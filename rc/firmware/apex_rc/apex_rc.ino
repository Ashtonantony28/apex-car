// Apex RC main board firmware: ESP32-S3-WROOM-1 + DRV8701P + ICM-42688-P, Xbox Series pad over BLE (Bluepad32).
// This sketch is the HAL only: every decision is in the portable core (rc/firmware/core, library apex_core).
// Pins and scaling come from rc/ecad/io_map.yaml through the generated params.hpp (no pin literals here).
// Board package: esp32-bluepad32 4.1.0 (arduino-esp32 2.0.17, ESP-IDF 4.4), board "ESP32S3 Dev Module".
//
//   control task, core 1, 500 Hz: read IMU (SPI), ADCs, hall, link snapshot -> Controller::step -> bridge,
//                                 servo, lights
//   loop(), core 1, low priority: Bluepad32 update, assist toggles, rumble, USB-serial telemetry at 50 Hz
//   Bluetooth runs on core 0 (Bluepad32 / BTstack)
#include <apex_core.h>

#include <Arduino.h>
#include <Bluepad32.h>
#include <SPI.h>
#include <driver/mcpwm.h>

namespace P = apex::params;
namespace IO = apex::params::io;

// ------------------------------------------------------------------ peripherals (channel allocation only)
static const uint8_t kLedcServo = 0;            // LEDC timer 0 (ch0/ch1 share it: servo + fallback ESC, 50 Hz)
static const uint8_t kLedcEsc = 1;
static const uint8_t kLedcHeadL = 2, kLedcHeadR = 3, kLedcTailL = 4, kLedcTailR = 5;
static const uint8_t kServoBits = 16;
static const uint32_t kLightHz = 1000;          // flicker-free on camera
static const uint8_t kLightBits = 8;
static const uint32_t kSpiHz = 10000000;        // ICM-42688-P SPI <= 24 MHz (DS-000347 tab. 9)
static const int kIsenseSamples = 8;            // async oversampling of SO -> mean = i_motor x duty
static const uint32_t kNtcEverySteps = 25;      // NTCs are slow: 20 Hz is plenty
static const uint32_t kWakeUs = 1000;           // DRV8701 nSLEEP wake time t_WAKE (SLVSCX5B)

// ICM-42688-P registers (DS-000347 rev 1.8, sec. 14/15)
static const uint8_t kRegDeviceConfig = 0x11, kRegAccelX1 = 0x1F, kRegPwrMgmt0 = 0x4E, kRegGyroConfig0 = 0x4F;
static const uint8_t kRegAccelConfig0 = 0x50, kRegWhoAmI = 0x75, kWhoAmI = 0x47, kSpiRead = 0x80;
static const uint8_t kPwrAccelGyroLn = 0x0F;    // gyro + accel low-noise mode
static const uint8_t kFs2000dps = 0x00, kFs16g = 0x00, kOdr1k = 0x06;  // FS_SEL << 5 | ODR

// ------------------------------------------------------------------ shared state
static portMUX_TYPE g_mux = portMUX_INITIALIZER_UNLOCKED;
static volatile uint32_t g_hall_count = 0;
static volatile uint32_t g_hall_edge_us = 0;
static apex_inputs g_link;          // link fields only, written by loop()
static apex_outputs g_out;          // snapshot for telemetry
static uint32_t g_overruns = 0, g_imu_errors = 0, g_report_gap_max_us = 0;
static apex::Controller g_core;
static ControllerPtr g_pad = nullptr;
static SPIClass g_spi(FSPI);

// ------------------------------------------------------------------ hall (spur gear, 2 magnets)
static void IRAM_ATTR hall_isr() {
  // GPIO interrupt instead of PCNT: the core needs the edge TIME for a period measurement, PCNT only counts
  const uint32_t t = micros();
  portENTER_CRITICAL_ISR(&g_mux);
  g_hall_count = g_hall_count + 1;
  g_hall_edge_us = t;
  portEXIT_CRITICAL_ISR(&g_mux);
}

// ------------------------------------------------------------------ DRV8701P bridge (Table 2, SLVSCX5B)
//   IN1 IN2: 00 coast, 10 forward, 01 reverse, 11 brake (both low sides, slow decay)
//   FWD duty d: IN1 = 1, IN2 high (brake) for 1 - d -> drive / slow-decay PWM, linear in d
//   REV duty d: IN2 = 1, IN1 high for 1 - d
//   BRAKE duty d: IN1 = IN2 = PWM d (synchronous, same timer): brake for d, coast for 1 - d
static void gen_level(mcpwm_generator_t g, bool high) {
  if (high) mcpwm_set_signal_high(MCPWM_UNIT_0, MCPWM_TIMER_0, g);
  else mcpwm_set_signal_low(MCPWM_UNIT_0, MCPWM_TIMER_0, g);
}
static void gen_pwm(mcpwm_generator_t g, float frac_high) {
  mcpwm_set_duty(MCPWM_UNIT_0, MCPWM_TIMER_0, g, frac_high * 100.0f);
  mcpwm_set_duty_type(MCPWM_UNIT_0, MCPWM_TIMER_0, g, MCPWM_DUTY_MODE_0);
}
static void bridge_write(uint8_t mode, float duty) {
  const float d = apex::clampf(duty, 0.0f, 1.0f);
  switch (mode) {
    case APEX_FWD: gen_level(MCPWM_GEN_A, true); gen_pwm(MCPWM_GEN_B, 1.0f - d); break;
    case APEX_REV: gen_pwm(MCPWM_GEN_A, 1.0f - d); gen_level(MCPWM_GEN_B, true); break;
    case APEX_BRAKE: gen_pwm(MCPWM_GEN_A, d); gen_pwm(MCPWM_GEN_B, d); break;
    default: gen_level(MCPWM_GEN_A, false); gen_level(MCPWM_GEN_B, false); break;  // coast
  }
}
static void bridge_init() {
  pinMode(IO::kPin_MOT_NSLEEP, OUTPUT);
  digitalWrite(IO::kPin_MOT_NSLEEP, LOW);
  mcpwm_gpio_init(MCPWM_UNIT_0, MCPWM0A, IO::kPin_MOT_IN1);
  mcpwm_gpio_init(MCPWM_UNIT_0, MCPWM0B, IO::kPin_MOT_IN2);
  mcpwm_config_t cfg;
  cfg.frequency = P::kPwmFrequencyHz;
  cfg.cmpr_a = 0.0f;
  cfg.cmpr_b = 0.0f;
  cfg.duty_mode = MCPWM_DUTY_MODE_0;
  cfg.counter_mode = MCPWM_UP_COUNTER;
  mcpwm_init(MCPWM_UNIT_0, MCPWM_TIMER_0, &cfg);
  bridge_write(APEX_COAST, 0.0f);
  digitalWrite(IO::kPin_MOT_NSLEEP, IO::kActiveLow_MOT_NSLEEP ? LOW : HIGH);
  delayMicroseconds(kWakeUs);
  pinMode(IO::kPin_MOT_NFAULT, INPUT);   // board pull-ups (io_map pull: up)
  pinMode(IO::kPin_MOT_SNSOUT, INPUT);
}

// ------------------------------------------------------------------ servo + lights (LEDC, arduino-esp32 2.x API)
static void servo_write_us(float us) {
  const float period_us = 1.0e6f / static_cast<float>(IO::kServoFrameHz);
  const uint32_t full = (1u << kServoBits) - 1u;
  ledcWrite(kLedcServo, static_cast<uint32_t>(us / period_us * static_cast<float>(full)));
}
static void light_write(uint8_t ch, float frac) {
  ledcWrite(ch, static_cast<uint32_t>(apex::clampf(frac, 0.0f, 1.0f) * ((1u << kLightBits) - 1u)));
}
static void outputs_init() {
  ledcSetup(kLedcServo, IO::kServoFrameHz, kServoBits);
  ledcAttachPin(IO::kPin_SERVO_PWM, kLedcServo);
  ledcSetup(kLedcEsc, IO::kServoFrameHz, kServoBits);   // fallback external ESC header (J4): held at neutral
  ledcAttachPin(IO::kPin_ESC_PWM, kLedcEsc);
  servo_write_us(IO::kServoCentreUs);
  ledcWrite(kLedcEsc, static_cast<uint32_t>(IO::kServoCentreUs * IO::kServoFrameHz / 1.0e6f * ((1u << kServoBits) - 1u)));
  const uint8_t ch[4] = {kLedcHeadL, kLedcHeadR, kLedcTailL, kLedcTailR};
  const int pin[4] = {IO::kPin_LIGHT_HEAD_L, IO::kPin_LIGHT_HEAD_R, IO::kPin_LIGHT_TAIL_L, IO::kPin_LIGHT_TAIL_R};
  for (int i = 0; i < 4; ++i) {
    ledcSetup(ch[i], kLightHz, kLightBits);
    ledcAttachPin(pin[i], ch[i]);
    light_write(ch[i], 0.0f);
  }
  pinMode(IO::kPin_LED_R, OUTPUT);
  pinMode(IO::kPin_LED_G, OUTPUT);
  pinMode(IO::kPin_LED_B, OUTPUT);
}
// Indicators flash the head + tail lamp on that side (the scale body has no amber lamps)
static void lights_write(const apex_outputs& o) {
  const bool il = o.lights & APEX_LIGHT_IND_LEFT, ir = o.lights & APEX_LIGHT_IND_RIGHT;
  const bool ind = (o.state == APEX_ARMED || o.state == APEX_FAILSAFE || o.state == APEX_CUTOFF);
  const float head = (o.lights & APEX_LIGHT_HEAD) ? P::kHeadDim : 0.0f;
  const float rev = (o.lights & APEX_LIGHT_REVERSE) ? 1.0f : 0.0f;  // reverse: tails full (no white rear lamp)
  const float tail = apex::maxf(o.tail_duty, rev);
  light_write(kLedcHeadL, (ind && il) ? 1.0f : ((ind && ir) ? 0.0f : head));
  light_write(kLedcHeadR, (ind && ir) ? 1.0f : ((ind && il) ? 0.0f : head));
  light_write(kLedcTailL, (ind && il) ? 1.0f : ((ind && ir) ? 0.0f : tail));
  light_write(kLedcTailR, (ind && ir) ? 1.0f : ((ind && il) ? 0.0f : tail));
  // status RGB: green armed, blue disarmed (red = fault bits), magenta failsafe, red cutoff
  const bool fault = (o.faults & (APEX_F_IMU | APEX_F_ADC_VBATT | APEX_F_ADC_IMOTOR | APEX_F_DRIVER | APEX_F_MOSFET_CUT |
                                  APEX_F_MOTOR_CUT)) != 0;
  const bool r = fault || o.state == APEX_FAILSAFE || o.state == APEX_CUTOFF;
  const bool g = o.state == APEX_ARMED && !fault;
  const bool b = o.state == APEX_DISARMED || o.state == APEX_FAILSAFE;
  digitalWrite(IO::kPin_LED_R, (r != IO::kActiveLow_LED_R) ? HIGH : LOW);
  digitalWrite(IO::kPin_LED_G, (g != IO::kActiveLow_LED_G) ? HIGH : LOW);
  digitalWrite(IO::kPin_LED_B, (b != IO::kActiveLow_LED_B) ? HIGH : LOW);
}

// ------------------------------------------------------------------ ADC (ADC1 only: ADC2 is unusable with BLE)
static uint16_t mv_to_counts(uint32_t mv) {
  const float c = static_cast<float>(mv) * 1.0e-3f / IO::kAdcFullScaleV * static_cast<float>(IO::kAdcMaxCounts);
  return static_cast<uint16_t>(apex::clampf(c, 0.0f, static_cast<float>(IO::kAdcMaxCounts)));
}
static void adc_init() {
  const int pins[5] = {IO::kPin_MOT_ISENSE, IO::kPin_VBAT_SENSE, IO::kPin_TEMP_FET, IO::kPin_TEMP_MOTOR,
                       IO::kPin_V6_SENSE};
  for (int i = 0; i < 5; ++i) analogSetPinAttenuation(pins[i], ADC_11db);
}

// ------------------------------------------------------------------ ICM-42688-P over SPI
static void imu_write(uint8_t reg, uint8_t v) {
  g_spi.beginTransaction(SPISettings(kSpiHz, MSBFIRST, SPI_MODE0));
  digitalWrite(IO::kPin_IMU_CS, LOW);
  g_spi.transfer(reg);
  g_spi.transfer(v);
  digitalWrite(IO::kPin_IMU_CS, HIGH);
  g_spi.endTransaction();
}
static void imu_read(uint8_t reg, uint8_t* buf, size_t n) {
  g_spi.beginTransaction(SPISettings(kSpiHz, MSBFIRST, SPI_MODE0));
  digitalWrite(IO::kPin_IMU_CS, LOW);
  g_spi.transfer(reg | kSpiRead);
  for (size_t i = 0; i < n; ++i) buf[i] = g_spi.transfer(0);
  digitalWrite(IO::kPin_IMU_CS, HIGH);
  g_spi.endTransaction();
}
static bool imu_init() {
  pinMode(IO::kPin_IMU_CS, OUTPUT);
  digitalWrite(IO::kPin_IMU_CS, HIGH);
  g_spi.begin(IO::kPin_IMU_SCLK, IO::kPin_IMU_MISO, IO::kPin_IMU_MOSI, IO::kPin_IMU_CS);
  imu_write(kRegDeviceConfig, 0x01);  // soft reset
  delay(2);
  uint8_t who = 0;
  imu_read(kRegWhoAmI, &who, 1);
  if (who != kWhoAmI) return false;
  imu_write(kRegGyroConfig0, static_cast<uint8_t>(kFs2000dps << 5 | kOdr1k));
  imu_write(kRegAccelConfig0, static_cast<uint8_t>(kFs16g << 5 | kOdr1k));
  imu_write(kRegPwrMgmt0, kPwrAccelGyroLn);
  delay(1);  // >= 200 us before further register writes after a mode change (DS sec. 12.9)
  return true;
}
static bool imu_sample(apex_inputs& in) {
  uint8_t b[12];
  imu_read(kRegAccelX1, b, sizeof(b));
  float a[3], g[3];
  const float as = IO::kImuAccelFullScaleMps2 / 32768.0f, gs = IO::kImuGyroFullScaleRadS / 32768.0f;
  for (int i = 0; i < 3; ++i) {
    a[i] = static_cast<int16_t>(b[2 * i] << 8 | b[2 * i + 1]) * as;
    g[i] = static_cast<int16_t>(b[6 + 2 * i] << 8 | b[6 + 2 * i + 1]) * gs;
  }
  const bool all_ff = (b[0] == 0xFF && b[1] == 0xFF && b[2] == 0xFF && b[3] == 0xFF);  // MISO stuck high
  in.ax = IO::kImuSignX * a[IO::kImuAxisX];
  in.ay = IO::kImuSignY * a[IO::kImuAxisY];
  in.az = IO::kImuSignZ * a[IO::kImuAxisZ];
  in.gz = IO::kImuSignZ * g[IO::kImuAxisZ];
  return !all_ff;
}

// ------------------------------------------------------------------ control task (500 Hz)
static bool g_imu_present = false;

static void control_task(void*) {
  TickType_t wake = xTaskGetTickCount();
  const TickType_t period = pdMS_TO_TICKS(1000 / P::kControlRateHz) > 0 ? pdMS_TO_TICKS(1000 / P::kControlRateHz) : 1;
  uint32_t step = 0;
  uint16_t ntc_fet = 0, ntc_mot = 0;
  for (;;) {
    vTaskDelayUntil(&wake, period);
    const uint32_t t0 = micros();
    apex_inputs in;
    portENTER_CRITICAL(&g_mux);
    in = g_link;
    in.hall_count = g_hall_count;
    in.hall_last_edge_us = g_hall_edge_us;
    portEXIT_CRITICAL(&g_mux);
    in.now_us = t0;
    in.imu_ok = g_imu_present && imu_sample(in);
    if (!in.imu_ok) ++g_imu_errors;
    in.imu_stamp_us = micros();
    uint32_t isum = 0;
    for (int i = 0; i < kIsenseSamples; ++i) isum += analogReadMilliVolts(IO::kPin_MOT_ISENSE);
    in.adc_imotor = mv_to_counts(isum / kIsenseSamples);
    in.adc_vbatt = mv_to_counts(analogReadMilliVolts(IO::kPin_VBAT_SENSE));
    if (step % kNtcEverySteps == 0) {
      ntc_fet = mv_to_counts(analogReadMilliVolts(IO::kPin_TEMP_FET));
      ntc_mot = mv_to_counts(analogReadMilliVolts(IO::kPin_TEMP_MOTOR));
    }
    in.adc_ntc_mosfet = ntc_fet;
    in.adc_ntc_motor = ntc_mot;
    in.driver_fault = (digitalRead(IO::kPin_MOT_NFAULT) == (IO::kActiveLow_MOT_NFAULT ? LOW : HIGH)) ? 1 : 0;
    in.hw_chop = (digitalRead(IO::kPin_MOT_SNSOUT) == (IO::kActiveLow_MOT_SNSOUT ? LOW : HIGH)) ? 1 : 0;

    apex_outputs o;
    g_core.step(in, o);
    bridge_write(o.bridge_mode, o.duty);
    servo_write_us(o.servo_pulse_us);
    lights_write(o);
    portENTER_CRITICAL(&g_mux);
    g_out = o;
    portEXIT_CRITICAL(&g_mux);
    if (micros() - t0 > 1000000u / P::kControlRateHz) ++g_overruns;
    ++step;
  }
}

// ------------------------------------------------------------------ Bluepad32 (Xbox Series pad, BLE)
static void on_connected(ControllerPtr ctl) {
  if (g_pad == nullptr) {
    g_pad = ctl;
    Serial.printf("pad connected: %s\n", ctl->getModelName().c_str());
  } else {
    ctl->disconnect();  // one driver
  }
}
static void on_disconnected(ControllerPtr ctl) {
  if (ctl != g_pad) return;
  g_pad = nullptr;
  portENTER_CRITICAL(&g_mux);
  g_link.link_connected = 0;  // -> failsafe in the core (immediately)
  portEXIT_CRITICAL(&g_mux);
  Serial.println("pad disconnected");
}
static void read_pad() {
  static bool y_prev = false, x_prev = false;
  static uint32_t last_rx = 0;
  if (g_pad == nullptr || !g_pad->isConnected() || !g_pad->hasData()) return;
  const uint32_t now = micros();
  if (last_rx != 0 && now - last_rx > g_report_gap_max_us) g_report_gap_max_us = now - last_rx;
  last_rx = now;
  const bool y = g_pad->y(), x = g_pad->x();
  portENTER_CRITICAL(&g_mux);
  g_link.link_connected = 1;
  g_link.link_last_rx_us = now;
  g_link.throttle_trigger = g_pad->throttle() / 1023.0f;  // right trigger (Bluepad32 0..1023)
  g_link.brake_trigger = g_pad->brake() / 1023.0f;        // left trigger
  g_link.steer = -g_pad->axisX() / 512.0f;                // left stick; Bluepad32 + = right, ADR 0001 + = left
  if (y && !y_prev) g_link.tc_enable = !g_link.tc_enable;
  if (x && !x_prev) g_link.yaw_enable = !g_link.yaw_enable;
  const bool tc = g_link.tc_enable, yaw = g_link.yaw_enable;
  portEXIT_CRITICAL(&g_mux);
  if (y && !y_prev) g_pad->playDualRumble(0, tc ? 120 : 300, 0x80, 0x40);
  if (x && !x_prev) g_pad->playDualRumble(0, yaw ? 120 : 300, 0x40, 0x80);
  y_prev = y;
  x_prev = x;
}

void setup() {
  Serial.begin(115200);  // USB-Serial-JTAG (GPIO19/20)
  bridge_init();         // bridge off before anything else
  outputs_init();
  adc_init();
  pinMode(IO::kPin_WHEEL_HALL, INPUT);  // board 10k pull-up + RC filter
  attachInterrupt(digitalPinToInterrupt(IO::kPin_WHEEL_HALL), hall_isr, IO::kActiveLow_WHEEL_HALL ? FALLING : RISING);
  g_imu_present = imu_init();
  if (!g_imu_present) Serial.println("ICM-42688-P not found (WHO_AM_I): limp mode, no TC / yaw control");
  memset(&g_link, 0, sizeof(g_link));
  g_link.tc_enable = 1;
  g_link.yaw_enable = 1;
  g_core.init(micros(), 0);
  BP32.setup(&on_connected, &on_disconnected);
  BP32.enableVirtualDevice(false);
  xTaskCreatePinnedToCore(control_task, "apex_ctrl", 6144, nullptr, configMAX_PRIORITIES - 2, nullptr, 1);
  Serial.println(apex::telemetry_csv_header());
}

void loop() {
  if (BP32.update()) read_pad();
  static uint32_t last_telem = 0, last_link = 0, last_rumble = 0;
  const uint32_t now = millis();
  if (now - last_telem >= 1000u / P::kTelemetryRateHz) {
    last_telem = now;
    apex_outputs o;
    portENTER_CRITICAL(&g_mux);
    o = g_out;
    portEXIT_CRITICAL(&g_mux);
    char line[256];
    if (apex::telemetry_csv(o, micros(), line, sizeof(line)) > 0) Serial.println(line);
    if (g_pad && (o.faults & (APEX_F_BATT_DERATE | APEX_F_BATT_CUTOFF)) && now - last_rumble > 5000u) {
      last_rumble = now;
      g_pad->playDualRumble(0, 400, 0xC0, 0x40);  // low battery: rumble every 5 s
    }
  }
  if (now - last_link >= 2000u) {  // link / timing health (bench-check the report interval, docs/FIRMWARE.md)
    last_link = now;
    Serial.printf("#link max_report_gap_ms %.1f overruns %lu imu_err %lu\n", g_report_gap_max_us / 1000.0f,
                  static_cast<unsigned long>(g_overruns), static_cast<unsigned long>(g_imu_errors));
    g_report_gap_max_us = 0;
  }
  delay(1);
}
