#include "telemetry.hpp"

#include <stdio.h>
#include <string.h>

#include "apex_math.hpp"
#include "framing.hpp"
#include "params.hpp"
#include "tunables.hpp"

namespace apex {
namespace tlm {

namespace {
// stream message bits (pending_)
enum StreamBit : uint16_t {
  BIT_STATUS = 1u << 0, BIT_IMU = 1u << 1, BIT_POWER = 1u << 2, BIT_CONTROL = 1u << 3,
  BIT_THERMAL = 1u << 4, BIT_FAULTS = 1u << 5
};
const uint8_t kStreamOrder[] = {MSG_STATUS, MSG_IMU, MSG_POWER, MSG_CONTROL, MSG_THERMAL, MSG_FAULTS};
const uint16_t kStreamBits[] = {BIT_STATUS, BIT_IMU, BIT_POWER, BIT_CONTROL, BIT_THERMAL, BIT_FAULTS};
constexpr int kStreams = 6;

const char* const kStateNames[] = {"DISARMED", "ARMED", "FAILSAFE", "CUTOFF"};
const char* state_name(uint8_t s) { return s < 4 ? kStateNames[s] : "?"; }

struct FaultName {
  uint32_t bit;
  const char* name;
};
const FaultName kFaultNames[] = {
    {APEX_F_LINK_LOST, "link lost"},         {APEX_F_IMU, "IMU fault"},
    {APEX_F_ADC_VBATT, "ADC vbatt fault"},   {APEX_F_ADC_IMOTOR, "ADC current fault"},
    {APEX_F_ADC_NTC_MOSFET, "MOSFET NTC fault"}, {APEX_F_ADC_NTC_MOTOR, "motor NTC fault"},
    {APEX_F_MOSFET_DERATE, "MOSFET derate"}, {APEX_F_MOSFET_CUT, "MOSFET over-temp cut"},
    {APEX_F_MOTOR_DERATE, "motor derate"},   {APEX_F_MOTOR_CUT, "motor over-temp cut"},
    {APEX_F_BATT_DERATE, "battery low derate"}, {APEX_F_BATT_CUTOFF, "battery cutoff"},
    {APEX_F_DRIVER, "DRV8701 nFAULT"},       {APEX_F_I2T_SPENT, "I2t peak budget spent"},
};
}  // namespace

void Link::reset(uint32_t now_us) {
  rx_len_ = 0;
  rx_overflow_ = false;
  tx_seq_ = 0;
  rq_head_ = rq_count_ = 0;
  lq_head_ = lq_count_ = 0;
  save_pending_ = false;
  save_seq_ = 0;
  next_fast_us_ = now_us;
  fast_count_ = 0;
  pending_ = 0;
  in_ = apex_inputs{};
  out_ = apex_outputs{};
  have_snapshot_ = false;
  last_obs_us_ = now_us;
  boot_us_ = now_us;
  charge_as_ = 0.0f;
  t_fet_max_ = t_mot_max_ = 0.0f;
  latched_ = 0;
  st_ = LinkStats{};
  queue_hello();  // announce on (re)connect
}

// ------------------------------------------------------------------------------------------------- rx
void Link::rx(const uint8_t* data, size_t n) {
  for (size_t i = 0; i < n; ++i) {
    const uint8_t b = data[i];
    if (b == 0) {
      if (rx_overflow_) {
        ++st_.rx_overflows;
      } else if (rx_len_ > 0) {
        uint8_t dec[kMaxFrame];
        const long m = cobs_decode(rx_buf_, rx_len_, dec, sizeof(dec));
        if (m < 0) {
          ++st_.rx_cobs_errors;
        } else if (static_cast<size_t>(m) < kHeader + kCrcLen) {
          ++st_.rx_length_errors;
        } else {
          const size_t pl = static_cast<size_t>(m) - kCrcLen;
          if (get_u16(dec + pl) != crc16_ccitt(dec, pl)) {
            ++st_.rx_crc_errors;
          } else {
            ++st_.rx_frames;
            handle_frame(dec, pl);
          }
        }
      }
      rx_len_ = 0;
      rx_overflow_ = false;
    } else if (rx_len_ < sizeof(rx_buf_)) {
      rx_buf_[rx_len_++] = b;
    } else {
      rx_overflow_ = true;  // too long for any valid frame: drop until the next delimiter
    }
  }
}

void Link::handle_frame(const uint8_t* p, size_t n) {
  const uint8_t ver = p[0], id = p[1], seq = p[2];
  const uint8_t* body = p + kHeader;
  const size_t bn = n - kHeader;
  if (ver != params::kTlmProtocolVersion) {
    ++st_.rx_version_errors;
    queue_ack(id, seq, ACK_BAD_VERSION, 0);
    return;
  }
  switch (id) {
    case CMD_PING:
      queue_hello();
      queue_ack(id, seq, ACK_OK, 0);
      break;
    case CMD_PARAM_GET:
      if (bn != 1) {
        ++st_.rx_length_errors;
        queue_ack(id, seq, ACK_BAD_LENGTH, 0);
      } else if (body[0] == kParamAll) {
        if (kReplyQueue - rq_count_ < static_cast<size_t>(TUN_COUNT) + 1u) {
          queue_ack(id, seq, ACK_BUSY, body[0]);
        } else {
          for (uint8_t i = 0; i < TUN_COUNT; ++i) queue_param(i);
          queue_ack(id, seq, ACK_OK, body[0]);
        }
      } else if (tunable_info(body[0]) == nullptr) {
        queue_ack(id, seq, ACK_BAD_ID, body[0]);
      } else {
        queue_param(body[0]);
        queue_ack(id, seq, ACK_OK, body[0]);
      }
      break;
    case CMD_PARAM_SET:
      if (bn != 5) {
        ++st_.rx_length_errors;
        queue_ack(id, seq, ACK_BAD_LENGTH, 0);
      } else {
        const TunSetResult r = tunable_set(body[0], get_f32(body + 1));
        if (r == TUN_SET_OK || r == TUN_SET_CLAMPED) queue_param(body[0]);
        const uint8_t st = r == TUN_SET_OK ? ACK_OK
                           : r == TUN_SET_CLAMPED ? ACK_CLAMPED
                           : r == TUN_SET_BAD_ID  ? ACK_BAD_ID
                                                  : ACK_BAD_VALUE;
        queue_ack(id, seq, st, body[0]);
      }
      break;
    case CMD_PARAM_SAVE:
      if (save_pending_) {
        queue_ack(id, seq, ACK_BUSY, 0);
      } else {
        save_pending_ = true;  // ACK when the HAL reports the flash write
        save_seq_ = seq;
      }
      break;
    case CMD_PARAM_DEFAULTS:
      tunables_reset();
      queue_ack(id, seq, ACK_OK, 0);
      break;
    case CMD_CLEAR_FAULTS:
      latched_ = out_.faults;
      queue_ack(id, seq, ACK_OK, 0);
      break;
    default:
      queue_ack(id, seq, ACK_UNKNOWN, 0);
      break;
  }
}

void Link::save_done(bool ok) {
  if (!save_pending_) return;
  save_pending_ = false;
  queue_ack(CMD_PARAM_SAVE, save_seq_, ok ? ACK_OK : ACK_SAVE_FAILED, 0);
  log(ok ? LOG_INFO : LOG_ERROR, ok ? "parameters saved to flash" : "parameter save FAILED", last_obs_us_);
}

// ------------------------------------------------------------------------------------------------- replies
bool Link::queue_reply(uint8_t id, const uint8_t* body, size_t n) {
  if (rq_count_ >= kReplyQueue) {
    ++st_.replies_dropped;
    return false;
  }
  Reply& r = replies_[(rq_head_ + rq_count_) % kReplyQueue];
  r.data[0] = id;
  memcpy(r.data + 1, body, n);
  r.len = static_cast<uint8_t>(n + 1);
  ++rq_count_;
  return true;
}

void Link::queue_ack(uint8_t cmd, uint8_t seq, uint8_t status, uint8_t arg) {
  const uint8_t b[4] = {cmd, seq, status, arg};
  queue_reply(MSG_ACK, b, sizeof(b));
}

void Link::queue_param(uint8_t id) {
  const TunableInfo* in = tunable_info(id);
  uint8_t b[2 + 16 + kParamNameLen + kParamUnitLen] = {};
  b[0] = id;
  b[1] = static_cast<uint8_t>((in->integer ? 1u : 0u) | (tunables().v[id] != in->def ? 2u : 0u));
  put_f32(b + 2, tunables().v[id]);
  put_f32(b + 6, in->min);
  put_f32(b + 10, in->max);
  put_f32(b + 14, in->def);
  strncpy(reinterpret_cast<char*>(b + 18), in->name, kParamNameLen - 1);
  strncpy(reinterpret_cast<char*>(b + 18 + kParamNameLen), in->unit, kParamUnitLen - 1);
  queue_reply(MSG_PARAM, b, sizeof(b));
}

void Link::queue_hello() {
  uint8_t b[20] = {};
  b[0] = static_cast<uint8_t>(params::kTlmProtocolVersion);
  b[1] = TUN_COUNT;
  put_u16(b + 2, static_cast<uint16_t>(params::kControlRateHz));
  put_u16(b + 4, static_cast<uint16_t>(tun(TUN_TELEMETRY_HZ)));
  put_u32(b + 6, kFwVersion);
  put_u32(b + 10, elapsed_us(last_obs_us_, boot_us_));
  put_u32(b + 14, st_.rx_frames);
  put_u16(b + 18, static_cast<uint16_t>(st_.rx_crc_errors + st_.rx_cobs_errors + st_.rx_length_errors));
  queue_reply(MSG_HELLO, b, sizeof(b));
}

void Link::log(uint8_t level, const char* text, uint32_t now_us) {
  if (lq_count_ == kLogQueue) {  // drop the oldest
    lq_head_ = (lq_head_ + 1) % kLogQueue;
    --lq_count_;
    ++st_.log_dropped;
  }
  LogEntry& e = logs_[(lq_head_ + lq_count_) % kLogQueue];
  e.t_us = now_us;
  e.level = level;
  size_t n = 0;
  while (n < kLogTextMax && text[n] != '\0') {
    e.text[n] = text[n];
    ++n;
  }
  e.len = static_cast<uint8_t>(n);
  ++lq_count_;
}

// ------------------------------------------------------------------------------------------------- observe
void Link::observe(const apex_inputs& in, const apex_outputs& out) {
  const uint32_t now = in.now_us;
  if (have_snapshot_) {
    const float dt = clampf(us_to_s(elapsed_us(now, last_obs_us_)), 0.0f, params::kMaxDtS * 50.0f);
    const bool drive = out_.bridge_mode == APEX_FWD || out_.bridge_mode == APEX_REV;
    // battery current through the bridge: motor current x duty in drive (slow decay recirculates the rest)
    charge_as_ += (drive ? absf(out_.i_motor_est) * out_.duty : 0.0f) * dt;
    if (out.state != out_.state) {
      char t[kLogTextMax];
      snprintf(t, sizeof(t), "state %s -> %s", state_name(out_.state), state_name(out.state));
      log(out.state == APEX_ARMED || out.state == APEX_DISARMED ? LOG_INFO : LOG_WARN, t, now);
    }
  }
  const uint32_t prev = have_snapshot_ ? out_.faults : 0u;
  const uint32_t rising = out.faults & ~prev & kLoggedFaults;
  for (const FaultName& f : kFaultNames) {
    if (rising & f.bit) log(f.bit & (APEX_F_MOSFET_CUT | APEX_F_MOTOR_CUT | APEX_F_BATT_CUTOFF | APEX_F_DRIVER)
                                ? LOG_ERROR : LOG_WARN, f.name, now);
  }
  latched_ |= out.faults & kLoggedFaults;
  t_fet_max_ = have_snapshot_ ? maxf(t_fet_max_, out.t_mosfet_c) : out.t_mosfet_c;
  t_mot_max_ = have_snapshot_ ? maxf(t_mot_max_, out.t_motor_c) : out.t_motor_c;
  in_ = in;
  out_ = out;
  have_snapshot_ = true;
  last_obs_us_ = now;
}

// ------------------------------------------------------------------------------------------------- tx
size_t Link::body_stream(uint8_t id, uint8_t* b) const {
  const apex_inputs& in = in_;
  const apex_outputs& o = out_;
  put_u32(b, in.now_us);
  switch (id) {
    case MSG_STATUS: {
      b[4] = o.state;
      b[5] = o.esc_state;
      b[6] = o.bridge_mode;
      b[7] = o.lights;
      put_u32(b + 8, o.faults);
      const float f[] = {o.v_est, o.v_wheel, o.throttle_cmd, o.steer_cmd, o.road_wheel_rad, o.duty, o.derate};
      for (int i = 0; i < 7; ++i) put_f32(b + 12 + 4 * i, f[i]);
      b[40] = static_cast<uint8_t>((in.tc_enable ? 1u : 0u) | (in.yaw_enable ? 2u : 0u) |
                                   (in.link_connected ? 4u : 0u) | (in.imu_ok ? 8u : 0u));
      return 41;
    }
    case MSG_IMU: {
      const float f[] = {in.ax, in.ay, in.az, in.gz, o.yaw_ref, o.yaw_excess};
      for (int i = 0; i < 6; ++i) put_f32(b + 4 + 4 * i, f[i]);
      return 28;
    }
    case MSG_POWER: {
      const bool drive = o.bridge_mode == APEX_FWD || o.bridge_mode == APEX_REV;
      const float f[] = {o.vbatt, o.vbatt_filt, o.i_motor_est, drive ? absf(o.i_motor_est) * o.duty : 0.0f,
                         o.i_limit, o.i2t_budget, charge_mah()};
      for (int i = 0; i < 7; ++i) put_f32(b + 4 + 4 * i, f[i]);
      return 32;
    }
    case MSG_CONTROL: {
      const float f[] = {o.slip_est, o.accel_bias, o.tc_scale, o.yaw_scale, o.servo_rad, o.servo_pulse_us,
                         o.tail_duty};
      for (int i = 0; i < 7; ++i) put_f32(b + 4 + 4 * i, f[i]);
      return 32;
    }
    case MSG_THERMAL: {
      const float f[] = {o.t_mosfet_c, o.t_motor_c, t_fet_max_, t_mot_max_};
      for (int i = 0; i < 4; ++i) put_f32(b + 4 + 4 * i, f[i]);
      return 20;
    }
    default: {  // MSG_FAULTS
      put_u32(b + 4, o.faults);
      put_u32(b + 8, latched_);
      b[12] = o.state;
      return 13;
    }
  }
}

size_t Link::frame(uint8_t id, const uint8_t* body, size_t n, uint8_t* out, size_t cap) {
  uint8_t p[kMaxPayload + kCrcLen];
  p[0] = static_cast<uint8_t>(params::kTlmProtocolVersion);
  p[1] = id;
  p[2] = tx_seq_;
  memcpy(p + kHeader, body, n);
  const size_t pl = kHeader + n;
  put_u16(p + pl, crc16_ccitt(p, pl));
  if (cap < cobs_max_encoded(pl + kCrcLen) + 1u) return 0;
  const size_t m = cobs_encode(p, pl + kCrcLen, out, cap - 1u);
  out[m] = 0;
  ++tx_seq_;
  ++st_.tx_frames;
  return m + 1;
}

size_t Link::tx(uint32_t now_us, uint8_t* buf, size_t cap) {
  size_t w = 0;
  // 1) replies (ACK / PARAM / HELLO)
  while (rq_count_ > 0) {
    const Reply& r = replies_[rq_head_];
    const size_t m = frame(r.data[0], r.data + 1, r.len - 1u, buf + w, cap - w);
    if (m == 0) return w;
    w += m;
    rq_head_ = (rq_head_ + 1) % kReplyQueue;
    --rq_count_;
  }
  // 2) streams: a new period marks the fast messages (and every slow_divider-th period the slow ones) pending
  if (have_snapshot_ && time_reached(now_us, next_fast_us_)) {
    const uint32_t period = s_to_us(1.0f / clampf(tun(TUN_TELEMETRY_HZ), static_cast<float>(params::kTlmRateMinHz),
                                                  static_cast<float>(params::kTlmRateMaxHz)));
    next_fast_us_ = diff_us(now_us, next_fast_us_) > static_cast<int32_t>(period) ? now_us + period
                                                                                   : next_fast_us_ + period;
    pending_ |= BIT_STATUS | BIT_IMU | BIT_POWER | BIT_CONTROL;
    if (fast_count_++ % static_cast<uint32_t>(params::kTlmSlowDivider) == 0) pending_ |= BIT_THERMAL | BIT_FAULTS;
  }
  for (int i = 0; i < kStreams; ++i) {
    if (!(pending_ & kStreamBits[i])) continue;
    uint8_t b[kMaxPayload];
    const size_t n = body_stream(kStreamOrder[i], b);
    const size_t m = frame(kStreamOrder[i], b, n, buf + w, cap - w);
    if (m == 0) return w;
    w += m;
    pending_ = static_cast<uint16_t>(pending_ & ~kStreamBits[i]);
  }
  // 3) one log line per call
  if (lq_count_ > 0) {
    const LogEntry& e = logs_[lq_head_];
    uint8_t b[5 + kLogTextMax];
    put_u32(b, e.t_us);
    b[4] = e.level;
    memcpy(b + 5, e.text, e.len);
    const size_t m = frame(MSG_LOG, b, 5u + e.len, buf + w, cap - w);
    if (m == 0) return w;
    w += m;
    lq_head_ = (lq_head_ + 1) % kLogQueue;
    --lq_count_;
  }
  return w;
}

}  // namespace tlm
}  // namespace apex
