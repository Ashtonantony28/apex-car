# Apex RC firmware (milestone M5)

The 1:10 car's firmware. It is a portable C++17 control core plus an ESP32-S3 Arduino HAL, with host
unit tests and firmware-in-the-loop (SIL) runs against `sim.rc_plant.RCPlant`.

**Every number below is MODELLED.** No hardware has run this code yet (CLAUDE.md rule 5).

## Verify

| What | Command | Result (2026-12-02) |
|---|---|---|
| Host unit tests | `make rc-fw-test` (`bash rc/firmware/tests/run.sh`) | 89 cases / 247 374 checks pass (2026-12-09), g++ ASan+UBSan `-Werror`; clang++ `-O2 -Werror`; core also builds as gnu++11 and gnu++17 with `-Wdouble-promotion`; core line coverage 100 % (1050/1050, minimum 95) |
| ESP32-S3 build | `make rc-fw-build` (`bash rc/firmware/build.sh`) | 602 653 B flash (18 % of 3 342 336), 70 996 B RAM (21 % of 327 680), no project warnings (2026-12-09) |
| SIL | `make sil` (`python -m rc.firmware.sil.run`) | 6/6 PASS; plots and `summary.json` in `out/sil/` |
| pytest | `pytest -q tests/test_rc_fw_params.py tests/test_rc_fw_sil.py` | 14 pass; `params.hpp` up to date; every SIL scenario gated |

## Layout

```
rc/firmware/
  gen_params.py      spec/rc.yaml + rc/ecad/io_map.yaml + rc/ecad/parts.yaml + tuning.yaml + sim.kinematics -> core/params.hpp
  tuning.yaml        firmware-only gains and thresholds (each one commented); everything physical comes from the spec
  core/              portable C++17: no heap, no Arduino/IDF includes, wrap-safe uint32 us time, float only
    apex_io.h          C structs apex_inputs / apex_outputs (the HAL <-> core contract; also the SIL ABI)
    apex_math.hpp      clamp / slew / LPF / wrap-safe time
    input_shaping      deadband, expo, rate limit (instant release and reversal to 0)
    esc                drive/brake/reverse state machine; never FWD<->REV in consecutive steps
    current_limit      I^2t budget, current controller, sensing model, back-EMF observer, regen floor, plug brake
    speed_estimator    hall period speed, hall+back-EMF wheel fusion, IMU/wheel vehicle-speed estimator
    traction           slip PI -> drive-current target; anti-lock scale in braking
    yaw_control        bicycle yaw-rate reference, counter-steer and throttle cut on excess yaw
    sensors            ADC counts -> volts, amps, degC (NTC Beta)
    supervisor         arming, link / IMU / ADC / thermal / battery failsafes, derates, latched LVC
    lights             head/tail/brake/indicators/hazard, status RGB
    apex_core          Controller::step: sense -> supervise -> estimate -> ESC -> assists -> limits -> outputs; CSV telemetry
  apex_rc/apex_rc.ino  ESP32-S3 HAL (the only hardware-specific code)
  build.sh             arduino-cli + esp32-bluepad32 4.1.0 -> out/fw_build/
  sil/                 apex_core_c.{h,cpp} C API (shared lib), build_lib.sh, run.py (ctypes + scenarios)
  tests/               mtest.hpp harness, test_modules.cpp, test_system.cpp, run.sh, coverage_report.py
```

## Control step (500 Hz, `control.control_rate_hz`)

1. **Wheel speed.** The hall period gives the speed, fused with the back-EMF speed (see Estimation).
2. **Supervisor.**
   - Link timeout `control.failsafe_timeout_s`.
   - IMU checks: stale, NaN or out of range.
   - ADC rails.
   - MOSFET and motor NTC derate, then cut (with hysteresis).
   - Battery: IR-compensated and low-passed, derate first, then a latched cutoff.
   - States: DISARMED → ARMED (requires neutral sticks held for 0.3 s), FAILSAFE, CUTOFF.
3. **Speed estimator.** Vehicle speed, slip and accelerometer bias.
4. **ESC.**
   - Throttle drives forward.
   - Stick back while rolling forward brakes. Reverse needs a stop plus a neutral pass.
   - A brake step is inserted between FWD and REV.
5. **Yaw control.** Counter-steer and throttle scale.
6. **Traction control.** Drive-current target, or the anti-lock scale.
7. **Current limiter.** Gives the final duty.
8. **Outputs.** Servo table, lights, telemetry.

## Bridge: DRV8701P (TI SLVSCX5B, Table 2)

| IN1 IN2 | Mode | HAL (MCPWM0, 20 kHz) |
|---|---|---|
| 0 0 | coast | both low |
| 1 0 | forward | IN1 high, IN2 PWM (1 − d): slow decay |
| 0 1 | reverse | mirrored |
| 1 1 | brake (both low-side FETs on) | both PWM d (coast for the rest of the period) |

Forward and reverse use slow decay. One consequence: a drive duty below the back-EMF ratio E/V
*brakes* the motor, and duty 0 is a full short brake. The core accounts for this with the regeneration floor and the plug-brake rules below.

## Current limit and sensing

- **Sensing (SLVSCX5B §7.3.4).**
  - The SO amplifier (A_V = 20, 1 mΩ shunt) only sees current while the bridge drives.
  - The ADC average is therefore ≈ i_motor × duty in drive, and 0 in brake.
  - Motor current = reading / duty, valid when duty ≥ 0.08.
  - In brake the current is modelled as d·E/R.
- **Budget.**
  - Limit: `peak_current_a` while an I²t budget lasts, then `current_limit_a` once it is spent.
  - The budget integrates (i² − I_c²)dt.
  - Capacity: (I_pk² − I_c²) × `peak_time_s`.
  - The peak returns once the budget is 50 % refilled.
  - Long-run RMS therefore never exceeds the continuous rating.
- **Current controller.**
  - Drive: d = d_prev + g·(R/V)·(I* − i_meas). Without a measurement it uses the model feed-forward (I*R + Ke·ω)/V.
  - For i = (Vd − E)/R the loop converges at rate (1 − g) without knowing E. The unit test shows this with a 40 % resistance error.
  - The loop acts on the unfiltered per-step reading. A low-pass inside the loop overshot to 79 A in the stall test, so the filter now feeds only the budget, the chop flag and telemetry.
- **Back-EMF observer.**
  - Drive: E = Vd − Ri. Plug brake: E = Ri − Vd.
  - Gives a motor-speed measurement every step, which the slow 2-magnet hall cannot.
- **Regeneration floor.** In drive, d ≥ (E − I_brake·R)/V. That braking current flows only through the unmeasured slow-decay path.
- **Hardware chopping.**
  - Firmware limit ≤ DRV8701 chop current: nominal 60.6 A from parts.yaml, minimum 41.3 A (see gaps).
  - Chopping is detected by SNSOUT (GPIO from io_map) or by measured i ≥ 0.95 × I_chop.
  - While it chops, the cap may fall but not rise.
- **Plug brake (failsafe only).** "Active brake" means driving against the motion below 2 m/s, where the short brake gets weak.
  - Current = 0.8 × the rear-axle traction-limit current (8.4 A), scaled by anti-lock. A zero target means zero.
  - While the short-circuit current E/R alone reaches that target, a partial-duty short brake is used instead. Duty 0 in plug would be a full short brake that anti-lock cannot modulate.
  - Plug duty is capped at E/V, so the plug fades as the wheel slows.
  - A plug measurement showing E ≈ 0 (wheel stopped or reversed) ends the plug until the mode is left.
  - The ESC also ends it when the IMU-based estimate drops below 0.15 m/s (`failsafe.active_brake_end_mps`). Once ended, it is latched off for the rest of that forced-brake episode, so a lagging estimate that swings back over the threshold cannot plug a wheel that has already stopped.
  - An earlier version fell back to the full brake current when anti-lock released and spun the wheel backwards. The unit test `current_limit_plug_brake` and the link-loss SIL now guard against this.

## Estimation

- **Hall.**
  - 2 magnets on the spur give one edge per π rad of spur, i.e. 38.2 mm of travel.
  - Speed is measured from edge periods over a ≥ 4 ms window, timestamped in the HAL ISR with micros().
  - Between edges the reading decays as one edge per elapsed time. **That value is only an upper bound** (`HallSpeed::decaying()`).
  - The reading reports 0 after 0.4 s with no edge.
  - The first edge after standstill marks the reading invalid until a period exists.
  - Measurement age = time since the reference edge + half the period.
- **Wheel fusion.**
  - v = v_bemf + h, with h low-passed (τ 0.15 s) towards v_hall − v_bemf(then).
  - v_bemf(then) is taken from a 64-sample history at the hall's age, so the hall lag does not enter the offset.
  - Without a back-EMF measurement (brake, coast, low duty) the hall is used alone, with its delay advanced by a_body × age.
- **Vehicle speed.**
  - Integrates IMU ax minus a learned bias, corrected by the wheel.
  - Strong gain (8/s) when rolling, or when the reading is physically impossible: car faster than a driven wheel, or slower than a braked wheel.
  - Weak gain (0.15/s) when slipping.
  - Bias is learned only from small innovations while rolling.
  - ZUPT at standstill.
  - A bound-only hall reading may pull the estimate down but never up. Without this rule, the braked-wheel rule dragged the estimate up to the decaying bound after a stop and delayed the stop detection.
  - Under braking, the IMU prediction never increases the speed (braking cannot push the car forward on level ground). The "braked wheel faster than the car" rule trusts only hall readings younger than 30 ms (`estimator.braked_wheel_max_age_s`): an older period describes the faster wheel of the past.

## Traction control and anti-lock

- **TC.**
  - PI on the slip error versus `control.traction_slip_target` (kp 0.8, ki 15/s, anti-windup).
  - Cuts immediately; releases at a bounded 4/s.
  - Output scale × I_pk (minimum 2 A) is a **drive-current target** enforced by the current controller.
  - Duty is a poor torque handle at low speed, where i = (Vd − E)/R is very sensitive to d. The duty-based version limit-cycled.
- **Braking.**
  - The same scale multiplies the short-brake duty, or the plug current (anti-lock).
- **Controls.** Gamepad Y toggles TC and X toggles yaw control (rumble confirms).

## Yaw stability

- **Reference.** r_ref = v·δ/(L + K·v²), saturated at μ·g/v.
  - K comes from the spec tyres: identical MF on both axles with front_share 0.48 gives K ≈ 0 (neutral).
  - μ = `wheels.mf_lateral.D`.
- **Action.**
  - Only the excess |r| − |r_ref| beyond a 0.08 rad/s deadband is acted on.
  - Counter-steer −`control.yaw_gain` × excess, limited to 50 % of lock.
  - Throttle scale 1 − 1.5 × excess.
- **Overshoot metric (SIL, used for the "halved" target).**
  - overshoot = (peak r − steady r) / steady r after a steer step.
  - steady = mean of the last 0.5 s of a 2.5 s hold; the speed is held by a driver loop.
  - Target: overshoot(on) ≤ (1 − 0.5) × overshoot(off).

## Failsafes

- **Link.**
  - Bluepad32 report age > 0.25 s → FAILSAFE.
  - Steering centred; throttle to a forced brake (short brake 0.8 duty with anti-lock, plug below 2 m/s); coast once stopped.
- **Arming.** Requires neutral sticks for 0.3 s after connect or recovery.
- **IMU.**
  - Stale (> 20 ms), NaN or out of range disables TC, yaw control and the IMU estimator, and derates to 0.5.
- **ADC.** A rail stuck at 0 or full scale (< 16 counts from either end) → cut or derate per channel.
- **Thermal.**
  - MOSFET: linear derate 80 → 95 °C, then cut. Motor: 80 → 100 °C. Hysteresis 10 °C; derate floor 0.25.
  - An NTC fault derates to 0.5.
- **Battery.**
  - V + I·R_pack, low-passed with τ 1.5 s, so sag is ridden through.
  - Derate from cutoff + 0.15 V/cell.
  - Cutoff latched after 1 s below `cutoff_v_per_cell`; motor off.
  - Implausible readings (< 3 V) are treated as an ADC fault.
- **DRV8701 nFAULT.** Reported in the fault bits and telemetry.

## HAL (apex_rc.ino, ESP32-S3)

Pins come from `rc/ecad/io_map.yaml` through `params.hpp` (`io::kPin_*`). Nothing is hard-coded in the sketch.

- **Motor bridge.**
  - MCPWM0 A/B on IN1/IN2 at `electronics.pwm_frequency_hz` (20 kHz), using the mode table above.
  - nSLEEP is driven high at start; nFAULT and SNSOUT are inputs.
- **Servo.** LEDC ch0 at 50 Hz, 16 bit; pulse = 1500 + 636.62 µs/rad × servo angle (1000..2000 µs).
- **Lights.** LEDC ch2–5 at 1 kHz; status RGB on its own pin.
- **ADC1.**
  - `analogReadMilliVolts` is converted to ideal counts, so the core's scaling does not depend on the per-chip eFuse calibration.
  - Motor current is oversampled 8× per step; NTCs are read every 25 steps.
- **IMU (ICM-42688-P on SPI).**
  - Soft reset, then WHO_AM_I = 0x47.
  - ±16 g / ±2000 dps at 1 kHz ODR; PWR_MGMT0 = 0x0F.
  - 12-byte burst from 0x1F; axis map and signs from `tuning.yaml imu.axis_vehicle_*` (ADR 0001 frame).
- **Hall.** A GPIO edge ISR records the count and a micros() timestamp. PCNT would count but not timestamp; the period method needs the timestamps.
- **Gamepad (Bluepad32).**
  - Throttle = throttle()/1023 − brake()/1023.
  - Steer = −axisX/512 (ADR 0001: + = left).
- **Loop.** A FreeRTOS task on core 1 runs at 500 Hz via `vTaskDelayUntil`.
- **Telemetry.** 50 Hz CSV over USB CDC (`telemetry_csv_header()`), plus a link-health line.
- **Build.** The board package defaults to gnu++11; `build.sh` passes `-std=gnu++17`. It uses the legacy MCPWM and `ledcSetup` APIs (arduino-esp32 2.0.17).

## SIL results (MODELLED: core library + sim.rc_plant, 2 ms control step, 1 ms plant substeps, seeded sensor noise)

### link_loss: PASS

| v at link loss (m/s) | stop after trigger (s) | mean decel (m/s²) | fraction of rear-axle limit |
|---|---|---|---|
| 2.0 (gated) | 0.448 | 4.5 | 0.88 |
| 2.9 | 0.752 | 3.9 | 0.77 |
| 4.8 | 1.214 | 3.9 | 0.77 |

- **Criterion.**
  - Stop within `targets.failsafe_stop_s_max` = 0.5 s of the failsafe trigger at the 2 m/s reference.
  - Every row: mean deceleration ≥ 0.7 × the rear-axle limit; coast within 0.6 s of the stop; steering centred.
- **Why 2 m/s, and why from the trigger.**
  - Only the rear axle brakes, so no controller can beat a_rear = g·D·(1 − front_share) = 5.1 m/s².
  - That means 0.5 s is reachable only from ≤ 2.55 m/s.
  - The 0.25 s link timeout is its own spec value, which is why the time is counted from the trigger.
- **Margin.** 0.448 s at 2 m/s, against a physics floor of 0.39 s (2.0 / 5.1). On 2026-12-09 the 4-layer board revision (2 FETs per switch) took the old controller to 0.504 s. The fixes: the drive-resistance model now divides Rds_on by `parallel`, the plug runs down to 0.15 m/s instead of 0.3 m/s (the short brake alone gave only about 1.3 m/s² below 0.3 m/s), with the per-episode plug latch and the estimator braking rules above.
- **Coast window.** 0.6 s covers the time the hall's 1/T bound needs to fall below the stop speed, plus the stop hold.

### tc: PASS

- Launch at full throttle on μ = `targets.tc_mu` = 0.4.
- Max rear slip once vx ≥ 1 m/s: **0.124** with TC on versus 0.892 with it off (target ≤ 0.15).
- Speed after 2 s: 3.31 m/s on versus 2.04 m/s off.
- Slip below 1 m/s is reported (0.93 on the first edges) but not gated, because slip is ill-defined at standstill.

### step_steer: PASS

- Manoeuvre: μ 0.5, 6 m/s, steer step sized for 0.76 μg steady.
- Overshoot: **off 1.03** (15° sideslip), **on 0.005**, a reduction of **99.5 %**.
- Spin case at 0.8 μg: spins with yaw control off, holds with it on (8.2° sideslip, overshoot 0.016).
- **Note.** After the 2026-12-02 06:00 plant revision the open-loop car barely overshoots below 0.74 μg, then spins above 0.77 μg. The amplitude sweep in `summary.json` shows that cliff. With the earlier plant, the 0.6 μg case gave off 0.29 / on 0.11.

### current: PASS

- Two cases: 40 s of hard driving on μ 1, and launch stress on μ 2 with TC off.
- |i| max 43.6 A / 42.0 A, against the 60 A peak.
- Windowed RMS 10.7 / 18.5 A (5 s) against the I²t envelope sqrt(I_c² + E_cap/T).
- **The 2S plant cannot sustain > 30 A.** The I²t budget dropped to 0.992 at the lowest, so budget exhaustion and the continuous limit are proven only by the unit tests (12 V plant in the loop).

### lvc: PASS

- 1000 mAh pack started at SoC 0.06, with drive/brake cycles.
- Cutoff at OCV **3.399 V/cell**, against a 3.4 V target and a −0.05/+0.10 band.
- Terminal sag went down to 3.388 V/cell before the cutoff without tripping it early.
- Derate came before the cutoff; motor off after.

### thermal: PASS

- MOSFET: Tj max 83 °C (target ≤ 100 °C), derate seen.
- Motor: winding max 96 °C, held by the derate (minimum 0.39) without reaching the 100 °C cut.

## Bench checks before first drive (not yet done)

1. **Servo.** µs/rad and centre trim against the real servo; full lock must stay within 1000..2000 µs with no binding.
2. **IMU.** Axis map and signs: tilt and rotate the car, then compare ax/ay/gz with ADR 0001.
3. **Hall.** Count edges per spur turn (2 expected); check the ISR timestamp jitter.
4. **Current.** SO offset (VOFF) and gain against a clamp meter. Confirm SNSOUT goes low at the chop current.
5. **Gamepad.** Measure the Bluepad32 report interval against the 250 ms timeout; check reconnect plus the re-arm sequence.
6. **Motor model.** Measure Ke and R (back-EMF observer, feed-forward). Compare the plug-brake end and the ZUPT on carpet.
7. **Battery.** Check the divider ratio and the LVC trip point against a bench supply.

## Known gaps

- **Chop current.** The DRV8701 chop minimum is 41.3 A (parts.yaml, VREF tolerance), below the 60 A firmware peak. On a low-tolerance part the hardware binds first; the SNSOUT logic handles it, but the peak is not reachable. Raise VREF or document it (ECAD owner).
- **Untested hardware paths.** The HAL is compiled but not run. MCPWM dead time and update timing, ADC timing and the ISR load are untested.
- **Stop distance.** The link-loss stop distance is physics-limited with rear-only braking: the 0.5 s target holds only up to about 2.5 m/s.
- **Yaw-scenario sensitivity.** The yaw scenario depends on where the plant's limit cliff sits (0.74–0.77 μg). A plant change can move it.
- **Low-speed hall.** The 2-magnet hall gives coarse speed below about 0.3 m/s. Stop detection lags the physical stop by up to 0.4 s.
- **Estimator.** It assumes level ground. A slope appears as accelerometer bias, learned only while rolling.
