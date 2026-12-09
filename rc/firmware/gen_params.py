"""Generate rc/firmware/core/params.hpp from the single sources of truth (CLAUDE.md rule 3):

- spec/rc.yaml            vehicle facts (control, electronics, powertrain, steering, battery, tyres)
- rc/ecad/io_map.yaml     board facts: firmware signal -> ESP32-S3 GPIO, peripheral, scaling (ECAD workstream)
- rc/ecad/parts.yaml      DRV8701 chop limit, ADC full scale (ECAD workstream)
- rc/firmware/tuning.yaml firmware-only tuning (deadbands, gains, thresholds), each value justified there
- sim.kinematics          RC steering linkage table (servo arm angle <-> mean road-wheel angle)

    python -m rc.firmware.gen_params            # rewrite core/params.hpp
    python -m rc.firmware.gen_params --check    # exit 1 if core/params.hpp is out of date (used by tests)

Output is deterministic (sorted, fixed float formatting) so the up-to-date test is a plain text compare.
"""
from __future__ import annotations

import argparse
import math
import sys
from pathlib import Path

import yaml

HERE = Path(__file__).resolve().parent
ROOT = HERE.parent.parent
SPEC = ROOT / "spec" / "rc.yaml"
IO_MAP = ROOT / "rc" / "ecad" / "io_map.yaml"
TUNING = HERE / "tuning.yaml"
OUT = HERE / "core" / "params.hpp"
G = 9.80665  # standard gravity (ISO 80000-3), m/s^2
SERVO_TABLE_N = 21
HALL_MAGNETS = 2  # spec electronics.wheel_speed: "hall sensor + 2 magnets on the spur gear" (prose in the spec)


def _load(p: Path) -> dict:
    with open(p) as f:
        return yaml.safe_load(f)


def _f(x: float) -> str:
    """C++ float literal, round-trippable for float32 and stable across runs."""
    s = repr(float(x))
    if "e" in s or "E" in s:
        m, e = s.lower().split("e")
        if "." not in m:
            m += ".0"
        return f"{m}e{int(e)}f"
    if "." not in s:
        s += ".0"
    return s + "f"


class Emitter:
    def __init__(self):
        self.lines: list[str] = []

    def section(self, title: str):
        self.lines.append("")
        self.lines.append(f"// ---- {title}")

    def f(self, name: str, value: float, src: str):
        self.lines.append(f"constexpr float {name} = {_f(value)};  // {src}")

    def i(self, name: str, value: int, src: str, ctype: str = "int"):
        self.lines.append(f"constexpr {ctype} {name} = {int(value)};  // {src}")

    def b(self, name: str, value: bool, src: str):
        self.lines.append(f"constexpr bool {name} = {'true' if value else 'false'};  // {src}")

    def raw(self, line: str):
        self.lines.append(line)


# ------------------------------------------------------------------ io_map / parts
PARTS = ROOT / "rc" / "ecad" / "parts.yaml"
ADC_BITS = 12  # ESP32-S3 SAR ADC1 resolution (ESP32-S3 TRM, ch. "On-Chip Sensors and Analog Signal Processing")
REQUIRED_SIGNALS = ["MOT_IN1", "MOT_IN2", "MOT_NSLEEP", "MOT_NFAULT", "MOT_SNSOUT", "MOT_ISENSE", "SERVO_PWM",
                    "IMU_CS", "IMU_MOSI", "IMU_SCLK", "IMU_MISO", "IMU_INT1", "WHEEL_HALL", "VBAT_SENSE",
                    "TEMP_FET", "TEMP_MOTOR", "LIGHT_HEAD_L", "LIGHT_HEAD_R", "LIGHT_TAIL_L", "LIGHT_TAIL_R",
                    "LED_R", "LED_G", "LED_B"]


def io_values(io: dict, parts: dict, tun: dict) -> tuple[dict, dict]:
    """Board-facing constants from rc/ecad/io_map.yaml (format in its header comment) + rc/ecad/parts.yaml.

    Returns (values, pins): values = {name: (value, source[, kind])}, pins = {SIGNAL: (gpio, source)}.
    """
    sig = io["signals"]
    missing = [s for s in REQUIRED_SIGNALS if s not in sig]
    if missing:
        raise KeyError(f"io_map.yaml lacks signals the firmware needs: {missing}")
    isn, vb, tf, tm = (sig[k]["scale"] for k in ("MOT_ISENSE", "VBAT_SENSE", "TEMP_FET", "TEMP_MOTOR"))
    if isn["kind"] != "linear" or vb["kind"] != "divider" or tf["kind"] != "ntc_pullup" or tm != tf:
        raise ValueError("io_map scale kinds changed: update gen_params.parse (linear / divider / ntc_pullup)")
    drv, mcu = parts["drv8701"], parts["mcu"]
    if drv.get("variant") != "P":
        raise ValueError("firmware HAL drives the DRV8701P (IN1/IN2) truth table; parts.yaml says otherwise")
    g = 9.80665
    v = {
        "kAdcMaxCounts": ((1 << ADC_BITS) - 1, f"ESP32-S3 ADC1 {ADC_BITS}-bit", "int"),
        "kAdcFullScaleV": (mcu["adc_full_scale_v"], "parts.yaml mcu.adc_full_scale_v"),
        "kVbattDividerGain": ((vb["r_top_ohm"] + vb["r_bottom_ohm"]) / vb["r_bottom_ohm"],
                              "io_map VBAT_SENSE (r_top + r_bottom) / r_bottom"),
        "kShuntOhm": (isn["shunt_ohm"], "io_map MOT_ISENSE shunt_ohm"),
        "kShuntAmpGain": (isn["amp_gain"], "io_map MOT_ISENSE amp_gain (DRV8701 A_V)"),
        "kImotorSoOffsetV": (isn["offset_v"], "io_map MOT_ISENSE offset_v (DRV8701 V_OFF typ.)"),
        "kImotorPinToSoGain": (isn["v_per_unit"] / (isn["shunt_ohm"] * isn["amp_gain"]),
                               "v_per_unit / (shunt x gain): 1 = SO straight to the pin (470R/1nF)"),
        "kNtcPullupOhm": (tf["r_pullup_ohm"], "io_map TEMP_FET/TEMP_MOTOR r_pullup_ohm"),
        "kNtcR0Ohm": (tf["r25_ohm"], "io_map r25_ohm"),
        "kNtcT0K": (tf["t_ref_c"] + 273.15, "io_map t_ref_c in K"),
        "kNtcBetaK": (tf["beta_k"], "io_map beta_k"),
        "kNtcSupplyV": (tf["v_supply"], "io_map v_supply"),
        "kHwChopCurrentA": (drv["chop_limit_a_nominal"], "parts.yaml drv8701.chop_limit_a_nominal"),
        "kHwChopCurrentMinA": (drv["chop_limit_a_min"], "parts.yaml drv8701.chop_limit_a_min (tolerance corner)"),
        "kImuAccelFullScaleMps2": (tun["imu"]["accel_full_scale_g"] * g, "tuning imu.accel_full_scale_g"),
        "kImuGyroFullScaleRadS": (math.radians(tun["imu"]["gyro_full_scale_dps"]), "tuning imu.gyro_full_scale_dps"),
        "kImuOdrHz": (tun["imu"]["odr_hz"], "tuning imu.odr_hz", "int"),
        "kImuAxisX": (tun["imu"]["axis_vehicle_x"][0], "tuning imu.axis_vehicle_x (chip axis)", "int"),
        "kImuSignX": (tun["imu"]["axis_vehicle_x"][1], "tuning imu.axis_vehicle_x (sign)", "int"),
        "kImuAxisY": (tun["imu"]["axis_vehicle_y"][0], "tuning imu.axis_vehicle_y (chip axis)", "int"),
        "kImuSignY": (tun["imu"]["axis_vehicle_y"][1], "tuning imu.axis_vehicle_y (sign)", "int"),
        "kImuAxisZ": (tun["imu"]["axis_vehicle_z"][0], "tuning imu.axis_vehicle_z (chip axis)", "int"),
        "kImuSignZ": (tun["imu"]["axis_vehicle_z"][1], "tuning imu.axis_vehicle_z (sign)", "int"),
        "kServoCentreUs": (tun["servo"]["centre_us"], "tuning servo.centre_us"),
        "kServoUsPerRad": (tun["servo"]["us_per_rad"], "tuning servo.us_per_rad"),
        "kServoMinUs": (tun["servo"]["min_us"], "tuning servo.min_us (io_map SERVO_PWM 1000-2000 us)"),
        "kServoMaxUs": (tun["servo"]["max_us"], "tuning servo.max_us"),
        "kServoFrameHz": (tun["servo"]["frame_hz"], "tuning servo.frame_hz", "int"),
    }
    pins = {}
    for name in sorted(sig):
        e = sig[name]
        pins[name] = (e["gpio"], f"io_map {name}: {e.get('periph', '')} {e.get('dir', '')}"
                                  + (f" active {e['active']}" if 'active' in e else ""))
    for name in sorted(sig):
        if "active" in sig[name]:
            v[f"kActiveLow_{name}"] = (sig[name]["active"] == "low", f"io_map {name}.active", "bool")
    return v, pins


# ------------------------------------------------------------------ main generator
def generate() -> str:
    spec = _load(SPEC)
    tun = _load(TUNING)
    io = _load(IO_MAP)
    parts = _load(PARTS)
    iov, pins = io_values(io, parts, tun)

    c, el, pt, st = spec["control"], spec["electronics"], spec["powertrain"], spec["steering"]
    bat, wh, ms, dim, tg = pt["battery"], spec["wheels"], spec["mass"], spec["dimensions"], spec["targets"]
    mot = pt["motor"]
    e = Emitter()
    e.raw("// GENERATED by rc/firmware/gen_params.py from spec/rc.yaml, rc/ecad/io_map.yaml, rc/firmware/tuning.yaml")
    e.raw("// and sim.kinematics. DO NOT EDIT: change the sources and run `python -m rc.firmware.gen_params`.")
    e.raw("// tests/test_rc_fw_params.py fails when this file is out of date. Units: ADR 0001 (SI).")
    e.raw("#pragma once")
    e.raw("#include <stdint.h>")
    e.raw("")
    e.raw("namespace apex {")
    e.raw("namespace params {")

    e.section("control (spec control)")
    rate = c["control_rate_hz"]
    e.i("kControlRateHz", rate, "control.control_rate_hz")
    e.f("kControlDtS", 1.0 / rate, "1 / control_rate_hz")
    e.f("kMaxDtS", 10.0 / rate, "dt clamp: 10 nominal steps (a stalled loop never integrates a huge dt)")
    e.f("kFailsafeTimeoutS", c["failsafe_timeout_s"], "control.failsafe_timeout_s")
    e.f("kSteeringExpo", c["steering_expo"], "control.steering_expo")
    e.f("kTractionSlipTarget", c["traction_slip_target"], "control.traction_slip_target")
    e.f("kYawGain", c["yaw_gain"], "control.yaw_gain (rad road-wheel per rad/s yaw-rate excess)")

    e.section("electronics / battery (spec electronics, powertrain.battery)")
    e.i("kPwmFrequencyHz", el["pwm_frequency_hz"], "electronics.pwm_frequency_hz", "uint32_t")
    e.f("kCurrentLimitA", el["current_limit_a"], "electronics.current_limit_a (continuous)")
    e.f("kPeakCurrentA", el["peak_current_a"], "electronics.peak_current_a")
    e.i("kCells", bat["cells"], "powertrain.battery.cells")
    cutoff = bat["cutoff_v_per_cell"] * bat["cells"]
    e.f("kBattCutoffV", cutoff, "cutoff_v_per_cell x cells")
    e.f("kBattDerateStartV", (bat["cutoff_v_per_cell"] + tun["failsafe"]["batt_derate_margin_v_per_cell"]) * bat["cells"],
        "(cutoff + tuning margin) x cells")
    e.f("kPackResistanceOhm", bat["internal_resistance_ohm"], "powertrain.battery.internal_resistance_ohm")

    e.section("powertrain / wheels (spec powertrain, wheels)")
    r_w = wh["diameter"] / 2
    e.f("kWheelRadiusM", r_w, "wheels.diameter / 2")
    e.f("kDiffRatio", pt["diff_ratio"], "powertrain.diff_ratio")
    e.f("kMotorPerSpur", pt["spur_teeth"] / pt["pinion_teeth"], "spur_teeth / pinion_teeth")
    e.f("kWheelSpeedPerSpurRadS", r_w / pt["diff_ratio"], "m/s of rear wheel per rad/s of spur = r / diff_ratio")
    mags = HALL_MAGNETS
    e.i("kHallEdgesPerSpurRev", mags, "electronics.wheel_speed: 2 magnets on the spur, one edge each")
    e.f("kHallMetresPerEdge", 2 * math.pi / mags * r_w / pt["diff_ratio"], "2 pi / edges x r / diff_ratio")
    ke = 1.0 / (mot["kv_rpm_per_v"] * 2 * math.pi / 60)
    e.f("kMotorKeVsPerRad", ke, "1 / Kv (powertrain.motor.kv_rpm_per_v)")
    e.f("kMotorResistanceOhm", mot["resistance_ohm"], "powertrain.motor.resistance_ohm")
    rds = parts["mosfet"]["rds_on_ohm"]["vgs_4v5_max_25c"] / parts["mosfet"].get("parallel", 1)
    e.f("kDriveResistanceOhm", mot["resistance_ohm"] + 2 * rds + iov["kShuntOhm"][0],
        "motor + 2 switches x Rds_on / parallel (parts.yaml mosfet, 4.5 V max 25 C) + shunt: the loop behind V_batt")

    e.section("vehicle (spec dimensions, mass, wheels, steering)")
    e.f("kGravity", G, "standard gravity")
    e.f("kKelvinOffset", 273.15, "0 C in K")
    e.f("kWheelbaseM", dim["wheelbase"], "dimensions.wheelbase")
    mlat = wh["mf_lateral"]
    ca_per_n = mlat["B"] * mlat["C"] * mlat["D"]  # cornering stiffness per unit load (rad^-1), same both axles
    m = ms["target_total"]
    mf, mr = m * ms["front_share"], m * (1 - ms["front_share"])
    cf, cr = ca_per_n * mf * G, ca_per_n * mr * G
    k_us = round(mf / cf - mr / cr, 12) + 0.0  # exact +0 for identical axles, not float residue
    e.f("kUndersteerGradient", k_us,
        "rad/(m/s^2) = m_f/C_f - m_r/C_r, C = B C D Fz from wheels.mf_lateral (same tyre both axles -> neutral)")
    e.f("kMuNominal", mlat["D"], "wheels.mf_lateral.D peak friction (yaw-rate saturation mu g / v)")
    mlong = wh["mf_longitudinal"]
    i_trac = (mlong["D"] * m * G * (1 - ms["front_share"]) * r_w
              / (pt["spur_teeth"] / pt["pinion_teeth"] * pt["diff_ratio"] * pt["driveline_efficiency"] * ke))
    e.f("kTractionLimitCurrentA", i_trac,
        "motor current whose wheel force = mf_longitudinal.D x static rear-axle load (mu ~ 1 surface)")
    e.f("kActiveBrakeCurrentA", i_trac * tun["failsafe"]["active_brake_current_frac"],
        "plug-brake current: tuning active_brake_current_frac x kTractionLimitCurrentA")
    e.f("kPlugEndMotorRadS", tun["failsafe"]["active_brake_end_mps"] / (r_w / pt["diff_ratio"])
        * pt["spur_teeth"] / pt["pinion_teeth"],
        "motor speed of active_brake_end_mps at the rear wheel: below it a plug measurement ends the plug")
    e.f("kPlugBemfCapMult", tun["failsafe"]["active_brake_bemf_cap_mult"],
        "tuning: plug duty <= this x E / V (applied voltage bounded by the measured back-EMF: no reversal)")
    e.f("kMaxRoadWheelRad", math.radians(st["max_road_wheel_angle_deg"]), "steering.max_road_wheel_angle_deg")

    e.section("targets (spec targets; used by tests / SIL, listed for traceability)")
    e.f("kFailsafeStopSMax", tg["failsafe_stop_s_max"], "targets.failsafe_stop_s_max")
    e.f("kTcSlipMax", tg["tc_slip_max"], "targets.tc_slip_max")
    e.f("kMosfetTjMaxC", tg["mosfet_tj_max_c"], "targets.mosfet_tj_max_c")

    e.section("tuning (rc/firmware/tuning.yaml)")
    t = tun
    tmap = [
        ("kStickDeadband", t["input"]["stick_deadband"]), ("kTriggerDeadband", t["input"]["trigger_deadband"]),
        ("kThrottleRatePerS", t["input"]["throttle_rate_per_s"]), ("kSteerRatePerS", t["input"]["steer_rate_per_s"]),
        ("kReverseScale", t["input"]["reverse_scale"]),
        ("kStopSpeedMps", t["esc"]["stop_speed_mps"]), ("kStopHoldS", t["esc"]["stop_hold_s"]),
        ("kDragBrake", t["esc"]["drag_brake"]),
        ("kPeakTimeS", t["current"]["peak_time_s"]), ("kBudgetRecoverFrac", t["current"]["budget_recover_frac"]),
        ("kCurrentLoopGain", t["current"]["loop_gain"]), ("kBemfMinCurrentA", t["current"]["bemf_min_current_a"]),
        ("kMinSenseDuty", t["current"]["min_sense_duty"]), ("kSenseTauS", t["current"]["sense_tau_s"]),
        ("kHwChopMargin", t["current"]["hw_chop_margin"]), ("kBrakeCurrentFrac", t["current"]["brake_current_frac"]),
        ("kWheelNonslipPerS", t["estimator"]["k_wheel_nonslip_per_s"]),
        ("kWheelSlipPerS", t["estimator"]["k_wheel_slip_per_s"]), ("kBiasPerS2", t["estimator"]["k_bias_per_s2"]),
        ("kBiasMaxMps2", t["estimator"]["bias_max_mps2"]),
        ("kBiasInnovMaxMps", t["estimator"]["bias_innov_max_mps"]), ("kNonslipSlipMax", t["estimator"]["nonslip_slip_max"]),
        ("kNonslipAccelMaxMps2", t["estimator"]["nonslip_accel_max_mps2"]),
        ("kZuptHoldS", t["estimator"]["zupt_hold_s"]), ("kZuptAccelMaxMps2", t["estimator"]["zupt_accel_max_mps2"]),
        ("kSlipSpeedFloorMps", t["estimator"]["slip_speed_floor_mps"]),
        ("kHallWindowS", t["estimator"]["hall_window_s"]), ("kHallTimeoutS", t["estimator"]["hall_timeout_s"]),
        ("kWheelAccelTauS", t["estimator"]["wheel_accel_tau_s"]),
        ("kFusionTauS", t["estimator"]["fusion_tau_s"]),
        ("kBrakedWheelMaxAgeS", t["estimator"]["braked_wheel_max_age_s"]),
        ("kTractionKp", t["traction"]["kp"]), ("kTractionKiPerS", t["traction"]["ki_per_s"]),
        ("kTractionMinSpeedMps", t["traction"]["min_speed_mps"]),
        ("kTractionMinCurrentA", t["traction"]["min_current_a"]),
        ("kTractionReleaseRatePerS", t["traction"]["release_rate_per_s"]),
        ("kYawDeadbandRadS", t["yaw"]["deadband_rad_s"]), ("kYawMinSpeedMps", t["yaw"]["min_speed_mps"]),
        ("kYawMaxCountersteerFrac", t["yaw"]["max_countersteer_frac"]),
        ("kYawThrottleCutPerRadS", t["yaw"]["throttle_cut_per_rad_s"]), ("kYawRefTauS", t["yaw"]["ref_tau_s"]),
        ("kFailsafeBrakeDuty", t["failsafe"]["brake_duty"]),
        ("kActiveBrakeBelowMps", t["failsafe"]["active_brake_below_mps"]),
        ("kActiveBrakeMaxDuty", t["failsafe"]["active_brake_max_duty"]),
        ("kActiveBrakeEndMps", t["failsafe"]["active_brake_end_mps"]),
        ("kArmNeutralHoldS", t["failsafe"]["arm_neutral_hold_s"]), ("kImuTimeoutS", t["failsafe"]["imu_timeout_s"]),
        ("kImuFaultDerate", t["failsafe"]["imu_fault_derate"]), ("kNtcFaultDerate", t["failsafe"]["ntc_fault_derate"]),
        ("kMosfetDerateStartC", t["failsafe"]["mosfet_derate_start_c"]), ("kMosfetCutC", t["failsafe"]["mosfet_cut_c"]),
        ("kMotorDerateStartC", t["failsafe"]["motor_derate_start_c"]), ("kMotorCutC", t["failsafe"]["motor_cut_c"]),
        ("kTempHysteresisC", t["failsafe"]["temp_hysteresis_c"]), ("kDerateFloor", t["failsafe"]["derate_floor"]),
        ("kBattSagTauS", t["failsafe"]["batt_sag_tau_s"]),
        ("kBattCutoffConfirmS", t["failsafe"]["batt_cutoff_confirm_s"]),
        ("kBattDerateFloor", t["failsafe"]["batt_derate_floor"]),
        ("kVbattMinPlausibleV", t["failsafe"]["vbatt_min_plausible_v"]),
        ("kIndicatorThreshold", t["lights"]["indicator_threshold"]), ("kBlinkHz", t["lights"]["blink_hz"]),
        ("kTailDim", t["lights"]["tail_dim"]), ("kHeadDim", t["lights"]["head_dim"]),
    ]
    for name, val in tmap:
        e.f(name, val, "tuning")
    e.b("kBrakeSlipEnable", t["traction"]["brake_slip_enable"], "tuning traction.brake_slip_enable")
    e.i("kAdcMinCounts", t["failsafe"]["adc_min_counts"], "tuning failsafe.adc_min_counts")
    e.i("kTelemetryRateHz", t["telemetry"]["rate_hz"], "tuning telemetry.rate_hz")

    e.section("telemetry protocol (tuning telemetry; docs/GROUNDSTATION.md)")
    tl = t["telemetry"]
    e.i("kTlmProtocolVersion", tl["protocol_version"], "tuning telemetry.protocol_version")
    e.i("kTlmRateMinHz", tl["rate_min_hz"], "tuning telemetry.rate_min_hz")
    e.i("kTlmRateMaxHz", tl["rate_max_hz"], "tuning telemetry.rate_max_hz")
    e.i("kTlmSlowDivider", tl["slow_divider"], "tuning telemetry.slow_divider")
    rng = tl["tunable_ranges"]
    for key, cname in (("steering_expo", "SteeringExpo"), ("tc_slip_target", "TcSlipTarget"), ("yaw_gain", "YawGain"),
                       ("current_cap_a", "CurrentCapA"), ("throttle_limit", "ThrottleLimit")):
        lo, hi = rng[key]
        if key == "current_cap_a" and hi == 0:
            hi = el["peak_current_a"]
            src_hi = "electronics.peak_current_a"
        else:
            src_hi = f"tuning telemetry.tunable_ranges.{key}"
        e.f(f"kTun{cname}Min", lo, f"tuning telemetry.tunable_ranges.{key}")
        e.f(f"kTun{cname}Max", hi, src_hi)

    e.section("steering linkage (sim.kinematics servo_table: mean road-wheel angle -> servo arm angle)")
    rw, sv = servo_table()
    e.i("kServoTableN", len(rw), "points")
    e.raw("constexpr float kServoTableRoadWheel[kServoTableN] = {" + ", ".join(_f(x) for x in rw) + "};")
    e.raw("constexpr float kServoTableServo[kServoTableN] = {" + ", ".join(_f(x) for x in sv) + "};")
    # small-angle ratio at centre, for documentation / fallbacks
    mid = len(rw) // 2
    e.f("kServoRadPerRoadWheelRad", (sv[mid + 1] - sv[mid - 1]) / (rw[mid + 1] - rw[mid - 1]),
        "linkage ratio at centre")

    e.section(f"board (rc/ecad/io_map.yaml v{io['version']} {io['board']}, rc/ecad/parts.yaml)")
    e.raw("namespace io {")
    for name in sorted(iov):
        val = iov[name]
        kind = val[2] if len(val) > 2 else "float"
        if kind == "int":
            e.i(name, val[0], val[1])
        elif kind == "bool":
            e.b(name, val[0], val[1])
        else:
            e.f(name, val[0], val[1])
    for sig in sorted(pins):
        e.i(f"kPin_{sig}", pins[sig][0], pins[sig][1])
    e.raw("}  // namespace io")
    e.raw("")
    e.raw("}  // namespace params")
    e.raw("}  // namespace apex")
    return "\n".join(e.lines) + "\n"


def servo_table(n: int = SERVO_TABLE_N):
    """(road_wheel_mean, servo) arrays, monotonic, from sim.kinematics (RC linkage)."""
    sys.path.insert(0, str(ROOT))
    from sim import kinematics as kin  # noqa: E402

    a, left, right = kin.servo_table(n)
    rw = [(float(l) + float(r)) / 2 for l, r in zip(left, right)]
    return [round(x, 7) for x in rw], [round(float(x), 7) for x in a]


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("--check", action="store_true", help="exit 1 if params.hpp is out of date")
    a = ap.parse_args(argv)
    text = generate()
    if a.check:
        cur = OUT.read_text() if OUT.exists() else ""
        if cur != text:
            print(f"{OUT} is out of date: run python -m rc.firmware.gen_params", file=sys.stderr)
            return 1
        print(f"{OUT} up to date")
        return 0
    OUT.write_text(text)
    print(f"wrote {OUT}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
