"""Firmware parameter generation (rc/firmware/gen_params.py -> core/params.hpp). Exact or stated tolerances."""
import math
import re
import subprocess
import sys
from pathlib import Path

import yaml

ROOT = Path(__file__).resolve().parents[1]
PARAMS = ROOT / "rc" / "firmware" / "core" / "params.hpp"


def _params() -> dict:
    vals = {}
    for m in re.finditer(r"constexpr \w+ (k\w+) = ([-+0-9.eE]+)f?;", PARAMS.read_text()):
        vals[m.group(1)] = float(m.group(2))
    return vals


def _spec() -> dict:
    return yaml.safe_load((ROOT / "spec" / "rc.yaml").read_text())


def test_params_hpp_is_up_to_date():
    # the committed header must equal what the generator makes from spec + io_map + parts + tuning
    r = subprocess.run([sys.executable, "-m", "rc.firmware.gen_params", "--check"], cwd=ROOT,
                       capture_output=True, text=True)
    assert r.returncode == 0, r.stdout + r.stderr


def test_generation_is_deterministic():
    from rc.firmware import gen_params
    assert gen_params.generate() == gen_params.generate()


def test_spec_values_pass_through_exactly():
    p, s = _params(), _spec()
    assert p["kControlRateHz"] == s["control"]["control_rate_hz"]
    assert p["kControlDtS"] == 1.0 / s["control"]["control_rate_hz"]
    assert p["kFailsafeTimeoutS"] == s["control"]["failsafe_timeout_s"]
    assert p["kCurrentLimitA"] == s["electronics"]["current_limit_a"]
    assert p["kPeakCurrentA"] == s["electronics"]["peak_current_a"]
    bat = s["powertrain"]["battery"]
    assert math.isclose(p["kBattCutoffV"], bat["cutoff_v_per_cell"] * bat["cells"], rel_tol=1e-9)


def test_derived_values_analytic():
    p, s = _params(), _spec()
    pt, wh = s["powertrain"], s["wheels"]
    r_w = wh["diameter"] / 2
    # m/s of rear wheel per rad/s of spur: v = w_spur r / diff_ratio (rel 1e-9)
    assert math.isclose(p["kWheelSpeedPerSpurRadS"], r_w / pt["diff_ratio"], rel_tol=1e-9)
    # one hall edge per (2 pi / 2 magnets) rad of spur -> travel per edge (rel 1e-9)
    assert math.isclose(p["kHallMetresPerEdge"], math.pi * r_w / pt["diff_ratio"], rel_tol=1e-9)
    # drive loop resistance = motor + two conducting switches of `parallel` FETs each (parts.yaml, 4.5 V max 25 C) + 1 mOhm shunt (rel 1e-6)
    parts = yaml.safe_load((ROOT / "rc" / "ecad" / "parts.yaml").read_text())
    rds = parts["mosfet"]["rds_on_ohm"]["vgs_4v5_max_25c"] / parts["mosfet"].get("parallel", 1)
    assert math.isclose(p["kDriveResistanceOhm"], pt["motor"]["resistance_ohm"] + 2 * rds + p["kShuntOhm"],
                        rel_tol=1e-6)
    # same tyre on both axles with the spec mass split -> understeer gradient from C = B C D Fz (here neutral)
    assert abs(p["kUndersteerGradient"]) < 1e-9
    # failsafe plug-end motor speed = active_brake_end_mps at the wheel (rel 1e-6)
    tun = yaml.safe_load((ROOT / "rc" / "firmware" / "tuning.yaml").read_text())
    w = tun["failsafe"]["active_brake_end_mps"] / p["kWheelSpeedPerSpurRadS"] * p["kMotorPerSpur"]
    assert math.isclose(p["kPlugEndMotorRadS"], w, rel_tol=1e-6)


def test_firmware_never_asks_more_than_hardware_chop():
    # the DRV8701 chop limit (parts.yaml nominal) is at or above the firmware peak: the firmware limit binds
    hpp = PARAMS.read_text()
    chop = float(re.search(r"kHwChopCurrentA = ([0-9.eE+-]+)f", hpp).group(1))
    assert chop >= _params()["kPeakCurrentA"]


def _array(name: str) -> list:
    m = re.search(name + r"\[\w*\] = \{([^}]*)\}", PARAMS.read_text())
    return [float(x.strip().rstrip("f")) for x in m.group(1).split(",") if x.strip()]


def test_servo_table_monotonic_symmetric_and_within_lock():
    road, servo = _array("kServoTableRoadWheel"), _array("kServoTableServo")
    assert len(road) == len(servo) == 21
    assert all(b > a for a, b in zip(road, road[1:])) and all(b > a for a, b in zip(servo, servo[1:]))
    for a, b in zip(servo, reversed(servo)):
        assert math.isclose(a, -b, abs_tol=1e-6)
    # full road-wheel lock = spec steering.max_road_wheel_angle_deg (abs 1e-6 rad)
    assert math.isclose(road[-1], math.radians(_spec()["steering"]["max_road_wheel_angle_deg"]), abs_tol=1e-6)
    # servo pulse at full lock stays inside the servo's 1000..2000 us range
    p = _params()
    assert p["kServoCentreUs"] + p["kServoUsPerRad"] * servo[-1] <= p["kServoMaxUs"] + 1e-6
