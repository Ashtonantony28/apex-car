"""Tests for sim/rc_plant.py (the SIL plant) and the RC powertrain checks. Tolerances stated per test."""
import math
import time

import pytest

from apex import spec
from sim import performance as perf
from sim.rc_plant import BRAKE, COAST, FORWARD, REVERSE, RCPlant

DT = 1e-3
KEYS = {"t", "x", "y", "psi", "vx", "vy", "yaw_rate", "ax", "ay", "gz", "spur_rad_s", "wheel_speed_rear",
        "wheel_speed_front_mean", "slip_rear", "v_batt", "i_batt", "i_motor", "mosfet_temp_c", "motor_temp_c",
        "road_wheel_angle"}


def run(p, mode, duty, servo, t):
    o = None
    for _ in range(int(t / DT)):
        o = p.step(mode, duty, servo, DT)
    return o


def test_interface_and_determinism():
    a, b, c = RCPlant(mu=1.0, seed=0), RCPlant(mu=1.0, seed=0), RCPlant(mu=1.0, seed=1)
    a.reset(x=0, y=0, psi=0, vx=0)
    oa = run(a, FORWARD, 0.5, 0.2, 0.3)
    ob = run(b, FORWARD, 0.5, 0.2, 0.3)
    oc = run(c, FORWARD, 0.5, 0.2, 0.3)
    assert KEYS <= set(oa)
    assert oa == ob                                    # same seed -> bit-identical
    assert oa["gz"] != oc["gz"] and oa["x"] == oc["x"]  # the seed only changes the sensor noise
    assert oa["t"] == pytest.approx(0.3)


def test_stall_current_and_voltage_sag():
    """First step from rest at full duty: i = OCV' / (R_loop + R_int), V_batt = OCV - R_int * i_batt
    (tol 1e-9: closed-form electrical solution)."""
    p = RCPlant(noise=False)
    o = p.step(FORWARD, 1.0, 0.0, DT)
    r_loop = p.r_motor + 2 * p.rds25 * (1 + p.rds_tc * (p.t_amb - 25.0)) / p.n_par + p.r_shunt  # FETs in parallel
    ocv = 2 * spec.rc()["sim"]["battery_ocv_v_per_cell"]["v"][-1]
    i = (ocv - p.r_int * p.i_elec) / (r_loop + p.r_int)
    assert o["i_motor"] == pytest.approx(i, rel=1e-9)
    assert o["v_batt"] == pytest.approx(ocv - p.r_int * (i + p.i_elec), rel=1e-9)
    assert o["i_batt"] == pytest.approx(i + p.i_elec, rel=1e-9)


def test_top_speed_matches_torque_balance():
    """Plant terminal speed at full duty vs the closed-form motor/drag balance: within 1.5 % (the plant
    has ~1 % driven-wheel slip and a warming MOSFET)."""
    sim, ana = perf.rc_top_speed(), perf.rc_top_speed_analytic()
    assert sim["v_ms"] == pytest.approx(ana["v_ms"], rel=0.015)
    assert sim["v_ms"] < ana["v_ms"]
    # no-load ceiling: v < OCV / Ke through the gearing
    p = RCPlant(noise=False)
    assert ana["v_ms"] < ana["ocv"] / p.kt / p.ratio * p.params.rw_r


def test_modes_and_signs():
    p = RCPlant(noise=False)
    o = run(p, FORWARD, 0.6, 0.0, 1.5)
    v1 = o["vx"]
    assert v1 > 2.0 and o["i_motor"] > 0 and o["spur_rad_s"] > 0 and abs(o["y"]) < 1e-6
    assert o["spur_rad_s"] == pytest.approx(o["wheel_speed_rear"] / p.params.rw_r * p.ratio_diff)
    o = run(p, COAST, 0.0, 0.0, 0.5)
    assert 0.5 * v1 < o["vx"] < v1 and o["i_motor"] == 0.0            # coasting: slow decay only
    o = run(p, BRAKE, 1.0, 0.0, 0.05)
    assert o["i_motor"] < 0                                           # short brake: current opposes
    o = run(p, BRAKE, 1.0, 0.0, 2.0)
    assert abs(o["vx"]) < 0.05
    o = run(p, REVERSE, 0.4, 0.0, 1.0)
    assert o["vx"] < -0.5 and o["i_motor"] < 0 and o["i_batt"] > 0
    # regeneration: low forward duty at speed returns current to the pack (slow-decay PWM)
    p.reset(vx=6.0)
    o = p.step(FORWARD, 0.2, 0.0, DT)
    assert o["i_motor"] < 0 and o["i_batt"] < p.i_elec
    # steering sign: positive servo angle -> left turn -> positive yaw rate and lateral acceleration
    p.reset(vx=2.0)
    o = run(p, FORWARD, 0.25, 0.2, 0.6)
    assert o["road_wheel_angle"] > 0 and o["yaw_rate"] > 0 and o["ay_true"] > 0 and o["y"] > 0
    p.reset(vx=2.0)
    o2 = run(p, FORWARD, 0.25, -0.2, 0.6)
    assert o2["yaw_rate"] == pytest.approx(-o["yaw_rate"], rel=1e-6)   # left/right symmetric


def test_servo_rate_limit_and_linkage():
    st = spec.rc()["steering"]
    p = RCPlant(noise=False)
    o = run(p, COAST, 0.0, 1.0, 0.05)
    rate = math.radians(60) / st["servo_speed_s_per_60deg"]
    assert o["servo_angle"] == pytest.approx(rate * 0.05, rel=0.02)   # slew-limited: angle = rate * t
    o = run(p, COAST, 0.0, 1.0, 0.5)
    assert o["road_wheel_angle"] == pytest.approx(math.radians(st["max_road_wheel_angle_deg"]), abs=1e-3)


def test_low_mu_spins_the_wheels_and_set_mu_works():
    p = RCPlant(mu=1.0, noise=False)
    hi = run(p, FORWARD, 1.0, 0.0, 0.5)
    p.reset()
    p.set_mu(spec.rc()["targets"]["tc_mu"])
    lo = run(p, FORWARD, 1.0, 0.0, 0.5)
    assert lo["vx"] < 0.6 * hi["vx"] and lo["slip_rear"] > 0.5
    assert lo["ax_true"] <= spec.rc()["targets"]["tc_mu"] * 9.81 * 1.05


def test_battery_and_thermal_bookkeeping():
    p = RCPlant(noise=False, capacity_mah=100.0)
    q = 0.0
    for _ in range(3000):
        o = p.step(FORWARD, 0.7, 0.0, DT)
        q += o["i_batt"] * DT
    assert 1.0 - o["soc"] == pytest.approx(q / (100.0 * 3.6), rel=1e-9)     # coulomb counting
    assert o["mosfet_temp_c"] > p.t_amb and o["motor_temp_c"] > p.t_amb
    # MOSFET steady state (closed form) satisfies Tj - Ta = Rth * I^2 * Rds(Tj) for the 100 % conduction case
    r = perf.rc_mosfet_tj()
    tj = r["tj_low_side_100pct_c"]
    rds = r["rds_on_25c_ohm"] * (1 + p.rds_tc * (tj - 25.0))
    assert tj - r["ambient_c"] == pytest.approx(r["rth_ja_c_per_w"] * r["current_a"] ** 2 * rds, rel=1e-9)


def test_runs_at_least_20x_real_time():
    p = RCPlant()
    n = 5000
    t0 = time.perf_counter()
    for i in range(n):
        p.step(FORWARD, 0.8, 0.3 * math.sin(i * 0.01), DT)
    speedup = n * DT / (time.perf_counter() - t0)
    assert speedup >= 20.0, f"plant runs at only {speedup:.1f}x real time"


def test_servo_margin_method():
    """Kingpin scrub moment = mu*Fz*sqrt((l^2+w^2)/12 + e^2) (stated method); hand value for the spec."""
    r = perf.rc_servo_margin()
    l, w = spec.rc()["sim"]["contact_patch"]
    from sim import kinematics as K
    e = K.corner("rc", "front").derived(0.0)["scrub_radius"]
    assert r["kingpin_moment_per_wheel_nm"] == pytest.approx(
        r["mu"] * r["front_wheel_load_n"] * math.sqrt((l * l + w * w) / 12 + e * e), rel=1e-12)
    assert r["margin"] == pytest.approx(r["servo_torque_rated_nm"] / r["servo_torque_needed_nm"])
