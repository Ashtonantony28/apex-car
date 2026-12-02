"""Analytic reference tests for sim/tyre.py and sim/dynamics.py. Tolerances stated per test."""
import dataclasses
import math

import numpy as np
import pytest

from apex import spec
from sim import handling
from sim.dynamics import G, Vehicle7, params_from_spec
from sim.tyre import Tyre

DT = 1e-3


@pytest.fixture(scope="module")
def car():
    return params_from_spec("car")


@pytest.mark.parametrize("name", ["car", "rc"])
def test_mf_slope_at_origin_is_BCD_Fz(name):
    """dFy/dalpha(0) = By*Cy*Dy*Fz and dFx/dkappa(0) = Bx*Cx*Dx*Fz at the nominal load (tol 1e-5 relative,
    central difference with h = 1e-5)."""
    sp = spec.load(name)
    t = Tyre.from_spec(sp)
    sec = sp["tyres"] if name == "car" else sp["wheels"]
    fz = sec.get("nominal_load", 5.0)
    h = 1e-5
    lat, lon = sec["mf_lateral"], sec["mf_longitudinal"]
    slope_y = -(t.forces(0.0, h, fz)[1] - t.forces(0.0, -h, fz)[1]) / (2 * h)
    slope_x = (t.forces(h, 0.0, fz)[0] - t.forces(-h, 0.0, fz)[0]) / (2 * h)
    assert slope_y == pytest.approx(lat["B"] * lat["C"] * lat["D"] * fz, rel=1e-5)
    assert slope_x == pytest.approx(lon["B"] * lon["C"] * lon["D"] * fz, rel=1e-5)
    assert t.cornering_stiffness(fz) == pytest.approx(lat["B"] * lat["C"] * lat["D"] * fz, rel=1e-12)


def test_mf_peak_load_sensitivity_and_ellipse():
    sp = spec.car()["tyres"]
    t = Tyre.from_spec(spec.car())
    fz0 = sp["nominal_load"]
    # peak of the pure curves = D * Fz at the nominal load (tol 1e-9), found at the analytic peak slip
    assert -t.forces(0.0, t.alpha_peak, fz0)[1] == pytest.approx(sp["mf_lateral"]["D"] * fz0, rel=1e-9)
    assert t.forces(t.kappa_peak, 0.0, fz0)[0] == pytest.approx(sp["mf_longitudinal"]["D"] * fz0, rel=1e-9)
    al = np.linspace(0, 0.5, 2001)
    assert t.pure_fy(al, fz0).max() <= sp["mf_lateral"]["D"] * fz0 * (1 + 1e-9)
    # load sensitivity: mu(2 Fz0) = D * (1 + ls)
    assert -t.forces(0.0, t.alpha_peak, 2 * fz0)[1] / (2 * fz0) == pytest.approx(
        sp["mf_lateral"]["D"] * (1 + sp["load_sensitivity"]), rel=1e-9)
    # combined slip at s = 1 lies on the friction ellipse (tol 1e-9)
    for th in np.linspace(0.1, 1.4, 6):
        fx, fy, s = t.forces(t.kappa_peak * math.cos(th), t.alpha_peak * math.sin(th), fz0)
        assert s == pytest.approx(1.0)
        assert (fx / (sp["mf_longitudinal"]["D"] * fz0)) ** 2 + (fy / (sp["mf_lateral"]["D"] * fz0)) ** 2 == pytest.approx(1.0, abs=1e-9)
    # signs and symmetry; scalar and numpy paths agree
    fx, fy, _ = t.forces(0.05, 0.03, fz0)
    fx2, fy2, _ = t.forces(-0.05, -0.03, fz0)
    assert fx > 0 > fy and (fx2, fy2) == pytest.approx((-fx, -fy))
    assert -t.forces(0.0, 0.07, fz0)[1] == pytest.approx(float(t.pure_fy(0.07, fz0)), rel=1e-12)
    assert t.forces(0.0, 0.1, 0.0) == (0.0, 0.0, 0.0)


def test_static_loads_and_steady_state_load_transfer(car):
    """Sum Fz = m g at rest; in steady cornering the roll moment of the wheel loads equals m*ay*h
    (tol 0.5 %: lagged accelerations have settled, aero lift at 15 m/s < 0.1 % of the weight)."""
    veh = Vehicle7(car)
    assert sum(veh.fz) == pytest.approx(car.m * G, rel=1e-12)
    wf, wr = car.axle_loads()
    assert (wf / (car.m * G)) == pytest.approx(spec.car()["mass"]["front_share"], rel=1e-12)
    veh.reset(vx=15.0)
    hold = handling._SpeedHold(car)
    for _ in range(6000):
        veh.step(DT, 0.03, 0.03, hold.torque(veh, 15.0))
    moment = (veh.fz[1] - veh.fz[0]) * car.tf / 2 + (veh.fz[3] - veh.fz[2]) * car.tr / 2
    assert veh.ay > 0.2 * G
    assert moment == pytest.approx(car.m * veh.ay * car.h, rel=5e-3)
    # yaw-rate and lateral acceleration are consistent in steady state: ay = v * r (tol 0.5 %)
    assert veh.ay == pytest.approx(veh.vx * veh.r, rel=5e-3)


@pytest.mark.parametrize("name,compliance", [("car", False), ("car", True), ("rc", False)])
def test_yaw_rate_gain_matches_linear_bicycle_model(name, compliance):
    """Steady-state yaw-rate gain r/delta = v / (L + K v^2), K = (Wf/Cf - Wr/Cr)/g (+ steering-compliance
    term), [Gil] eq. 6-15/6-16. The nonlinear 7-DOF model at 0.05 g must match within 1 %
    (tyre-curve curvature and load transfer are < 0.5 % there)."""
    # open diff and no aero lift: the bicycle model has neither the LSD yaw moment (-4.7 % on the car's
    # gain) nor the lift-induced load shift (+0.7 %)
    p = dataclasses.replace(params_from_spec(name), tbr=1.0, lift_f=0.0, lift_r=0.0)
    if not compliance:
        p = dataclasses.replace(p, k_steer=0.0)
    r = handling.step_steer(name, ay_g=0.05, p=p, t_end=3.0 if name == "car" else 1.0)
    assert r["yaw_gain"] == pytest.approx(p.yaw_rate_gain(r["speed_kmh"] / 3.6), rel=0.01)


def test_understeer_gradient_matches_linear_value(car):
    """K measured from two steady states (delta = L/R + K ay) vs (Wf/Cf - Wr/Cr)/g + compliance term.
    Tolerance 0.05 deg/g at 0.05 g. Rigid steering: analytic 0.034 deg/g; with compliance 1.03 deg/g."""
    car = dataclasses.replace(car, tbr=1.0, lift_f=0.0, lift_r=0.0)   # open diff, no lift, as in the bicycle model
    for p in (car, dataclasses.replace(car, k_steer=0.0)):
        r = handling.step_steer("car", ay_g=0.05, p=p, t_end=3.0)
        v = r["speed_kmh"] / 3.6
        delta = math.radians(r["delta_deg"])
        k_meas = (delta - p.L * r["yaw_rate_ss"] / v) / (v * r["yaw_rate_ss"])       # rad per m/s^2
        assert math.degrees(k_meas) * G == pytest.approx(math.degrees(p.understeer_gradient()) * G, abs=0.05)
    wf, wr = car.axle_loads()
    cf, cr = car.axle_cornering_stiffness()
    assert dataclasses.replace(car, k_steer=0.0).understeer_gradient() == pytest.approx((wf / cf - wr / cr) / G)


def test_constant_decel_braking_distance(car):
    """Fixed brake torques below the grip limit, no drag / rolling resistance: a = F / (m + sum J/r^2),
    distance = v0^2 / (2 a). Tolerance 0.5 % (tyre slip build-up at the start)."""
    p = dataclasses.replace(car, drag=0.0, lift_f=0.0, lift_r=0.0, f_rr=0.0)
    veh = Vehicle7(p)
    v0 = 20.0
    veh.reset(vx=v0)
    tb_f, tb_r = 600.0, 300.0
    while veh.vx > 0.01:
        veh.step(DT, 0.0, 0.0, 0.0, 0.0, tb_f, tb_r)
    force = 2 * tb_f / p.rw_f + 2 * tb_r / p.rw_r
    m_eff = p.m + 2 * p.jw_f / p.rw_f ** 2 + 2 * p.jw_r / p.rw_r ** 2
    assert veh.x == pytest.approx(v0 ** 2 / (2 * force / m_eff), rel=5e-3)
    assert abs(veh.y) < 1e-9 and abs(veh.psi) < 1e-9


def test_open_diff_straight_line_acceleration(car):
    """Carrier torque T on a grippy straight: a = (T/r - drag - rr) / (m + sum J/r^2 + J_carrier/r^2).
    Tolerance 1 %, measured over 1 s after a 0.5 s run-in."""
    p = dataclasses.replace(car, tbr=1.0)
    veh = Vehicle7(p)
    veh.reset(vx=10.0)
    T, jc = 900.0, 20.0
    for _ in range(500):                                     # let the slip and the load transfer build up
        veh.step(DT, 0.0, 0.0, T, jc)
    v_a = veh.vx
    for _ in range(1000):
        veh.step(DT, 0.0, 0.0, T, jc)
    v_b = veh.vx
    m_eff = p.m + 2 * p.jw_f / p.rw_f ** 2 + 2 * p.jw_r / p.rw_r ** 2 + jc / p.rw_r ** 2
    v_mid = 0.5 * (v_a + v_b)
    f_mid = T / p.rw_r - p.drag * v_mid ** 2 - p.f_rr * p.m * G
    assert (v_b - v_a) / 1.0 == pytest.approx(f_mid / m_eff, rel=0.01)
    assert veh.w[2] == pytest.approx(veh.w[3], rel=1e-9) and f_mid > 0


def test_handling_runs_are_sane(car):
    cr = handling.constant_radius("car")
    assert 0.8 < cr["max_lat_g"] < spec.car()["tyres"]["mf_lateral"]["D"] + 0.02      # cannot beat the tyre mu
    # nonlinear understeer gradient (0.1-0.4 g fit) within 0.3 deg/g of the linear value
    assert cr["understeer_deg_per_g"] == pytest.approx(cr["linear_understeer_deg_per_g"], abs=0.3)
    ss = handling.step_steer("car")
    assert ss["ay_ss_g"] == pytest.approx(spec.car()["sim"]["step_steer_ay_g"], rel=0.05)
    assert 0 <= ss["overshoot_pct"] < 30 and 0.05 < ss["t90_s"] < 0.5
    tr = handling.lane_change_track(spec.car()["dimensions"]["overall_width"])
    assert tr["length"] == 125 and [round(l[1] - l[0]) for l in tr["lanes"]] == [15, 25, 30]
