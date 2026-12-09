"""Lap-time simulator (sim/laptime.py): analytic and reference tests first (CLAUDE.md rule 2). MODELLED.

Tolerances are stated next to each check with the reason for them.
"""
import math
from dataclasses import replace

import numpy as np
import pytest

from sim import laptime as L
from sim.dynamics import G, params_from_spec
from sim.tyre import Tyre


def _point_mass_params(name):
    """The spec vehicle reduced to the analytic point-mass case: no load sensitivity, no load transfer (h = 0),
    no aero, no rolling resistance. Lateral friction = Dy exactly."""
    p = params_from_spec(name)
    t = p.tyre_f
    tyre = Tyre({"B": t.By, "C": t.Cy, "D": t.Dy, "E": t.Ey}, {"B": t.Bx, "C": t.Cx, "D": t.Dx, "E": t.Ex})
    return replace(p, tyre_f=tyre, tyre_r=tyre, h=0.0, hrc_f=0.0, hrc_r=0.0, drag=0.0, lift_f=0.0, lift_r=0.0,
                   f_rr=0.0)


@pytest.fixture(scope="module")
def envelopes():
    out = {}
    for name in ("car", "rc"):
        veh = L.QSSVehicle(name)
        out[name] = (veh, veh.envelope())
    return out


# ------------------------------------------------------------------------------------------ analytic
@pytest.mark.parametrize("name,radius,mu", [("car", 50.0, 1.0), ("car", 120.0, 0.8), ("rc", 3.0, 1.0),
                                            ("rc", 1.2, 0.6)])
def test_circle_lap_time_point_mass(name, radius, mu):
    """No aero, unlimited power, no load transfer: lap = 2 pi R / sqrt(mu_y g R), mu_y = Dy x mu.
    Tolerance 1e-6 relative: the corner-speed cap is solved exactly inside each table bracket."""
    p = _point_mass_params(name)
    veh = L.QSSVehicle(name, p=p, mu=mu, unlimited_power=True)
    ggv = veh.envelope()
    tr = L.circle_track(radius, 0.0, radius / 200)
    res = L.speed_profile(tr, ggv)
    mu_y = p.tyre_f.Dy * mu
    expect = 2 * math.pi * radius / math.sqrt(mu_y * G * radius)
    assert res["lap_time_s"] == pytest.approx(expect, rel=1e-6)
    assert np.allclose(res["v"], math.sqrt(mu_y * G * radius), rtol=1e-6)


def test_load_transfer_moment_and_total(envelopes):
    """Sum of wheel loads = m g - aero lift; lateral transfer moment sum((Fz_right - Fz_left) t / 2) = m ay h and
    longitudinal transfer (rear - front) = m ax h / L, exact to round-off (1e-9 relative) with the 7-DOF
    model's roll-centre / roll-stiffness split."""
    veh, _ = envelopes["car"]
    p = veh.p
    v, ax, ay = 30.0, -3.0, 6.0
    fz = veh.loads(v, ax, ay)
    assert sum(fz) == pytest.approx(p.m * G - (p.lift_f + p.lift_r) * v * v, rel=1e-12)
    m_lat = (fz[1] - fz[0]) * p.tf / 2 + (fz[3] - fz[2]) * p.tr / 2
    assert m_lat == pytest.approx(p.m * ay * p.h, rel=1e-9)
    fz0 = veh.loads(v, 0.0, ay)
    d_rear = (fz[2] + fz[3]) - (fz0[2] + fz0[3])
    assert d_rear == pytest.approx(p.m * ax * p.h / p.L, rel=1e-9)


def test_straight_line_matches_performance(envelopes):
    """The QSS envelope reproduces the time-domain 7-DOF straight-line results of sim/performance.py.
    0-100 km/h within 3 %: the 7-DOF launch control holds slip 0.11 with a PI loop, the QSS sits on the
    friction peak. 100-0 within 2.5 % after adding the pressure build-up the QSS omits: a linear rise over T
    costs v0 T / 2 - a T^2 / 24 of distance (exact for a linear ramp). The remaining gap is the ABS slip target
    (0.11) being below the peak slip. Top speeds (both are power balances) within 0.5 %."""
    from apex import spec
    from sim import performance as P
    veh, ggv = envelopes["car"]
    acc = P.car_accel()
    assert L.straight_line(veh, ggv, 0.0, 100 / 3.6)["t_s"] == pytest.approx(acc["t_s"], rel=0.03)
    br = P.car_brake()
    qss = L.straight_line(veh, ggv, br["v0_ms"], 0.0)
    T = spec.car()["sim"]["brake_rise_time"]
    a = br["v0_ms"] ** 2 / (2 * qss["distance_m"])
    assert qss["distance_m"] + br["v0_ms"] * T / 2 - a * T * T / 24 == pytest.approx(br["distance_m"], rel=0.025)
    assert veh.top_speed() == pytest.approx(P.car_top_speed()["v_ms"], rel=0.005)
    rc, _ = envelopes["rc"]
    assert rc.top_speed() == pytest.approx(P.rc_top_speed_analytic()["v_ms"], rel=0.005)


def test_qss_skidpad_vs_time_domain(envelopes):
    """QSS lateral limit at the skidpad speed vs the 7-DOF constant-radius run (sim/handling.py, R = 30 m).
    Within 7 %: the time-domain limit is the largest quasi-steady ay with the path radius inside 3 % of R while
    the speed ramps, and it carries steering compliance and the real yaw balance with the rear drive force. The
    QSS envelope may only be above it (it is an upper bound)."""
    from sim import handling
    veh, ggv = envelopes["car"]
    td = handling.constant_radius("car")
    ay_td = td["max_lat_g"] * G
    v = math.sqrt(ay_td * 30.0)
    ay_qss = ggv.ay_max(v)
    assert ay_qss >= ay_td * 0.999
    assert ay_qss == pytest.approx(ay_td, rel=0.07)


# ------------------------------------------------------------------------------------------ racing line
def test_racing_line_on_circle_is_concentric_outer_edge():
    """Plain circle: the analytic minimum-curvature line is the concentric circle at the outer edge
    (curvature 1/(R + |alpha|) falls as the line moves out). The brief expected the centreline; that is not the
    minimum-curvature answer (see docs/LAPTIME.md). Concentric to 1 mm, on the outer bound to 2 mm, curvature
    to 0.1 %."""
    R, w, hw = 40.0, 10.0, 0.9
    tr = L.circle_track(R, w, 0.5)
    rl = L.racing_line(tr, hw)
    off = rl["offset_line"]
    assert np.std(off) < 1e-3
    assert np.mean(off) == pytest.approx(-(w / 2 - hw), abs=2e-3)
    assert np.allclose(rl["track"].kappa, 1.0 / (R + w / 2 - hw), rtol=1e-3)


def test_racing_line_on_straight_stays_on_centreline():
    """Open straight with both ends on the centreline: zero curvature everywhere is optimal, so the line stays on
    the centreline (to 1e-9 m)."""
    n = 200
    s = np.arange(n) * 1.0
    z = np.zeros(n)
    tr = L.Track("straight", s, z, s, z, z, np.full(n, 5.0), np.full(n, 5.0), float(n - 1), closed=False)
    rl = L.racing_line(tr, 0.9)
    assert np.abs(rl["offset_line"]).max() < 1e-9


@pytest.mark.parametrize("name", ["car", "rc"])
def test_racing_line_inside_track_and_faster(name, envelopes):
    """On the real tracks: the line stays inside the edges less the half-width (2 % of the track width for the
    spline resampling), has lower total curvature^2 than the centreline, and is faster."""
    veh, ggv = envelopes[name]
    tr = L.load_track(L.DEFAULT_TRACK[name])
    rl = L.racing_line(tr, veh.width / 2)
    tol = 0.02 * (tr.w_left[0] + tr.w_right[0])
    assert np.all(rl["offset"] >= rl["lo"] - tol) and np.all(rl["offset"] <= rl["hi"] + tol)
    assert rl["sum_kappa2"] < float(np.sum(tr.kappa ** 2) * tr.length / tr.n)
    t_c = L.speed_profile(tr, ggv)["lap_time_s"]
    t_r = L.speed_profile(rl["track"], ggv)["lap_time_s"]
    assert t_r < t_c


# ------------------------------------------------------------------------------------------ profile
@pytest.mark.parametrize("name", ["car", "rc"])
def test_speed_profile_never_exceeds_envelope(name, envelopes):
    """Every node: v <= corner cap and |ay| <= ay_max(v). Every accelerating segment i -> i+1: ax <= ax_max at node
    i (forward pass); every braking segment: ax >= ax_min at node i+1 (backward pass). Tolerance 1e-9 (round-off)."""
    veh, ggv = envelopes[name]
    tr = L.load_track(L.DEFAULT_TRACK[name])
    for track in (tr, L.racing_line(tr, veh.width / 2)["track"]):
        r = L.speed_profile(track, ggv)
        v, ax, ay = r["v"], r["ax"], r["ay"]
        n = track.n
        eps = 1e-9
        assert np.all(v[:-1] <= r["v_cap"][:-1] * (1 + eps))
        assert all(abs(ay[i]) <= ggv.ay_max(v[i]) * (1 + 1e-6) + eps for i in range(n))
        ay_next = np.append(ay[1:], ay[0])
        for i in range(n):
            if ax[i] > 0:
                assert ax[i] <= ggv.ax_max(v[i], ay[i]) + eps, (i, ax[i])
            else:
                assert ax[i] >= ggv.ax_min(v[i + 1], ay_next[i]) - eps, (i, ax[i])
        assert r["lap_time_s"] == pytest.approx(sum(r["sector_times_s"]), rel=1e-12)


def test_tracks_closed_and_reproducible():
    """Committed tracks match the seeded generator; heading closes on 2 pi and the lap lengths are the targets."""
    from sim.tracks import gen
    assert gen.main(["--check"]) == 0
    for name, length in (("gt_circuit", 3500.0), ("rc_lot", 60.0)):
        tr = L.load_track(name)
        assert tr.length == pytest.approx(length, abs=1e-6)
        total = float(np.sum(0.5 * (tr.kappa + np.roll(tr.kappa, -1)) * tr.ds))
        assert total == pytest.approx(2 * math.pi, abs=1e-6)


def test_rc_energy_and_trend(envelopes):
    """RC battery bookkeeping: laps x charge per lap = usable charge; the mean current lies between the
    electronics draw and the current limit. Trends: +5 % mass is slower, +5 % mu is faster."""
    veh, ggv = envelopes["rc"]
    tr = L.load_track("rc_lot")
    r = L.speed_profile(tr, ggv)
    cap = veh.sp["powertrain"]["battery"]["capacity_mah_worst"]
    e = L.rc_energy(r, veh, cap)
    assert e["laps_per_pack"] * e["charge_per_lap_mah"] == pytest.approx((1 - e["soc_cutoff"]) * cap, rel=1e-12)
    assert veh.plant.i_elec < e["mean_current_a"] < veh.i_lim
    assert e["energy_per_lap_j"] > e["energy_per_lap_terminal_j"] > 0
    p0 = veh.p
    heavy = L.speed_profile(tr, L.QSSVehicle("rc", p=replace(p0, m=p0.m * 1.05)).envelope())["lap_time_s"]
    grippy = L.speed_profile(tr, L.QSSVehicle("rc", mu=1.05).envelope())["lap_time_s"]
    assert heavy > r["lap_time_s"] > grippy
