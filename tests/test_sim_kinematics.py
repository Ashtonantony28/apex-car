"""Analytic reference tests for sim/kinematics.py (CLAUDE.md rule 2). Tolerances are stated per test."""
import math

import numpy as np
import pytest

from apex import spec
from sim import kinematics as K

R_TYRE = 0.30


def _planar(upper_inner_z=0.45, upper_outer_z=0.45, upper_inner_y=0.30, upper_outer_y=0.70):
    """Front-view planar double wishbone (all arm axes parallel to x), zero camber/toe/caster."""
    return dict(
        wheel_centre=[0.0, 0.75, R_TYRE],
        lca_front_inner=[0.2, 0.30, 0.15], lca_rear_inner=[-0.2, 0.30, 0.15], lca_outer=[0.0, 0.70, 0.15],
        uca_front_inner=[0.2, upper_inner_y, upper_inner_z], uca_rear_inner=[-0.2, upper_inner_y, upper_inner_z],
        uca_outer=[0.0, upper_outer_y, upper_outer_z],
        # tie rod parallel to and in the plane of the lower arm: its line passes through the instant centre
        tie_rod_inner=[0.1, 0.30, 0.15], tie_rod_outer=[0.1, 0.70, 0.15],
        damper_lower=[0.0, 0.50, 0.15], damper_upper=[0.0, 0.50, 0.55],
    )


def test_parallel_equal_length_has_zero_camber_change():
    """Parallelogram linkage: the upright translates without rotating. Tolerance 1e-8 deg (solver noise)."""
    c = K.Corner(_planar(), R_TYRE)
    for b in (-0.05, -0.01, 0.01, 0.05):
        p = c.pose(b)
        assert abs(p["camber_deg"]) < 1e-8
        assert abs(p["toe_deg"]) < 1e-8
        assert np.allclose(p["R"], np.eye(3), atol=1e-10)


def test_parallel_arms_roll_centre_on_ground_and_motion_ratio_half():
    """Parallel horizontal arms: instant centre at infinity -> roll centre on the ground (tol 1e-6 m).
    Vertical damper at mid-span of the lower arm -> motion ratio 0.5 exactly at static (tol 1e-5)."""
    d = K.Corner(_planar(), R_TYRE).derived(0.0)
    assert abs(d["roll_centre_height"]) < 1e-6
    assert d["motion_ratio"] == pytest.approx(0.5, abs=1e-5)


def test_roll_centre_matches_instant_centre_hand_construction():
    """Hand case: lower arm horizontal at z = 0.15; upper arm from (y 0.40, z 0.40) to (0.65, 0.45), slope
    0.2, meets z = 0.15 at y = 0.65 - 0.30/0.2 = -0.85 -> IC (-0.85, 0.15). Contact patch (0.75, 0).
    Roll centre = line CP->IC at y = 0: 0.15 * 0.75 / (0.75 + 0.85) = 0.0703125 m. Tolerance 2e-5 m
    (central difference of the exact pose)."""
    c = K.Corner(_planar(upper_inner_z=0.40, upper_outer_z=0.45, upper_inner_y=0.40, upper_outer_y=0.65), R_TYRE)
    assert c.derived(0.0)["roll_centre_height"] == pytest.approx(0.15 * 0.75 / 1.60, abs=2e-5)


def test_camber_rate_matches_front_view_swing_arm():
    """Same hand case: front-view swing-arm length = 0.75 + 0.85 = 1.60 m, so camber rate
    = -atan(1/1.60) rad per m of contact-patch travel -> -0.3581 deg per 10 mm (tol 2 %: wheel-centre
    travel is used as the driver and the centre sits 0.3 m above the instant-centre height line)."""
    c = K.Corner(_planar(upper_inner_z=0.40, upper_outer_z=0.45, upper_inner_y=0.40, upper_outer_y=0.65), R_TYRE)
    h = 1e-4
    rate = (c.pose(h)["camber_deg"] - c.pose(-h)["camber_deg"]) / (2 * h)
    assert rate == pytest.approx(-math.degrees(1 / 1.60), rel=0.02)


@pytest.mark.parametrize("name", ["car", "rc"])
def test_link_lengths_are_preserved_at_the_corners_of_the_envelope(name):
    """Rigid links: every link length at full bump/droop x full lock equals static within 1e-10 m."""
    lock = K.rack_lock(name)
    for axle in ("front", "rear"):
        s = spec.load(name)["suspension"][axle]
        hp = spec.hardpoints(name, axle)
        tin, tout = ("tie_rod_inner", "tie_rod_outer") if axle == "front" else ("toe_link_inner", "toe_link_outer")
        for bump in (-s["travel_droop"], s["travel_bump"]):
            for steer in ((-lock, lock) if axle == "front" else (0.0,)):
                p = K.corner_pose(name, axle, "left", bump, steer)
                for out_key, inner in (("lca_outer", "lca_front_inner"), ("lca_outer", "lca_rear_inner"),
                                       ("uca_outer", "uca_front_inner"), ("uca_outer", "uca_rear_inner")):
                    assert np.linalg.norm(p[out_key] - hp[inner]) == pytest.approx(
                        np.linalg.norm(hp[out_key] - hp[inner]), abs=1e-10)
                assert np.linalg.norm(p["tie_outer"] - p["tie_inner"]) == pytest.approx(
                    np.linalg.norm(hp[tout] - hp[tin]), abs=1e-10)
                assert p["wheel_centre"][2] == pytest.approx(hp["wheel_centre"][2] + bump, abs=1e-10)
                assert np.allclose(p["R"] @ hp["wheel_centre"] + p["t"], p["wheel_centre"], atol=1e-12)
                assert np.allclose(p["R"] @ p["R"].T, np.eye(3), atol=1e-12)


@pytest.mark.parametrize("name", ["car", "rc"])
def test_mirrored_corner_gives_mirrored_results(name):
    """ADR 0001: right corner at rack travel s is the mirror of the left corner at -s (tol 1e-12)."""
    M = np.diag([1.0, -1.0, 1.0])
    s = spec.load(name)["suspension"]["front"]
    lock = K.rack_lock(name)
    for bump, steer in ((0.0, 0.0), (s["travel_bump"], 0.4 * lock), (-s["travel_droop"], -lock)):
        l = K.corner_pose(name, "front", "left", bump, -steer)
        r = K.corner_pose(name, "front", "right", bump, steer)
        assert np.allclose(r["wheel_centre"], M @ l["wheel_centre"], atol=1e-12)
        assert np.allclose(r["R"], M @ l["R"] @ M, atol=1e-12)
        assert r["camber_deg"] == pytest.approx(l["camber_deg"], abs=1e-12)
        assert r["toe_deg"] == pytest.approx(l["toe_deg"], abs=1e-12)
        assert r["steer_angle_deg"] == pytest.approx(-l["steer_angle_deg"], abs=1e-12)
        assert r["spin_axis"][1] < 0 < l["spin_axis"][1]          # spin axis points outboard on both sides
        # the right upright satisfies the right-side (mirrored) hardpoint constraints
        hp = spec.hardpoints(name, "front", "right")
        assert np.linalg.norm(r["lca_outer"] - hp["lca_front_inner"]) == pytest.approx(
            np.linalg.norm(hp["lca_outer"] - hp["lca_front_inner"]), abs=1e-10)
        assert np.allclose(r["R"] @ hp["uca_outer"] + r["t"], r["uca_outer"], atol=1e-12)


@pytest.mark.parametrize("name", ["car", "rc"])
def test_static_pose_and_steer_sign(name):
    s = spec.load(name)
    f = s["suspension"]["front"]
    p = K.corner_pose(name, "front", "left", 0.0)
    assert np.allclose(p["R"], np.eye(3), atol=1e-12) and np.allclose(p["t"], 0, atol=1e-12)
    assert p["camber_deg"] == pytest.approx(f["static_camber_deg"], abs=1e-9)
    assert p["toe_deg"] == pytest.approx(f["static_toe_deg"], abs=1e-9)
    # contact patch on the spec track (tol 0.2 % of the track)
    assert 2 * p["contact_patch"][1] == pytest.approx(s["dimensions"]["track_front"], rel=2e-3)
    assert p["contact_patch"][2] == pytest.approx(0.0, abs=2e-4)
    lock = K.rack_lock(name)
    left, right = K.road_wheel_angles(name, lock)
    assert left > right > 0                                   # + rack = left turn, inner wheel turns more
    assert (left + right) / 2 == pytest.approx(math.radians(s["steering"]["max_road_wheel_angle_deg"]), abs=1e-6)
    l2, r2 = K.road_wheel_angles(name, -lock)
    assert (l2, r2) == pytest.approx((-right, -left), abs=1e-9)
    assert K.rack_travel_for_angle(name, -math.radians(10)) == pytest.approx(-K.rack_travel_for_angle(name, math.radians(10)))


def test_rc_servo_mapping():
    lock = K.servo_lock_angle()
    assert 0.3 < lock < math.radians(60)                      # reachable by a +-60 deg hobby servo
    l, r = K.servo_to_road_wheel(lock)
    assert (l + r) / 2 == pytest.approx(math.radians(spec.rc()["steering"]["max_road_wheel_angle_deg"]), abs=1e-6)
    assert K.servo_to_road_wheel(0.0) == pytest.approx((0.0, 0.0), abs=1e-12)
    assert K.rack_to_servo(K.servo_to_rack(0.2)) == pytest.approx(0.2)


@pytest.mark.parametrize("name", ["car", "rc"])
def test_kinematic_targets(name):
    """Spec targets (never loosened): roll centres, bump steer, camber gain, turning circle."""
    t = K.kin_targets(name)
    m = K.metrics(name)
    for axle in ("front", "rear"):
        lo, hi = t[f"roll_centre_{axle}_m"]
        assert lo <= m[axle]["roll_centre_height"] <= hi
        assert m[axle]["bump_steer_deg"] <= t["bump_steer_deg_max"]
        lo, hi = t["camber_gain_deg_per_25mm"]
        assert lo <= m[axle]["camber_gain_deg"] <= hi
    assert m["steering"]["turning_circle"] <= t["turning_circle_m_max"]


def test_envelope_file(tmp_path):
    env = K.sweep_envelope("rc", n_steer=3, n_bump=3)
    assert set(env["corners"]) == {"FL", "FR", "RL", "RR"}
    assert len(env["corners"]["FL"]["samples"]) == 9 and len(env["corners"]["RL"]["samples"]) == 3
    K.sweep_envelope("rc")                                   # restore the full-resolution file
