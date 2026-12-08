"""Fast tests that the CAD pose maths agrees with the spec hardpoints and with sim.kinematics (no solids built)."""
import numpy as np
import pytest

from apex import spec as apex_spec
from car import layout
from sim import kinematics as K

POSE_TOL = 1e-6          # m: static pose must reproduce the spec hardpoints (solver tolerance)
LINK_TOL = 1e-6          # m: rigid links keep their length through the travel


@pytest.mark.parametrize("axle", ["front", "rear"])
@pytest.mark.parametrize("side", ["left", "right"])
def test_static_pose_reproduces_spec_hardpoints(axle, side):
    hp = apex_spec.hardpoints("car", axle, side)
    pose = K.corner_pose("car", axle, side, 0.0, 0.0)
    assert np.allclose(pose["t"], 0.0, atol=POSE_TOL)
    assert np.allclose(pose["R"], np.eye(3), atol=POSE_TOL)
    for k in ("lca_outer", "uca_outer", "wheel_centre"):
        assert np.allclose(pose[k], hp[k], atol=POSE_TOL), k


def test_left_right_hardpoints_mirror_and_match_track():
    d = apex_spec.car()["dimensions"]
    for axle, track in (("front", d["track_front"]), ("rear", d["track_rear"])):
        l, r = apex_spec.hardpoints("car", axle, "left"), apex_spec.hardpoints("car", axle, "right")
        for k in l:
            assert np.allclose(l[k] * np.array([1.0, -1.0, 1.0]), r[k])
        wc = l["wheel_centre"]
        assert abs(wc[2] - apex_spec.tyre_radius("car", axle)) < 0.02          # loaded radius ~ unloaded radius
        assert abs(2 * wc[1] - track) < 0.03                                    # contact patch shifts with camber only
    assert abs(apex_spec.hardpoints("car", "front")["wheel_centre"][0]) < 1e-9
    assert abs(apex_spec.hardpoints("car", "rear")["wheel_centre"][0] + d["wheelbase"]) < 1e-9


@pytest.mark.parametrize("axle", ["front", "rear"])
def test_links_keep_length_over_travel(axle):
    s = apex_spec.car()["suspension"][axle]
    hp = apex_spec.hardpoints("car", axle, "left")
    tie = "tie_rod" if axle == "front" else "toe_link"
    steers = (-K.rack_lock("car"), 0.0, K.rack_lock("car")) if axle == "front" else (0.0,)
    for bump in (-s["travel_droop"], 0.0, s["travel_bump"]):
        for steer in steers:
            p = K.corner_pose("car", axle, "left", bump, steer)
            assert abs(np.linalg.norm(p["tie_outer"] - p["tie_inner"]) - np.linalg.norm(hp[tie + "_outer"] - hp[tie + "_inner"])) < LINK_TOL
            for arm in ("lca", "uca"):
                for end in ("front", "rear"):
                    assert abs(np.linalg.norm(p[f"{arm}_outer"] - hp[f"{arm}_{end}_inner"]) -
                               np.linalg.norm(hp[f"{arm}_outer"] - hp[f"{arm}_{end}_inner"])) < LINK_TOL


def test_cabin_and_engine_layout_inside_wheelbase():
    d = apex_spec.car()["dimensions"]
    it = layout.interior()
    assert -d["wheelbase"] < it["seat_hip_point"][0] < 0.0
    assert it["steering_wheel_centre"][0] > it["seat_hip_point"][0]
    assert it["pedal_heel_point"][0] > it["steering_wheel_centre"][0]
    eo = layout.engine_origin()
    assert -d["wheelbase"] / 2 < eo[0] < 0.0 and abs(eo[1]) < 1e-9          # front-mid engine on the centre line
    st = layout.driveline_stations()
    assert st["gearbox_rear"] < st["bell_rear"] < st["bell_front"] <= st["block_rear"] < 0.0


@pytest.mark.parametrize("axle", ["front", "rear"])
def test_cad_motion_groups_follow_the_kinematics(axle):
    """car.cad.suspension poses its solids with these transforms: identity at static, and at a pose the arm
    rotations carry the static outer ball joints onto the solved ones (no solids are built here)."""
    from car.cad import suspension as S
    locs, _ = S.group_locations(axle, 0.0, 0.0)
    for g, loc in locs.items():
        assert np.allclose(S._apply(loc, (100.0, 200.0, 300.0)), (100.0, 200.0, 300.0), atol=1e-6), g
    s = apex_spec.car()["suspension"][axle]
    steer = K.rack_lock("car") if axle == "front" else 0.0
    h = S.hp(axle)                                               # mm
    for bump in (-s["travel_droop"], s["travel_bump"]):
        locs, pose = S.group_locations(axle, bump, steer)
        for arm in ("lca", "uca"):
            assert np.allclose(S._apply(locs[arm], h[f"{arm}_outer"]), pose[f"{arm}_outer"] * 1000.0, atol=1e-3)
        for k in ("lca_outer", "uca_outer", "wheel_centre"):
            assert np.allclose(S._apply(locs["upright"], h[k]), pose[k] * 1000.0, atol=1e-3)
