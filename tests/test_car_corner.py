"""Fast packaging checks of the wheel corner from the profile data the solids are revolved from (no solids built).

The exact B-rep clearance of the same parts is part of `python -m car.cad.audit`; this guards the design rule.
"""
import numpy as np
import pytest

from car.cad import params as P
from car.cad import suspension as S
from car.cad import wheels as W


def _point_segment(p, a, b) -> float:
    p, a, b = (np.asarray(v, float) for v in (p, a, b))
    d = b - a
    t = np.clip((p - a) @ d / (d @ d), 0.0, 1.0)
    return float(np.linalg.norm(p - a - t * d))


@pytest.mark.parametrize("axle", ["front", "rear"])
def test_caliper_clears_the_rim(axle):
    """Caliper body to the spoke dish and to the barrel: >= params.RIM_CALIPER_CLEAR_MIN (3 mm)."""
    sec = S.caliper_section(axle)
    spoke = W.spoke_inboard_samples(axle)
    gap = min(_point_segment(q, sec[i], sec[(i + 1) % len(sec)]) for q in spoke for i in range(len(sec)))
    assert gap >= P.RIM_CALIPER_CLEAR_MIN, gap
    # every spoke sample must be outboard of the caliper outline where they share a radius (not merely far from it)
    ao = max(a for _, a in sec)
    r_nose = sec[3][0]
    assert all(a > ao for r, a in spoke if r >= r_nose)
    assert W.barrel_inner_radius(axle) - max(r for r, _ in sec) >= P.RIM_CALIPER_CLEAR_MIN


@pytest.mark.parametrize("axle", ["front", "rear"])
def test_damper_eye_shank_clears_the_clevis_tabs(axle):
    """The lower-eye shank swings between the LCA clevis tabs: it must be narrower than the gap between them."""
    assert P.ROD_END_GAP / 2 - P.DAMPER_NECK_R >= 2.0
    assert P.ROD_END_W < P.ROD_END_GAP


def test_inner_cv_plunge_stays_inside_the_housing_allowance():
    """The half-shaft has a fixed length, so the inner (tripod) joint slides along the diff output axis as the
    wheel moves; the housing bore is cut for params.CV_PLUNGE (inboard, outboard)."""
    import math

    from apex import spec as apex_spec
    from car.cad import driveline as D
    s = apex_spec.car()["suspension"]["rear"]
    B0, wc0 = S.wheel_frame("rear")
    L, c = D.half_shaft_length(), D.diff_output_centre()
    plunge = []
    for bump in np.linspace(-s["travel_droop"], s["travel_bump"], 11):
        locs, _ = S.group_locations("rear", float(bump), 0.0)
        jo = S._apply(locs["upright"], wc0 + B0[:, 2] * P.CV_OUTER_A)
        plunge.append(jo[1] - math.sqrt(L * L - (jo[0] - c[0]) ** 2 - (jo[2] - c[2]) ** 2) - c[1])
    assert abs(plunge[5]) < 1e-6                       # static: joint on its nominal centre
    assert -P.CV_PLUNGE[0] + 1.0 <= min(plunge) and max(plunge) <= P.CV_PLUNGE[1] - 1.0, (min(plunge), max(plunge))
    assert max(plunge) + P.CV_BALL_R * 0.5 < P.CV_INNER_MOUTH + P.CV_BALL_R       # ball stays retained in the bore


def test_rack_end_socket_stays_outside_the_housing_at_full_lock():
    from car.cad import steering as ST
    from sim import kinematics as K
    _, yi = ST.rack_axis()
    face = yi - P.RACK_SOCKET_BACK - K.rack_lock("car") * 1000.0          # socket inboard face at full lock, mm
    assert face - P.RACK_HOUSING_HALF >= 3.0, face


@pytest.mark.parametrize("key", sorted(P.ARM_VIA))
def test_cranked_legs_stay_between_pivot_and_ball_joint(key):
    """A via point lies in the arm plane, inboard of the ball joint and outboard of the pivot axis."""
    axle, which, end = key
    pts, style = S.leg_path(axle, which, end)
    assert style == "cranked" and len(pts) == 3
    O, w, ax, n = S.arm_plane(axle, which)
    reach = (pts[0] - O) @ w
    assert 0.0 < (pts[1] - O) @ w < reach
    assert abs((pts[1] - O) @ n) < 1e-6
