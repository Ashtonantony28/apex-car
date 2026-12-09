"""Fast tests of the body surface definition (car/cad/body_lines.py, pure numpy): overall dimensions within
BODY_DIM_TOL of the spec, smooth closed sections, and the panel split lines inside the body. The lofted B-rep is
checked by `python -m car.cad.audit` (valid solids) and uses exactly these sections."""
import numpy as np

from apex import spec as apex_spec
from car.cad import body_lines as bl
from car.cad import params as P

BODY_DIM_TOL = 0.01          # task requirement: body dimensions within 1 % of spec/car.yaml
MM = 1000.0


def test_overall_dimensions_within_one_percent():
    d = apex_spec.car()["dimensions"]
    x0, x1, ymax, zmin, zmax = bl.bbox()
    assert abs((x1 - x0) / d["overall_length"] - 1.0) < BODY_DIM_TOL
    assert abs(2 * ymax / d["overall_width"] - 1.0) < BODY_DIM_TOL
    assert abs(zmax / d["overall_height"] - 1.0) < BODY_DIM_TOL
    assert abs(x1 / d["front_overhang"] - 1.0) < BODY_DIM_TOL
    assert zmin > 0.0


def test_sections_are_closed_symmetric_and_smooth():
    x0, x1, *_ = bl.bbox()
    for x in np.linspace(x0 + 0.2, x1 - 0.2, 15):
        sec = bl.section(float(x))
        assert np.isfinite(sec).all()
        assert abs(sec[:, 0].max() + sec[:, 0].min()) < 1e-9          # symmetric about y = 0
        seg = np.diff(np.vstack([sec, sec[:1]]), axis=0)
        ang = np.arctan2(seg[:, 1], seg[:, 0])
        turn = np.abs((np.diff(np.concatenate([ang, ang[:1]])) + np.pi) % (2 * np.pi) - np.pi)
        assert turn.max() < np.radians(35.0), (x, np.degrees(turn.max()))   # no corners: a spline, not a polygon


def test_inner_skin_is_inside_outer():
    t = apex_spec.car()["body"]["panel_thickness"]
    sec, inner = bl.section(-1.2), bl.section(-1.2, inset=t)
    assert np.abs(inner[:, 0]).max() < np.abs(sec[:, 0]).max()
    assert inner[:, 1].max() < sec[:, 1].max()


def test_split_lines_lie_on_the_body():
    x0, x1, *_ = bl.bbox()
    for x in (P.NOSE_SPLIT_X, P.SCUTTLE_X, P.TAIL_SPLIT_X, P.BACKLIGHT_X, *P.ROOF_X, *P.DOOR_X):
        assert x0 * MM < x < x1 * MM
    assert P.TAIL_SPLIT_X < P.BACKLIGHT_X < P.ROOF_X[1] < P.ROOF_X[0] < P.SCUTTLE_X < P.NOSE_SPLIT_X
    assert P.GAP_FIXED > 0 and P.GAP_OPENING >= P.GAP_FIXED


def test_arch_radius_covers_tyre_at_full_bump():
    for axle in ("front", "rear"):
        s = apex_spec.car()["suspension"][axle]
        r = (apex_spec.tyre_radius("car", axle) + s["travel_bump"]) * MM + P.ARCH_CLEARANCE
        assert P.ARCH_CLEARANCE >= 15.0 and r > apex_spec.tyre_radius("car", axle) * MM


def test_diffuser_sits_on_the_ground_clearance_line_and_strakes_miss_the_rails():
    from car import frame as fr
    c = apex_spec.car()
    assert P.DIFFUSER_Z[0] == c["dimensions"]["ground_clearance"] * MM       # nothing below the spec clearance
    nodes, _ = fr.frame_members()
    r = fr.tube("main_tube")["od"] * MM / 2
    for n in ("R2L", "RE1L"):                                               # the rails the ramp passes under
        y = nodes[n][1] * MM
        assert all(abs(y - fy) > r + 10.0 for fy in P.DIFFUSER_FIN_Y)


def test_lamp_unit_and_pods_fit_their_panels():
    a, b = P.HEADLAMP_AB
    assert P.HEADLAMP_BOWL < P.HEADLAMP_UNIT_INSET < 1.0                     # bowl inside the unit, unit inside the lens
    assert P.HEADLAMP_BOWL_DEPTH < P.HEADLAMP_PROJECTOR[0] + P.HEADLAMP_PROJECTOR[1] < P.HEADLAMP_DEPTH   # projector roots in the floor
    assert P.DOOR_X[1] < P.DOOR_HANDLE_AT[0] - P.DOOR_HANDLE_SEMI[0] and P.DOOR_HANDLE_AT[0] + P.DOOR_HANDLE_SEMI[0] < P.DOOR_X[0]
    assert P.SILL_Z < P.DOOR_HANDLE_AT[2] < min(z for _, z in P.BELT) - P.DOOR_HANDLE_SEMI[1]
    assert P.TANK_X[0] - 2 * P.FILLER_R < P.FILLER_AT[0] < P.TANK_X[1] + 2 * P.FILLER_R    # filler over the tank
