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


def test_arch_outlines_cover_tyre_at_full_bump():
    """Analytic floor under the sweep-grid fit: over the wheel the lip clears the unsteered tyre at full bump by the
    audit's 15 mm, the house (liner) is never inside the lip, and the outline never drops below the tyre radius."""
    from car.cad import body as B
    for axle in ("front", "rear"):
        s = apex_spec.car()["suspension"][axle]
        r_tyre = apex_spec.tyre_radius("car", axle) * MM
        top = r_tyre + s["travel_bump"] * MM
        liner = P.ARCH_LINER_T + P.ARCH_LINER_FIT
        assert B.arch_rho(axle, np.pi / 2, "house") - liner >= top + 15.0
        for th in np.linspace(0.0, np.pi, 37):
            assert B.arch_rho(axle, th, "house") >= B.arch_rho(axle, th) > r_tyre + 15.0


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
    lens_x = [x for x, _ in P.HEADLAMP_LOOP]
    lens_t = [t for _, t in P.HEADLAMP_LOOP]
    assert P.NOSE_SPLIT_X < min(lens_x) and max(lens_x) < bl.bbox()[1] * MM   # the lens lies on the nose clip
    assert 7.0 <= min(lens_t) and max(lens_t) < 9.0                           # between the wing crest and the bonnet valley
    edge, pocket, depth, pocket_depth = P.HEADLAMP_HOUSING
    assert 0.0 < edge < pocket and pocket_depth < depth                       # housing inside the lens, pocket inside the housing
    for f, t, r in P.HEADLAMP_PROJ:                                           # projectors inside the outline, rooted in the floor
        assert 0.0 < f < 1.0 and min(lens_t) < t < max(lens_t)
        assert P.HEADLAMP_PROJ_DEPTH + r > pocket_depth
    f0, f1, off, w = P.HEADLAMP_DRL
    assert 0.0 < f0 < f1 < 1.0 and off > 0.0 and w > 0.0
    band_z = [z for _, z in P.TAIL_BAND]
    for y, z in P.TAIL_LAMP:                                                  # the lamp lies inside the black band
        assert min(band_z) < z < max(band_z) and y <= max(q[0] for q in P.TAIL_BAND)
    assert P.DOOR_X[1] < P.DOOR_HANDLE_AT[0] - P.DOOR_HANDLE_SEMI[0] and P.DOOR_HANDLE_AT[0] + P.DOOR_HANDLE_SEMI[0] < P.DOOR_X[0]
    assert P.SILL_Z < P.DOOR_HANDLE_AT[2] < min(z for _, z in P.BELT) - P.DOOR_HANDLE_SEMI[1]
    assert P.TANK_X[0] - 2 * P.FILLER_R < P.FILLER_AT[0] < P.TANK_X[1] + 2 * P.FILLER_R    # filler over the tank


def test_wheel_spoke_pattern_leaves_real_spokes_and_windows():
    """Ten spokes in five pairs: the slot inside a pair and the window between pairs both keep a positive width at
    their inner radius after the spoke half-widths (plus draft at the wheel face) are taken off."""
    import math
    assert P.WHEEL_SPOKES == 10 and 0.0 < P.WHEEL_PAIR_DEG < 180.0 / P.WHEEL_SPOKES
    sw = P.WHEEL_SPOKE_W / 2
    slot = math.radians(P.WHEEL_PAIR_DEG) - math.asin(sw / P.WHEEL_SLOT_R0)
    window = math.radians(360.0 / P.WHEEL_SPOKES - P.WHEEL_PAIR_DEG) - math.asin(sw / P.WHEEL_WINDOW_R0)
    assert slot * P.WHEEL_SLOT_R0 > 6.0 and window * P.WHEEL_WINDOW_R0 > 15.0          # half widths (mm) > corner radii
    face_w = P.WHEEL_SPOKE_W - 2 * 70.0 * math.tan(math.radians(P.WHEEL_SPOKE_DRAFT_DEG))   # ~70 mm from the back plane to the face
    assert face_w > 12.0
    assert P.WHEEL_NUT_AF / math.sqrt(3) + 1.0 <= 13.0                                 # nut collar inside its 13 mm seat
