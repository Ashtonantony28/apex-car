"""Fast checks of the RC CAD's ECAD interface (main board, fan, headers) and the body detail inputs. No assembly build;
runs in a few seconds. MODELLED geometry.

Tolerances: 1e-6 mm on positions copied between files (pure arithmetic), 0.01 mm on solids read from the STEP.
"""
from __future__ import annotations

import math
import re

import numpy as np
import pytest

from rc.cad import board as BD
from rc.cad import chassis as C
from rc.cad import layout as LY

pytestmark = pytest.mark.skipif(not BD.STEP.exists() or not BD.POS.exists(), reason="rc/ecad fab set not present")


def _placement():
    return BD.PLACEMENT.read_text() if BD.PLACEMENT.exists() else ""


@pytest.mark.parametrize("ref,path", [("J1", "PWR.J1"), ("J2", "PWR.J2"), ("J5", "PER.J5"), ("J8", "PER.J8"), ("J12", "PER.J12"),
                                      ("U1", "MCU.U1"), ("C1", None)])
def test_pos_file_matches_placement(ref, path):
    """The fab pick-and-place file (what the CAD reads) agrees with layout/placement.py (what the ECAD placed)."""
    fp = {r[0]: r for r in BD.footprints()}
    assert ref in fp
    if path is None or not _placement():
        return
    m = re.search(r'PLACE\["%s\.X"\]\s*=\s*\(([-\d.]+),\s*([-\d.]+)' % re.escape(path), _placement())
    assert m, path
    assert fp[ref][2] == pytest.approx(float(m.group(1)), abs=1e-6)
    assert fp[ref][3] == pytest.approx(float(m.group(2)), abs=1e-6)


def test_step_board_outline_and_holes():
    pcb, _ = BD._pcb_and_parts()
    bb = pcb.bounding_box()
    from rc.cad import params as PR
    p = PR.params()
    assert bb.max.X - bb.min.X == pytest.approx(p.board[0], abs=0.01)
    assert bb.max.Y - bb.min.Y == pytest.approx(p.board[1], abs=0.01)
    assert abs(bb.center().X) < 0.01 and abs(bb.center().Y) < 0.01
    # 4 x M3 holes at (+-31.5, +-21.5): a vertical ray through each hole centre misses the PCB
    from rc.cad import body as BO
    for sx in (-1, 1):
        for sy in (-1, 1):
            hx, hy = sx * (p.board[0] / 2 - p.board_inset), sy * (p.board[1] / 2 - p.board_inset)
            assert (hx, hy) == pytest.approx((sx * 31.5, sy * 21.5), abs=1e-6)
            assert not BO._hits(pcb, (hx, hy, -5.0), (0, 0, 1))


def test_every_footprint_has_a_body():
    """Each pick-and-place footprint is either in the STEP or added from PACKAGES (wire pads excepted)."""
    added = set(BD.added_refs())
    _, parts = BD._pcb_and_parts()
    cs = [q.bounding_box().center() for q in parts]
    for ref, pkg, x, y, rot, side in BD.footprints():
        if pkg == BD.WIRE_PAD:
            continue
        in_step = any(abs(c.X - x) < 1.0 and abs(c.Y + y) < 1.0 for c in cs)
        assert in_step or ref in added, (ref, pkg)


def test_header_pin1_origin():
    """KiCad headers are placed by pin 1; rotation 90 runs the row along +x, rotation 0 along +y (board y down)."""
    x, y, rot, n = BD.header_centre("J5")
    fp = {r[0]: r for r in BD.footprints()}["J5"]
    assert rot == 90 and n == 3
    assert (x, y) == pytest.approx((fp[2] + BD.PITCH, fp[3]), abs=1e-6)
    x, y, rot, n = BD.header_centre("J12")
    fp = {r[0]: r for r in BD.footprints()}["J12"]
    assert rot == 0 and n == 2
    assert (x, y) == pytest.approx((fp[2], fp[3] + BD.PITCH / 2), abs=1e-6)


def test_fan_position_and_gap():
    """Fan frame centred over the power stage at the ECAD position, its underside FAN_GAP above the top copper."""
    c = LY.L()["board_c"]
    f0 = C.fan_mount_dims()["f0"]
    want = BD.vehicle_xy("FAN", c)
    assert f0[0] == pytest.approx(want[0], abs=1e-6) and f0[1] == pytest.approx(want[1], abs=1e-6)
    assert f0[2] - (c[2] + BD.top_z()) == pytest.approx(BD.FAN_GAP, abs=1e-6)


def test_nothing_under_the_fan_taller_than_the_gap():
    """Every top-side body under the fan footprint stays at or below the fan's underside. The 10 mm polymer caps C1-C3
    reach exactly the 10.0 mm gap at their nominal height (zero clearance: reported in docs/RC-CAD.md)."""
    t = BD.top_z()
    fx, fy = BD.ECAD["FAN"]
    a = BD.FAN_SIZE[0] / 2
    worst = 0.0
    for ref, s, mat in BD.added_parts():
        bb = s.bounding_box()
        if bb.max.X > fx - a and bb.min.X < fx + a and bb.max.Y > -fy - a and bb.min.Y < -fy + a and bb.max.Z > t:
            worst = max(worst, bb.max.Z - t)
    assert worst <= BD.FAN_GAP + 1e-6


def test_body_detail_cutters_follow_the_car():
    """Lamp, glazing and grille cutters come from the car's own outlines x 0.1 and sit on the 1:10 body where the
    car has them (0.5 mm: the 1:10 outlines round their corners in true skin length and hold the lens off the wing
    crest and the nose tip, see rc.cad.body LENS_*)."""
    from rc.cad import body as BO
    cs = {n: c for n, c, m in BO._details_cutters()}
    if not cs:
        pytest.skip("car.cad.params not available")
    for n in ("body_headlamp_L", "body_headlamp_R", "body_tailband", "body_windscreen", "body_backlight", "body_sideglass_L",
              "body_grille", "body_grille_side_L", "body_grille_scoop_R"):
        assert n in cs
    from car.cad import body as CB
    from car.cad import params as CP
    hl = cs["body_headlamp_L"].bounding_box()
    car = CB.skin_loop(CB.headlamp_loop())[0] * BO.SCALE
    assert car[:, 0].min() - 6.0 < hl.min.X and hl.max.X < car[:, 0].max() + 6.0     # cutter = lens + its run-out along the (raked) skin normals
    assert hl.min.Y > 0.0 and cs["body_headlamp_R"].bounding_box().max.Y < 0.0
    assert BO.LENS_X_MAX <= max(x for x, _ in CP.HEADLAMP_LOOP) and BO.LENS_T_MIN >= min(t for _, t in CP.HEADLAMP_LOOP)
    gr = cs["body_grille"].bounding_box()
    assert gr.max.Y == pytest.approx(max(y for y, _ in CP.INTAKE_MAIN) * BO.SCALE, abs=1.5)   # walls lean with the skin normals
    assert gr.max.Y == pytest.approx(-gr.min.Y, abs=1e-6)
    tl = BO.tail_outlines()
    band, lamp = np.array(tl["band"]), np.array(tl["lamp"])
    assert np.abs(band[:, 0]).max() <= BO.TAIL_FLAT[0] + 1e-9 and band[:, 1].max() <= BO.TAIL_FLAT[1] + 1e-9
    assert band[:, 1].min() == pytest.approx(min(z for _, z in CP.TAIL_BAND) * BO.SCALE)
    assert np.abs(lamp[:, 0]).max() <= np.abs(band[:, 0]).max() - BO.TAIL_RIM + 1e-9
    assert lamp[:, 1].min() >= band[:, 1].min() + BO.TAIL_RIM - 1e-9 and lamp[:, 1].max() <= band[:, 1].max() - BO.TAIL_RIM + 1e-9


def test_body_printability_margins():
    """The numbers the wall check depends on: wall over min_wall, mesh bars and bevels that leave min_wall, the body
    cache key covering the car's body lines."""
    from rc.cad import body as BO
    from rc.cad import params as PR
    mw = PR.params().min_wall
    assert PR.BODY_WALL >= mw + 0.05 and PR.BODY_FLANGE_T >= mw
    assert BO.MESH_BAR >= mw + 0.2 and BO.MESH_BAR - 2 * BO.BEVEL > 0.5       # bar at mid-wall / at the skins
    assert (PR.BODY_WALL - BO.BEVEL) * math.sqrt(2.0) >= mw                   # ray from a bevel through the wall
    assert BO.DRL_W >= mw + 2 * BO.BEVEL and BO.TAIL_RIM >= mw + BO.BEVEL
    assert PR.BODY_ARCH_CLEAR >= PR.CLEAR
    assert BO.LINES_REV == BO.lines_hash(), "car body lines changed: set rc.cad.body.LINES_REV = lines_hash() (rebuilds the RC body cache)"


def test_interior_clears_the_fan_air_column():
    """The tub floor's opening is wider than the audit's air column over the fan and the floor sits above the leads."""
    from rc.cad import assembly as A
    from rc.cad import audit as AU
    from rc.cad import interior as IN
    assert IN.VENT_HOLE_R > AU.AIR_COLUMN_R
    assert np.allclose(IN._fan_xy(), C.fan_mount_dims()["f0"][:2])
    assert IN.FLOOR_Z > A.HALL_LEAD_Z + 0.8 + 1.0           # hall lead radius 0.8 + 1 mm
