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
    """Lamp, glazing and grille cutters come from car.cad.params x 0.1 and sit inside the 1:10 body envelope."""
    from rc.cad import body as BO
    cs = {n: c for n, c, m in BO._details_cutters()}
    if not cs:
        pytest.skip("car.cad.params not available")
    for n in ("body_headlamp_L", "body_taillamp_R", "body_windscreen", "body_backlight", "body_sideglass_L", "body_grille"):
        assert n in cs
    from car.cad import params as CP
    hl = cs["body_headlamp_L"].bounding_box()
    assert (hl.min.X + hl.max.X) / 2 == pytest.approx(CP.HEADLAMP_C[0] * 0.1, abs=0.05)
    assert (hl.min.Y + hl.max.Y) / 2 == pytest.approx(CP.HEADLAMP_C[1] * 0.1, abs=0.05)
    assert math.isclose(cs["body_grille"].bounding_box().max.Y, CP.GRILLE_HALF_W * 0.1, abs_tol=1e-6)


def test_interior_clears_the_fan_air_column():
    """The tub floor's opening is wider than the audit's air column over the fan and the floor sits above the leads."""
    from rc.cad import assembly as A
    from rc.cad import audit as AU
    from rc.cad import interior as IN
    assert IN.VENT_HOLE_R > AU.AIR_COLUMN_R
    assert np.allclose(IN._fan_xy(), C.fan_mount_dims()["f0"][:2])
    assert IN.FLOOR_Z > A.HALL_LEAD_Z + 0.8 + 1.0           # hall lead radius 0.8 + 1 mm
