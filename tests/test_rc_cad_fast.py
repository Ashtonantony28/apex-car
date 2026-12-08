"""Fast checks of the RC mechanical CAD inputs (no assembly build; < 60 s). MODELLED geometry.

Tolerances: lengths 1e-9 mm where they are pure arithmetic of the spec, 0.05 mm for the gear centre distance
(the audit's tolerance), 1e-6 mm / 1e-6 rad on the static kinematic identity, 1e-6 mm on the left/right mirror.
"""
from __future__ import annotations

import csv
import math

import numpy as np
import pytest

from apex import spec as S
from apex.spec import ROOT
from rc.cad import chassis as C
from rc.cad import kin
from rc.cad import layout as LY
from rc.cad import params as PR
from rc.cad import steering as ST


def test_params_follow_spec():
    p, r = PR.params(), S.rc()
    assert p.plate_t == pytest.approx(r["dimensions"]["chassis_plate_thickness"] * 1000, abs=1e-9)
    assert p.ground == pytest.approx(r["dimensions"]["ground_clearance"] * 1000, abs=1e-9)
    assert p.wheel_d == pytest.approx(r["wheels"]["diameter"] * 1000, abs=1e-9)
    assert p.hp["front"]["wheel_centre"][1] == pytest.approx(S.hardpoints("rc", "front")["wheel_centre"][1] * 1000)
    assert PR.BODY_WALL >= p.min_wall


def test_pinion_spur_centre_distance():
    p, L = PR.params(), LY.L()
    cd_theory = p.module * (p.pinion_z + p.spur_z) / 2
    placed = math.hypot(L["motor_axis"][1], L["motor_axis"][2] - L["z_ax"])
    assert placed == pytest.approx(cd_theory, abs=0.05)


@pytest.mark.parametrize("axle", ["front", "rear"])
def test_static_pose_is_identity_and_mirrored(axle):
    T = kin.upright_T(axle, "left", 0.0, 0.0)
    assert np.allclose(T[:3, :3], np.eye(3), atol=1e-6)
    assert np.allclose(T[:3, 3], 0.0, atol=1e-6)
    lock = kin.rack_lock() if axle == "front" else 0.0
    Tl = kin.upright_T(axle, "left", 3.0, lock)
    Tr = kin.upright_T(axle, "right", 3.0, -lock)
    assert np.allclose(kin.mirror_M(Tl), Tr, atol=1e-6)


def test_steering_lock_within_servo_and_linkage():
    lock = kin.rack_lock()
    assert 0 < lock < ST.BC_ARM
    psi, ball, stud = ST.servo_angle(lock)
    assert np.linalg.norm(ball - stud) == pytest.approx(ST.SERVO_LINK, abs=1e-6)
    assert abs(math.degrees(psi)) < 45.0          # standard servo travel +-45 deg (typ.)
    d0, _ = ST.drag_offset(0.0)
    assert np.allclose(d0, 0.0)


def _inside(poly, x, y):
    n, c = len(poly), False
    for i in range(n):
        (x1, y1), (x2, y2) = poly[i], poly[(i + 1) % n]
        if (y1 > y) != (y2 > y) and x < (x2 - x1) * (y - y1) / (y2 - y1) + x1:
            c = not c
    return c


def test_bolt_registry_consistent():
    b = C.bolts()
    names = [r[0] for r in b]
    assert len(names) == len(set(names))
    left = C.plate_outline()
    poly = left + [(x, -y) for x, y in reversed(left)]
    for name, x, y, zt, kind in b:
        assert _inside(poly, x, y), name
    pts = np.array([(r[1], r[2]) for r in b])
    d = np.linalg.norm(pts[:, None] - pts[None], axis=-1) + np.eye(len(pts)) * 1e9
    assert d.min() >= 2 * PR.M3_NUT_AF / 2 + 0.3, "nut pockets overlap"


def test_bom_csv_parses_if_built():
    f = ROOT / "rc" / "BOM-mech.csv"
    if not f.exists():
        pytest.skip("rc/BOM-mech.csv not generated yet (python -m rc.cad.build)")
    rows = list(csv.DictReader(open(f)))
    total = [r for r in rows if r["item"] == "TOTAL"]
    assert len(total) == 1
    s = sum(float(r["total_cad_est"]) for r in rows if r["item"] != "TOTAL")
    assert float(total[0]["total_cad_est"]) == pytest.approx(s, abs=0.02)
    assert "estimate" in total[0]["note"]


def test_ecad_positions_match_placement():
    """board.ECAD copies of the ECAD placement (literal entries) and the fan block must match the ECAD files."""
    import re
    from rc.cad import board as BD
    if not BD.PLACEMENT.exists():
        pytest.skip("rc/ecad/layout/placement.py not present")
    txt = BD.PLACEMENT.read_text()
    for key, ref in (("BAT+", "PWR.J1"), ("BAT-", "PWR.J2"), ("J5", "PER.J5"), ("J8", "PER.J8"), ("J12", "PER.J12")):
        m = re.search(r'PLACE\["%s\.X"\]\s*=\s*\(([-\d.]+),\s*([-\d.]+)' % re.escape(ref), txt)
        assert m, ref
        assert BD.ECAD[key] == pytest.approx((float(m.group(1)), float(m.group(2))), abs=1e-6), key
    import yaml
    fan = yaml.safe_load(open(BD.ROOT / "rc" / "ecad" / "parts.yaml"))["fan"]
    assert tuple(fan["size_mm"]) == BD.FAN_SIZE
    assert tuple(fan["centre_mm"]) == BD.ECAD["FAN"]
    assert fan["height_above_board_mm"] == BD.FAN_GAP
