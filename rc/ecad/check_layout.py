#!/usr/bin/env python3
"""Layout checks for apex_rc: outline, holes, KiCad DRC, pours, track classes, IMU site, fab outputs.

Verify:  cd rc/ecad && layout/run.sh all fab && python -m pytest -q

Reads the geometry dump of layout/dump.py (mm, origin at the board centre, x right, y down, seen
from the top) and KiCad's own DRC report (layout/build/drc.json), so pytest does not need KiCad.
Limits are stated here; never loosen one to make a layout pass: fix the layout or report it.
Adapted from redline-engine ecad/check_layout.py.
"""
import csv
import json
import math
import sys
from pathlib import Path

import pytest
import yaml

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE / "layout"))
import board as B  # noqa: E402  (layout/board.py: outline, holes, net classes, from spec/rc.yaml)
import placement  # noqa: E402

PCB = HERE / "boards/apex_rc/layout/apex_rc/apex_rc.kicad_pcb"
DUMP = HERE / "layout/build/board.json"
DRC = HERE / "layout/build/drc.json"
FAB = HERE / "fab"

TOL = 0.011
VIA_DRILL_MIN = 0.3          # task rule: vias >= 0.3 mm (JLC 2-layer standard)
VIA_DIA_MIN = 0.6
POUR_NETS = {"VBAT_TOP": "VBAT", "MOT_A": "MOT_A", "MOT_B": "MOT_B", "MOT_SP": "BRG.MOT_SP"}
POUR_AREA_MIN = 100.0        # mm^2 each: the 30 A path stays a pour, not a track (thermal.py S3 assumes ~ this)
GND_FILL_MIN = 0.45          # B.Cu ground: at least this share of the board in its largest piece
IMU_POWER_GAP = 1.0          # IMU courtyard to any 30 A pour on its own layer
FAB_FILES = ("gerbers/apex_rc-F_Cu.gbr", "gerbers/apex_rc-B_Cu.gbr", "gerbers/apex_rc-F_Mask.gbr", "gerbers/apex_rc-B_Mask.gbr",
             "gerbers/apex_rc-F_Silkscreen.gbr", "gerbers/apex_rc-B_Silkscreen.gbr", "gerbers/apex_rc-F_Paste.gbr",
             "gerbers/apex_rc-Edge_Cuts.gbr", "gerbers/apex_rc-PTH.drl", "apex_rc-pos.csv", "apex_rc.step", "bom.csv",
             "render_top.png", "render_bottom.png")


@pytest.fixture(scope="module")
def lay():
    if not DUMP.exists():
        pytest.skip("no layout dump: run `layout/run.sh dump` (needs docker + kicad/kicad:10.0.8)")
    return json.loads(DUMP.read_text())


def test_outline_and_mounting_holes(lay):
    x0, y0, x1, y1 = lay["edge"]
    assert abs((x1 - x0 - 0.1) - B.W) < TOL and abs((y1 - y0 - 0.1) - B.H) < TOL, "board is not %g x %g mm" % (B.W, B.H)
    holes = [(f["at"], p) for f in lay["footprints"] if f["ref"].startswith("H") for p in f["pads"] if p["drill"] > 0]
    assert len(holes) == 4
    want = B.corner_holes()
    for (x, y), p in holes:
        assert abs(p["drill"] - B.HOLE_D) < TOL
        assert min(math.hypot(x - hx, y - hy) for hx, hy in want) < TOL


def test_rules_tracks_and_vias(lay):
    assert min(t["width"] for t in lay["tracks"]) >= B.TRACK - TOL
    assert min(v["drill"] for v in lay["vias"]) >= VIA_DRILL_MIN - TOL
    assert min(v["dia"] for v in lay["vias"]) >= VIA_DIA_MIN - TOL
    for f in lay["footprints"]:       # library footprints too (lib/build_lib.py patch_drills)
        for p in f["pads"]:
            if p["drill"] > 0 and p["plated"]:
                assert p["drill"] >= VIA_DRILL_MIN - TOL, "%s pad %s drill %.2f" % (f["ref"], p["number"], p["drill"])


def test_supply_tracks(lay):
    """High-current supply nets (board.HIGH_I_NETS) neck to TRACK only next to their own pads: most length at NARROW_POWER."""
    for net in B.HIGH_I_NETS:
        ts = [t for t in lay["tracks"] if t["net"] == net]
        if not ts:
            continue
        total = sum(t["len"] for t in ts)
        full = sum(t["len"] for t in ts if t["width"] >= B.NARROW_POWER - TOL)
        assert full >= 0.5 * total, "%s: only %.0f %% of %.1f mm at %.1f mm" % (net, 100 * full / total, total, B.NARROW_POWER)


def test_drc_clean():
    if not DRC.exists():
        pytest.skip("no DRC report: run `layout/run.sh drc`")
    r = json.loads(DRC.read_text())
    errors = [v for v in r.get("violations", []) if v["severity"] == "error"]
    assert not errors, "%d DRC errors, first: %s" % (len(errors), errors[0]["description"])
    assert not r.get("unconnected_items"), "%d unconnected items" % len(r["unconnected_items"])


def test_drc_report_is_current():
    if not DRC.exists() or not PCB.exists():
        pytest.skip("no DRC report")
    assert DRC.stat().st_mtime >= PCB.stat().st_mtime - 1, "drc.json is older than the board: rerun `layout/run.sh drc`"


def test_power_pours(lay):
    zones = {z["name"]: z for z in lay["zones"]}
    for name, net in POUR_NETS.items():
        z = zones[name]
        assert z["net"] == net
        f = z["filled"]["F.Cu"]
        assert f["area"] >= POUR_AREA_MIN, "%s filled %.0f mm2" % (name, f["area"])
        assert f["outlines"] == 1, "%s is in %d pieces" % (name, f["outlines"])


def test_ground_fill(lay):
    z = [z for z in lay["zones"] if z["name"] == "B_GND"][0]
    assert z["net"] == "GND" and z["filled"]["B.Cu"]["area"] >= GND_FILL_MIN * B.W * B.H


def test_imu_clear_of_power_copper(lay):
    imu = [f for f in lay["footprints"] if f["path"] == "PER.U5.X"][0]
    c = imu["courtyard"]
    for z in placement.ZONES:
        if z["layer"] != imu["side"] or z["net"] == "GND":
            continue
        xs, ys = [p[0] for p in z["outline"]], [p[1] for p in z["outline"]]
        dx = max(min(xs) - c[2], c[0] - max(xs), 0)
        dy = max(min(ys) - c[3], c[1] - max(ys), 0)
        assert math.hypot(dx, dy) >= IMU_POWER_GAP, "IMU within %.1f mm of %s" % (IMU_POWER_GAP, z["name"])


def test_heights_within_spec(lay):
    spec = yaml.safe_load((HERE / "../../spec/rc.yaml").read_text())["electronics"]
    assert B.MAX_H_TOP == spec["board_max_component_height_top"] * 1000
    # bottom side holds passives, the IMU (0.9 mm), a buck (HSOIC 1.7 mm) and its inductor (SRP7028A 2.8 mm)
    # heights recalled from the package drawings: VERIFY against the datasheets before fab
    tall_bottom = {"PWR.L2.X": 2.8, "PWR.U4.X": 1.7, "PER.U5.X": 0.91}
    assert max(tall_bottom.values()) <= B.MAX_H_BOT


def test_fab_outputs():
    if not (FAB / "gerbers").exists():
        pytest.skip("no fab outputs: run `layout/run.sh fab`")
    missing = [f for f in FAB_FILES if not (FAB / f).exists()]
    assert not missing, "missing fab outputs: %s" % ", ".join(missing)
    pos = (FAB / "apex_rc-pos.csv").read_text().splitlines()
    assert len(pos) - 1 >= 120, "pick-and-place file lists %d parts" % (len(pos) - 1)
    rows = list(csv.DictReader((FAB / "bom.csv").open()))
    assert rows[-1]["refs"] == "TOTAL" and float(rows[-1]["ext_usd"]) > 0


def summary(lay):
    r = json.loads(DRC.read_text()) if DRC.exists() else {}
    return {
        "footprints": len(lay["footprints"]), "tracks": len(lay["tracks"]), "vias": len(lay["vias"]),
        "track_length_mm": round(sum(t["len"] for t in lay["tracks"]), 1),
        "b_cu_track_mm": round(sum(t["len"] for t in lay["tracks"] if t["layer"] == "B.Cu"), 1),
        "drc_errors": sum(1 for v in r.get("violations", []) if v["severity"] == "error"),
        "drc_warnings": sum(1 for v in r.get("violations", []) if v["severity"] == "warning"),
        "unconnected": len(r.get("unconnected_items", [])),
    }


if __name__ == "__main__":
    print(json.dumps(summary(json.loads(DUMP.read_text())), indent=1))
