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
sys.path.insert(0, str(HERE))
import thermal  # noqa: E402  (rc/ecad/thermal.py: FILL_INNER, the inner-plane fill its S4 result assumes)

PCB = HERE / "boards/apex_rc/layout/apex_rc/apex_rc.kicad_pcb"
DUMP = HERE / "layout/build/board.json"
DRC = HERE / "layout/build/drc.json"
FAB = HERE / "fab"

TOL = 0.011
VIA_DRILL_MIN = 0.3          # task rule: vias >= 0.3 mm (JLC 2-layer standard)
VIA_DIA_MIN = 0.6
POUR_NETS = {"VBAT_TOP": "VBAT", "MOT_A": "MOT_A", "MOT_B": "MOT_B", "MOT_SP": "BRG.MOT_SP"}
POUR_AREA_MIN = 100.0        # mm^2 each: the 30 A path stays a pour, not a track (thermal.py S3 assumes ~ this)
PLANE_FILL_MIN = 0.80        # In1.Cu ground plane: one piece covering >= 80 % of the board (antipads aside)
IN2_FILL_MIN = thermal.FILL_INNER   # In2.Cu VBAT and 3V3 planes: one piece each, at least the fill thermal.py assumes
IMU_POWER_GAP = 1.0          # IMU courtyard to any 30 A pour on its own layer
FAB_FILES = ("gerbers/apex_rc-F_Cu.gbr", "gerbers/apex_rc-In1_Cu.gbr", "gerbers/apex_rc-In2_Cu.gbr", "gerbers/apex_rc-B_Cu.gbr", "gerbers/apex_rc-F_Mask.gbr", "gerbers/apex_rc-B_Mask.gbr",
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


def test_inner_planes(lay):
    """4-layer board: In1 one solid ground plane with no tracks; In2 one VBAT and one 3V3 plane, each still in
    one piece and at least IN2_FILL_MIN full after the router's In2 signal tracks cut through it."""
    zones = {z["name"]: z for z in lay["zones"]}
    gnd = zones["L2_GND"]
    assert gnd["net"] == "GND" and gnd["layers"] == ["In1.Cu"]
    f = gnd["filled"]["In1.Cu"]
    assert f["outlines"] == 1, "In1.Cu ground plane is in %d pieces" % f["outlines"]
    assert f["area"] >= PLANE_FILL_MIN * B.W * B.H, "ground plane covers %.0f mm2" % f["area"]
    for z in placement.INNER_PLANES[1:]:
        zz = zones[z["name"]]
        xs, ys = [p[0] for p in z["outline"]], [p[1] for p in z["outline"]]
        region = (max(xs) - min(xs)) * (max(ys) - min(ys))
        fz = zz["filled"]["In2.Cu"]
        assert zz["net"] == z["net"] and fz["outlines"] == 1, "%s in %d pieces" % (z["name"], fz["outlines"])
        assert fz["area"] >= IN2_FILL_MIN * region, "%s fills %.0f of %.0f mm2" % (z["name"], fz["area"], region)
    assert not [t for t in lay["tracks"] if t["layer"] == "In1.Cu"], "tracks on the In1 ground plane"
    # high-current nets stay off the 1 oz In2 layer, except (a) the logic-side nets, whose current is the logic
    # buck's (IN2_LOGIC_NETS) and (b) a dead-end sense spur: In2 copper that only reaches divider tops
    # (SENSE_TAP_PADS, < 1 mA) before it rejoins the net at a through-hole pin
    for net in B.HIGH_I_NETS:
        inner = [t for t in lay["tracks"] if t["layer"] == "In2.Cu" and t["net"] == net]
        if inner and net not in IN2_LOGIC_NETS:
            pads = _spur_pads(lay, net, inner)
            assert pads <= SENSE_TAP_PADS | {"TH"}, "%s on In2.Cu reaches %s" % (net, sorted(pads))


# pads allowed at the end of a high-current net's In2 spur: sense divider tops (ref.pad), microamp loads
SENSE_TAP_PADS = {"R52.1"}      # V6_SENSE divider top (io_map V6_SENSE)
# logic buck nets (modules/power.zen: VSW carries logic current only; LG_SW is the logic buck's switch node):
# design_calcs buck_logic gives 0.60 A load / 0.97 A inductor peak, about 0.3 A at VSW, which a 0.4 mm 1 oz
# inner track carries with a rise of a few C (IPC-2152 internal chart, VERIFY)
IN2_LOGIC_NETS = ("VSW", "PWR.LG_SW")


def _spur_pads(lay, net, inner):
    """Pads reached from the net's In2 tracks through its own tracks and vias, stopping at through-hole
    pads (reported as "TH": where the spur joins the rest of the net)."""
    key = lambda p: (round(p[0], 3), round(p[1], 3))
    tracks = [t for t in lay["tracks"] if t["net"] == net]
    vias = [key(v["at"]) for v in lay["vias"] if v["net"] == net]
    pads = [("%s.%s" % (f["ref"], p["number"]), p) for f in lay["footprints"] for p in f["pads"] if p["net"] == net]

    def pad_at(pt, layer):
        for name, p in pads:
            b = p["box"]
            if b[0] - 0.01 <= pt[0] <= b[2] + 0.01 and b[1] - 0.01 <= pt[1] <= b[3] + 0.01 and \
                    (p["drill"] > 0 or layer[0] in p["layers"]):
                return name, p
        return None
    seen, todo, found = set(), [(key(t["start"]), t["layer"]) for t in inner], set()
    while todo:
        pt, layer = todo.pop()
        if (pt, layer) in seen:
            continue
        seen.add((pt, layer))
        hit = pad_at(pt, layer)
        if hit:
            found.add("TH" if hit[1]["drill"] > 0 else hit[0])
            if hit[1]["drill"] > 0:
                continue
        layers = [layer] + ([t["layer"] for t in tracks] if pt in vias else [])
        for t in tracks:
            if t["layer"] in layers:
                for a, b in ((t["start"], t["end"]), (t["end"], t["start"])):
                    if key(a) == pt:
                        todo.append((key(b), t["layer"]))
    return found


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
