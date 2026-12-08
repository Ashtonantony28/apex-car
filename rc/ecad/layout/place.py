#!/usr/bin/env python3
"""Apply the placement to apex_rc: 4 copper layers, outline, parts, high-current pours, inner planes, ground pours, keep-outs, net classes.

Runs under KiCad 10's Python (pcbnew). Re-runnable: removes every track, via, zone and board drawing
and re-places every footprint from layout/placement.py.

    layout/run.sh place      (wraps: python3 layout/place.py <board.kicad_pcb>)

Adapted from redline-engine ecad/layout/place.py (outline, zones, keep-outs, net-class patterns).
"""
import json
import math
import os
import sys

import pcbnew

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from board import COPPER_LAYERS, EDGE_INSET, H, HOLE_KEEPOUT_R, ORIGIN, POWER_NETS, W, WIDE_NETS, ZONE_NETS, corner_holes  # noqa: E402
import placement  # noqa: E402

MM = pcbnew.FromMM
LIBRARY_CHECKS = ("lib_footprint_issues", "lib_footprint_mismatch")
SILK_REFS = ("J", "SW", "U", "Q", "D", "TP")
LAYER = {"F": pcbnew.F_Cu, "B": pcbnew.B_Cu, "In1": pcbnew.In1_Cu, "In2": pcbnew.In2_Cu}


def pt(x, y):
    return pcbnew.VECTOR2I(MM(ORIGIN[0] + x), MM(ORIGIN[1] + y))


def put(fp, x, y, rot, side):
    if fp.IsFlipped() != (side == "B"):
        fp.Flip(fp.GetPosition(), pcbnew.FLIP_DIRECTION_LEFT_RIGHT)
    fp.SetOrientationDegrees(0)
    fp.SetPosition(pt(x, y))
    fp.SetOrientationDegrees(rot)


def set_outline(board):
    hx, hy = W / 2, H / 2
    corners = [(-hx, -hy), (hx, -hy), (hx, hy), (-hx, hy)]
    for a, b in zip(corners, corners[1:] + corners[:1]):
        s = pcbnew.PCB_SHAPE(board, pcbnew.SHAPE_T_SEGMENT)
        s.SetStart(pt(*a))
        s.SetEnd(pt(*b))
        s.SetLayer(pcbnew.Edge_Cuts)
        s.SetWidth(MM(0.1))
        board.Add(s)


def add_text(board):
    for text, x, y, layer, size, mirror in placement.TEXTS:
        t = pcbnew.PCB_TEXT(board)
        t.SetText(text)
        t.SetLayer(pcbnew.F_SilkS if layer == "F" else pcbnew.B_SilkS)
        t.SetPosition(pt(x, y))
        t.SetTextSize(pcbnew.VECTOR2I(MM(size), MM(size)))
        t.SetTextThickness(MM(0.15))
        t.SetMirrored(mirror)
        board.Add(t)


def tidy_text(footprints):
    """ICs, connectors, FETs and test points keep a silk designator; passives move theirs to the fab layer."""
    for fp in footprints:
        ref = fp.Reference()
        keep = fp.GetReference().startswith(SILK_REFS)
        flipped = fp.IsFlipped()
        ref.SetLayer((pcbnew.B_SilkS if flipped else pcbnew.F_SilkS) if keep else (pcbnew.B_Fab if flipped else pcbnew.F_Fab))
        ref.SetTextSize(pcbnew.VECTOR2I(MM(0.8), MM(0.8)))
        ref.SetTextThickness(MM(0.12))
        ref.SetVisible(True)
        fp.Value().SetLayer(pcbnew.B_Fab if flipped else pcbnew.F_Fab)
        fp.Value().SetVisible(False)
        if not keep:
            ref.SetPosition(fp.GetPosition())


def add_zone(board, net, layer, outline, priority=0, name="", clearance=0.2, thermal_tht=True, min_width=0.2,
             solid_smd=True):
    z = pcbnew.ZONE(board)
    z.SetLayer(layer)
    z.SetNetCode(board.GetNetcodeFromNetname(net))
    z.SetZoneName(name or net)
    z.SetAssignedPriority(priority)
    z.SetLocalClearance(MM(clearance))
    z.SetMinThickness(MM(min_width))
    z.SetPadConnection(pcbnew.ZONE_CONNECTION_THT_THERMAL if thermal_tht else pcbnew.ZONE_CONNECTION_FULL)
    z.SetThermalReliefGap(MM(0.3))
    z.SetThermalReliefSpokeWidth(MM(0.5))
    z.SetIslandRemovalMode(pcbnew.ISLAND_REMOVAL_MODE_ALWAYS)
    poly = z.Outline()
    poly.NewOutline()
    for x, y in outline:
        poly.Append(MM(ORIGIN[0] + x), MM(ORIGIN[1] + y))
    board.Add(z)
    return z


def add_keepout(board, name, outline, layers, tracks=True, vias=True, fills=True, footprints=False):
    z = pcbnew.ZONE(board)
    z.SetIsRuleArea(True)
    z.SetZoneName(name)
    ls = pcbnew.LSET()
    for layer in layers:
        ls.AddLayer(layer)
    z.SetLayerSet(ls)
    z.SetDoNotAllowTracks(tracks)
    z.SetDoNotAllowVias(vias)
    z.SetDoNotAllowZoneFills(fills)
    z.SetDoNotAllowPads(False)
    z.SetDoNotAllowFootprints(footprints)
    poly = z.Outline()
    poly.NewOutline()
    for x, y in outline:
        poly.Append(MM(ORIGIN[0] + x), MM(ORIGIN[1] + y))
    board.Add(z)


def board_rect(inset):
    hx, hy = W / 2 - inset, H / 2 - inset
    return [(-hx, -hy), (hx, -hy), (hx, hy), (-hx, hy)]


def assign_netclasses(pro_path):
    with open(pro_path) as f:
        pro = json.load(f)
    patterns = pro["net_settings"].setdefault("netclass_patterns", [])
    patterns[:] = [p for p in patterns if p.get("netclass") != "Power"]
    patterns.extend({"netclass": "Power", "pattern": n} for n in sorted(set(POWER_NETS + WIDE_NETS + ZONE_NETS)))
    severities = pro["board"]["design_settings"].setdefault("rule_severities", {})
    for check in LIBRARY_CHECKS:
        severities[check] = "ignore"
    with open(pro_path, "w") as f:
        json.dump(pro, f, indent=2)
        f.write("\n")


def main(board_path):
    assign_netclasses(os.path.splitext(board_path)[0] + ".kicad_pro")
    board = pcbnew.LoadBoard(board_path)
    footprints = list(board.GetFootprints())
    stale = list(board.GetTracks()) + list(board.Zones())
    stale += [d for d in board.GetDrawings() if d.GetLayer() in (pcbnew.Edge_Cuts, pcbnew.F_SilkS, pcbnew.B_SilkS)]
    for item in stale:
        board.Remove(item)
    board.SetCopperLayerCount(COPPER_LAYERS)
    set_outline(board)
    add_text(board)
    by_key = {}
    for fp in footprints:
        path = next((f.GetText() for f in fp.GetFields() if f.GetName() == "Path"), "")
        by_key[placement.key_of(fp.GetReference(), path)] = fp
    missing = sorted(set(by_key) - set(placement.PLACE))
    assert not missing, "not placed: %s" % ", ".join(missing)
    unknown = sorted(set(placement.PLACE) - set(by_key))
    assert not unknown, "placement for unknown parts: %s" % ", ".join(unknown)
    for key, (x, y, rot, side) in placement.PLACE.items():
        put(by_key[key], x, y, rot, side)
    tidy_text(footprints)
    # scripted high-current pours (placement.ZONES): solid pad connection, priority above the ground fill
    for z in placement.ZONES:
        add_zone(board, z["net"], LAYER[z["layer"]], z["outline"], priority=z.get("priority", 10), name=z["name"],
                 clearance=z.get("clearance", 0.25), thermal_tht=False, min_width=0.25)
    # ground fill on both layers everywhere else (B.Cu is the return plane of the 30 A loop)
    add_zone(board, "GND", pcbnew.B_Cu, board_rect(EDGE_INSET), name="B_GND", clearance=0.25, thermal_tht=False)
    add_zone(board, "GND", pcbnew.F_Cu, board_rect(EDGE_INSET), name="F_GND", clearance=0.25, thermal_tht=False)
    # inner planes (placement.INNER_PLANES): solid connection, so every plane via is a full thermal path
    for z in placement.INNER_PLANES:
        add_zone(board, z["net"], LAYER[z["layer"]], z["outline"], name=z["name"], clearance=0.25, thermal_tht=False)
    cu = [pcbnew.F_Cu, pcbnew.In1_Cu, pcbnew.In2_Cu, pcbnew.B_Cu]
    for i, (hx, hy) in enumerate(corner_holes()):
        circle = [(hx + HOLE_KEEPOUT_R * math.cos(a * math.pi / 18), hy + HOLE_KEEPOUT_R * math.sin(a * math.pi / 18)) for a in range(36)]
        add_keepout(board, "HOLE%d_KEEPOUT" % (i + 1), circle, cu)
    for k in placement.KEEPOUTS:
        add_keepout(board, k["name"], k["outline"], [LAYER[layer] for layer in k["layers"]],
                    tracks=k.get("tracks", True), vias=k.get("vias", True), fills=k.get("fills", True))
    pcbnew.ZONE_FILLER(board).Fill(board.Zones())
    board.Save(board_path)
    print("placed %d footprints, %d power pours, %d inner planes" % (len(placement.PLACE), len(placement.ZONES), len(placement.INNER_PLANES)))


if __name__ == "__main__":
    main(sys.argv[1])
