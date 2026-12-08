"""Routing steps for apex_rc that need KiCad's Python (run through layout/run.sh).

  route.py apply  <board> <tracks.json> locked|unlocked   add tracks and vias (preroute / autoroute)
  route.py finish <board>                                 dangling vias out, silk, refill, save

Coordinates in the JSON are mm from the board centre (layout/board.py).
Adapted from redline-engine ecad/layout/route.py (itself from drone-design): four copper layers, tracks on F, In2, B; the
ground and high-current pours already come from place.py, so finish only prunes, tidies silk and refills.
"""
import json
import math
import os
import sys

import pcbnew

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from board import ORIGIN, PLANE_NETS  # noqa: E402
from place import pt  # noqa: E402

MM = pcbnew.FromMM
LAYER = {"F": pcbnew.F_Cu, "B": pcbnew.B_Cu, "I": pcbnew.In2_Cu, "F.Cu": pcbnew.F_Cu, "B.Cu": pcbnew.B_Cu,
         "In2.Cu": pcbnew.In2_Cu}


def add_track(board, t, locked):
    tr = pcbnew.PCB_TRACK(board)
    tr.SetStart(pt(*t["start"]))
    tr.SetEnd(pt(*t["end"]))
    tr.SetWidth(MM(t["width"]))
    tr.SetLayer(LAYER[t["layer"]])
    tr.SetNetCode(board.GetNetcodeFromNetname(t["net"]))
    tr.SetLocked(locked)
    board.Add(tr)


def add_via(board, v, locked):
    via = pcbnew.PCB_VIA(board)
    via.SetPosition(pt(*v["at"]))
    via.SetViaType(pcbnew.VIATYPE_THROUGH)
    via.SetLayerPair(pcbnew.F_Cu, pcbnew.B_Cu)
    via.SetWidth(pcbnew.F_Cu, MM(v["dia"]))
    via.SetDrill(MM(v["drill"]))
    via.SetNetCode(board.GetNetcodeFromNetname(v["net"]))
    via.SetLocked(locked)
    board.Add(via)


def apply(board_path, json_path, locked="locked"):
    locked = locked == "locked"
    board = pcbnew.LoadBoard(board_path)
    if locked:
        assert not list(board.GetTracks()), "board already has tracks: run place first"
    data = json.load(open(json_path))
    for t in data["tracks"]:
        if t["start"] != t["end"]:
            add_track(board, t, locked)
    for v in data["vias"]:
        add_via(board, v, locked)
    pcbnew.ZONE_FILLER(board).Fill(board.Zones())
    board.Save(board_path)
    print("applied %d tracks, %d vias" % (len(data["tracks"]), len(data["vias"])))


def prune_vias(board, tracks, footprints):
    """Vias that ended up with copper on one layer only (not counting the ground plane): a drill hit."""
    segs = {}
    for t in tracks:
        if t.Type() != pcbnew.PCB_VIA_T:
            a, b = t.GetStart(), t.GetEnd()
            segs.setdefault(t.GetNetCode(), []).append((a.x, a.y, b.x, b.y, t.GetLayer()))
    pads = {}
    for fp in footprints:
        for p in fp.Pads():
            pads.setdefault(p.GetNetCode(), []).append(p)

    def touches(c, r, seg):
        ax, ay, bx, by, _ = seg
        vx, vy = bx - ax, by - ay
        L2 = vx * vx + vy * vy
        t = 0.0 if L2 == 0 else max(0.0, min(1.0, ((c.x - ax) * vx + (c.y - ay) * vy) / L2))
        return (ax + t * vx - c.x) ** 2 + (ay + t * vy - c.y) ** 2 <= r * r

    gone = []
    for v in tracks:
        if v.Type() != pcbnew.PCB_VIA_T or v.GetNetname() in PLANE_NETS or v.IsLocked():   # locked = scripted (pour arrays)
            continue
        c, r = v.GetPosition(), v.GetWidth(pcbnew.F_Cu) / 2
        layers = {seg[4] for seg in segs.get(v.GetNetCode(), []) if touches(c, r, seg)}
        for p in pads.get(v.GetNetCode(), []):
            if p.GetBoundingBox().Contains(c):
                layers.update(l for l in (pcbnew.F_Cu, pcbnew.B_Cu) if p.IsOnLayer(l))
        if len(layers) < 2:
            gone.append(v)
    names = ["%s @(%.2f, %.2f)" % (v.GetNetname(), pcbnew.ToMM(v.GetPosition().x) - ORIGIN[0], pcbnew.ToMM(v.GetPosition().y) - ORIGIN[1]) for v in gone]
    return gone, names


def finish(board_path):
    import silk
    board = pcbnew.LoadBoard(board_path)
    tracks, footprints = list(board.GetTracks()), list(board.GetFootprints())
    gone, pruned = prune_vias(board, tracks, footprints)
    silk.tidy(board)
    for v in gone:
        board.Remove(v)
    pcbnew.ZONE_FILLER(board).Fill(board.Zones())
    board.Save(board_path)
    print("finished: %d dangling vias removed%s" % (len(pruned), (": " + ", ".join(pruned)) if pruned else ""))


if __name__ == "__main__":
    cmd, args = sys.argv[1], sys.argv[2:]
    {"apply": apply, "finish": finish}.get(cmd, lambda *a: sys.exit(__doc__))(*args)
