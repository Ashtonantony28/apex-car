#!/usr/bin/env python3
"""Remove dangling track segments from the board file (host Python, text edit of the S-expression).

    python3 layout/prune.py <board.kicad_pcb> <dump.json>      (layout/run.sh finish runs it)

A segment end that touches no pad, via or other segment of its net on its layer, and lies outside every
pour of its net on that layer, is dangling (an escape or ground stub the router did not use, or the
tail of a rip-up); KiCad reports it as track_dangling. Repeats until none is left. Done on the text:
pcbnew's vector wrappers misbehave in a script that also edits the board (KiCad 10 bindings).
"""
import json
import math
import os
import re
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from board import ORIGIN  # noqa: E402
import placement  # noqa: E402
from matplotlib.path import Path  # noqa: E402

TOL = 0.002          # mm, coordinate match between the dump and the file


def seg_dist(p, a, b):
    vx, vy = b[0] - a[0], b[1] - a[1]
    L2 = vx * vx + vy * vy
    t = 0.0 if L2 == 0 else max(0.0, min(1.0, ((p[0] - a[0]) * vx + (p[1] - a[1]) * vy) / L2))
    return math.hypot(p[0] - a[0] - t * vx, p[1] - a[1] - t * vy)


def in_box(p, b, grow=0.0):
    return b[0] - grow <= p[0] <= b[2] + grow and b[1] - grow <= p[1] <= b[3] + grow


def dangling(d):
    pads = [(p["net"], p["box"], set(p["layers"]) | ({"F", "B", "I"} if p["drill"] > 0 else set()))
            for f in d["footprints"] for p in f["pads"]]
    pours = [(z["net"], z["layer"], Path(z["outline"])) for z in placement.ZONES] + \
            [(z["net"], {"In1": "I1", "In2": "I"}[z["layer"]], Path(z["outline"])) for z in placement.INNER_PLANES]
    tracks = list(d["tracks"])
    gone = []
    while True:
        bad = []
        for t in tracks:
            L = {"F.Cu": "F", "B.Cu": "B", "In2.Cu": "I"}[t["layer"]]
            for end in (t["start"], t["end"]):
                hit = any(n == t["net"] and L in ls and in_box(end, b, 0.01) for n, b, ls in pads)
                hit = hit or any(v["net"] == t["net"] and math.hypot(v["at"][0] - end[0], v["at"][1] - end[1]) <= v["dia"] / 2 + 0.01
                                 for v in d["vias"])
                hit = hit or any(o is not t and o["net"] == t["net"] and o["layer"] == t["layer"] and
                                 seg_dist(end, o["start"], o["end"]) <= o["width"] / 2 for o in tracks)
                hit = hit or any(n == t["net"] and zl == L and path.contains_point(end) for n, zl, path in pours)
                if not hit:
                    bad.append(t)
                    break
        if not bad:
            return gone
        gone += bad
        tracks = [t for t in tracks if not any(t is b for b in bad)]


def remove(text, segs):
    out, n = text, 0
    for t in segs:
        sx, sy = t["start"][0] + ORIGIN[0], t["start"][1] + ORIGIN[1]
        ex, ey = t["end"][0] + ORIGIN[0], t["end"][1] + ORIGIN[1]
        for m in re.finditer(r"\n\t\(segment\n\t\t\(start ([-\d.]+) ([-\d.]+)\)\n\t\t\(end ([-\d.]+) ([-\d.]+)\)\n(?:\t\t[^\n]*\n)*?\t\)", out):
            a = [float(v) for v in m.groups()]
            if (abs(a[0] - sx) < TOL and abs(a[1] - sy) < TOL and abs(a[2] - ex) < TOL and abs(a[3] - ey) < TOL) and \
                    ('(net "%s")' % t["net"]) in m.group(0) and ('(layer "%s")' % t["layer"]) in m.group(0):
                out = out[:m.start()] + out[m.end():]
                n += 1
                break
    return out, n


def main(board_path, dump_path):
    d = json.load(open(dump_path))
    segs = dangling(d)
    text = open(board_path, encoding="utf-8").read()
    text, n = remove(text, segs)
    open(board_path, "w", encoding="utf-8").write(text)
    print("prune: %d dangling segments found, %d removed%s" % (len(segs), n, (": " + ", ".join(sorted({t["net"] for t in segs}))) if segs else ""))


if __name__ == "__main__":
    main(sys.argv[1], sys.argv[2])
