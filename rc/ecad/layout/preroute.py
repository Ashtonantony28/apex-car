#!/usr/bin/env python3
"""Scripted copper for apex_rc (host Python), before the maze router.

    python3 layout/preroute.py <placed.json> <preroute.json>

Adapted from redline-engine ecad/layout/preroute.py. B.Cu is a ground pour wherever the bottom
islands of placement.ZONES are not, so:

  * every SMD ground pad gets a via to the bottom ground: a grid of vias in large ground pads
    (exposed pads), else one via just outside the pad on a short stub, away from its footprint's
    centre; never inside a bottom island of another net;
  * every scripted pour with a via_pitch gets a via array: a B.Cu island is stitched to the F.Cu pour of
    the same net (thermal vias under the FET pairs, rc/ecad/thermal.py scenario S3), the SHUNT_GND
    island to the bottom ground (the 30 A return);
  * the DRV8701 SP pin gets a Kelvin track straight to the shunt's MOT_SP pad;
  * every connected pad of the 0.5 mm pitch USB-C and IMU footprints (ESCAPE_FP, pad narrower than FINE) gets a straight escape stub
    along its long axis, away from its footprint's centre, so that the router starts on the grid
    outside the pin field (the pads themselves are off the 0.1 mm grid).

Output: tracks and vias (mm, board-centre coordinates) for route.py apply. Deterministic.
"""
import json
import math
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from board import CLR, HOLE_KEEPOUT_R, corner_holes, inside_outline  # noqa: E402
import placement  # noqa: E402
from matplotlib.path import Path  # noqa: E402

VIA_D, VIA_DRILL = 0.6, 0.3
VIA_PITCH = 0.75            # via centre to via centre (holes 0.45 mm apart, rule 0.25)
EP_MIN = 1.2                # a ground pad this wide both ways takes vias in the pad
EP_PITCH = 1.2
SPACE = CLR + 0.05          # via / stub to foreign copper, with margin for the router's grid
EDGE = 0.5
STUB_W = 0.3
DOUBLE = ()
ARRAY_PAD_GAP = 0.25        # array via edge to any pad (no via in or against an SMD pad)
KELVIN_W = 0.25
FINE = 0.35                 # a pad this narrow (0.5 mm pitch QFN / LGA / USB-C) gets an escape stub
ESCAPE = 0.45               # stub reaches this far past the pad tip, clear of the pin field
ESC_W = 0.2                 # signal track width (board.TRACK)
ESCAPE_FP = ("USB_C_Receptacle", "LGA-14")   # parts whose pads sit off the router grid; QFNs escape by themselves


def zone_path(z):
    return Path(z["outline"])


def b_islands():
    return [(z["net"], zone_path(z)) for z in placement.ZONES if z["layer"] == "B"]


def box_dist(b, x, y):
    dx = max(b[0] - x, 0, x - b[2])
    dy = max(b[1] - y, 0, y - b[3])
    return math.hypot(dx, dy)


def seg_box_dist(a, b, box, steps=12):
    return min(box_dist(box, a[0] + (b[0] - a[0]) * t / steps, a[1] + (b[1] - a[1]) * t / steps) for t in range(steps + 1))


def main(src, dst):
    d = json.load(open(src))
    foreign = []        # (box, net, is_hole) of all SMD/TH pads
    for f in d["footprints"]:
        for p in f["pads"]:
            if not p["layers"] and not p["drill"]:
                continue    # paste-only aperture
            foreign.append((p["box"], p["net"], p["drill"] > 0 and not p["layers"] or p["npth"]))
    vias, tracks = [], []

    islands = b_islands()

    def via_ok(x, y, own_box=None, net="GND"):
        if not inside_outline(x, y, EDGE + VIA_D / 2):
            return False
        for inet, path in islands:
            if inet != net and path.contains_point((x, y), radius=VIA_D + 0.6):
                return False
        for hx, hy in corner_holes():
            if math.hypot(x - hx, y - hy) < HOLE_KEEPOUT_R + VIA_D / 2 + 0.1:
                return False
        for box, net, hole in foreign:
            dist = box_dist(box, x, y) - VIA_D / 2
            if net == "GND" and not hole:
                # no via in or against another ground pad (solder wicking), except its own pad
                if box is not own_box and dist < 0.1:
                    return False
            elif dist < (0.3 if hole else SPACE):
                return False
        for v in vias:
            if math.hypot(v["at"][0] - x, v["at"][1] - y) < VIA_PITCH:
                return False
        return True

    def stub_ok(a, b, own_box):
        for box, net, hole in foreign:
            if net != "GND" and seg_box_dist(a, b, box) < SPACE + STUB_W / 2:
                return False
        return True

    count_ep = count_out = 0
    missed = []
    for f in sorted(d["footprints"], key=lambda f: f["ref"]):
        cx, cy = f["at"]
        for p in f["pads"]:
            if p["net"] != "GND" or p["drill"] > 0 or "F" not in p["layers"]:
                continue
            b = p["box"]
            w, h = b[2] - b[0], b[3] - b[1]
            if w >= EP_MIN and h >= EP_MIN:
                nx, ny = max(1, int((w - 0.6) / EP_PITCH) + 1), max(1, int((h - 0.6) / EP_PITCH) + 1)
                x0, y0 = p["at"][0] - (nx - 1) * EP_PITCH / 2, p["at"][1] - (ny - 1) * EP_PITCH / 2
                placed = 0
                for i in range(nx):
                    for j in range(ny):
                        x, y = round(x0 + i * EP_PITCH, 3), round(y0 + j * EP_PITCH, 3)
                        if box_dist((b[0] + 0.3, b[1] + 0.3, b[2] - 0.3, b[3] - 0.3), x, y) < 1e-9 and via_ok(x, y, b):
                            vias.append({"net": "GND", "at": [x, y], "dia": VIA_D, "drill": VIA_DRILL})
                            placed += 1
                if placed:
                    count_ep += placed
                    continue
            want = 2 if f["path"] in DOUBLE else 1
            px, py = p["at"]
            # directions, best first: away from the footprint centre, then the others
            dirs = [(1, 0), (-1, 0), (0, 1), (0, -1)]
            dirs.sort(key=lambda u: -((px - cx) * u[0] + (py - cy) * u[1]) if (abs(px - cx) + abs(py - cy)) > 0.3 else 0)
            got = 0
            for ux, uy in dirs:
                half = (w if ux else h) / 2
                for extra in (0.0, 0.2, 0.4, 0.7, 1.0, 1.5):
                    for side in (0.0, 0.5, -0.5):
                        dist = half + 0.15 + VIA_D / 2 + extra
                        x = round(px + ux * dist + (side * (w / 2) if uy else 0), 2)
                        y = round(py + uy * dist + (side * (h / 2) if ux else 0), 2)
                        a = (px + (side * (w / 2) if uy else 0), py + (side * (h / 2) if ux else 0))
                        if via_ok(x, y, b) and stub_ok(a, (x, y), b):
                            vias.append({"net": "GND", "at": [x, y], "dia": VIA_D, "drill": VIA_DRILL})
                            tracks.append({"net": "GND", "layer": "F.Cu", "start": [round(a[0], 3), round(a[1], 3)],
                                           "end": [x, y], "width": STUB_W})
                            got += 1
                            break
                    if got and (got >= want or True):
                        break
                if got >= want:
                    break
            count_out += got
            if not got:
                missed.append("%s.%s" % (f["ref"], p["number"]))
    # via arrays of the scripted pours
    count_arr = 0
    pads_all = [(b, hole) for b, n, hole in foreign]
    tops = {z["net"]: zone_path(z) for z in placement.ZONES if z["layer"] == "F"}
    for z in placement.ZONES:
        if not z.get("via_pitch"):
            continue
        pitch = z["via_pitch"]
        path = zone_path(z)
        other = tops.get(z["net"]) if z["layer"] == "B" else None
        xs = [q[0] for q in z["outline"]]
        ys = [q[1] for q in z["outline"]]
        nx_, ny_ = int((max(xs) - min(xs)) / pitch), int((max(ys) - min(ys)) / pitch)
        x0 = (min(xs) + max(xs)) / 2 - nx_ * pitch / 2
        y0 = (min(ys) + max(ys)) / 2 - ny_ * pitch / 2
        for i in range(nx_ + 1):
            for j in range(ny_ + 1):
                x, y = round(x0 + i * pitch, 3), round(y0 + j * pitch, 3)
                if not path.contains_point((x, y), radius=-(VIA_D + 0.6)):
                    continue
                if other is not None and not other.contains_point((x, y), radius=-(VIA_D + 0.6)):
                    continue
                if any(box_dist(b, x, y) < VIA_D / 2 + (0.3 if hole else ARRAY_PAD_GAP) for b, hole in pads_all):
                    continue
                if any(math.hypot(v["at"][0] - x, v["at"][1] - y) < VIA_PITCH for v in vias):
                    continue
                if not inside_outline(x, y, EDGE + VIA_D / 2):
                    continue
                vias.append({"net": z["net"], "at": [x, y], "dia": VIA_D, "drill": VIA_DRILL})
                count_arr += 1
    # Kelvin: DRV8701 SP (pin 21) straight to the shunt's MOT_SP pad
    fp = {f["path"]: f for f in d["footprints"]}
    sp_pin = [p for p in fp["BRG.U2.X"]["pads"] if p["number"] == "21"][0]
    sh_pad = [p for p in fp["BRG.R_SHUNT.R"]["pads"] if p["net"] == "BRG.MOT_SP"][0]
    a, b = sp_pin["at"], sh_pad["at"]
    mid = [round(a[0], 3), round(b[1] - (sh_pad["box"][3] - sh_pad["box"][1]) / 2 - 0.6, 3)]
    for s_, e_ in ((a, [a[0], mid[1] - abs(b[0] - a[0])]), ([a[0], mid[1] - abs(b[0] - a[0])], [b[0], mid[1]]), ([b[0], mid[1]], b)):
        tracks.append({"net": "BRG.MOT_SP", "layer": "F.Cu", "start": [round(s_[0], 3), round(s_[1], 3)],
                       "end": [round(e_[0], 3), round(e_[1], 3)], "width": KELVIN_W})
    # escape stubs for fine-pitch pads
    count_pads = {}
    for f in d["footprints"]:
        for p in f["pads"]:
            count_pads[p["net"]] = count_pads.get(p["net"], 0) + 1
    stubs = []
    count_esc = 0
    for f in sorted(d["footprints"], key=lambda f: f["ref"]):
        cx, cy = f["at"]
        for p in f["pads"]:
            b = p["box"]
            w, h = b[2] - b[0], b[3] - b[1]
            n = p["net"]
            if not f["footprint"].startswith(ESCAPE_FP) and not any(k in f["footprint"] for k in ESCAPE_FP):
                continue
            if p["drill"] or not p["layers"] or min(w, h) > FINE or n in ("", "GND") or count_pads.get(n, 0) < 2:
                continue
            px, py = p["at"]
            if w > h:
                u = (1 if px >= cx else -1, 0)
                end = (px + u[0] * (w / 2 + ESCAPE), py)
            else:
                u = (0, 1 if py >= cy else -1)
                end = (px, py + u[1] * (h / 2 + ESCAPE))
            end = (round(end[0], 3), round(end[1], 3))
            ok = all(seg_box_dist((px, py), end, bx) >= CLR + ESC_W / 2 + 0.03 for bx, net, _ in foreign if net != n)
            ok = ok and all(math.hypot(v["at"][0] - end[0], v["at"][1] - end[1]) >= VIA_D / 2 + CLR + ESC_W / 2 + 0.03
                            for v in vias if v["net"] != n)
            ok = ok and all(math.hypot(e[0] - end[0], e[1] - end[1]) >= CLR + ESC_W + 0.03 for e, nn_ in stubs if nn_ != n)
            if not ok:
                continue
            stubs.append((end, n))
            tracks.append({"net": n, "layer": p["layers"][0] + ".Cu", "start": [round(px, 3), round(py, 3)], "end": list(end), "width": ESC_W})
            count_esc += 1
    print("preroute: %d array vias in the scripted pours, Kelvin SP track, %d escape stubs" % (count_arr, count_esc))
    json.dump({"tracks": tracks, "vias": vias}, open(dst, "w"), indent=0)
    print("preroute: %d ground vias in exposed pads, %d beside pads; %d ground pads left to the router%s" % (
        count_ep, count_out, len(missed), (": " + " ".join(missed)) if missed else ""))


if __name__ == "__main__":
    main(sys.argv[1], sys.argv[2])
