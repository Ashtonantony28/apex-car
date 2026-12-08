#!/usr/bin/env python3
"""Scripted copper for apex_rc (host Python), before the maze router.

    python3 layout/preroute.py <placed.json> <preroute.json>

Adapted from redline-engine ecad/layout/preroute.py. Four layers: In1 is a solid ground plane,
In2 carries the VBAT and 3V3 planes (placement.INNER_PLANES), so:

  * every SMD pad of a plane net gets a via to its plane (ground pads everywhere, VBAT / 3V3 pads inside
    their In2 region and outside a scripted pour of their own net): a grid of vias in large pads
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
NO_EP_VIAS = ("PWR.U4.X",)  # bottom-side buck under the ESP32 module: no vias up through the module (trim.py)
ARRAY_PAD_GAP = 0.25        # array via edge to any pad (no via in or against an SMD pad)
KELVIN_W = 0.25
HOLE_GAP = 0.3              # drill edge to drill edge (rule hole_to_hole 0.25)
PLANE_VIA_MARGIN = 0.25 + VIA_D / 2   # place.py inner-plane zone clearance + via radius: a plane via clears the In2 split
FINE = 0.35                 # a pad this narrow (0.5 mm pitch QFN / LGA / USB-C) gets an escape stub
ESCAPE = 0.45               # stub reaches this far past the pad tip, clear of the pin field
ESC_W = 0.2                 # signal track width (board.TRACK)
# DRV8701 bottom row (pins 20..24 = GND, SP, GL2, SH2, GH2 at 0.5 mm pitch, U2 rotated so they face down):
# GH2 must reach its gate resistors above the chip and SH2 the MOT_B pour on the right, across GL2's and the
# Kelvin SP track's way down. Both drop through a via just below the row (offsets from the pin centre, mm);
# GL2 and SP then run straight down past them. Hand-placed after the maze router failed on these two pins.
SW_LINK_W = 0.6             # servo buck SW pin width (LMR33630 DDA pin 0.59 mm, footprint pad)
USB_DP_JOIN_DY = 1.445      # via 0.42 mm below the D- pad ends, clear of the receptacle's peg holes
U2_ESC_W = 0.25               # between 0.25 mm pins at 0.5 mm pitch: 0.2 mm space each side, 2 oz rule
U2_ESCAPES = (
    ("24", "BRG.GH2", ((0.0, 0.55), (0.35, 0.9))),                 # via 0.6 mm right of the row end
    ("23", "MOT_B", ((0.0, 0.95), (0.4, 1.35), (0.4, 1.65))),       # via below the GH2 via, clear of GL2
    ("9", "MOT_NFAULT", ((0.0, -1.0),)),                            # top row: via straight above the pin, into the freed column
)
# other hand escapes (footprint, pin, net, offsets from the pin centre): the servo buck's BOOT pin is boxed in
# by the SW-to-L1 link on its right and the VCC / FB escapes on its left, so it drops to a via just below
# (0.22 mm to the L1 pad, 0.28 mm to the SW link, 0.23 mm to C36 and R50 on B.Cu)
HAND_ESCAPES = (
    ("PWR.U3.X", "7", "PWR.SV_BOOT", ((0.265, 0.98),)),
)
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
    drills = []         # (x, y, drill) of every drilled pad: hole-to-hole spacing for new vias
    for f in d["footprints"]:
        for p in f["pads"]:
            if not p["layers"] and not p["drill"]:
                continue    # paste-only aperture
            foreign.append((p["box"], p["net"], p["drill"] > 0 and not p["layers"] or p["npth"]))
            if p["drill"] > 0:
                drills.append((p["at"][0], p["at"][1], p["drill"]))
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
        for hx, hy, dr in drills:
            if math.hypot(x - hx, y - hy) < (VIA_DRILL + dr) / 2 + HOLE_GAP:
                return False
        for box, pnet, hole in foreign:
            dist = box_dist(box, x, y) - VIA_D / 2
            if pnet == net and not hole:
                # no via in or against another pad of its own net (solder wicking), except its own pad
                # (and the other copper entries of the same pad stack, which overlap it)
                if own_box is not None and box_dist(own_box, (box[0] + box[2]) / 2, (box[1] + box[3]) / 2) < 1e-9:
                    continue
                if dist < 0.1:
                    return False
            elif dist < (0.3 if hole else SPACE):
                return False
        for v in vias:
            gap = VIA_PITCH if v["net"] == net else VIA_D + SPACE + 0.05
            if math.hypot(v["at"][0] - x, v["at"][1] - y) < gap:
                return False
        for t in tracks:
            if t["net"] != net and seg_box_dist(t["start"], t["end"], (x, y, x, y)) < VIA_D / 2 + SPACE + t["width"] / 2:
                return False
        return True

    def stub_ok(a, b, own_box, net="GND"):
        for box, pnet, hole in foreign:
            if pnet != net and seg_box_dist(a, b, box) < SPACE + STUB_W / 2:
                return False
        return True

    planes = [(z["net"], zone_path(z)) for z in placement.INNER_PLANES]
    pours = [(z["net"], z["layer"], zone_path(z)) for z in placement.ZONES]

    def plane_pad(p):
        """A pad that takes a via to its inner plane: every ground pad; a VBAT / 3V3 pad inside its In2
        region unless it already sits in a scripted pour of its own net."""
        n = p["net"]
        if n == "GND":
            return True
        if not any(pn == n and path.contains_point(p["at"]) for pn, path in planes):
            return False
        return not any(zn == n and zl in p["layers"] and path.contains_point(p["at"]) for zn, zl, path in pours)

    def in_plane_via(net, x, y):
        """A VBAT / 3V3 via lands inside its In2 plane, clear of the split (plane clearance + via radius)."""
        if net == "GND":
            return True
        r = PLANE_VIA_MARGIN
        return any(pn == net and all(path.contains_point((x + dx, y + dy)) for dx, dy in ((r, 0), (-r, 0), (0, r), (0, -r)))
                   for pn, path in planes)

    count_ep = count_out = 0
    missed = []
    for f in sorted(d["footprints"], key=lambda f: f["ref"]):
        cx, cy = f["at"]
        for p in f["pads"]:
            if p["drill"] > 0 or not p["layers"] or not plane_pad(p):
                continue
            net = p["net"]
            lay = p["layers"][0] + ".Cu"
            b = p["box"]
            w, h = b[2] - b[0], b[3] - b[1]
            if w >= EP_MIN and h >= EP_MIN and f["path"] in NO_EP_VIAS:
                continue
            if w >= EP_MIN and h >= EP_MIN:
                nx, ny = max(1, int((w - 0.6) / EP_PITCH) + 1), max(1, int((h - 0.6) / EP_PITCH) + 1)
                x0, y0 = p["at"][0] - (nx - 1) * EP_PITCH / 2, p["at"][1] - (ny - 1) * EP_PITCH / 2
                placed = 0
                for i in range(nx):
                    for j in range(ny):
                        x, y = round(x0 + i * EP_PITCH, 3), round(y0 + j * EP_PITCH, 3)
                        if box_dist((b[0] + 0.3, b[1] + 0.3, b[2] - 0.3, b[3] - 0.3), x, y) < 1e-9 and via_ok(x, y, b, net) \
                                and in_plane_via(net, x, y):
                            vias.append({"net": net, "at": [x, y], "dia": VIA_D, "drill": VIA_DRILL})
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
                        if via_ok(x, y, b, net) and in_plane_via(net, x, y) and stub_ok(a, (x, y), b, net):
                            vias.append({"net": net, "at": [x, y], "dia": VIA_D, "drill": VIA_DRILL})
                            tracks.append({"net": net, "layer": lay, "start": [round(a[0], 3), round(a[1], 3)],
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
                if any(math.hypot(x - hx, y - hy) < (VIA_DRILL + dr) / 2 + HOLE_GAP for hx, hy, dr in drills):
                    continue
                if any(math.hypot(v["at"][0] - x, v["at"][1] - y) < (VIA_PITCH if v["net"] == z["net"] else VIA_D + SPACE + 0.05)
                       for v in vias):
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
    # hand escapes: DRV8701 pins whose nets leave on the wrong side of the row (U2_ESCAPES)
    for pin, net, pts in U2_ESCAPES:
        pad = [p for p in fp["BRG.U2.X"]["pads"] if p["number"] == pin][0]
        assert pad["net"] == net, (pin, pad["net"])
        x0, y0 = pad["at"]
        path = [(x0, y0)] + [(x0 + dx, y0 + dy) for dx, dy in pts]
        for s_, e_ in zip(path, path[1:]):
            tracks.append({"net": net, "layer": "F.Cu", "start": [round(s_[0], 3), round(s_[1], 3)],
                           "end": [round(e_[0], 3), round(e_[1], 3)], "width": U2_ESC_W})
        vias.append({"net": net, "at": [round(path[-1][0], 3), round(path[-1][1], 3)], "dia": VIA_D, "drill": VIA_DRILL})
    for path_, pin, net, pts in HAND_ESCAPES:
        pad = [p for p in fp[path_]["pads"] if p["number"] == pin][0]
        assert pad["net"] == net, (path_, pin, pad["net"])
        x0, y0 = pad["at"]
        path = [(x0, y0)] + [(x0 + dx, y0 + dy) for dx, dy in pts]
        for s_, e_ in zip(path, path[1:]):
            tracks.append({"net": net, "layer": "F.Cu", "start": [round(s_[0], 3), round(s_[1], 3)],
                           "end": [round(e_[0], 3), round(e_[1], 3)], "width": U2_ESC_W})
        vias.append({"net": net, "at": [round(path[-1][0], 3), round(path[-1][1], 3)], "dia": VIA_D, "drill": VIA_DRILL})
    # servo buck switch node: U3 SW (pin 8) straight onto the L1 pad beside it on F.Cu, so the 3 A switch
    # current never leaves the top layer (the maze router took it through In2 and three vias)
    sw = [p for p in fp["PWR.U3.X"]["pads"] if p["number"] == "8"][0]
    lb = [p for p in fp["PWR.L1.X"]["pads"] if p["net"] == sw["net"]][0]["box"]
    sx, sy = sw["at"]
    edge = sw["box"][3] if lb[1] > sy else sw["box"][1]
    tgt = (min(max(sx, lb[0] + SW_LINK_W), lb[2] - SW_LINK_W / 2), lb[1] + SW_LINK_W if lb[1] > sy else lb[3] - SW_LINK_W)
    for s_, e_ in (((sx, sy), (sx, edge)), ((sx, edge), tgt)):
        tracks.append({"net": sw["net"], "layer": "F.Cu", "start": [round(s_[0], 3), round(s_[1], 3)],
                       "end": [round(e_[0], 3), round(e_[1], 3)], "width": SW_LINK_W})
    # USB-C: the two D+ pins (A6, B6) straddle a D- pin; join them behind the row, under the receptacle body:
    # a via below each pin and an In2.Cu link (USB_DP_JOIN_DY below the pin centres)
    j = {p["number"]: p for p in fp["MCU.J11.X"]["pads"]}
    ends = []
    for pin in ("A6", "B6"):
        x0, y0 = j[pin]["at"]
        e = [round(x0, 3), round(y0 + USB_DP_JOIN_DY, 3)]
        tracks.append({"net": "MCU.USB_DP", "layer": "F.Cu", "start": [round(x0, 3), round(y0, 3)], "end": e, "width": ESC_W})
        vias.append({"net": "MCU.USB_DP", "at": e, "dia": VIA_D, "drill": VIA_DRILL})
        ends.append(e)
    tracks.append({"net": "MCU.USB_DP", "layer": "In2.Cu", "start": ends[0], "end": ends[1], "width": ESC_W})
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
    print("preroute: %d plane vias in exposed pads, %d beside pads; %d plane-net pads left to the router%s" % (
        count_ep, count_out, len(missed), (": " + " ".join(missed)) if missed else ""))


if __name__ == "__main__":
    main(sys.argv[1], sys.argv[2])
