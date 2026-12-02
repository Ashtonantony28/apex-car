#!/usr/bin/env python3
"""Fast placement review without KiCad (host Python + Pillow).

    python3 layout/preview.py [layout/build/raw.json] [out_prefix]

Takes a footprint dump: unplaced (every footprint at rot 0 on F) or placed (undone back to the local frame first),
applies layout/placement.py PLACE with KiCad's transform (flip = mirror x, then rotate counter-clockwise
on screen), and reports:
  - courtyard overlaps on each side (a through-hole pad also blocks the far side)
  - courtyards outside the board (U1's antenna keep-out is allowed past the left edge)
  - pads inside the mounting-hole copper keep-outs
Draws <out_prefix>_F.png and _B.png with the zones of placement.ZONES.
"""
import json
import math
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from board import EDGE_INSET, H, HOLE_KEEPOUT_R, W, corner_holes  # noqa: E402
import placement  # noqa: E402

OVERHANG_OK = ("MCU.U1.X", "MCU.J11.X")   # module antenna end; USB-C shell front at the edge
# The module courtyard is the body plus the antenna keep-out (a T shape); its bounding box would cover half
# the board. Use the body part for overlaps (local coordinates of the footprint); the keep-out is off-board.
COURTYARD_LOCAL = {"ESP32-S3-WROOM-1": (-9.75, -6.75, 9.75, 13.45)}


def xf(dx, dy, rot, side):
    if side == "B":
        dx = -dx
    a = math.radians(rot)
    c, s = round(math.cos(a), 9), round(math.sin(a), 9)
    return dx * c + dy * s, -dx * s + dy * c


def unxf(u, v, rot, side):
    """Inverse of xf: board offset -> footprint-local offset."""
    a = math.radians(rot)
    c, s = round(math.cos(a), 9), round(math.sin(a), 9)
    dx, dy = u * c - v * s, u * s + v * c
    return (-dx if side == "B" else dx), dy


def local(box, f, rot, side):
    """A box of an already placed dump back in the footprint's local frame (offset by f["at"])."""
    fx, fy = f["at"]
    pts = [unxf(box[0] - fx, box[1] - fy, rot, side), unxf(box[2] - fx, box[3] - fy, rot, side)]
    xs, ys = [p[0] + fx for p in pts], [p[1] + fy for p in pts]
    return [min(xs), min(ys), max(xs), max(ys)]


def rect(box, fx, fy, rot, side, ox, oy):
    pts = [xf(box[0] - fx, box[1] - fy, rot, side), xf(box[2] - fx, box[3] - fy, rot, side)]
    xs, ys = [p[0] + ox for p in pts], [p[1] + oy for p in pts]
    return [min(xs), min(ys), max(xs), max(ys)]


def placed(raw):
    out = []
    for f in raw["footprints"]:
        key = placement.key_of(f["ref"], f["path"] if f["path"] != f["ref"] else "")
        if key not in placement.PLACE:
            print("NOT PLACED", key)
            continue
        x, y, rot, side = placement.PLACE[key]
        fx, fy = f["at"]
        if f.get("side") == "B" or abs(f.get("rot", 0.0)) > 1e-6:
            # a dump of the placed board: undo the placement it was made with (dump rot = PLACE rot, both sides)
            prot = f["rot"]
            f = dict(f, courtyard=local(f["courtyard"], f, prot, f["side"]) if f["courtyard"] else None,
                     pads=[dict(p, box=local(p["box"], f, prot, f["side"]), layers=p["layers"] if f["side"] == "F" else
                                [{"F": "B", "B": "F"}[q] for q in p["layers"]]) for p in f["pads"]])
        g = {"key": key, "ref": f["ref"], "side": side, "at": (x, y),
             "court": rect(f["courtyard"], fx, fy, rot, side, x, y) if f["courtyard"] else None, "pads": []}
        if f["footprint"] in COURTYARD_LOCAL:
            c = COURTYARD_LOCAL[f["footprint"]]
            g["court"] = rect((c[0] + fx, c[1] + fy, c[2] + fx, c[3] + fy), fx, fy, rot, side, x, y)
        for p in f["pads"]:
            r = rect(p["box"], fx, fy, rot, side, x, y)
            layers = p["layers"] if side == "F" else [{"F": "B", "B": "F"}[q] for q in p["layers"]]
            g["pads"].append({"net": p["net"], "box": r, "layers": layers, "th": p["drill"] > 0})
        out.append(g)
    return out


def overlap(a, b, gap=0.0):
    return a[0] < b[2] - gap and b[0] < a[2] - gap and a[1] < b[3] - gap and b[1] < a[3] - gap


def check(fps):
    errs = []
    for i, a in enumerate(fps):
        if a["court"] is None:
            continue
        c = a["court"]
        if a["key"] not in OVERHANG_OK and (c[0] < -W / 2 or c[2] > W / 2 or c[1] < -H / 2 or c[3] > H / 2):
            errs.append("outside board: %s %s" % (a["key"], [round(v, 2) for v in c]))
        for b in fps[i + 1:]:
            if b["court"] and a["side"] == b["side"] and overlap(c, b["court"], 0.01):
                errs.append("courtyard overlap %s %s (%s)" % (a["key"], b["key"], a["side"]))
        far = "B" if a["side"] == "F" else "F"
        for b in fps:
            if b is a or b["side"] != far:
                continue
            for p in b["pads"]:
                if p["th"] and overlap(c, p["box"], 0.01):
                    errs.append("courtyard %s (%s) over through-hole pad of %s" % (a["key"], a["side"], b["key"]))
                    break
        for p in a["pads"]:
            for hx, hy in corner_holes():
                cx, cy = (p["box"][0] + p["box"][2]) / 2, (p["box"][1] + p["box"][3]) / 2
                r = math.hypot(p["box"][2] - p["box"][0], p["box"][3] - p["box"][1]) / 2
                if a["ref"].startswith("H"):
                    continue
                if math.hypot(cx - hx, cy - hy) < HOLE_KEEPOUT_R + r:
                    errs.append("pad of %s in hole keep-out" % a["key"])
            b = p["box"]
            if b[0] < -W / 2 + 0.4 or b[2] > W / 2 - 0.4 or b[1] < -H / 2 + 0.4 or b[3] > H / 2 - 0.4:
                errs.append("pad of %s within 0.4 mm of the edge" % a["key"])
    return sorted(set(errs))


def draw(fps, side, path):
    from PIL import Image, ImageDraw, ImageFont
    px, pad = 14, 8
    img = Image.new("RGB", (int((W + 2 * pad) * px), int((H + 2 * pad) * px)), "white")
    g = ImageDraw.Draw(img)
    font = ImageFont.load_default()

    def P(x, y):
        return ((x + W / 2 + pad) * px, (y + H / 2 + pad) * px)

    col = {"VBAT": (255, 210, 210), "MOT_A": (210, 255, 210), "MOT_B": (210, 230, 255), "BRG.MOT_SP": (255, 240, 190),
           "GND": (230, 230, 230)}
    for z in placement.ZONES:
        if z["layer"] == side:
            g.polygon([P(*q) for q in z["outline"]], fill=col.get(z["net"], (240, 220, 255)))
    for k in placement.KEEPOUTS:
        if side in k["layers"]:
            pts = [P(*q) for q in k["outline"]]
            g.line(pts + [pts[0]], fill=(255, 0, 255), width=2)
    g.rectangle([P(-W / 2, -H / 2), P(W / 2, H / 2)], outline="black", width=2)
    for hx, hy in corner_holes():
        g.ellipse([P(hx - HOLE_KEEPOUT_R, hy - HOLE_KEEPOUT_R), P(hx + HOLE_KEEPOUT_R, hy + HOLE_KEEPOUT_R)], outline=(200, 0, 200))
    for f in fps:
        mine = f["side"] == side
        for p in f["pads"]:
            if side in p["layers"]:
                b = p["box"]
                c = (90, 150, 90) if p["net"] == "GND" else ((150, 60, 60) if mine else (160, 160, 160))
                (g.ellipse if p["th"] else g.rectangle)([P(b[0], b[1]), P(b[2], b[3])], outline=c, width=2)
        if mine and f["court"]:
            c = f["court"]
            g.rectangle([P(c[0], c[1]), P(c[2], c[3])], outline=(0, 0, 200))
            g.text(P(*f["at"]), f["ref"], fill=(0, 0, 0), font=font, anchor="mm")
    if side == "B":
        img = img.transpose(Image.FLIP_LEFT_RIGHT)   # viewed from below
    img.save(path)


def main(raw_path="layout/build/raw.json", prefix="layout/build/preview"):
    fps = placed(json.load(open(raw_path)))
    errs = check(fps)
    for e in errs:
        print(e)
    print("%d placed, %d problems" % (len(fps), len(errs)))
    for side in "FB":
        draw(fps, side, "%s_%s.png" % (prefix, side))
    return errs


if __name__ == "__main__":
    main(*sys.argv[1:])
