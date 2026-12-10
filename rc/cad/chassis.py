"""Printed chassis parts (PETG) in vehicle coordinates (mm, static pose, left side where a part is handed).
Fasteners: M3 socket screws from the top into M3 nuts captive in hex pockets on the plate underside (the 4 mm
plate keeps the nuts flush, so the 6 mm ground clearance holds); countersunk screws where a battery or board
sits on top. Every bolt position comes from `bolts()`, so the plate holes and the parts always line up."""
from __future__ import annotations

import math
from functools import lru_cache

import numpy as np
from build123d import Box, Pos, Rot, Axis, Plane, fillet

from . import layout as LY
from . import lib
from . import params as PR
from . import steering as ST

R3 = PR.M3_CLEAR / 2
SPLICE_Y = (-5.6, 2.5)      # splice plate between the battery tray wall (y -6.1) and the electronics tray (y 3)


def _box(x0, x1, y0, y1, z0, z1, r=0.0):
    return lib.rbox(x1 - x0, y1 - y0, z1 - z0, r=r, c=((x0 + x1) / 2, (y0 + y1) / 2, (z0 + z1) / 2))


def vhole(x, y, z0, z1, r=R3):
    return lib.cyl(r, z1 - z0, (x, y, z0))


def mirror_y(s):
    return s.mirror(Plane.XZ)


def both(s):
    return s + mirror_y(s)


# ------------------------------------------------------------------------------------------------ bolt registry
@lru_cache(maxsize=None)
def bolts() -> list:
    """[(name, x, y, z_top, kind)] for every vertical M3 into the plate; kind 'nut' = socket head on top + captive
    nut in the plate underside; 'csk_up' = countersunk from the plate underside into a standoff/part above;
    'csk_down' = countersunk from the top (tray floors)."""
    p = PR.params()
    out = []
    for axle in ("front", "rear"):
        b = LY.blocks(axle)
        zt = b["z"][1] + b["flange_t"]
        for s in (1, -1):
            for k, (x, y) in enumerate(b["screws"]):
                out.append((f"block_{axle}_{'L' if s > 0 else 'R'}{k}", x, s * y, zt, "nut"))
    sb = servo_bracket_dims()
    for s in (1, -1):                                        # servo brackets
        for k, y in enumerate(sb["bolt_y"]):
            out.append((f"servo_bracket_{'L' if s > 0 else 'R'}{k}", sb["bolt_x"], s * y, p.plate_top + 3.0, "nut"))
        out.append((f"steer_post_{'L' if s > 0 else 'R'}", ST.geometry()["pivot"][0], s * 5.0, p.plate_top + 3.0, "nut"))
        # bumper screws outboard of the servo case (y +-20.25): head edge 0.5 mm clear of it
        out.append((f"bumper_{'L' if s > 0 else 'R'}", PR.PLATE_FRONT_X - 5.0, s * 23.5, p.plate_top + 3.0, "nut"))
    for k, (x, y) in enumerate([(-55.5, 12.5), (-55.5, 49.0), (-55.5, -8.0)]):          # motor mount foot
        out.append((f"motor_mount_{k}", x, y, p.plate_top + 3.0, "nut"))
    for s in (1, -1):
        out.append((f"front_brg_{'L' if s > 0 else 'R'}", LY.FRONT_BRG_X + LY.FRONT_BRG_GROW + 3.5, s * 8.5, p.plate_top + 3.0, "nut"))
    d = LY.L()["diff_c"]
    for s in (1, -1):
        for k, dx in enumerate((14.0, -14.0)):
            out.append((f"diff_{'L' if s > 0 else 'R'}{k}", d[0] + dx, s * 16.0, p.plate_top + 3.0, "nut"))
    L = LY.L()
    bl, bw, _ = p.batt
    bc = L["batt_c"]
    for k, (dx, dy) in enumerate([(1, 1), (1, -1), (-1, 1), (-1, -1)]):
        out.append((f"batt_tray_{k}", bc[0] + dx * (bl / 2 - 8.0), bc[1] + dy * (bw / 2 - 6.0), p.plate_top + 2.4, "csk_down"))
    bx, by = p.board
    c = L["board_c"]
    for k, (dx, dy) in enumerate([(1, 1), (1, -1), (-1, 1), (-1, -1)]):
        out.append((f"board_{k}", c[0] + dx * (bx / 2 - p.board_inset), c[1] + dy * (by / 2 - p.board_inset),
                    p.plate_top + 2.4, "csk_up"))
    fm = fan_mount_dims()
    for k, (x, y) in enumerate(fm["bolts"]):
        out.append((f"fan_mount_{k}", x, y, p.plate_top + 2.4 + fm["flange_t"], "nut"))
    for k, dx in enumerate((-9.0, 9.0)):
        out.append((f"splice_{k}", PR.PLATE_SPLIT_X + dx, SPLICE_Y[0] + (SPLICE_Y[1] - SPLICE_Y[0]) / 2, p.plate_top + 3.0, "nut"))
    return out


# ------------------------------------------------------------------------------------------------ chassis plate
def plate_outline():
    """Left-half outline (x, y), front to rear; mirrored for the full plate."""
    p = PR.params()
    W, M = PR.PLATE_HALF_W_ARMS, PR.PLATE_HALF_W_MID
    xr = p.hp["rear"]["lca_front_inner"][0]
    return [(PR.PLATE_FRONT_X, 20.0), (PR.PLATE_FRONT_X - 6.0, 30.0), (44.0, 34.0), (30.0, W), (-30.0, W),
            (-48.0, M - 6.0), (-62.0, M), (xr + 30.0, M), (xr + 14.0, W), (PR.PLATE_REAR_X + 10.0, W),
            (PR.PLATE_REAR_X, 24.0)]


def plate_full():
    p = PR.params()
    left = plate_outline()
    pts = left + [(x, -y) for x, y in reversed(left)]
    s = lib.prism(lib.round_poly(pts, 6.0, 5), p.plate_t, z0=p.ground)
    z0, z1 = p.ground, p.plate_top
    # bolt holes + nut pockets / countersinks
    for name, x, y, zt, kind in bolts():
        s = s - vhole(x, y, z0 - 1, z1 + 1)
        if kind in ("nut", "csk_down"):
            r = (PR.M3_NUT_AF + 0.15) / math.sqrt(3)
            s = s - lib.prism([(x + r * math.cos(a), y + r * math.sin(a)) for a in np.linspace(0, 2 * math.pi, 7)[:-1]],
                              PR.M3_NUT_H, z0=z0)
        elif kind == "csk_up":
            s = s - lib.cone(PR.M3_CSK_D / 2 + 0.1, R3, (PR.M3_CSK_D - PR.M3_CLEAR) / 2 + 0.1, (x, y, z0 - 0.1))
    L = LY.L()
    # spur slot (the 70T spur dips 0.9 mm above the plate top)
    s = s - _box(L["spur_x0"] - 2.0, L["spur_x1"] + 2.0, -24.0, 24.0, z0 - 1, z1 + 1, r=2.0)
    # lightening slots in unloaded zones (each >= 6 mm from any hole or edge)
    for (xa, xb, ya, yb) in [(-196.0, -214.0, -9.0, 9.0), (-196.0, -208.0, 30.0, 48.0), (-196.0, -208.0, -48.0, -30.0)]:
        s = s - _box(xb, xa, ya, yb, z0 - 1, z1 + 1, r=3.0)
    # perimeter ribs beside the trays (stiffen the long middle section, keep clear of the tyres)
    for (xa, xb, side) in [(-64.0, -108.0, 1), (-186.0, -205.0, 1), (-166.0, -205.0, -1)]:
        s = s + _box(xb, xa, side * (PR.PLATE_HALF_W_MID - 2.8) - PR.PLATE_RIB_W / 2,
                     side * (PR.PLATE_HALF_W_MID - 2.8) + PR.PLATE_RIB_W / 2, z1 - 0.01, z1 + PR.PLATE_RIB_H, r=1.0)
    return s


def dovetail(clear=0.0):
    """Dovetail tongue of the front half reaching back into the rear half (trapezoid, wider at the tip)."""
    p = PR.params()
    x0 = PR.PLATE_SPLIT_X
    pts = [(x0 + 0.5, -7.0 - clear), (x0 - 10.0 - clear, -11.0 - clear), (x0 - 10.0 - clear, 11.0 + clear),
           (x0 + 0.5, 7.0 + clear)]
    return lib.prism(pts, p.plate_t + 2, z0=p.ground - 1)


def plate_halves():
    p = PR.params()
    s = plate_full()
    big = 800.0
    front_box = _box(PR.PLATE_SPLIT_X, 400.0, -big, big, -10, 50)
    front = (s & front_box) + (s & dovetail(0.0))
    rear = (s - front_box) - dovetail(0.15)
    return front, rear


def splice_plate():
    p = PR.params()
    x0 = PR.PLATE_SPLIT_X
    s = _box(x0 - 14.0, x0 + 14.0, SPLICE_Y[0], SPLICE_Y[1], p.plate_top, p.plate_top + 3.0, r=2.0)
    for name, x, y, zt, kind in bolts():
        if name.startswith("splice"):
            s = s - vhole(x, y, p.plate_top - 1, p.plate_top + 5)
    return s


# ------------------------------------------------------------------------------------------------ arm blocks
def pin_keep(b, sg=1):
    """Material kept round the lower-arm pin bore when the toe-link pocket is cut (>= min_wall; was 0.35 mm)."""
    r = PR.HINGE_PIN_D / 2 + 0.05 + PR.params().min_wall + 0.1
    x0, x1 = b["rear"][0] - 1.0, b["front"][1] + 1.0
    return lib.cyl(r, x1 - x0, (x0, sg * b["yp"], b["zp"]), (1, 0, 0))


def arm_blocks(axle):
    """Left lower-arm mount blocks (front + rear) with blind 3 mm pin holes and screw holes."""
    b = LY.blocks(axle)
    out = []
    for key in ("front", "rear"):
        x0, x1 = b[key]
        s = _box(x0, x1, b["y"][0], b["y"][1], b["z"][0], b["z"][1], r=1.5)
        s = fillet(s.edges().group_by(Axis.Z)[-1], 1.0)
        if key == "front":
            s = s - lib.cyl(PR.HINGE_PIN_D / 2 + 0.05, b["pin"][1] - x0 + 0.01, (x0 - 0.01, b["yp"], b["zp"]), (1, 0, 0))
        else:
            s = s - lib.cyl(PR.HINGE_PIN_D / 2 + 0.05, x1 - b["pin"][0] + 0.01, (b["pin"][0], b["yp"], b["zp"]), (1, 0, 0))
        for x, y in b["screws"]:
            if x0 < x < x1:
                s = s - vhole(x, y, b["z"][0] - 1, b["z"][1] + 1)
        if axle == "rear" and key == "rear":   # relief under the toe-link ball and its cup
            ti = PR.params().hp["rear"]["toe_link_inner"]
            relief = lib.sphere(4.6, tuple(ti)) + lib.cyl(4.6, 8, tuple(ti), (0, 1, 0))
            s = s - (relief - pin_keep(b))
        out.append(s)
    return out


# ------------------------------------------------------------------------------------------------ towers
def tower(axle):
    """Shock tower: two legs per side standing on the arm-block flanges, carrying the upper-arm hinge pin, and a
    bridge across the car with the damper top lugs. One part (both sides)."""
    p = PR.params()
    h = p.hp[axle]
    b = LY.blocks(axle)
    zf = b["z"][1]
    t = b["flange_t"]
    uf, ur, du = h["uca_front_inner"], h["uca_rear_inner"], h["damper_upper"]
    hs = lib.ball_stud_height(ST.STUD_NECK)
    hsd = lib.ball_stud_height(PR.DAMPER_STUD_NECK)
    z_br0 = du[2] + PR.DAMPER_EYE_D / 2 + 1.5            # bridge underside above the damper's top eye
    z_br1 = z_br0 + 3.6
    y_out = du[1] + 6.0      # bridge/leg outer edge: covers the damper lug (+-4) with 2 mm; tyre clear at lock + bump
    leg_x = {"front": (uf[0] + 4.0, uf[0] + 8.0), "rear": (ur[0] - 7.0, ur[0] - 3.0)}
    if axle == "rear":   # front legs ahead of the upper arm's front leg, which bows round the damper (x -233)
        leg_x = {"front": (uf[0] + 11.5, uf[0] + 15.5), "rear": (ur[0] - LY.REAR_SCREW_X_REAR - 1.7, ur[0] - LY.REAR_SCREW_X_REAR + 2.3)}   # behind the toe pocket
    y0, y1 = b["y"][0] + 0.5, b["y"][1] - 1.0
    prof = [(y0, zf + t), (y1, zf + t), (uf[1] + 4.6, uf[2] - 6.0), (uf[1] + 4.6, uf[2] + 5.0), (y_out, z_br0 + 0.01),
            (y_out - 22.0, z_br0 + 0.01), (y0 + 2.0, uf[2] - 4.0)]
    legs = None
    for key, (xa, xb) in leg_x.items():
        pl = Plane(origin=(xa, 0, 0), x_dir=(0, 1, 0), z_dir=(1, 0, 0))
        leg = lib.prism(lib.round_poly(prof, 3.0, 4), xb - xa, plane=pl)
        legs = leg if legs is None else legs + leg
    # foot flanges over both blocks
    for key in ("front", "rear"):
        x0, x1 = b[key]
        legs = legs + _box(x0, x1, b["y"][0], b["y"][1], zf, zf + t, r=1.5)
    # pin bosses (around the upper-arm hinge pin) bridging leg to leg would block the arm: bosses only on legs
    ax = (ur - uf) / np.linalg.norm(ur - uf)
    for key, (xa, xb) in leg_x.items():
        legs = legs + lib.cyl(4.0, xb - xa, (xa, uf[1], uf[2]), (1, 0, 0))
    xmin = min(v[0] for v in leg_x.values())
    xmax = max(v[1] for v in leg_x.values())
    bridge = _box(xmin, xmax, -y_out, y_out, z_br0, z_br1, r=6.0)
    # damper top lug: stud along +x, ball at the hardpoint
    lug_x1 = du[0] - hsd
    lug = _box(lug_x1 - 4.0, lug_x1, du[1] - 4.0, du[1] + 4.0, du[2] - 4.0, z_br0 + 0.5, r=0.0)
    lug = lug + lib.cyl(4.0, 4.0, (lug_x1 - 4.0, du[1], du[2]), (1, 0, 0))
    lug = lug - lib.cyl(PR.M3_TAP / 2, 6.0, (lug_x1 - 5.0, du[1], du[2]), (1, 0, 0))
    half = legs + lug
    s = half + mirror_y(half) + bridge
    # lightening + body-post holes in the bridge
    xc = 0.5 * (xmin + xmax)
    for yy in (-14.0, 14.0):
        s = s - _box(xc - (xmax - xmin) / 2 + 7.0, xc + (xmax - xmin) / 2 - 7.0, yy - 7.0, yy + 7.0, z_br0 - 1, z_br1 + 1, r=3.0)
    for yy in (-30.0, 30.0):
        s = s - vhole(xc, yy, z_br0 - 1, z_br1 + 1)
    # relief in the foot flanges over the lower-arm sleeve ends (sleeve to flange edge was 0.58 mm)
    rr = lca_root_radius(axle) + PR.CLEAR + 0.3     # arm root corners swing on this radius (+ mesh margin)
    for sgn in (1, -1):
        for xe, d in ((b["sleeve"][1], 1.0), (b["sleeve"][0], -1.0)):
            xa = min(xe - d * 1.0, xe + d * (PR.CLEAR + 1.0))
            s = s - lib.cyl(rr, PR.CLEAR + 2.0, (xa, sgn * b["yp"], b["zp"]), (1, 0, 0))
    # hinge pin bores + block screw holes through the flanges
    s = s - lib.cyl(PR.HINGE_PIN_D / 2 + 0.05, 200, (xmin - 50, uf[1], uf[2]), (1, 0, 0))
    s = s - lib.cyl(PR.HINGE_PIN_D / 2 + 0.05, 200, (xmin - 50, -uf[1], uf[2]), (1, 0, 0))
    for sgn in (1, -1):
        for x, y in b["screws"]:
            s = s - vhole(x, sgn * y, zf - 1, zf + t + 1)
    if axle == "rear":   # toe-link ball stud tab on the rear legs (stud points down)
        ti = h["toe_link_inner"]
        tab = _box(ti[0] - 3.5, leg_x["rear"][1], ti[1] - 4.0, ti[1] + 4.0, ti[2] + hs, ti[2] + hs + 4.0, r=1.5)
        tab = tab + lib.cyl(4.0, 4.0, (ti[0], ti[1], ti[2] + hs))
        tab = tab - vhole(ti[0], ti[1], ti[2] + hs - 1, ti[2] + hs + 6, r=PR.M3_TAP / 2)
        s = s + tab + mirror_y(tab)
        # pocket for the toe-link ball and its cup in the leg flange (cup swings +-15 deg with bump)
        for sg in (1, -1):
            c = ti * np.array([1, sg, 1])
            relief = lib.sphere(4.6, tuple(c))
            for a in (-15.0, 0.0, 15.0):
                d = np.array([0.0, sg * math.cos(math.radians(a)), math.sin(math.radians(a))])
                relief = relief + lib.cyl(4.4, 12.0, tuple(c), tuple(d))
            s = s - (relief - pin_keep(b, sg))
    return s, {"z_br0": z_br0, "z_br1": z_br1, "leg_x": leg_x, "y_out": y_out, "xc": xc, "lug_x1": lug_x1}


# ------------------------------------------------------------------------------------------------ steering
def steering_post():
    p = PR.params()
    g = ST.geometry()
    px, py, pz = g["pivot"]
    hw = min(py + 5.0, LY.blocks("front")["yp"] - lca_root_radius("front") - PR.CLEAR - 0.1)   # inside the arm relief
    s = _box(px - 5.0, px + 5.0, -hw, hw, p.plate_top, p.plate_top + 3.0, r=3.0)
    for sg in (1, -1):
        s = s + lib.cone(5.0, 4.0, pz - p.plate_top - 3.0, (px, sg * py, p.plate_top + 3.0 - 0.01))
        s = s - vhole(px, sg * py, pz - 9.0, pz + 1, r=PR.M3_TAP / 2)
        s = s - vhole(px, sg * 5.0, p.plate_top - 1, p.plate_top + 4)
    return s - lca_swing_relief("front")


def lca_root_radius(axle):
    """Largest radius about the lower-arm hinge axis of the arm root (plate corners 3.5 mm off the axis, plate
    half-thickness about the arm plane, see suspension.lower_arm)."""
    p = PR.params()
    b = LY.blocks(axle)
    zc = 0.5 * (b["zp"] + p.hp[axle]["lca_outer"][2])
    return math.hypot(3.5, abs(zc - b["zp"]) + PR.ARM_T / 2)


def lca_swing_relief(axle):
    """Cylinders round both lower-arm hinge axes enclosing the arm's swing (inner plate edge 3 mm inboard of the
    axis, plate half-thickness about the arm plane) plus the swept clearance: cut from parts near the arm root."""
    b = LY.blocks(axle)
    r = lca_root_radius(axle) + PR.CLEAR + 0.1    # (0.1: mesh margin; more leaves < min_wall round the post's tap)
    x0, x1 = b["rear"][0] - 1.0, b["front"][1] + 1.0
    return lib.cyl(r, x1 - x0, (x0, b["yp"], b["zp"]), (1, 0, 0)) + lib.cyl(r, x1 - x0, (x0, -b["yp"], b["zp"]), (1, 0, 0))


def bellcrank():
    """Left bellcrank: pivot boss + arm to the drag-link pin (both on top of the drag link)."""
    g = ST.geometry()
    px, py, pz = g["pivot"]
    pts = lib.slot2d((px, py), (px + ST.BC_ARM, py), R3 + PR.params().min_wall + 0.2)   # >= min_wall round the pin hole
    s = lib.prism(pts, ST.BC_T, z0=pz)
    s = s + lib.cyl(3.6, ST.BC_T + 1.0, (px, py, pz))
    s = s - vhole(px, py, pz - 1, pz + 6) - vhole(px + ST.BC_ARM, py, pz - 1, pz + 6)
    return s


def drag_link():
    g = ST.geometry()
    TI = g["TI"]
    z0, z1 = g["drag_z0"], g["drag_z1"]
    x0, x1 = TI[0] - ST.DRAG_W / 2, TI[0] + ST.DRAG_W / 2
    s = _box(x0, x1, -TI[1] - 3.0, TI[1] + 3.0, z0, z1, r=2.5)
    for y in (TI[1], -TI[1]):   # tie-rod stud ends, tapped
        s = s + lib.cyl(3.6, z1 - z0, (TI[0], y, z0))
        s = s - vhole(TI[0], y, z0 - 1, z1 + 1, r=PR.M3_TAP / 2)
    st = g["drag_stud"]
    s = s + lib.cyl(3.4, z1 - z0, (st[0], st[1], z0))
    s = s - vhole(st[0], st[1], z0 - 1, z1 + 1, r=PR.M3_TAP / 2)
    for y in (g["pivot"][1], -g["pivot"][1]):   # bellcrank pins
        s = s - vhole(g["pivot"][0] + ST.BC_ARM, y, z0 - 1, z1 + 1, r=PR.M3_TAP / 2)
    return s


SB_UPRIGHT_T = 6.0           # servo bracket upright thickness (x): carries the ear screws, no gusset needed
SB_FLANGE_L = 12.5           # base flange length behind the ear face (two M3 to the plate)


def servo_bracket_dims():
    p = PR.params()
    c = ST.geometry()["case"]
    ear_x1 = c["x1"] - PR.SERVO_EAR_Z       # ear face toward the case bottom (the bracket side)
    y0, y1 = c["y1"] + 0.4, c["y1"] + PR.SERVO_EAR_LEN + 1.5
    # screws: head (5.5) clear of the case side (y1 of case) and of each other's nut pockets (6 mm pitch)
    # (and the clearance hole >= min_wall + 0.2 from the flange's inner edge y0)
    by0 = max(c["y1"] + PR.M3_HEAD_D / 2 + 0.25, y0 + R3 + p.min_wall + 0.2)
    return {"ear_x1": ear_x1, "y0": y0, "y1": y1, "bolt_x": ear_x1 + SB_UPRIGHT_T + 3.0,
            "bolt_y": (by0, by0 + 6.0), "y_flange": by0 + 6.0 + PR.M3_HEAD_D / 2 + 0.5}


def servo_bracket():
    """Left servo bracket: upright with the two ear screw holes + base flange to the plate."""
    p = PR.params()
    g = ST.geometry()
    c = g["case"]
    d = servo_bracket_dims()
    ear_x1, y0, y1 = d["ear_x1"], d["y0"], d["y1"]
    hy, hz = p.servo_holes
    s = _box(ear_x1, ear_x1 + SB_UPRIGHT_T, y0, y1, p.plate_top, c["z1"], r=1.0)
    s = s + _box(ear_x1, ear_x1 + SB_FLANGE_L, y0, d["y_flange"], p.plate_top, p.plate_top + 3.0, r=1.5)
    zc = 0.5 * (c["z0"] + c["z1"])
    for dz in (-hz / 2, hz / 2):
        s = s - lib.cyl(PR.M3_TAP / 2, 9.0, (ear_x1 - 1, hy / 2, zc + dz), (1, 0, 0))
    for name, x, y, zt, kind in bolts():
        if name.startswith("servo_bracket_L"):
            s = s - vhole(x, y, p.plate_top - 1, p.plate_top + 4)
    return s


BUMPER_H = 6.0               # bumper face height: stays 3 mm under the body's splitter skin (z >= 19 at x 66)


def bumper():
    p = PR.params()
    x0 = PR.PLATE_FRONT_X - 8.0
    s = _box(x0, PR.PLATE_FRONT_X + 4.0, -27.0, 27.0, p.plate_top, p.plate_top + 3.0, r=4.0)
    face = lib.prism_spline([(PR.PLATE_FRONT_X + 2.0, -30.0), (PR.PLATE_FRONT_X + 7.0, -20.0), (PR.PLATE_FRONT_X + 9.0, 0.0),
                             (PR.PLATE_FRONT_X + 7.0, 20.0), (PR.PLATE_FRONT_X + 2.0, 30.0), (PR.PLATE_FRONT_X + 4.0, 0.0)],
                            BUMPER_H, z0=p.plate_top)
    s = s + face
    for name, x, y, zt, kind in bolts():
        if name.startswith("bumper"):
            s = s - vhole(x, y, p.plate_top - 1, p.plate_top + 5)
    return s


# ------------------------------------------------------------------------------------------------ drivetrain mounts
def motor_mount():
    """Motor plate: motor bolts to its rear face (2 x M3 on the spec PCD, slotted for mesh), 5x10x4 bearing for
    the spur shaft, foot flange to the chassis plate, gussets."""
    p = PR.params()
    L = LY.L()
    z_ax, cd = L["z_ax"], L["cd"]
    x0, x1 = LY.MOTOR_PLATE_X, LY.MOTOR_PLATE_X + LY.MOTOR_PLATE_T
    ym = L["motor_axis"][1]
    pts = [(-13.0, p.plate_top), (ym + 20.5, p.plate_top), (ym + 20.5, z_ax + 8.0), (ym + 12.0, z_ax + 21.0),
           (ym - 14.0, z_ax + 21.0), (-13.0, z_ax + 10.0)]
    pl = Plane(origin=(x0, 0, 0), x_dir=(0, 1, 0), z_dir=(1, 0, 0))
    s = lib.prism(lib.round_poly(pts, 4.0, 4), x1 - x0, plane=pl)
    s = s + _box(x0 - 12.0, x0 + 0.01, -13.0, ym + 20.5, p.plate_top, p.plate_top + 3.0, r=2.0)   # foot behind
    for yy in (-11.0, ym + 19.5):          # gussets clear of the can (r 17.9)
        s = s + lib.prism([(x0 - 12.0 + 1, p.plate_top + 2.9), (x0 + 0.01, p.plate_top + 2.9), (x0 + 0.01, z_ax)],
                          2.0, plane=Plane(origin=(0, yy + 1.0, 0), x_dir=(1, 0, 0), z_dir=(0, -1, 0)))
    # motor bore (front boss), mesh slots for the two motor screws (+-1.5 mm along y)
    s = s - lib.cyl(PR.MOTOR_BOSS_D / 2 + 0.4, 10, (x0 - 1, ym, z_ax), (1, 0, 0))
    for dz in (-p.motor_pcd / 2, p.motor_pcd / 2):
        slot = lib.prism(lib.slot2d((ym - 1.5, z_ax + dz), (ym + 1.5, z_ax + dz), R3), 10.0, plane=Plane(
            origin=(x0 - 1, 0, 0), x_dir=(0, 1, 0), z_dir=(1, 0, 0)))
        s = s - slot
    d, D, B = PR.BEARING_SMALL
    s = s - lib.cyl(D / 2 + 0.05, B + 0.01, (x1 - B, 0, z_ax), (1, 0, 0))
    s = s - lib.cyl(d / 2 + 1.0, 10, (x0 - 1, 0, z_ax), (1, 0, 0))
    s = s - lib.cyl(5.5, 14, (x0 - 13, 0, z_ax), (1, 0, 0))  # clearance for the rear cup
    for name, x, y, zt, kind in bolts():
        if name.startswith("motor_mount"):
            s = s - vhole(x, y, p.plate_top - 1, p.plate_top + 4)
    return s


def front_bearing_bracket():
    """Front spur-shaft bearing pillar with the hall-sensor arm over the spur (magnets in the spur face)."""
    p = PR.params()
    L = LY.L()
    z_ax = L["z_ax"]
    d, D, B = PR.BEARING_SMALL
    x0 = LY.FRONT_BRG_X - 4.5                    # bearing seat face (bearing position in the assembly)
    x1 = LY.FRONT_BRG_X + LY.FRONT_BRG_GROW      # pillar front: lip ahead of the bearing = 4.5 + grow - B >= min_wall
    pts = [(-11.5, p.plate_top), (11.5, p.plate_top), (6.5, z_ax - 4.0), (6.5, z_ax + 6.0), (-6.5, z_ax + 6.0),
           (-6.5, z_ax - 4.0)]
    pl = Plane(origin=(x0, 0, 0), x_dir=(0, 1, 0), z_dir=(1, 0, 0))
    s = lib.prism(lib.round_poly(pts, 2.5, 4), x1 - x0, plane=pl)
    s = s + _box(x0 - 1.0, x1 + 6.5, -11.5, 11.5, p.plate_top, p.plate_top + 3.0, r=2.0)   # screws ahead
    s = s - lib.cyl(D / 2 + 0.05, B + 0.01, (x0 - 0.01, 0, z_ax), (1, 0, 0))
    s = s - lib.cyl(d / 2 + 1.0, 10, (x0 - 1, 0, z_ax), (1, 0, 0))
    # hall arm: up and back over the spur face, sensor pocket facing -x at the magnet radius
    r_mag = hall_radius()
    arm = _box(x0, x1, -4.0, 4.0, z_ax + 5.0, z_ax + r_mag + 5.0, r=1.5)
    arm = arm + _box(L["spur_x1"] + 1.2, x1, -4.0, 4.0, z_ax + r_mag - 3.5, z_ax + r_mag + 5.0, r=1.5)
    arm = arm - _box(L["spur_x1"] + 1.15, L["spur_x1"] + 2.9, -2.1, 2.1, z_ax + r_mag - 2.2, z_ax + r_mag + 1.8)
    # lead channel from the pocket up through the arm top (1.6 mm hall lead bundle)
    arm = arm - _box(L["spur_x1"] + 1.15, L["spur_x1"] + 2.9, -1.0, 1.0, z_ax + r_mag + 1.0, z_ax + r_mag + 6.0)
    s = s + arm
    for name, x, y, zt, kind in bolts():
        if name.startswith("front_brg"):
            s = s - vhole(x, y, p.plate_top - 1, p.plate_top + 4)
    return s


def hall_radius():
    p = PR.params()
    return p.module * p.spur_z / 2 - 6.0       # magnets on a circle 6 mm inside the spur pitch circle


def diff_housing():
    """Rear gear-diff housing in two halves split on the axle plane (each prints flat on its split face):
    front half with the pinion snout (2 x 5x10x4), rear cap; 10x15x4 case bearings; feet bolted to the plate."""
    p = PR.params()
    L = LY.L()
    d = L["diff_c"]
    xa, za = d[0], d[2]
    r_in = (PR.DIFF_MODULE * PR.DIFF_RING_Z / 2 + PR.DIFF_MODULE * 1.1) + 1.2
    r_out = r_in + LY.HOUSING_WALL
    dB, DB, BB = PR.BEARING_BIG
    half_w = PR.DIFF_CASE_L / 2 + 1.5
    body = lib.cyl(r_out, 2 * half_w, (xa, -half_w, za), (0, 1, 0))
    body = fillet(body.edges(), 2.0)
    snout = lib.cyl(8.0, LY.DIFF_SNOUT_LEN, (xa, 0, za), (1, 0, 0))
    body = body + snout + lib.cyl(9.5, 3.0, (xa + LY.DIFF_SNOUT_LEN - 3.0, 0, za), (1, 0, 0))
    # bearing bosses
    for sg in (1, -1):
        body = body + lib.cyl(DB / 2 + 2.4, 3.0, (xa, sg * half_w, za), (0, sg, 0))
    # feet
    for sg in (1, -1):
        foot = _box(xa - 19.0, xa + 19.0, sg * 11.0 - 8.5, sg * 11.0 + 8.5, p.plate_top, p.plate_top + 3.0, r=2.5)
        web = _box(xa - 16.0, xa + 16.0, sg * 11.0 - 1.5, sg * 11.0 + 1.5, p.plate_top, za, r=0.0)
        body = body + foot + (web - lib.cyl(r_in, 2 * half_w + 10, (xa, -half_w - 5, za), (0, 1, 0)))
    # interior: ring-gear cavity, case bore, pinion bores + bearings
    body = body - lib.cyl(r_in, 2 * half_w - 2 * BB - 1.0, (xa, -half_w + BB + 0.5, za), (0, 1, 0))
    body = body - lib.cyl(DB / 2 + 0.05, 2 * half_w + 8, (xa, -half_w - 4, za), (0, 1, 0))
    body = body - lib.cyl(dB / 2 + 0.6, 2 * half_w + 12, (xa, -half_w - 6, za), (0, 1, 0))
    dS, DS, BS = PR.BEARING_SMALL
    xs = xa + LY.DIFF_SNOUT_LEN
    body = body - lib.cyl(DS / 2 + 0.05, BS + 0.01, (xs - BS, 0, za), (1, 0, 0))
    hp_ = L["h_apex_pinion"] + LY.DIFF_PINION_BACKOFF       # pinion heel position (shimmed back)
    body = body - lib.cyl(DS / 2 + 0.05, BS + 0.01, (xa + hp_ + 2.0 + 0.5, 0, za), (1, 0, 0))
    body = body - lib.cyl(dS / 2 + 0.8, LY.DIFF_SNOUT_LEN + 5, (xa, 0, za), (1, 0, 0))
    body = body - lib.cyl(7.6, hp_ + 2.5 - 0.01, (xa, 0, za), (1, 0, 0))
    for name, x, y, zt, kind in bolts():
        if name.startswith("diff_"):
            body = body - vhole(x, y, p.plate_top - 1, p.plate_top + 4)
    big = 300.0
    front = body & _box(xa, xa + big, -big, big, -10, 100)
    rear = body & _box(xa - big, xa, -big, big, -10, 100)
    return front, rear


# ------------------------------------------------------------------------------------------------ trays
def battery_tray():
    p = PR.params()
    L = LY.L()
    bl, bw, bh = p.batt
    c = L["batt_c"]
    fl, wl = 2.4, LY.TRAY_WALL
    x0, x1 = c[0] - bl / 2 - wl - 0.3, c[0] + bl / 2 + wl + 0.3
    y0, y1 = c[1] - bw / 2 - wl - 0.3, c[1] + bw / 2 + wl + 0.3
    z0 = p.plate_top
    s = _box(x0, x1, y0, y1, z0, z0 + fl, r=3.0)
    # low side walls + end stops; strap slots in the side walls
    wall_h = 9.0
    outer = _box(x0, x1, y0, y1, z0, z0 + fl + wall_h, r=3.0)
    inner = _box(x0 + wl, x1 - wl, y0 + wl, y1 - wl, z0 + fl - 0.01, z0 + fl + wall_h + 1, r=2.0)
    s = s + (outer - inner)
    s = s - _box(x1 - wl - 1, x1 + 1, c[1] - 9.0, c[1] + 9.0, z0 + fl + 2.0, z0 + fl + wall_h + 1, r=0.0)   # lead exit
    for xs in (c[0] - 20.0, c[0] + 20.0):
        for yy in (y0, y1):
            s = s - _box(xs - 10.0, xs + 10.0, yy - 2, yy + 2, z0 + fl + 1.5, z0 + fl + 4.5, r=0.0)
    # floor lightening (between the screws)
    s = s - _box(c[0] - bl / 2 + 16.0, c[0] + bl / 2 - 16.0, c[1] - bw / 2 + 10.0, c[1] + bw / 2 - 10.0, z0 - 1, z0 + fl + 1, r=4.0)
    for name, x, y, zt, kind in bolts():
        if name.startswith("batt_tray"):
            s = s - vhole(x, y, z0 - 1, z0 + fl + 1)
            s = s - lib.cone(R3, PR.M3_CSK_D / 2 + 0.1, (PR.M3_CSK_D - PR.M3_CLEAR) / 2 + 0.1, (x, y, z0 + fl - (PR.M3_CSK_D - PR.M3_CLEAR) / 2 - 0.1 + 0.001))
    return s


def battery_strap():
    """Hook-and-loop strap over the battery through the side-wall slots (bought, modelled as a 19 x 1 mm band)."""
    p = PR.params()
    L = LY.L()
    bl, bw, bh = p.batt
    c = L["batt_c"]
    z_top = c[2] + bh
    wl, t = LY.TRAY_WALL, 1.0
    ty0, ty1 = c[1] - bw / 2 - wl - 0.3, c[1] + bw / 2 + wl + 0.3       # tray wall outer faces
    zs = p.plate_top + 2.4 + 1.5 + 1.0                                   # band level inside the wall slots
    out = None
    for xs in (c[0] - 20.0, c[0] + 20.0):
        # over the battery, down outside both walls, in through the wall slots to the battery side
        band = _box(xs - 9.5, xs + 9.5, ty0 - t, ty1 + t, z_top, z_top + t)
        for ya, yb, yi in ((ty0 - t, ty0, c[1] - bw / 2), (ty1, ty1 + t, c[1] + bw / 2)):
            band = band + _box(xs - 9.5, xs + 9.5, ya, yb, zs, z_top + t)
            band = band + _box(xs - 9.5, xs + 9.5, min(ya, yi), max(yb, yi), zs, zs + t)
        out = band if out is None else out + band
    return out


def electronics_tray():
    """Thin tray under the main board: four standoff seats on the spec hole pattern + wire guides."""
    p = PR.params()
    L = LY.L()
    bx, by = p.board
    c = L["board_c"]
    z0 = p.plate_top
    x0, x1 = c[0] - bx / 2 - 2.0, c[0] + bx / 2 + 2.0
    y0, y1 = c[1] - by / 2 - 2.0, c[1] + by / 2 + 2.0
    s = _box(x0, x1, y0, y1, z0, z0 + 2.4, r=4.0)
    s = s - _box(x0 + 10.0, x1 - 10.0, y0 + 10.0, y1 - 10.0, z0 - 1, z0 + 4, r=4.0)
    for name, x, y, zt, kind in bolts():
        if name.startswith("board_"):
            s = s + lib.cyl(4.0, 2.4, (x, y, z0)) - vhole(x, y, z0 - 1, z0 + 4)
        if name.startswith("fan_mount"):
            s = s - vhole(x, y, z0 - 1, z0 + 4)
    return s


FAN_RING_T = 2.5            # fan clamp ring on the intake face of the fan
FAN_WALL_T = 2.4


def fan_mount_dims():
    from . import board as BD
    p = PR.params()
    L = LY.L()
    c = L["board_c"]
    top = c[2] + BD.top_z()
    f0 = BD.fan_mount_point(c, top)                      # fan frame underside centre
    a = BD.FAN_SIZE[0]
    y_wall0 = c[1] + p.board[1] / 2 + 0.4                # wall just outside the board's left edge
    return {"f0": f0, "a": a, "z_top": f0[2] + BD.FAN_SIZE[2], "y_wall": (y_wall0, y_wall0 + FAN_WALL_T),
            "x": (f0[0] - a / 2, f0[0] + a / 2), "flange_t": 2.5, "flange_y": (y_wall0 - 6.4, y_wall0 + FAN_WALL_T),
            "bolts": [(f0[0] - 9.0, y_wall0 - 3.2), (f0[0] + 9.0, y_wall0 - 3.2)]}


def fan_mount():
    """Fan bracket (rc/ecad parts.yaml `fan`: 30 mm fan 10 mm above the power stage, blowing down): a wall standing
    on the electronics tray beside the board, with a clamp ring on the fan's intake face (28 mm opening) bolted
    through the fan's corner holes. The fan's sides stay open: the jet exhausts sideways over the board edges."""
    from . import board as BD
    p = PR.params()
    d = fan_mount_dims()
    f0, a = d["f0"], d["a"]
    x0, x1 = d["x"]
    yw0, yw1 = d["y_wall"]
    z0 = p.plate_top + 2.4
    zt = d["z_top"]
    s = _box(x0, x1, yw0, yw1, z0, zt + FAN_RING_T, r=1.0)
    s = s + _box(x0, x1, d["flange_y"][0], d["flange_y"][1], z0, z0 + d["flange_t"], r=1.5)
    ring = _box(f0[0] - a / 2 - 1.0, f0[0] + a / 2 + 1.0, f0[1] - a / 2 - 1.0, f0[1] + a / 2 + 1.0, zt, zt + FAN_RING_T, r=3.5)
    s = s + ring + _box(f0[0] - 7.0, f0[0] + 7.0, f0[1] + a / 2, yw1, zt, zt + FAN_RING_T, r=0.0)
    s = s - lib.cyl(14.0, 10.0, (f0[0], f0[1], zt - 1))                  # intake opening
    for sx in (-1, 1):
        for sy in (-1, 1):
            s = s - vhole(f0[0] + sx * BD.FAN_HOLE_PITCH / 2, f0[1] + sy * BD.FAN_HOLE_PITCH / 2, zt - 1, zt + 5)
    for name, x, y, zt_, kind in bolts():
        if name.startswith("fan_mount"):
            s = s - vhole(x, y, z0 - 1, z0 + 5)
    return s
