"""Apex RC assembly: every part instance at its static pose (mm, vehicle frame) plus posing for steer/bump.

Inst.shape is the solid at the static pose. Moving parts carry `group` = (corner, member) with corner in
FL/FR/RL/RR and member in {upright, lca, uca}; `posed()` moves them with rc.cad.kin and rebuilds the parts whose
shape depends on the pose (dampers, links, dogbones, steering). Shapes are cached as BREP under out/rc/cache,
keyed by a hash of the rc/cad sources, the spec files and the ECAD STEP (if present)."""
from __future__ import annotations

import hashlib
import math
import os
import pickle
from dataclasses import dataclass, field
from functools import lru_cache
from pathlib import Path

import numpy as np
from build123d import Location, Plane, Pos, Rot, import_brep, export_brep

from apex.spec import ROOT

from . import board as BD
from . import bought as B
from . import chassis as C
from . import kin
from . import layout as LY
from . import lib
from . import params as PR
from . import steering as ST
from . import suspension as SU

OUT = ROOT / "out" / "rc"
CACHE = OUT / "cache"
CORNERS = {"FL": ("front", "left"), "FR": ("front", "right"), "RL": ("rear", "left"), "RR": ("rear", "right")}


@dataclass
class Inst:
    name: str
    shape: object
    material: str
    printed: bool = False
    group: tuple | None = None        # (corner, member) for moving parts
    mass_kg: float | None = None      # bought parts with a datasheet/typical mass; else volume x density
    density: float | None = None      # kg/mm^3 (None + printed -> PETG)
    print_rot: tuple = (0.0, 0.0, 0.0)  # Euler XYZ (deg) giving the print orientation
    bom: str | None = None            # BOM line key
    multi: bool = False               # several solids by design (e.g. board components)
    dyn: str | None = None            # rebuilt per pose: 'damper', 'link', 'dogbone', 'steer'


BODY_ONLY = ("body.py", "interior.py", "render.py", "build.py", "audit.py")   # do not change chassis / corner shapes
NO_SHAPES = ("render.py", "build.py", "audit.py", "tess.py")   # change no shapes at all: left out of every cache key


def source_hash(chassis_only: bool = False) -> str:
    h = hashlib.sha1()
    for f in sorted((ROOT / "rc" / "cad").glob("*.py")):
        if f.name in NO_SHAPES or (chassis_only and f.name in BODY_ONLY):
            continue
        h.update(f.read_bytes())
    for f in ("spec/rc.yaml", "spec/car.yaml"):
        h.update((ROOT / f).read_bytes())
    if BD.STEP.exists():
        h.update(str(BD.STEP.stat().st_mtime).encode())
    body = ROOT / "car" / "cad" / "body.py"
    if body.exists():
        h.update(body.read_bytes())
    return h.hexdigest()[:12]


def _place(shape, origin, z_dir, x_hint=(1, 0, 0)):
    return lib.loc_from_matrix(lib.frame_matrix(origin, z_dir, x_hint)) * shape


def _mirror(s):
    return s.mirror(Plane.XZ)


def _side(s, side):
    return s if side == "left" else _mirror(s)


STEEL = PR.masses()["steel"]
ALU = PR.masses()["aluminium"]


# ------------------------------------------------------------------------------------------------ builders
def _fasteners(insts):
    p = PR.params()
    for name, x, y, zt, kind in C.bolts():
        if kind in ("nut", "csk_down"):
            insts.append(Inst(f"nut_{name}", lib.hex_nut().moved(Pos(x, y, p.ground)), "bolt", density=STEEL, bom="m3_nut"))
        if kind == "nut":
            L = zt - p.ground - 0.4
            insts.append(Inst(f"screw_{name}", lib.socket_screw(L).moved(Pos(x, y, zt)), "bolt", density=STEEL, bom="m3_screw"))
        elif kind == "csk_down":
            L = zt - p.ground - 0.4
            insts.append(Inst(f"screw_{name}", lib.csk_screw(L).moved(Pos(x, y, zt)), "bolt", density=STEEL, bom="m3_screw"))
        elif kind == "csk_up":
            L = p.plate_t + 2.4 + 5.0
            s = lib.csk_screw(L).moved(Rot(180, 0, 0)).moved(Pos(x, y, p.ground))
            insts.append(Inst(f"screw_{name}", s, "bolt", density=STEEL, bom="m3_screw"))


def _stud(name, ball, direction, neck, shank=5.0, bom="ball_stud"):
    hs = lib.ball_stud_height(neck)
    d = np.asarray(direction, float)
    d /= np.linalg.norm(d)
    s = _place(lib.ball_stud(shank, neck), np.asarray(ball) - d * hs, d)
    return Inst(name, s, "steel", density=STEEL, bom=bom)


def chassis_insts():
    p = PR.params()
    out = []
    f, r = C.plate_halves()
    out.append(Inst("plate_front", f, "petg_black", printed=True))
    out.append(Inst("plate_rear", r, "petg_black", printed=True))
    out.append(Inst("splice_plate", C.splice_plate(), "petg_black", printed=True))
    for axle in ("front", "rear"):
        a = axle[0].upper()
        bf, br = C.arm_blocks(axle)
        for side in ("left", "right"):
            s = side[0].upper()
            out.append(Inst(f"block_{a}{s}_front", _side(bf, side), "petg_grey", printed=True))
            out.append(Inst(f"block_{a}{s}_rear", _side(br, side), "petg_grey", printed=True))
        tw, info = C.tower(axle)
        out.append(Inst(f"tower_{axle}", tw, "petg_black", printed=True, print_rot=(180, 0, 0)))
        h = p.hp[axle]
        hs = lib.ball_stud_height(ST.STUD_NECK)
        # upper-arm hinge pins through the tower legs
        xs = [v for v in info["leg_x"].values()]
        x0, x1 = min(v[0] for v in xs), max(v[1] for v in xs)
        for side in ("left", "right"):
            sg = 1 if side == "left" else -1
            uf = h["uca_front_inner"]
            pin = lib.hinge_pin(x1 - x0 - 0.4).moved(Rot(0, 90, 0)).moved(Pos(x0 + 0.2, sg * uf[1], uf[2]))
            out.append(Inst(f"pin_uca_{a}{side[0].upper()}", pin, "steel", density=STEEL, bom="hinge_pin"))
            b = LY.blocks(axle)
            pin = lib.hinge_pin(b["pin"][1] - b["pin"][0] - 0.2).moved(Rot(0, 90, 0)).moved(Pos(b["pin"][0] + 0.1, sg * b["yp"], b["zp"]))
            out.append(Inst(f"pin_lca_{a}{side[0].upper()}", pin, "steel", density=STEEL, bom="hinge_pin"))
            du = h["damper_upper"] * np.array([1, sg, 1])
            out.append(_stud(f"stud_damper_top_{a}{side[0].upper()}", du, (1, 0, 0), PR.DAMPER_STUD_NECK))
            if axle == "rear":
                ti = h["toe_link_inner"] * np.array([1, sg, 1])
                out.append(_stud(f"stud_toe_inner_{side[0].upper()}", ti, (0, 0, -1), ST.STUD_NECK))
    # steering
    g = ST.geometry()
    out.append(Inst("steering_post", C.steering_post(), "petg_grey", printed=True))
    bc = C.bellcrank()
    out.append(Inst("bellcrank_L", bc, "petg_grey", printed=True, dyn="steer"))
    out.append(Inst("bellcrank_R", _mirror(bc), "petg_grey", printed=True, dyn="steer"))
    out.append(Inst("drag_link", C.drag_link(), "petg_grey", printed=True, dyn="steer"))
    for sg, s in ((1, "L"), (-1, "R")):
        st_ = _stud(f"stud_tierod_inner_{s}", g["TI"] * np.array([1, sg, 1]), (0, 0, -1), ST.STUD_NECK)
        st_.dyn = "steer"
        out.append(st_)
        piv = g["pivot"] * np.array([1, sg, 1])
        for k, xy in enumerate((piv, piv + np.array([ST.BC_ARM, 0, 0]))):
            scr = lib.socket_screw(ST.BC_T + 6.0 if k == 0 else ST.BC_T + 3.5).moved(Pos(xy[0], xy[1], piv[2] + ST.BC_T + (1.0 if k == 0 else 0.0)))
            out.append(Inst(f"screw_bellcrank_{s}{k}", scr, "bolt", density=STEEL, bom="m3_screw", dyn="steer"))
    out.append(Inst("stud_servo_link_drag", _stud("x", g["drag_stud"], (0, 0, 1), ST.STUD_NECK).shape, "steel",
                    density=STEEL, bom="ball_stud", dyn="steer"))
    sb = C.servo_bracket()
    out.append(Inst("servo_bracket_L", sb, "petg_grey", printed=True))
    out.append(Inst("servo_bracket_R", _mirror(sb), "petg_grey", printed=True))
    out.append(Inst("bumper", C.bumper(), "petg_black", printed=True))
    out.append(Inst("bumper_foam", bumper_foam(), "foam", mass_kg=0.004, bom="bumper_foam"))
    # servo
    sv = B.servo()
    Ms = servo_matrix()
    out.append(Inst("servo_case", lib.loc_from_matrix(Ms) * sv["servo_case"], "servo_black", mass_kg=PR.SERVO_MASS, bom="servo"))
    out.append(Inst("servo_spline", lib.loc_from_matrix(Ms) * sv["servo_spline"], "brass", mass_kg=0.0))
    for k, (y, z) in enumerate(servo_ear_holes()):
        c = g["case"]
        ear_x0 = c["x1"] - PR.SERVO_EAR_Z - PR.SERVO_EAR_T
        scr = lib.socket_screw(PR.SERVO_EAR_T + 5.5).moved(Rot(0, 90, 0)).moved(Pos(ear_x0, y, z))
        out.append(Inst(f"screw_servo_{k}", scr, "bolt", density=STEEL, bom="m3_screw"))
    out += steering_dyn(0.0)
    # driveline
    out += driveline_insts()
    # trays, battery, board
    out.append(Inst("battery_tray", C.battery_tray(), "petg_grey", printed=True))
    for k, band in enumerate(C.battery_strap().solids()):
        out.append(Inst(f"battery_strap_{k}", band, "strap", mass_kg=0.003, bom="battery_strap"))
    bt = B.battery()
    L = LY.L()
    bc_ = L["batt_c"]
    Mb = np.eye(4)
    Mb[:3, 0], Mb[:3, 1], Mb[:3, 2] = (1, 0, 0), (0, 1, 0), (0, 0, 1)
    Mb[:3, 3] = bc_
    for k, v in bt.items():
        out.append(Inst(k, lib.loc_from_matrix(Mb) * v, {"battery_case": "lipo", "battery_boot": "rubber", "battery_balance": "wire_white"}[k],
                        mass_kg=PR.params().batt and (PR.masses()["battery"] if k == "battery_case" else 0.0),
                        bom="battery" if k == "battery_case" else None))
    out.append(Inst("electronics_tray", C.electronics_tray(), "petg_grey", printed=True))
    bd = BD.board()
    c = L["board_c"]
    for k, (v, mat) in bd.items():      # board mass (spec estimate) carried by the PCB, components included
        out.append(Inst(k, v.moved(Pos(*c)), mat, mass_kg=PR.masses()["board"] if k == "board_pcb" else 0.0,
                        multi=k != "board_pcb"))
    out.append(Inst("fan_mount", C.fan_mount(), "petg_black", printed=True, print_rot=(90, 0, 0)))
    for k, (name, x, y, zt, kind) in enumerate([b for b in C.bolts() if b[0].startswith("board_")]):
        so = lib.prism([(3.0 * math.cos(a), 3.0 * math.sin(a)) for a in np.linspace(0, 2 * math.pi, 7)[:-1]],
                       LY.BOARD_STANDOFF - 2.4, z0=p.plate_top + 2.4)
        so = so.moved(Pos(x, y, 0)) - lib.cyl(1.5, 30, (x, y, 0))
        out.append(Inst(f"standoff_{k}", so, "nylon", density=1.14e-6, bom="standoff"))
        scr = lib.socket_screw(5.0).moved(Pos(x, y, c[2] + BD.top_z()))
        out.append(Inst(f"screw_board_top_{k}", scr, "bolt", density=STEEL, bom="m3_screw"))
    out += wiring_insts()
    _fasteners(out)
    return out


def bumper_foam():
    from build123d import fillet as _f, Axis
    # back face cut from the bumper itself, so the foam seats on the bumper face over its whole height
    s = lib.prism_spline([(PR.PLATE_FRONT_X + 1.0, -30.0), (PR.PLATE_FRONT_X + 12.0, -24.0), (PR.PLATE_FRONT_X + 15.5, 0.0),
                          (PR.PLATE_FRONT_X + 12.0, 24.0), (PR.PLATE_FRONT_X + 1.0, 30.0), (PR.PLATE_FRONT_X + 5.0, 0.0)],
                         C.BUMPER_H, z0=PR.params().plate_top)   # under the body's splitter
    s = s - C.bumper()
    for name, x, y, zt, kind in C.bolts():     # head + driver clearance around the bumper screws
        if name.startswith("bumper_"):
            s = s - lib.cyl(PR.M3_HEAD_D / 2 + 0.3, C.BUMPER_H + 1.0, (x, y, zt - 0.5))
    return s


def servo_matrix():
    g = ST.geometry()
    M = np.eye(4)
    M[:3, 0] = (0, 1, 0)       # local x (case length) -> +y
    M[:3, 1] = (0, 0, -1)
    M[:3, 2] = (-1, 0, 0)      # output axis -> -x
    M[:3, 3] = g["shaft"]
    return M


def servo_ear_holes():
    p = PR.params()
    g = ST.geometry()
    c = g["case"]
    hx, hz = p.servo_holes
    yc = 0.5 * (c["y0"] + c["y1"])
    zc = 0.5 * (c["z0"] + c["z1"])
    return [(yc + sy * hx / 2, zc + sz * hz / 2) for sy in (-1, 1) for sz in (-1, 1)]


def steering_dyn(rack):
    """Parts that move with the steering at drag-link travel `rack` (mm)."""
    g = ST.geometry()
    d, phi = ST.drag_offset(rack)
    psi, hb, stud = ST.servo_angle(rack)
    out = []
    sv = B.servo_saver(g["horn_r"])
    Ms = servo_matrix()
    z_s0 = ST.SPLINE_TO_ARM - 3.0     # saver hub start above the output face
    Msaver = Ms @ lib.matrix_from_loc(Pos(0, 0, z_s0)) @ lib.matrix_from_loc(Rot(0, 0, 0))
    # horn arm along local +x of the saver -> world +z at psi = 0; servo local y = world -z, so rotate -90 about z
    Mrot = lib.matrix_from_loc(Rot(0, 0, -90 + math.degrees(-psi) * 1.0))
    Mh = Msaver @ Mrot
    out.append(Inst("servo_saver", lib.loc_from_matrix(Mh) * sv["saver"], "saver_black", mass_kg=0.008, bom="servo_saver",
                    dyn="steer"))
    out.append(Inst("servo_saver_spring", lib.loc_from_matrix(Mh) * sv["saver_spring"], "steel", density=STEEL, dyn="steer"))
    out.append(Inst("stud_servo_horn", _stud("x", hb, (-1, 0, 0), ST.STUD_NECK).shape, "steel", density=STEEL,
                    bom="ball_stud", dyn="steer"))
    cups, rod = SU.link(hb, stud, open_dir_a=(-1, 0, 0), open_dir_b=(0, 0, -1), turnbuckle=False)
    # 15 mm ball-to-ball: a one-piece moulded double ball-cup link (the two cup bosses merge)
    out.append(Inst("servo_link", cups + rod, "cup_black", density=1.15e-6, bom="servo_link", dyn="steer"))
    return out


def driveline_insts():
    p = PR.params()
    L = LY.L()
    out = []
    z = L["z_ax"]
    ma = L["motor_axis"]
    mot = B.motor540()
    for k, v in mot.items():
        out.append(Inst(k, _place(v, ma, (1, 0, 0), (0, 1, 0)), {"motor_can": "motor_can", "motor_endbell": "endbell",
                                                                 "motor_shaft": "steel"}[k],
                        mass_kg=PR.masses()["motor"] if k == "motor_can" else 0.0, bom="motor" if k == "motor_can" else None))
    for k, dz in enumerate((-p.motor_pcd / 2, p.motor_pcd / 2)):
        scr = lib.socket_screw(LY.MOTOR_PLATE_T + 3.5).moved(Rot(0, -90, 0)).moved(Pos(LY.MOTOR_PLATE_X + LY.MOTOR_PLATE_T, ma[1], z + dz))
        out.append(Inst(f"screw_motor_{k}", scr, "bolt", density=STEEL, bom="m3_screw"))
    x_p0 = LY.MOTOR_PLATE_X + LY.MOTOR_PLATE_T + 0.5
    pin = lib.spur_gear(p.module, p.pinion_z, LY.PINION_W - 1.5, bore=p.motor_shaft_d, hub=(p.module * p.pinion_z - 3.0, 1.5))
    out.append(Inst("pinion", _place(pin, (x_p0, ma[1], z), (1, 0, 0)), "steel", density=STEEL, bom="pinion"))
    spur = lib.spur_gear(p.module, p.spur_z, LY.SPUR_W, bore=LY.SPUR_SHAFT_D)
    rm = C.hall_radius()
    for a in (0.0, 180.0):          # spur local x maps to vehicle +z: magnets at the top and bottom
        spur = spur - lib.cyl(1.55, 2.0, (rm * math.cos(math.radians(a)), rm * math.sin(math.radians(a)), LY.SPUR_W - 2.0))
    out.append(Inst("spur", _place(spur, (L["spur_x0"], 0, z), (1, 0, 0), (0, 0, 1)), "spur_white", density=1.14e-6, bom="spur"))
    for k, a in enumerate((90.0, 270.0)):
        yz = (0.0, rm) if k == 0 else (0.0, -rm)
        mg = lib.cyl(1.5, 2.0, (L["spur_x1"] - 2.0, yz[0], z + yz[1]), (1, 0, 0))
        out.append(Inst(f"magnet_{k}", mg, "magnet", mass_kg=0.0001, bom="magnet"))
    # TO-92S hall body (1.5 x 4 x 3) seated against the back wall of its pocket (x = spur_x1 + 2.9)
    hall = lib.rbox(1.5, 4.0, 3.0, r=0.3, c=(L["spur_x1"] + 2.9 - 0.75, 0, z + rm - 0.2))
    out.append(Inst("hall_sensor", hall, "chip", mass_kg=0.0003, bom="hall"))
    shaft_x0, shaft_x1 = L["front_cup_x1"] - 4.0, LY.FRONT_BRG_X + 0.5
    out.append(Inst("spur_shaft", lib.cyl(LY.SPUR_SHAFT_D / 2, shaft_x1 - shaft_x0, (shaft_x0, 0, z), (1, 0, 0)), "steel",
                    density=STEEL, bom="spur_shaft"))
    out.append(Inst("motor_mount", C.motor_mount(), "petg_black", printed=True, print_rot=(0, 90, 0)))
    out.append(Inst("front_bearing_bracket", C.front_bearing_bracket(), "petg_black", printed=True, print_rot=(0, 90, 0)))
    d, D, Bw = PR.BEARING_SMALL
    xbm = LY.MOTOR_PLATE_X + LY.MOTOR_PLATE_T - Bw
    xbf = LY.FRONT_BRG_X - 4.5
    for nm, x in (("brg_motor_plate", xbm), ("brg_front_bracket", xbf)):
        out.append(Inst(nm, _place(lib.bearing(d, D, Bw), (x, 0, z), (1, 0, 0)), "bearing", mass_kg=PR.masses()["bearing_small"],
                        bom="bearing_5x10x4"))
    # cups + propshaft
    out.append(Inst("cup_front", cup((L["front_cup_x1"] - 4.0, 0, z), (-1, 0, 0)), "steel", density=STEEL, bom="outdrive_cup"))
    out.append(Inst("cup_rear", cup((L["pin_shaft_end"], 0, z), (1, 0, 0)), "steel", density=STEEL, bom="outdrive_cup"))
    # ball centres 7.8 mm into the cups: ball (r 2.7) clear of the cup web, cross pin inside the slot
    xa = L["front_cup_x1"] - 7.8
    xb = L["pin_shaft_end"] - 4.0 + 7.8
    prop = lib.rod((xb, 0, z), (xa, 0, z), LY.PROP_D / 2)
    for xx in (xa, xb):
        prop = prop + lib.sphere(2.7, (xx, 0, z)) + lib.rod((xx, 0, z - 3.8), (xx, 0, z + 3.8), 0.9)
    out.append(Inst("propshaft", prop, "steel", density=STEEL, bom="propshaft"))
    # diff
    df = C.diff_housing()
    out.append(Inst("diff_housing_front", df[0], "petg_black", printed=True, print_rot=(0, -90, 0)))
    out.append(Inst("diff_housing_rear", df[1], "petg_black", printed=True, print_rot=(0, 90, 0)))
    dc = L["diff_c"]
    gd = B.gear_diff()
    Md = lib.frame_matrix(dc, (0, 1, 0), (1, 0, 0))
    out.append(Inst("diff_case", lib.loc_from_matrix(Md) * gd["diff_case"], "steel_dark", mass_kg=PR.DIFF_MASS, bom="gear_diff"))
    out.append(Inst("diff_ring", lib.loc_from_matrix(Md) * gd["diff_ring"], "steel", mass_kg=0.0))
    out.append(Inst("diff_pinion", _place(B.diff_pinion(), dc + np.array([LY.DIFF_PINION_BACKOFF, 0, 0]), (-1, 0, 0), (0, 0, 1)), "steel", density=STEEL, bom="gear_diff"))
    dB, DB, BB = PR.BEARING_BIG
    for sg in (1, -1):
        y0 = 11.5 if sg > 0 else -15.5
        out.append(Inst(f"brg_diff_{'L' if sg > 0 else 'R'}", _place(lib.bearing(dB, DB, BB), (dc[0], y0, z), (0, 1, 0)), "bearing",
                        mass_kg=PR.masses()["bearing_big"], bom="bearing_10x15x4"))
    xs = dc[0] + LY.DIFF_SNOUT_LEN
    for nm, x in (("brg_pinion_front", xs - 4.0), ("brg_pinion_rear", dc[0] + L["h_apex_pinion"] + LY.DIFF_PINION_BACKOFF + 2.5)):
        out.append(Inst(nm, _place(lib.bearing(d, D, Bw), (x, 0, z), (1, 0, 0)), "bearing", mass_kg=PR.masses()["bearing_small"],
                        bom="bearing_5x10x4"))
    return out


def cup(face, opening):
    """Outdrive cup: front face (the shaft side) at `face`, opening (dogbone side) along `opening`; it slides
    4 mm over the 5 mm shaft end."""
    o = np.asarray(opening, float)
    f = np.asarray(face, float)
    base = f - o * 4.0
    s = lib.revolve_profile([(0, 0), (LY.CUP_D / 2 - 0.5, 0), (LY.CUP_D / 2, 0.5), (LY.CUP_D / 2, LY.CUP_L - 0.5),
                             (LY.CUP_D / 2 - 0.5, LY.CUP_L), (0, LY.CUP_L)])
    s = s - lib.cyl(2.505, 4.01, (0, 0, -0.01)) - lib.cyl(2.85, LY.CUP_L - 5.0 + 0.02, (0, 0, 5.0))
    from build123d import Box
    s = s - Pos(0, 0, LY.CUP_L - 1.5) * Box(1.8, LY.CUP_D + 1, 4.2)
    return _place(s, base, o)


def _pair_route(centre, half_sep):
    """Two parallel cable routes either side of a centre line, offset along its horizontal normal (carried over
    vertical runs, kept continuous), so twin leads never cross."""
    P = [np.asarray(p, float) for p in centre]
    n_prev, offs = None, []
    for k in range(len(P)):
        t = P[min(k + 1, len(P) - 1)] - P[max(k - 1, 0)]
        n = np.cross((0.0, 0.0, 1.0), t)
        if np.linalg.norm(n) < 1e-6 * max(1.0, np.linalg.norm(t)):
            n = n_prev
        else:
            n = n / np.linalg.norm(n)
            if n_prev is not None and n @ n_prev < 0:
                n = -n
        offs.append(n)
        n_prev = n
    return [[p + s * half_sep * n for p, n in zip(P, offs)] for s in (-1.0, 1.0)]


MOTOR_LEAD_Z = 5.5         # motor lead centre above the top copper: over the tallest part under the fan (L1 2.8) +1.5
MOT_B_LANE_Y = 5.3         # board y (down) of the MOT_B lane: clear of the J12 plug (y <= 3.3)
MOT_A_LANE_Y = 9.3         # MOT_A lane, 4 mm further in (two 2.4 mm leads, 1.6 mm apart); passes over L1 (2.8 high)
PIGTAIL_SEP = 6.5          # battery pigtail centres apart where they cross (2 x 2.1 radius + 2.3 mm)
HALL_LEAD_Z = 56.0         # hall lead height: over the motor can (50.4) and under the interior floor (64)
FAN_SCREW_SHORT = 0.5      # fan screw tip stops 0.5 mm above the fan's outlet face


def wiring_insts():
    """Battery leads -> in-line XT60 pair (lying on the battery strap) -> pigtail to the board's BAT+/BAT- pads;
    motor leads (end-bell tabs -> MOT_A/MOT_B pads, in under the fan); servo lead (grommet -> over the servo and the
    driveline -> J5); hall lead (spur bracket -> J8); fan lead (frame -> J12). Routed off every moving part."""
    p = PR.params()
    L = LY.L()
    out = []
    c = L["board_c"]
    top = c[2] + BD.top_z()
    hdr_top = top + BD.HEADER_H
    W = lambda name, pts, r, mat: out.append(Inst(name, lib.tube_polyline(pts, r), mat, density=4.0e-6))
    pad = lambda key, dz=0.0: np.append(BD.vehicle_xy(key, c), top + dz)
    # --- battery: leads to the male XT60, mated female, pigtail to the pads
    ex, sp = B.battery_lead_exit()
    ex = ex + L["batt_c"]
    bl, bw, bh = p.batt
    xw, t_xt = PR.XT60_BODY[0], PR.XT60_BODY[1]
    mate = np.array([L["batt_c"][0] + 16.0, L["batt_c"][1] + 6.0, L["batt_c"][2] + bh + 1.0 + t_xt / 2])   # on the strap
    Mm = lib.frame_matrix(tuple(mate), (1, 0, 0), (0, 0, 1))
    Mf = lib.frame_matrix(tuple(mate), (-1, 0, 0), (0, 0, 1))
    out.append(Inst("xt60_male", lib.loc_from_matrix(Mm) * B.xt60(True), "xt60", mass_kg=0.004, bom="xt60"))
    out.append(Inst("xt60_female", lib.loc_from_matrix(Mf) * B.xt60(False), "xt60", mass_kg=0.004, bom="xt60"))
    m_end = mate + (PR.XT60_BODY[2], 0, 0)
    centre = [ex, ex + (5.0, 0, 0), ex + (9.0, 0, 7.0), (ex[0] + 2.0, ex[1] + 5.0, mate[2] + 2.0),
              m_end + (12.0, 0, 0), m_end + (6.0, 0, 0), m_end]
    for k, pts in enumerate(_pair_route(centre, sp)):
        W(f"battery_lead_{k}", pts, PR.BATT_LEAD_D / 2, "wire_red" if k else "wire_black")
    f_end = mate - (PR.XT60_BODY[2], 0, 0)
    for k, (key, o) in enumerate((("BAT-", -sp), ("BAT+", sp))):
        e = f_end + (0, o, 0)
        q = pad(key)
        # straight off the plug, up over the strap and the propshaft, then straight down onto the pad
        if key == "BAT+":     # the + lead rides over the - lead (PIGTAIL_SEP between centres)
            mid = [(e[0] - 4.5, e[1] + 1.0, e[2] + 1.5 + PIGTAIL_SEP), (q[0], -2.0, top + 22.0 + PIGTAIL_SEP),
                   (q[0], q[1] - 12.0, top + 20.0)]
        else:     # the - lead first runs back along the strap, then crosses under the + lead
            mid = [(e[0] - 12.0, e[1] + 1.0, e[2] + 1.0), (q[0] + 2.0, q[1] - 12.0, top + 20.0)]
        W(f"battery_pigtail_{k}", [e, e - (6.0, 0, 0)] + mid + [q + (0, 0, 10.0), q + (0, 0, PR.BATT_LEAD_D / 2)],
          PR.BATT_LEAD_D / 2, "wire_red" if key == "BAT+" else "wire_black")
    # --- motor leads: tab tips (end bell, +-y) -> MOT pads under the fan (fan frame at top + FAN_GAP). The 10 mm bulk
    # capacitors C1-C3 stand along the board's -y edge (vehicle +y) and the J5-J7 header row along its +y edge, so
    # both leads come in over the board's front edge in two lanes (board y MOT_B_LANE_Y / MOT_A_LANE_Y), between the
    # J12 plug and L1, over the FETs and under the fan, then turn onto their pads.
    ma = L["motor_axis"]
    eb_x = ma[0] - p.motor_l - 3.0
    tip_r = PR.MOTOR_ENDBELL_D / 2 + 5.0
    zw = top + MOTOR_LEAD_Z                              # wire centre: over the parts (<= 2.8), under the fan
    xb_front = c[0] + p.board[0] / 2                     # board front edge (vehicle x)
    for k, (s_, key, lane) in enumerate(((1, "MOT_B", MOT_B_LANE_Y), (-1, "MOT_A", MOT_A_LANE_Y))):
        tab = np.array([eb_x, ma[1] + s_ * tip_r, ma[2]])
        q = pad(key)
        yl = BD.vehicle_xy((0.0, lane), c)[1]
        mid = [(tab[0] - 6.5, tab[1] - s_ * 1.5, zw + 3.0), (xb_front + 4.0, yl + s_ * 4.0, zw + 1.0), (xb_front - 4.0, yl, zw),
               (q[0] + 6.0, yl, zw), (q[0], yl + 4.0 * (1 if q[1] > yl else -1), zw)]
        W(f"wire_motor_{k}", [tab, tab + (0, s_ * 3.0, 0)] + mid + [q + (0, 0, 4.0), q + (0, 0, 1.2)], 1.2,
          "wire_red" if k == 0 else "wire_black")

    # --- plugs on the headers: 2.54 mm crimp housings over the pins, the leads leave their tops
    def plug(key, n, rot, name):
        hx, hy, rot, n = BD.header_centre(key)
        xy = BD.vehicle_xy((hx, hy), c)
        z0 = top + BD.HEADER_BASE
        out.append(Inst(name, B.dupont(n).moved(Rot(0, 0, rot)).moved(Pos(xy[0], xy[1], z0)), "cup_black",
                        mass_kg=0.0005, bom="dupont"))
        return np.array([xy[0], xy[1], z0 + B.DUPONT_L])

    # --- servo lead: grommet face (-y end of the case, near its bottom) -> J5 (pins along the board x: rot 90)
    g = ST.geometry()
    cc = g["case"]
    gx = cc["x1"] - 4.0                                  # grommet 4 mm from the case bottom (servo(): -H + 4)
    start = np.array([gx, cc["y0"] - 2.5, g["shaft"][2]])
    j5 = plug("J5", 3, 90, "plug_servo")
    W("wire_servo", [start, start + (0, -5.0, 0), start + (-1.0, -7.0, 8.0), (cc["x1"] - 12.0, -6.0, cc["z1"] + 6.0),
                     (10.0, -3.0, 50.5), (-20.0, -3.0, 54.0), (-50.0, -3.0, 56.5),   # over the hall arm (top z 52.5)
                     (-90.0, -1.0, 56.0),
                     (-125.0, 4.0, 54.0), (j5[0], j5[1], j5[2] + 10.0), j5 + (0, 0, 3.0), j5], 1.0, "wire_black")
    # --- hall lead: from the top of the hall pocket on the bearing bracket -> J8, kept out of the fan's air column
    rm = C.hall_radius()
    h0 = np.array([L["spur_x1"] + 2.15, 0.0, L["z_ax"] - 0.2 + rm + 1.5])     # top of the hall body (in its channel)
    j8 = plug("J8", 3, 90, "plug_hall")
    fx = C.fan_mount_dims()["f0"][0] - BD.FAN_SIZE[0] / 2 - 10.0               # behind the fan's air column
    W("wire_hall", [h0, h0 + (0, 0, 7.0), (h0[0] - 10.0, 6.0, h0[2] + 12.0), (-80.0, 10.0, HALL_LEAD_Z),
                    (-125.0, 10.0, HALL_LEAD_Z), (fx, 12.0, HALL_LEAD_Z), (j8[0] + 4.0, j8[1] - 12.0, j8[2] + 9.0),
                    (j8[0], j8[1], j8[2] + 6.0), j8 + (0, 0, 2.0), j8], 0.8, "wire_white")
    # --- fan + its lead to J12
    fd = C.fan_mount_dims()
    f0 = fd["f0"]
    fan = B.fan30()
    for k, v in fan.items():
        out.append(Inst(k, v.moved(Pos(*f0)), "fan_black", mass_kg=0.006 if k == "fan_frame" else 0.0,
                        bom="fan30" if k == "fan_frame" else None))
    for k, (sx, sy) in enumerate(((1, 1), (1, -1), (-1, 1), (-1, -1))):
        x, y = f0[0] + sx * BD.FAN_HOLE_PITCH / 2, f0[1] + sy * BD.FAN_HOLE_PITCH / 2
        L_s = C.FAN_RING_T + BD.FAN_SIZE[2] - FAN_SCREW_SHORT
        out.append(Inst(f"screw_fan_{k}", lib.socket_screw(L_s).moved(Pos(x, y, fd["z_top"] + C.FAN_RING_T)), "bolt",
                        density=STEEL, bom="fan_screw"))
    j12 = plug("J12", 2, 0, "plug_fan")
    lead0 = np.array([f0[0] + BD.FAN_SIZE[0] / 2, f0[1] - 6.0, f0[2] + 2.0])     # lead exits the frame side
    W("wire_fan", [lead0, lead0 + (2.0, 0, 0), (j12[0] - 0.5, j12[1] - 2.0, j12[2] + 4.0), j12 + (0, 0, 2.0), j12],
      0.6, "wire_red")
    # lead ends seated in their connector boots / housings / the fan frame grommet: the connector shape is cut from the
    # lead, so the two touch over the seat instead of overlapping
    conns = [it for it in out if it.name.startswith(("xt60_", "plug_", "fan_frame"))]
    for it in out:
        if not it.name.startswith(("wire_", "battery_lead", "battery_pigtail")):
            continue
        for cn in conns:
            bb_a, bb_b = it.shape.bounding_box(), cn.shape.bounding_box()
            if bb_a.min.X <= bb_b.max.X and bb_b.min.X <= bb_a.max.X and bb_a.min.Y <= bb_b.max.Y and \
                    bb_b.min.Y <= bb_a.max.Y and bb_a.min.Z <= bb_b.max.Z and bb_b.min.Z <= bb_a.max.Z:
                it.shape = max((it.shape - cn.shape).solids(), key=lambda q: q.volume)
    return out


# ------------------------------------------------------------------------------------------------ corners
def corner_insts():
    p = PR.params()
    out = []
    wh = B.wheel()
    for axle in ("front", "rear"):
        h = p.hp[axle]
        a = axle[0].upper()
        lca, uca = SU.lower_arm(axle), SU.upper_arm(axle)
        lcap, ucap = SU.lower_arm_cap(axle), SU.upper_arm_cap(axle)
        upr = SU.upright(axle)
        ax = SU.axle_shaft(axle)
        W = h["wheel_centre"]
        TO = h["tie_rod_outer"] if axle == "front" else h["toe_link_outer"]
        d, D, Bw = PR.BEARING_SMALL
        yb0, yb1 = SU.bearing_y(axle)
        hsu = lib.ball_stud_height(SU.STUD_NECK_UP)
        Mw = lib.frame_matrix(W, (0, 1, 0), (1, 0, 0))
        parts_l = {
            "lca": [("lca", lca, "petg_grey", True, None), ("lca_cap", lcap, "petg_grey", True, None),
                    ("stud_damper_low", _stud("x", h["damper_lower"], (1, 0, 0), ST.STUD_NECK).shape, "steel", False, "ball_stud")],
            "uca": [("uca", uca, "petg_grey", True, None), ("uca_cap", ucap, "petg_grey", True, None)],
            "upright": [("upright", upr, "petg_black", True, None), ("axle", ax, "steel", False, "axle"),
                        ("brg_out", _place(lib.bearing(d, D, Bw), (W[0], yb1 - Bw, W[2]), (0, 1, 0)), "bearing", False, "bearing_5x10x4"),
                        ("brg_in", _place(lib.bearing(d, D, Bw), (W[0], yb0, W[2]), (0, 1, 0)), "bearing", False, "bearing_5x10x4"),
                        ("hex", _place(B.hex_hub(), (W[0], W[1], W[2]), (0, 1, 0), (1, 0, 0)), "alu_blue", False, "hex"),
                        ("rim", lib.loc_from_matrix(Mw) * wh["rim"], "rim", False, "wheel"),
                        ("tyre", lib.loc_from_matrix(Mw) * wh["tyre"], "rubber", False, "tyre"),
                        ("nut", _place(B.wheel_nut(), (W[0], W[1] + 2.6, W[2]), (0, 1, 0)), "alu_blue", False, "wheel_nut"),
                        ("stud_low", _stud("x", h["lca_outer"], (0, 0, -1), SU.STUD_NECK_UP).shape, "steel", False, "ball_stud"),
                        ("stud_up", _stud("x", h["uca_outer"], (0, 0, 1), SU.STUD_NECK_UP).shape, "steel", False, "ball_stud"),
                        ("stud_link", _stud("x", TO, (0, 0, -1), ST.STUD_NECK).shape, "steel", False, "ball_stud")],
        }
        for side in ("left", "right"):
            cn = a + side[0].upper()
            for member, lst in parts_l.items():
                for nm, s, mat, printed, bom in lst:
                    mass, dens = None, None
                    if nm == "rim":
                        mass = PR.masses()["wheel"]
                    elif nm == "tyre":
                        mass = PR.masses()["tyre"]
                    elif nm.startswith("brg"):
                        mass = PR.masses()["bearing_small"]
                    elif not printed:
                        dens = ALU if mat == "alu_blue" else STEEL
                    out.append(Inst(f"{nm}_{cn}", _side(s, side), mat, printed=printed, group=(cn, member), mass_kg=mass,
                                    density=dens, bom=bom,
                                    print_rot=(90, 0, 0) if nm == "upright" else ((180, 0, 0) if nm == "uca_cap" else (0, 0, 0))))
    out += corner_dyn({c: 0.0 for c in CORNERS}, 0.0)
    return out


def corner_dyn(bumps: dict, rack: float, envelope=False):
    """Pose-dependent corner parts: dampers, tie rods / toe links, dogbones."""
    p = PR.params()
    out = []
    L = LY.L()
    for cn, (axle, side) in CORNERS.items():
        h = p.hp[axle]
        sg = 1.0 if side == "left" else -1.0
        m = np.array([1.0, sg, 1.0])
        bump = bumps.get(cn, 0.0)
        T, TI, TO = kin.pose(axle, side, bump, rack if axle == "front" else 0.0)
        Ml = kin.arm_M(axle, side, "lca", T)
        DL = (Ml @ np.r_[h["damper_lower"] * m, 1])[:3]
        DU = h["damper_upper"] * m
        if not envelope:
            dmp = B.damper(round(float(np.linalg.norm(DU - DL)), 2))
            Md = lib.frame_matrix(DL, DU - DL, (1, 0, 0))
            for k, v in dmp.items():
                out.append(Inst(f"{k}_{cn}", lib.loc_from_matrix(Md) * v,
                                {"damper_body": "alu_red", "damper_rod_end": "cup_black", "damper_shaft": "chrome",
                                 "damper_spring": "spring"}[k], mass_kg=PR.DAMPER_MASS if k == "damper_body" else 0.0,
                                bom="damper" if k == "damper_body" else None, dyn="damper", group=(cn, "damper")))
        if axle == "front":
            TIc = ST.tie_rod_inner(rack, side)
        else:
            TIc = TI
        cups, rod = SU.link(TIc, TO, (0, 0, 1), (0, 0, 1))
        nm = "tierod" if axle == "front" else "toelink"
        for k, cs in enumerate(cups.solids()):
            out.append(Inst(f"{nm}_cup{k}_{cn}", cs, "cup_black", density=1.15e-6, bom="ball_cup", dyn="link", group=(cn, "link")))
        out.append(Inst(f"{nm}_rod_{cn}", rod, "steel", density=STEEL, bom="turnbuckle", dyn="link", group=(cn, "link")))
        if axle == "rear":
            W = h["wheel_centre"]
            y_in = SU.bearing_y(axle)[0] - 1.0
            cup_ball = np.array([W[0], y_in - LY.CUP_L + 3.0, W[2]]) * m
            cb = (T @ np.r_[cup_ball, 1])[:3]
            ob = np.array([L["diff_c"][0], sg * (PR.DIFF_CASE_L / 2 + 8.0 - 3.0), L["z_ax"]])
            out.append(Inst(f"dogbone_{cn}", SU.dogbone(ob, cb), "steel_dark", density=STEEL, bom="dogbone", dyn="dogbone",
                            group=(cn, "dogbone")))
    return out


# ------------------------------------------------------------------------------------------------ all
def _load(key):
    idx = CACHE / f"assembly_{key}.pkl"
    if not idx.exists():
        return None
    insts = []
    for d in pickle.loads(idx.read_bytes()):
        insts.append(Inst(**{**d, "shape": import_brep(str(CACHE / key / f"{d['name']}.brep"))}))
    return insts


def _save(key, insts):
    empty = [it.name for it in insts if it.shape is None or it.shape.wrapped is None]
    if empty:
        raise ValueError(f"empty shapes: {empty}")
    (CACHE / key).mkdir(parents=True, exist_ok=True)
    meta = []
    for it in insts:
        export_brep(it.shape, str(CACHE / key / f"{it.name}.brep"))
        d = dict(it.__dict__)
        d.pop("shape")
        meta.append(d)
    (CACHE / f"assembly_{key}.pkl").write_bytes(pickle.dumps(meta))


def build_all(use_cache=True):
    """All instances. Chassis + corners and the body are cached separately (chassis key ignores the body-only
    modules), so body work does not rebuild the chassis."""
    from . import body as BO
    nobody = bool(os.environ.get("RC_NO_BODY"))      # fast iteration on the chassis (body skipped)
    CACHE.mkdir(parents=True, exist_ok=True)
    kc = "chassis_" + source_hash(chassis_only=True)
    ch = _load(kc) if use_cache else None
    if ch is None:
        ch = chassis_insts() + corner_insts()
        _save(kc, ch)
    if nobody:
        return ch
    kb = "body_" + source_hash()
    bo = _load(kb) if use_cache else None
    if bo is None:
        bo = BO.body_insts()
        _save(kb, bo)
    return ch + bo


def posed(insts, bumps: dict, rack: float):
    """Instances at a pose: corner members moved by kin, pose-dependent parts rebuilt, steering parts moved."""
    p = PR.params()
    out = []
    Ts = {cn: kin.pose(ax, sd, bumps.get(cn, 0.0), rack if ax == "front" else 0.0)[0] for cn, (ax, sd) in CORNERS.items()}
    d, phi = ST.drag_offset(rack)
    g = ST.geometry()
    for it in insts:
        if it.dyn in ("damper", "link", "dogbone") or it.name in ("servo_saver", "servo_saver_spring", "stud_servo_horn",
                                                                  "servo_link"):
            continue
        if it.group and it.group[1] in ("upright", "lca", "uca"):
            cn, member = it.group
            ax, sd = CORNERS[cn]
            M = Ts[cn] if member == "upright" else kin.arm_M(ax, sd, member, Ts[cn])
            out.append(Inst(**{**it.__dict__, "shape": it.shape.moved(lib.loc_from_matrix(M))}))
        elif it.dyn == "steer":
            if it.name.startswith("bellcrank") or it.name.startswith("screw_bellcrank"):
                sg = 1.0 if "_L" in it.name else -1.0
                piv = g["pivot"] * np.array([1, sg, 1])
                # parallelogram: both cranks turn by the same phi about their own pivots
                M = lib.matrix_from_loc(Pos(*piv)) @ lib.matrix_from_loc(Rot(0, 0, math.degrees(phi))) @ lib.matrix_from_loc(Pos(*(-piv)))
                out.append(Inst(**{**it.__dict__, "shape": it.shape.moved(lib.loc_from_matrix(M))}))
            else:
                out.append(Inst(**{**it.__dict__, "shape": it.shape.moved(Pos(*d))}))
        else:
            out.append(it)
    out += steering_dyn(rack)
    out += corner_dyn(bumps, rack)
    return out
