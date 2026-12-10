"""Bought parts with their real shapes (mm). Each builder returns a dict {sub-part key: solid} in a local frame
documented on the function; the assembly places them. Dimensions: spec/rc.yaml or rc.cad.params (cited)."""
from __future__ import annotations

import math

import numpy as np
from build123d import Axis, Box, Plane, Pos, Rot, fillet, chamfer

from . import lib
from . import params as PR


# ------------------------------------------------------------------------------------------------ 540 motor
def motor540() -> dict:
    """540 can motor. Local: axis +z, front face at z=0, can toward -z, shaft toward +z. Mount holes on x."""
    p = PR.params()
    R, L = p.motor_d / 2, p.motor_l
    can = lib.revolve_profile([(0, 0), (R - 1.2, 0), (R, -1.2), (R, -L + 0.8), (R - 0.8, -L), (0, -L)])
    # cooling vents near the rear of the can, two can flats-style indents (crimp tabs) at the end bell joint
    for k in range(4):
        a = math.radians(45 + 90 * k)
        slot = lib.rbox(10.0, 3.2, 6.0, r=1.5).rotate(Axis.Z, math.degrees(a)).moved(
            Pos(R * math.cos(a), R * math.sin(a), -L + 7.0))
        can = can - slot
    for dx in (-p.motor_pcd / 2, p.motor_pcd / 2):
        can = can - lib.cyl(1.25, 4.0, (dx, 0, -4.0))
    boss = lib.revolve_profile([(0, -0.1), (PR.MOTOR_BOSS_D / 2, -0.1), (PR.MOTOR_BOSS_D / 2, PR.MOTOR_BOSS_H - 0.3),
                                (PR.MOTOR_BOSS_D / 2 - 0.3, PR.MOTOR_BOSS_H), (0, PR.MOTOR_BOSS_H)])
    can = can + boss
    eb_r = PR.MOTOR_ENDBELL_D / 2
    eb = lib.revolve_profile([(0, -L), (eb_r, -L), (eb_r, -L - PR.MOTOR_ENDBELL_L + 1.0),
                              (eb_r - 1.0, -L - PR.MOTOR_ENDBELL_L), (0, -L - PR.MOTOR_ENDBELL_L)])
    for s in (-1, 1):   # brush hoods and solder tabs
        hood = lib.rbox(6.0, 8.0, 5.5, r=1.0, c=(s * (eb_r + 1.5), 0, -L - 3.0))
        eb = eb + hood
        tab = Pos(s * (eb_r + 3.0), 0, -L - 3.0) * Box(4.0, PR.MOTOR_TAB_W, 0.5)
        tab = tab - lib.cyl(0.9, 2, (s * (eb_r + 3.8), 0, -L - 4.0))
        eb = eb + tab
    eb = eb - lib.cyl(2.5, 2.0, (0, 0, -L - PR.MOTOR_ENDBELL_L - 0.5))
    shaft_bore = lib.cyl(p.motor_shaft_d / 2 + 0.02, L + PR.MOTOR_ENDBELL_L + PR.MOTOR_BOSS_H + 2, (0, 0, -L - PR.MOTOR_ENDBELL_L - 1))
    can, eb = can - shaft_bore, eb - shaft_bore      # bushing bores: the shaft runs through can and end bell
    shaft = lib.cyl(p.motor_shaft_d / 2, PR.MOTOR_SHAFT_EXT + L + 2.0, (0, 0, -L - 2.0))
    return {"motor_can": can, "motor_endbell": eb, "motor_shaft": shaft}


# ------------------------------------------------------------------------------------------------ servo
def servo() -> dict:
    """Standard servo (MG996R class). Local: output axis +z, output face at z=0, case below (z<0), shaft at the
    origin, case along +x (shaft SERVO_SHAFT_OFF from the -x end), width along y."""
    p = PR.params()
    L, W, H = p.servo
    x0 = -PR.SERVO_SHAFT_OFF
    case = lib.rbox(L, W, H, r=1.2, c=(x0 + L / 2, 0, -H / 2))
    case = fillet(case.edges().group_by(Axis.Z)[-1], 0.8)
    # top cover step (cover is a separate moulding on real servos) and a raised gear-train bulge
    bulge = lib.rbox(L * 0.55, W - 2.0, 2.0, r=3.0, c=(x0 + L * 0.3, 0, 0.9))
    ear_z = -H + PR.SERVO_EAR_Z
    ears = lib.rbox(L + 2 * PR.SERVO_EAR_LEN, W - 1.0, PR.SERVO_EAR_T, r=1.0, c=(x0 + L / 2, 0, ear_z + PR.SERVO_EAR_T / 2))
    hx, hy = p.servo_holes
    for sx in (-1, 1):
        for sy in (-1, 1):
            ears = ears - lib.cyl(2.2, 4, (x0 + L / 2 + sx * hx / 2, sy * hy / 2, ear_z - 1))
        ears = ears - Pos(x0 + L / 2 + sx * (L / 2 + PR.SERVO_EAR_LEN), 0, ear_z) * Box(4.4, 1.6, 6)   # ear slots
    body = case + bulge + ears
    # wire exit grommet on the -x end, label recess on the side
    body = body + lib.rbox(3.0, 7.0, 4.0, r=1.0, c=(x0 - 1.0, 0, -H + 4.0))
    body = body - lib.rbox(L * 0.6, 0.6, H * 0.35, r=1.0, c=(x0 + L * 0.5, W / 2, -H * 0.55))
    turret = lib.revolve_profile([(0, -0.1), (PR.SERVO_TURRET_D / 2, -0.1), (PR.SERVO_TURRET_D / 2, PR.SERVO_TURRET_H - 0.4),
                                  (PR.SERVO_TURRET_D / 2 - 0.4, PR.SERVO_TURRET_H), (0, PR.SERVO_TURRET_H)]).moved(Pos(0, 0, 1.8))
    spl = lib.prism(lib.involute_outline(PR.SERVO_SPLINE_D / 25.0, 25, n_flank=2, n_tip=1, n_root=1),
                    PR.SERVO_SPLINE_H, z0=1.8 + PR.SERVO_TURRET_H)
    return {"servo_case": body + turret, "servo_spline": spl}


def servo_saver(radius) -> dict:
    """Servo saver (Tamiya 51000 class): hub on the spline, spring-loaded collar, arm to the ball hole at `radius`.
    Local: axis +z from z=0 (on the spline), arm along +x."""
    bore = PR.SERVO_SPLINE_D / 2 + PR.SERVO_SPLINE_D / 25.0 + 0.05      # spline tip radius + 0.05
    hub = lib.cyl(5.2, 6.0, (0, 0, 0)) - lib.cyl(bore, 7, (0, 0, -0.5))
    spring_c = lib.cyl(6.4, 2.2, (0, 0, 0.6)) - lib.cyl(5.25, 3, (0, 0, 0.4))   # below the arm (z >= 3)
    arm = lib.prism(lib.slot2d((0, 0), (radius, 0), 3.4), 3.0, z0=6.0 - 3.0) - lib.cyl(1.6, 8, (radius, 0, 1))
    arm = arm - lib.cyl(bore, 10, (0, 0, -1))
    return {"saver": hub + arm, "saver_spring": spring_c}


# ------------------------------------------------------------------------------------------------ battery
def battery() -> dict:
    """2S hardcase shorty. Local: bottom centre at origin, length along +x (lead exits at +x), width y, height z.
    The 12 AWG leads and the XT60 plug are routed in vehicle coordinates by the assembly (wiring_insts)."""
    p = PR.params()
    L, W, H = p.batt
    case = lib.rbox(L, W, H, r=PR.BATT_CORNER_R, c=(0, 0, H / 2))
    case = fillet(case.edges().filter_by(Axis.Z, reverse=True), 1.5)
    case = case - lib.rbox(L * 0.7, W * 0.6, 0.5, r=2.0, c=(-L * 0.05, 0, H - 0.2))     # label recess
    case = case - lib.rbox(0.6, W * 0.7, H * 0.5, r=1.0, c=(-L / 2, 0, H / 2))          # end-cap seam
    # lead exit boot + balance lead
    boot = lib.rbox(2.5, 16.0, 6.0, r=1.2, c=(L / 2 + 1.25, 0, H * 0.6))      # moulded onto the end cap
    # balance lead starts inside the boot and is trimmed by it: square seat, contact without overlap
    bal = lib.tube_polyline([(L / 2 + 1.0, 6.4, H * 0.6), (L / 2 + 7.0, 6.4, H * 0.6), (L / 2 + 12.0, 9.0, H * 0.5),
                             (L / 2 + 16.0, 12.0, H * 0.45)], 1.4) - boot
    return {"battery_case": case, "battery_boot": boot, "battery_balance": bal}


def battery_lead_exit() -> tuple:
    """(boot face centre, lead spacing) in the battery's local frame."""
    L, W, H = PR.params().batt
    return np.array([L / 2 + 2.5, 0.0, H * 0.6]), 2.6       # 4.2 mm leads side by side, 1 mm apart


# ------------------------------------------------------------------------------------------------ wheel + tyre
RIM_SPOKE_W = 3.0   # spoke width (printed PETG: 2.5 x print.min_wall)
RIM_PAIR_DEG = 11.0 # half angle between the two spokes of a pair (car.cad.params.WHEEL_PAIR_DEG)
RIM_WINDOW_R0, RIM_SLOT_R0, RIM_WINDOW_FILLET = 11.5, 15.0, 0.9   # inner radius of the windows / of the slots, corner radius
RIM_HUB_R = 8.6     # hub boss round the 12 mm hex (corners r 6.93): 1.7 mm wall, clear of the upright's ball-stud bosses
def wheel() -> dict:
    """Wheel rim (axis +z, z=0 = wheel centre plane = hub mounting face, +z outboard; 12 mm hex pocket on the
    inboard side z<0) and tyre."""
    p = PR.params()
    w = p.wheel_w
    rb = PR.RIM_BEAD_D / 2
    rf = PR.RIM_FLANGE_D / 2
    t = PR.RIM_BARREL_T
    prof = [(rb - t, -w / 2 + 1.2), (rb - 0.5, -w / 2), (rf, -w / 2), (rf, -w / 2 + 1.0), (rb, -w / 2 + 2.0),
            (rb, w / 2 - 2.0), (rf, w / 2 - 1.0), (rf, w / 2), (rb - 0.5, w / 2), (rb - t, w / 2 - 1.2)]
    rim = lib.revolve_profile(prof)
    # face: dished spoke disc from the hub to the outer lip
    face = lib.revolve_profile([(8.0, 1.0), (rb - t + 0.2, w / 2 - 3.0), (rb - t + 0.2, w / 2 - 1.2), (8.0, 4.0)])
    hub = lib.revolve_profile([(2.6, -PR.HEX_LEN), (RIM_HUB_R, -PR.HEX_LEN), (RIM_HUB_R, 3.0), (RIM_HUB_R - 0.6, 4.2), (2.6, 4.2)])
    disc = face + hub
    # five twin spokes (the car's wheel at 1:10: ten spokes in pairs, a slot inside each pair, a window between
    # pairs); every spoke RIM_SPOKE_W wide all the way out
    n = PR.RIM_SPOKES
    hw = RIM_SPOKE_W / 2
    r1 = rb - t - 2.6

    def window(a, half, r0):
        """Window centred on angle a between two spoke flanks `half` rad either side of it, from r0 to r1."""
        pts = []
        for r, sg in ((r1, 1.0), (r0, -1.0)):
            h = half - math.asin(hw / r)
            pts += [(r * math.cos(a + sg * (-h + 2 * h * i / 8)), r * math.sin(a + sg * (-h + 2 * h * i / 8))) for i in range(9)]
        return lib.prism(lib.round_poly(pts, RIM_WINDOW_FILLET, 3), 12.0, z0=-2.0)
    pair = math.radians(RIM_PAIR_DEG)
    for k in range(n):
        a = 2 * math.pi * k / n
        disc = disc - window(a, pair, RIM_SLOT_R0) - window(a + math.pi / n, math.pi / n - pair, RIM_WINDOW_R0)
    hexr = (p.hex_af + 0.05) / math.sqrt(3)
    disc = disc - lib.prism([(hexr * math.cos(a), hexr * math.sin(a)) for a in np.linspace(0, 2 * math.pi, 7)[:-1]],
                            PR.HEX_LEN + 0.01, z0=-PR.HEX_LEN - 0.005)
    disc = disc - lib.cyl(5.0, 2.0, (0, 0, 2.6))       # wheel-nut recess
    rim = rim + disc
    # tyre: carcass with rounded shoulders + 2 circumferential grooves + shoulder sipes
    R = p.wheel_r
    tyre = lib.revolve_spline([("l", [(rb, -w / 2 + 0.6), (rb, w / 2 - 0.6), (rb + 3.0, w / 2)]),
                               ("s", [(rb + 3.0, w / 2), (R - 0.8, w / 2 - 0.6), (R, w / 2 - 3.0)]),
                               ("l", [(R, w / 2 - 3.0), (R, -w / 2 + 3.0)]),
                               ("s", [(R, -w / 2 + 3.0), (R - 0.8, -w / 2 + 0.6), (rb + 3.0, -w / 2)]),
                               ("l", [(rb + 3.0, -w / 2), (rb, -w / 2 + 0.6)])])
    for zg in (-w / 6, w / 6):
        tyre = tyre - lib.revolve_profile([(R - 1.0, zg - 0.8), (R + 1, zg - 0.8), (R + 1, zg + 0.8), (R - 1.0, zg + 0.8)])
    for k in range(PR.TYRE_SIPES):
        a = 360.0 * k / PR.TYRE_SIPES
        for s in (-1, 1):
            sipe = Pos(R, 0, s * (w / 2 - 3.2)) * Box(2.0, 1.0, 5.2)
            tyre = tyre - sipe.rotate(Axis.Z, a + (s * 360.0 / PR.TYRE_SIPES / 4))
    tyre = tyre - rim          # the bead wraps the rim flanges (the rubber takes the rim's shape)
    return {"rim": rim, "tyre": tyre}


def tyre_envelope() -> object:
    """Smooth outer envelope of the tyre (no tread cuts) for fast swept-clearance distances (conservative)."""
    p = PR.params()
    w, R, rb = p.wheel_w, p.wheel_r, PR.RIM_BEAD_D / 2
    return lib.revolve_spline([("l", [(rb - 2.0, -w / 2), (rb - 2.0, w / 2), (rb + 3.0, w / 2)]),
                               ("s", [(rb + 3.0, w / 2), (R - 0.8, w / 2 - 0.6), (R, w / 2 - 3.0)]),
                               ("l", [(R, w / 2 - 3.0), (R, -w / 2 + 3.0)]),
                               ("s", [(R, -w / 2 + 3.0), (R - 0.8, -w / 2 + 0.6), (rb + 3.0, -w / 2)]),
                               ("l", [(rb + 3.0, -w / 2), (rb - 2.0, -w / 2)])])


def hex_hub() -> object:
    """12 mm aluminium hex with 2 mm pin slot; local axis +z, z in [-HEX_LEN, 0] (outboard face at 0)."""
    p = PR.params()
    r = p.hex_af / math.sqrt(3)
    hx = lib.prism([(r * math.cos(a), r * math.sin(a)) for a in np.linspace(0, 2 * math.pi, 7)[:-1]], PR.HEX_LEN,
                   z0=-PR.HEX_LEN)
    hx = hx & lib.revolve_profile([(0, -PR.HEX_LEN), (p.hex_af / 2 + 0.3, -PR.HEX_LEN), (r, -PR.HEX_LEN + 0.5),
                                   (r, -0.5), (p.hex_af / 2 + 0.3, 0), (0, 0)])
    hx = hx - lib.cyl(PR.AXLE_D / 2 + 0.02, 10, (0, 0, -6))
    hx = hx - Pos(0, 0, -PR.HEX_LEN + 1.0) * Box(PR.HEX_PIN_D + 0.1, p.hex_af + 2, 2.0)
    return hx


def wheel_nut() -> object:
    """M4 serrated flange nut, local axis +z, flange face at z=0."""
    r = PR.WHEEL_NUT_AF / math.sqrt(3)
    n = lib.prism([(r * math.cos(a), r * math.sin(a)) for a in np.linspace(0, 2 * math.pi, 7)[:-1]], PR.WHEEL_NUT_H - 1.2,
                  z0=1.2)
    n = n + lib.cone(5.0, 4.2, 1.2)
    n = n & lib.revolve_profile([(0, 0), (5.0, 0), (5.0, 1.2), (r, 2.0), (r, PR.WHEEL_NUT_H - 0.4),
                                 (PR.WHEEL_NUT_AF / 2, PR.WHEEL_NUT_H), (0, PR.WHEEL_NUT_H)])
    return n - lib.cyl(2.0, 10, (0, 0, -1))


# ------------------------------------------------------------------------------------------------ damper
def damper(length) -> dict:
    """Mini oil damper, eye to eye `length`. Local: lower eye centre at origin, upper eye at (0, 0, length),
    eye bores along x (ball-stud axis). Body (with cap and upper eye) is the upper part."""
    eye_r, eye_t = PR.DAMPER_EYE_D / 2, PR.DAMPER_EYE_T
    Rb = PR.DAMPER_BODY_D / 2
    top = length
    zb1 = top - eye_r + 0.6                       # body top (cap underside of the upper eye)
    zb0 = zb1 - PR.DAMPER_BODY_L
    body = lib.revolve_profile([(0, zb0), (Rb - 0.4, zb0), (Rb, zb0 + 0.4), (Rb, zb1 - 3.0), (PR.DAMPER_CAP_D / 2, zb1 - 2.6),
                                (PR.DAMPER_CAP_D / 2, zb1 - 0.4), (PR.DAMPER_CAP_D / 2 - 0.4, zb1), (0, zb1)])
    for k in range(3):   # threaded collar grooves (spring preload collar at the bottom of the body)
        body = body - lib.revolve_profile([(Rb - 0.25, zb0 + 1.5 + 1.2 * k), (Rb + 1, zb0 + 1.5 + 1.2 * k),
                                           (Rb + 1, zb0 + 1.9 + 1.2 * k), (Rb - 0.25, zb0 + 1.9 + 1.2 * k)])
    collar = lib.cyl(PR.DAMPER_SPRING_OD / 2 + 0.3, 2.0, (0, 0, zb0 + 0.6)) - lib.cyl(Rb - 0.2, 3, (0, 0, zb0))
    eye_u = lib.cyl(eye_r, eye_t, (-eye_t / 2, 0, top), (1, 0, 0)) + lib.cyl(2.6, top - zb1 + 0.5, (0, 0, zb1 - 0.5))
    eye_u = eye_u - lib.sphere(PR.BALL_D / 2 + 0.05, (0, 0, top)) - lib.cyl(1.8, eye_t + 2, (-eye_t, 0, top), (1, 0, 0))
    body = body + eye_u
    body = body - lib.cyl(PR.DAMPER_SHAFT_D / 2 + 0.05, 4.0, (0, 0, zb0 - 0.01))      # shaft seal bore
    # lower: moulded rod end with spring seat, chromed shaft
    seat_z = 7.0
    rod_end = lib.cyl(eye_r, eye_t, (-eye_t / 2, 0, 0), (1, 0, 0)) + lib.cone(3.0, 2.2, seat_z - 1.0, (0, 0, 1.0))
    seat = lib.revolve_profile([(1.5, seat_z - 1.2), (PR.DAMPER_SPRING_OD / 2 + 0.4, seat_z - 0.6),
                                (PR.DAMPER_SPRING_OD / 2 + 0.4, seat_z), (1.5, seat_z)])
    rod_end = rod_end + seat
    rod_end = rod_end - lib.cyl(PR.DAMPER_SHAFT_D / 2 + 0.05, 3.0, (0, 0, seat_z - 2.99))   # shaft threads in
    rod_end = rod_end - lib.sphere(PR.BALL_D / 2 + 0.05) - lib.cyl(1.8, eye_t + 2, (-eye_t, 0, 0), (1, 0, 0))
    shaft = lib.cyl(PR.DAMPER_SHAFT_D / 2, zb0 - seat_z + 4.5, (0, 0, seat_z - 2.5))   # 2.5 in the rod end, 4 in the body
    spring_len = (zb0 + 0.6) - seat_z
    spr = lib.spring(PR.DAMPER_SPRING_OD, PR.DAMPER_SPRING_WIRE, spring_len - 0.02, PR.DAMPER_SPRING_TURNS).moved(
        Pos(0, 0, seat_z + 0.01))
    return {"damper_body": body + collar, "damper_rod_end": rod_end, "damper_shaft": shaft, "damper_spring": spr}


# ------------------------------------------------------------------------------------------------ diff + gears
def gear_diff() -> dict:
    """1:10 bevel gear diff: case on the axis +z (z=0 at the case centre), 40T ring gear with its teeth facing +z
    and its pitch apex at the origin, 10 mm bearing journals, outdrive cups with dogbone slots."""
    m, zr, zp = PR.DIFF_MODULE, PR.DIFF_RING_Z, PR.DIFF_PINION_Z
    gamma = math.atan2(zr, zp)
    rp = m * zr / 2
    h_apex = rp / math.tan(gamma)
    ring = lib.bevel_gear(m, zr, zp, PR.DIFF_FACE_W, bore=PR.DIFF_CASE_D - 0.2, back_t=2.5).moved(Pos(0, 0, -h_apex))
    Lc = PR.DIFF_CASE_L
    case = lib.revolve_profile([(0, -Lc / 2), (5.0, -Lc / 2), (5.0, -Lc / 2 + 4.0), (PR.DIFF_CASE_D / 2, -Lc / 2 + 6.0),
                                (PR.DIFF_CASE_D / 2, -h_apex - 2.5), (rp - 2.0, -h_apex - 2.5), (rp - 2.0, -h_apex - 0.5),
                                (PR.DIFF_CASE_D / 2, -h_apex - 0.5), (PR.DIFF_CASE_D / 2, Lc / 2 - 6.0),
                                (5.0, Lc / 2 - 4.0), (5.0, Lc / 2), (0, Lc / 2)])
    for k in range(4):   # case screws
        a = math.pi / 4 + k * math.pi / 2
        case = case - lib.cyl(0.9, 3, ((rp - 3.6) * math.cos(a), (rp - 3.6) * math.sin(a), -h_apex - 2.6))
        case = case + lib.cyl(1.6, 0.8, ((rp - 3.6) * math.cos(a), (rp - 3.6) * math.sin(a), -h_apex - 3.3))
    outs = None
    for s in (-1, 1):
        cup = lib.revolve_profile([(0, 0), (PR.DIFF_OUTDRIVE_D / 2, 0), (PR.DIFF_OUTDRIVE_D / 2, 7.5),
                                   (PR.DIFF_OUTDRIVE_D / 2 - 0.6, 8.0), (0, 8.0)])
        cup = cup - lib.cyl(2.75, 8, (0, 0, 2.0)) - Pos(0, 0, 6.0) * Box(2 * 0.9 + 0.1, PR.DIFF_OUTDRIVE_D + 1, 8.0)   # dogbone cross-pin 1.8 + 0.1
        cup = cup.moved(Pos(0, 0, Lc / 2)) if s > 0 else cup.moved(Rot(180, 0, 0) * Pos(0, 0, Lc / 2))
        outs = cup if outs is None else outs + cup
    ring = ring - case          # ring bolts onto the case flange: seat and bore follow the case
    return {"diff_case": case + outs, "diff_ring": ring}


def diff_pinion() -> object:
    """15T bevel pinion on its 5 mm shaft. Local: axis +z, apex at the origin (teeth toward +z, apex), shaft
    toward -z (the propshaft side)."""
    m, zr, zp = PR.DIFF_MODULE, PR.DIFF_RING_Z, PR.DIFF_PINION_Z
    gamma = math.atan2(zp, zr)
    rp = m * zp / 2
    h_apex = rp / math.tan(gamma)
    g = lib.bevel_gear(m, zp, zr, PR.DIFF_FACE_W, back_t=2.0).moved(Pos(0, 0, -h_apex))
    shaft = lib.cyl(PR.AXLE_D / 2, 22.0, (0, 0, -h_apex - 22.0))
    # tooth phase that meshes with diff_ring() as placed (3/4 pitch; found with the B-rep clash check)
    return (g + shaft).rotate(Axis.Z, 270.0 / zp)


# ------------------------------------------------------------------------------------------------ connectors, fan
def xt60(male: bool) -> object:
    """In-line XT60 body (Amass XT60, 15.8 x 8.2 x 16 mm incl. the cable boot). Local: mating face centre at the
    origin, cable end at +z, contacts along y (7.2 mm apart). Male: 4.5 mm sleeves recessed in the face; female:
    bullet pins standing 0 mm proud (mated pair = faces touching)."""
    w, t, L = PR.XT60_BODY
    s = lib.rbox(t, w, L, r=0.8, c=(0, 0, L / 2))
    s = s - lib.rbox(0.5, w - 3.0, 4.0, r=0.2, c=(t / 2, 0, L * 0.6))       # grip recess
    # keyed corners (the XT60 face is a trapezoid: two chamfered corners on one side)
    for sy in (-1, 1):
        s = s - Pos(t / 2, sy * w / 2, L / 2) * Box(2.2, 2.2, L + 1).rotate(Axis.Z, 45)
    if male:
        for sy in (-3.6, 3.6):
            s = s - lib.cyl(2.3, 5.0, (0, sy, -0.01))
    return s


FAN_HOLE_TAP = 2.5      # fan corner holes as threaded by M3 thread-forming fan screws (no nuts under the fan: the
                        # board's 10 mm bulk capacitors C1-C3 reach under the frame's -y edge)
DUPONT_L = 14.0         # 2.54 mm Dupont (DuPont / "jumper") crimp housing length (typ. 14 mm)
DUPONT_PIN_DEPTH = 6.0  # header pin engagement in the housing (2.5 mm base + 6 mm of the 8.5 mm pins)


def dupont(n: int) -> object:
    """n-way 2.54 mm crimp housing (servo / hall / fan plug). Local: base face centre at the origin, pins along y,
    the lead leaves the top at z = DUPONT_L. Square sockets 0.8 mm (pins 0.64) DUPONT_PIN_DEPTH deep."""
    L = 2.54 * n
    s = lib.rbox(2.5, L - 0.04, DUPONT_L, r=0.25, c=(0, 0, DUPONT_L / 2))
    for k in range(n):
        o = (k - (n - 1) / 2) * 2.54
        s = s - lib.rbox(0.8, 0.8, DUPONT_PIN_DEPTH + 0.01, c=(0, o, DUPONT_PIN_DEPTH / 2 - 0.005))
        s = s - lib.rbox(1.2, 1.0, 0.6, c=(1.25, o, DUPONT_L * 0.55))        # latch windows on the face
    return s


def fan30() -> dict:
    """30 x 30 x 10 mm axial fan (3010 class, parts.yaml fan). Local: frame underside (outlet, the side facing the
    board) centre at the origin, intake at z = 10, air blows toward -z. Frame with venturi bore, 4 corner holes on a
    24 mm square, outlet-side struts and motor hub; 7-blade rotor."""
    a, _, h = 30.0, 30.0, 10.0
    frame = lib.rbox(a, a, h, r=2.5, c=(0, 0, h / 2))
    frame = frame - lib.cyl(14.4, h + 2, (0, 0, -1))
    for sx in (-1, 1):
        for sy in (-1, 1):
            frame = frame - lib.cyl(FAN_HOLE_TAP / 2, h + 2, (sx * 12.0, sy * 12.0, -1))
            frame = frame - Pos(sx * 12.0, sy * 12.0, h / 2) * Box(5.2, 5.2, h - 2 * 1.6)   # corner flange pockets
    hub_seat = lib.cyl(9.0, 1.2, (0, 0, 0))
    for k in range(3):                                   # three struts at the outlet
        ang = 90.0 + 120.0 * k
        st = Pos(0, 0, 0.6) * Box(14.8, 1.6, 1.2)
        frame = frame + st.moved(Pos(7.4, 0, 0)).rotate(Axis.Z, ang)
    frame = frame + hub_seat
    hub = lib.revolve_profile([(0, 1.25), (8.4, 1.25), (8.4, 7.6), (7.9, 8.1), (0, 8.1)])
    rotor = hub
    for k in range(7):                                   # blades: twisted thin plates (lofted between root and tip)
        ang = 360.0 * k / 7
        blade = lib.prism([(8.0, -0.5), (14.0, -2.2), (14.0, 2.6), (8.0, 1.6)], 0.8,
                          plane=Plane(origin=(0, 0, 4.6), x_dir=(1, 0, 0), z_dir=(0, 0.42, 0.91)))
        rotor = rotor + blade.rotate(Axis.Z, ang)
    return {"fan_frame": frame, "fan_rotor": rotor}
