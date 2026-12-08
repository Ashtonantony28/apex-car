"""Steering linkage geometry (mm). Matches the sim model (sim.kinematics): the drag link carries both inner
tie-rod balls (spec `tie_rod_inner` at zero travel) and its lateral travel is the 'rack' input.

  servo (lying on its side, transverse, output axis -x) -> servo-saver horn (radius = spec
  suspension.front.servo_arm_radius, so rack = r sin(servo angle) as in sim.servo_to_rack) -> short lateral
  servo link -> drag link. The drag link is guided by two bellcranks (vertical pivots on the steering post
  behind it, arms of the same length pointing +x): a parallelogram, so it translates without rotating.
"""
from __future__ import annotations

import math
from functools import lru_cache

import numpy as np
from scipy.optimize import brentq

from apex import spec as S

from . import lib
from . import params as PR

BC_ARM = 12.0                # bellcrank arm (pivot -> drag-link pin), = horn radius so both arcs match
BC_PIVOT_Y = 17.5            # pivots inboard of the arm blocks (y 21..34), arm pins clear of the horn ball (y -10)
DRAG_W = 5.0                 # drag link section (x) ...
DRAG_H = 4.0                 # ... and depth (z), PETG
DRAG_Z_GAP = 1.6             # drag link underside above the lower-arm sleeves' top
BC_T = 3.0                   # bellcrank plate thickness
STUD_NECK = 0.5              # short-neck ball studs
SERVO_LINK = 15.0            # servo link ball to ball (two 5 mm cups + 3 mm rod)
SERVO_CASE_GAP = 0.5         # servo case side face above the plate top
SPLINE_TO_ARM = 8.0          # output face -> saver horn arm inner face (turret 4.8 + 0.2 gap + saver hub 3.0)
HORN_ARM_T = 3.0


def horn_radius():
    return S.rc()["suspension"]["front"]["servo_arm_radius"] * PR.MM


@lru_cache(maxsize=None)
def geometry() -> dict:
    p = PR.params()
    h = p.hp["front"]
    TI = h["tie_rod_inner"]
    hs = lib.ball_stud_height(STUD_NECK)
    L, W, Hs = p.servo                         # case length (y), width (z), height along the output (x)
    drag_z0 = TI[2] + hs                       # tie-rod studs hang from the drag-link underside
    drag_z1 = drag_z0 + DRAG_H
    piv = np.array([TI[0] - BC_ARM, BC_PIVOT_Y, drag_z1])     # left pivot (crank plate sits on the drag link)
    R = horn_radius()
    horn_ball_x = TI[0]                        # servo-link stud stands on the drag-link centre line
    ball_z = drag_z1 + hs
    shaft_z = ball_z - R
    x_face = horn_ball_x + hs + HORN_ARM_T + SPLINE_TO_ARM
    shaft_y = -(L / 2 - PR.SERVO_SHAFT_OFF)    # output near the right-hand end of the case
    horn_ball = np.array([horn_ball_x, shaft_y, ball_z])
    drag_stud = horn_ball + np.array([0.0, SERVO_LINK, 0.0])
    case = {"x0": x_face, "x1": x_face + Hs, "y0": -L / 2, "y1": L / 2,
            "z0": shaft_z - W / 2, "z1": shaft_z + W / 2}
    return {"TI": TI.copy(), "drag_z0": drag_z0, "drag_z1": drag_z1, "pivot": piv, "shaft": np.array([x_face, shaft_y, shaft_z]),
            "horn_ball": horn_ball, "drag_stud": drag_stud, "case": case, "stud_h": hs, "horn_r": R}


def drag_offset(rack):
    """Drag-link displacement (dx, dy) for lateral travel rack (mm): parallelogram arc of the bellcranks."""
    s = max(-1.0, min(1.0, rack / BC_ARM))
    phi = math.asin(s)
    return np.array([-BC_ARM * (1 - math.cos(phi)), rack, 0.0]), phi


def tie_rod_inner(rack, side="left"):
    g = geometry()
    d, _ = drag_offset(rack)
    m = np.array([1.0, 1.0 if side == "left" else -1.0, 1.0])
    return g["TI"] * m + d


def servo_angle(rack):
    """Horn angle psi (rad, about -x, + = horn ball to +y) keeping the servo-link length."""
    g = geometry()
    d, _ = drag_offset(rack)
    stud = g["drag_stud"] + d
    sh, R = g["shaft"], g["horn_r"]

    def ball(psi):
        return np.array([g["horn_ball"][0], sh[1] + R * math.sin(psi), sh[2] + R * math.cos(psi)])

    psi = brentq(lambda a: np.linalg.norm(ball(a) - stud) - SERVO_LINK, -1.2, 1.2)
    return psi, ball(psi), stud
