"""Packaging layout of the Apex RC (mm, vehicle frame). Every position is derived from the spec (via params) plus
a named design choice with its reason. Left-side values; the right side mirrors y unless stated."""
from __future__ import annotations

import math
from functools import lru_cache

import numpy as np

from . import params as PR

# --- driveline: spur + pinion ahead of the motor plate, motor beside the propshaft (front-mid, like the car engine)
MOTOR_SIDE = 1.0            # motor on the left of the propshaft, battery on the right (lateral balance)
MOTOR_PLATE_X = -48.0       # motor plate rear face (motor face bolts here): motor sits where the car engine is
MOTOR_PLATE_T = 4.0
PINION_W = 6.0              # 30T 0.6 module pinion (typ. 6 mm face incl. set-screw hub)
SPUR_W = 5.0                # 70T 0.6 module spur (typ. 5 mm face)
SPUR_SHAFT_D = 5.0          # 5 mm steel spur/centre shaft on 5x10x4 bearings
FRONT_BRG_X = -30.0         # front bearing seat face + 4.5 (behind the front lower-arm rear blocks at -25)
FRONT_BRG_GROW = 0.7        # pillar grows forward past FRONT_BRG_X so the lip ahead of the bearing is >= min_wall
CUP_L = 9.0                 # driveshaft outdrive cup length (5 mm bore, 2 mm cross-pin slot)
CUP_D = 10.0
PROP_D = 4.0                # centre propshaft bar (steel), pinned dogbone ends
DIFF_SNOUT_LEN = 33.0       # housing snout from the ring-gear axis toward the propshaft
HOUSING_WALL = 2.4
DIFF_PINION_BACKOFF = 0.5   # pinion shimmed 0.5 mm back from the pitch apex: backlash (no tooth interference)
# --- trays
BATT_X_FRONT = -63.0        # battery front end: tray wall clears the motor-mount foot (x -60) and its screw head
BATT_Y_INNER = -8.0         # 8 mm off the centreline: clears the propshaft (4 mm) and its cups (10 mm)
TRAY_FLOOR = 2.4
TRAY_WALL = 1.6
BOARD_X_FRONT = -113.0      # main board: behind the motor end bell, ahead of the rear arm blocks
BOARD_Y_INNER = 5.0
BOARD_STANDOFF = 12.0       # board underside above the plate top (M3 x 12 nylon standoffs)


@lru_cache(maxsize=None)
def L() -> dict:
    p = PR.params()
    z_ax = p.hp["rear"]["wheel_centre"][2]                       # propshaft / diff pinion axis at axle height
    spur_x1 = MOTOR_PLATE_X + MOTOR_PLATE_T + 1.0 + SPUR_W       # spur front face (1 mm behind... plate gap)
    spur_x0 = spur_x1 - SPUR_W
    cd = p.centre_distance
    motor_axis = np.array([MOTOR_PLATE_X, MOTOR_SIDE * cd, z_ax])
    diff_c = np.array([p.hp["rear"]["wheel_centre"][0], 0.0, z_ax])
    m, zr, zp = PR.DIFF_MODULE, PR.DIFF_RING_Z, PR.DIFF_PINION_Z
    h_apex_pinion = (m * zp / 2) / math.tan(math.atan2(zp, zr))
    pin_shaft_end = diff_c[0] + DIFF_PINION_BACKOFF + h_apex_pinion + 22.0             # diff_pinion(): 22 mm shaft behind the heel
    housing_front = diff_c[0] + DIFF_SNOUT_LEN
    rear_cup_x0 = pin_shaft_end - 4.0                             # cup slides 4 mm over the shaft end
    front_cup_x1 = MOTOR_PLATE_X - 2.0                            # spur shaft rear end, cup behind the plate
    bl, bw, bh = p.batt
    batt_c = np.array([BATT_X_FRONT - bl / 2, BATT_Y_INNER - bw / 2, p.plate_top + TRAY_FLOOR])
    bx, by = p.board
    board_c = np.array([BOARD_X_FRONT - bx / 2, BOARD_Y_INNER + by / 2, p.plate_top + BOARD_STANDOFF])
    return {"z_ax": z_ax, "spur_x0": spur_x0, "spur_x1": spur_x1, "motor_axis": motor_axis, "cd": cd,
            "diff_c": diff_c, "pin_shaft_end": pin_shaft_end, "housing_front": housing_front,
            "rear_cup_x0": rear_cup_x0, "front_cup_x1": front_cup_x1, "batt_c": batt_c, "board_c": board_c,
            "h_apex_pinion": h_apex_pinion}


# M3 clearance hole radius + print min wall + 0.2 margin: hole edge to block end (was 0.05 mm at the front block end)
SCREW_EDGE = PR.M3_CLEAR / 2 + PR.params().min_wall + 0.2


REAR_SCREW_X_REAR = 7.3    # rear axle: rear-block screws behind the tower's rear leg (moved back off the toe pocket)


def blocks(axle: str) -> dict:
    """Lower-arm mount blocks (left side): x ranges, pin, sleeve, screw positions."""
    p = PR.params()
    h = p.hp[axle]
    xf, xr = h["lca_front_inner"][0], h["lca_rear_inner"][0]
    yp, zp = h["lca_front_inner"][1], h["lca_front_inner"][2]
    rear_extra = 1.7 if axle == "rear" else 0.0
    xs_f = 1.5 if axle == "rear" else 4.8      # rear: shorter sleeve leaves room for the toe-link ball
    # rear axle: rear screws further back (the tower's rear leg moves back clear of the toe-link pocket) and the
    # inner screws further inboard (the front inner screw sits beside the pin bore end: >= min_wall between them)
    xs_r = REAR_SCREW_X_REAR if axle == "rear" else 4.8
    yi = (PR.HINGE_PIN_D / 2 + 0.05 + PR.params().min_wall + PR.M3_CLEAR / 2 + 0.2) if axle == "rear" else 2.5
    y1 = min(yp + 8.0, PR.PLATE_HALF_W_ARMS)
    yo = min(yp + 5.0, y1 - SCREW_EDGE)
    return {
        # blocks reach 2.5 mm past the tower legs so the M3 heads (5.5 mm) sit clear of the legs
        # (rear axle: the tower's front leg stands at xf + 4.5 .. 8.5, so its block runs to xf + 9 and the two
        # front screws sit behind the leg); every screw hole is >= SCREW_EDGE from the block ends and sides
        "front": (xf - 4.0, xf + (9.0 if axle == "rear" else xs_f + SCREW_EDGE)), "rear": (xr - xs_r - SCREW_EDGE, xr + 4.0),
        "y": (yp - yi - SCREW_EDGE, y1), "z": (p.plate_top, zp + 4.0),
        "pin": (xr - 1.0, xf + 1.0), "yp": yp, "zp": zp,
        "sleeve": (xr + 4.0 + PR.BLOCK_GAP + rear_extra, xf - 4.0 - PR.BLOCK_GAP),
        "screws": [(xf + xs_f, yp - yi), (xf + xs_f, yo), (xr - xs_r, yp - yi), (xr - xs_r, yo)],
        "flange_t": 3.8,       # tower foot flange: 1.2+ left over the lower-arm swing relief (chassis.tower)
    }
