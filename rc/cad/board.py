"""Main board (ECAD workstream). Uses rc/ecad/fab/apex_rc.step when it exists; until then a model of the board
outline (spec electronics.board_outline, 4 x M3 corner holes) and its main components inside the spec height
envelope (top <= board_max_component_height_top, bottom <= ..._bottom). Local frame: board underside centre at the
origin, x along the 70 mm side, components on +z."""
from __future__ import annotations

import math
from pathlib import Path

import numpy as np
from build123d import Box, Pos, import_step

from apex.spec import ROOT

from . import lib
from . import params as PR

STEP = ROOT / "rc" / "ecad" / "fab" / "apex_rc.step"
PLACEMENT = ROOT / "rc" / "ecad" / "layout" / "placement.py"
# ECAD pad / header / fan positions: board coordinates (mm from the board centre, x right, y DOWN, top view), as in
# rc/ecad/layout/placement.py and rc/ecad/parts.yaml `fan` (2026-12-02). The board sits in the car with board x
# along vehicle +x (as the STEP is exported), so vehicle = board centre + (x, -y). tests/test_rc_cad_fast.py checks
# these against placement.py.
ECAD = {
    "BAT+": (29.5, -13.4),      # PWR.J1 battery + pad
    "BAT-": (20.4, 20.0),       # PWR.J2 battery - pad (through-hole)
    "MOT_A": (-6.15, -1.6),     # BRG.J3 motor A pad (between LEG_A -9.0 / -3.3)
    "MOT_B": (14.85, -1.6),     # BRG.J4 motor B pad (between LEG_B 12.0 / 17.7)
    "J5": (9.4, 23.0),          # servo header (3 pin), rotated 90
    "J8": (-25.8, -23.0),       # hall header (3 pin), rotated 90
    "J12": (23.8, -0.5),        # fan header (2 pin)
    "FAN": (5.0, -2.0),         # fan centre, parts.yaml fan.centre_mm
}
FAN_SIZE = (30.0, 30.0, 10.0)   # parts.yaml fan.size_mm
FAN_GAP = 10.0                  # parts.yaml fan.height_above_board_mm (frame underside to the top copper)
FAN_HOLE_PITCH = 24.0           # 30 mm fan frame holes on a 24 mm square, 3.2 mm (typ. 3010 fan drawing)
HEADER_H = 8.5                  # 2.54 mm pin header: 2.5 mm base + pins (typ.)


def vehicle_xy(key_or_xy, centre):
    x, y = ECAD[key_or_xy] if isinstance(key_or_xy, str) else key_or_xy
    return np.array([centre[0] + x, centre[1] - y])


def source() -> str:
    return str(STEP.relative_to(ROOT)) if STEP.exists() else "spec envelope model (ECAD STEP not yet available)"


def board() -> dict:
    """Board solids in the board frame (PCB underside centre at the origin, top copper at z = board_t)."""
    p = PR.params()
    if STEP.exists():
        try:
            s = import_step(str(STEP))
            c = s.bounding_box().center()
            return {"board_step": s.moved(Pos(-c.X, -c.Y, 0.0))}     # KiCad STEP: PCB underside at z = 0
        except Exception:
            pass
    bx, by = p.board
    t = p.board_t
    pcb = lib.rbox(bx, by, t, r=2.0, c=(0, 0, t / 2))
    for sx in (-1, 1):
        for sy in (-1, 1):
            pcb = pcb - lib.cyl(p.board_hole_d / 2, t + 2, (sx * (bx / 2 - p.board_inset), sy * (by / 2 - p.board_inset), -1))
    top = t
    # ESP32-S3-WROOM-1 (18 x 25.5 x 3.1, Espressif datasheet), 8 power MOSFETs (5 x 6 SON), DRV8701 (QFN-24),
    # USB-C, IMU: at the ECAD placement (board y down -> -y here)
    parts = lib.rbox(18.0, 25.5, 3.1, r=0.5, c=(-22.0, 8.0, top + 1.55))
    for x in (-9.0, -3.3, 12.0, 17.7):
        for y in (-9.0, 6.0):
            parts = parts + lib.rbox(5.0, 6.0, 1.1, r=0.3, c=(x, -y, top + 0.55))
    parts = parts + lib.rbox(4.0, 4.0, 0.9, r=0.2, c=(4.35, 1.0, top + 0.45))
    parts = parts + lib.rbox(9.0, 7.4, 3.3, r=1.2, c=(-21.0, -21.35, top + 1.65))
    return {"board_pcb": pcb, "board_parts": parts}


def headers() -> object:
    """Pin headers the RC wiring plugs into (servo J5, hall J8, fan J12), board frame. Black base + gold pins."""
    p = PR.params()
    out = None
    for key, n, rot in (("J5", 3, 90), ("J8", 3, 90), ("J12", 2, 0)):
        x, y = ECAD[key]
        L = 2.54 * n
        lx, ly = (L, 2.5) if rot == 90 else (2.5, L)          # footprint pins run along board y at rot 0
        h = lib.rbox(lx, ly, 2.5, r=0.3, c=(x, -y, p.board_t + 1.25))
        for k in range(n):
            o = (k - (n - 1) / 2) * 2.54
            px, py = (x + o, -y) if rot == 90 else (x, -y + o)
            h = h + lib.rbox(0.64, 0.64, HEADER_H - 0.01, r=0.0, c=(px, py, p.board_t + HEADER_H / 2))
        out = h if out is None else out + h
    return out


def fan_mount_point(centre, board_top):
    """Vehicle position of the fan frame's underside centre."""
    xy = vehicle_xy("FAN", centre)
    return np.array([xy[0], xy[1], board_top + FAN_GAP])
