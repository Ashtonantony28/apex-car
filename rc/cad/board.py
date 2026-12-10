"""Main board (ECAD workstream, rc/ecad). The released fab STEP rc/ecad/fab/apex_rc.step (KiCad export) is the
source: its PCB solid and every component model it carries. The KiCad export left out the models of the larger
parts (ESP32 module, power FETs, bulk capacitors, inductors, headers, USB-C, ...), so each footprint of the
pick-and-place file rc/ecad/fab/apex_rc-pos.csv that has no solid in the STEP is added as a body of its package's
datasheet size (PACKAGES, cited). Without the fab set it falls back to a spec envelope model.

Board frame: PCB underside centre at the origin, x along the 70 mm side, top copper at z = top_z(), components on
+z (bottom-side parts below z = 0). Board top-view coordinates (rc/ecad: x right, y DOWN) map to this frame as
(x, -y); the board sits in the car with its x along vehicle +x, so vehicle = board centre + (x, -y)."""
from __future__ import annotations

import csv
import math
from functools import lru_cache

import numpy as np
from build123d import Compound, Pos, Rot, import_step

from apex.spec import ROOT

from . import lib
from . import params as PR

STEP = ROOT / "rc" / "ecad" / "fab" / "apex_rc.step"
POS = ROOT / "rc" / "ecad" / "fab" / "apex_rc-pos.csv"
PLACEMENT = ROOT / "rc" / "ecad" / "layout" / "placement.py"
POS_ORIGIN = (100.0, -100.0)    # KiCad page position of the board centre in the pos file / STEP (70 x 50 at 65..135, -125..-75)
# ECAD pad / header / fan positions: board coordinates (mm from the board centre, x right, y DOWN, top view), as in
# rc/ecad/layout/placement.py and rc/ecad/parts.yaml `fan`. tests/test_rc_cad_fast.py checks them against placement.py.
ECAD = {
    "BAT+": (29.5, -13.4),      # PWR.J1 battery + pad
    "BAT-": (20.4, 20.0),       # PWR.J2 battery - pad (through-hole)
    "MOT_A": (-6.15, -1.6),     # BRG.J3 motor A pad (between LEG_A -9.0 / -3.3)
    "MOT_B": (14.85, -1.6),     # BRG.J4 motor B pad (between LEG_B 12.0 / 17.7)
    "J5": (9.4, 23.0),          # servo header (3 pin), rotated 90
    "J7": (-13.6, 23.0),        # lights header (5 pin), rotated 90
    "J8": (-25.8, -23.0),       # hall header (3 pin), rotated 90
    "J12": (23.8, -0.5),        # fan header (2 pin)
    "FAN": (5.0, -2.0),         # fan centre, parts.yaml fan.centre_mm
}
FAN_SIZE = (30.0, 30.0, 10.0)   # parts.yaml fan.size_mm
FAN_GAP = 10.0                  # parts.yaml fan.height_above_board_mm (frame underside to the top copper)
FAN_HOLE_PITCH = 24.0           # 30 mm fan frame holes on a 24 mm square, 3.2 mm (typ. 3010 fan drawing)
HEADER_H = 8.5                  # 2.54 mm pin header: 2.5 mm base + pins (typ.)
HEADER_BASE = 2.5
PITCH = 2.54

# package -> (body x, body y, height, material, shape). Footprint-frame body sizes, nominal, from the datasheets:
PACKAGES = {
    "ESP32-S3-WROOM-1": (18.0, 25.5, 3.1, "module", "module"),            # Espressif ESP32-S3-WROOM-1 datasheet v1.8 s.7
    "VSONP-8-1EP_5x6_P1.27mm": (5.0, 6.0, 1.05, "chip", "box"),            # TI CSD17573Q5B datasheet (Q5B 5 x 6, 1.05 max)
    "CP_Elec_10x10": (10.0, 10.0, 10.0, "cap", "can"),                     # 10 x 10 SMD polymer cap: D 10, L 10.0 nominal
    "L_Bourns_SRP7028A_7.3x6.6mm": (7.3, 6.6, 2.8, "chip", "box"),         # Bourns SRP7028A: 7.3 x 6.6 x 2.8 max
    "TI_SO-PowerPAD-8_ThermalVias": (4.9, 3.9, 1.7, "chip", "box"),        # TI DDA (HSOIC-8): 4.9 x 3.9 x 1.7 max
    "USB_C_Receptacle_HRO_TYPE-C-31-M-12": (8.94, 7.3, 3.26, "steel", "box"),  # HRO TYPE-C-31-M-12 drawing
    "SW_SPST_TS-1088-xR020": (4.0, 3.0, 2.0, "chip", "button"),            # XKB TS-1088 drawing, 2.0 mm actuator height
    "D_SMB": (4.6, 3.6, 2.3, "chip", "box"),                               # JEDEC DO-214AA (SMB)
    "R_2512_6332Metric": (6.3, 3.2, 0.65, "chip", "box"),                  # 2512 chip resistor
    "LED_RGB_5050-6": (5.0, 5.0, 1.6, "led", "box"),                       # 5050 RGB LED
    "SOT-23-6": (2.9, 1.6, 1.1, "chip", "box"),                            # JEDEC MO-178
    "SOT-23": (2.9, 1.3, 1.1, "chip", "box"),
    "Texas_RGE0024H_VQFN-24-1EP_4x4mm_P0.5mm_EP2.7x2.7mm_ThermalVias": (4.0, 4.0, 0.9, "chip", "box"),   # TI RGE
    "Bosch_LGA-14_3x2.5mm_P0.5mm": (3.0, 2.5, 0.91, "chip", "box"),
    "D_SOD-123": (2.7, 1.6, 1.15, "chip", "box"),
}
MODULE_OFFSET = 0.75     # ESP32-S3-WROOM-1 footprint origin to module centre, toward the antenna (placement.py: antenna
                         # 6.75 mm over the board edge with the origin at x = -28.25)
WIRE_PAD = "SolderWire-4sqmm_1x01_D3mm_OD6mm"     # battery / motor leads are soldered straight in (wiring routes end there)


def vehicle_xy(key_or_xy, centre):
    x, y = ECAD[key_or_xy] if isinstance(key_or_xy, str) else key_or_xy
    return np.array([centre[0] + x, centre[1] - y])


def source() -> str:
    if STEP.exists():
        return f"{STEP.relative_to(ROOT)} + {len(added_refs())} package bodies for footprints without a STEP model"
    return "spec envelope model (ECAD STEP not yet available)"


@lru_cache(maxsize=None)
def _step_solids():
    s = import_step(str(STEP))
    return [q.moved(Pos(-POS_ORIGIN[0], -POS_ORIGIN[1], 0.0)) for q in s.solids()]


@lru_cache(maxsize=None)
def _pcb_and_parts():
    sols = _step_solids()
    pcb = max(sols, key=lambda q: q.volume)
    return pcb, [q for q in sols if q is not pcb]


def top_z() -> float:
    """Top copper in the board frame (the STEP's PCB top; spec board_thickness without the STEP)."""
    if STEP.exists():
        return float(_pcb_and_parts()[0].bounding_box().max.Z)
    return PR.params().board_t


@lru_cache(maxsize=None)
def footprints() -> list:
    """[(ref, package, x, y_down, rot_deg, side)] from the pick-and-place file (board coordinates)."""
    if not POS.exists():
        return []
    out = []
    with open(POS) as f:
        for r in csv.DictReader(f):
            out.append((r["Ref"], r["Package"], float(r["PosX"]) - POS_ORIGIN[0], -(float(r["PosY"]) - POS_ORIGIN[1]),
                        float(r["Rot"]), r["Side"]))
    return out


@lru_cache(maxsize=None)
def added_refs() -> tuple:
    """Footprints with no STEP solid near their position on their side (their models were not exported)."""
    if not STEP.exists():
        return ()
    _, parts = _pcb_and_parts()
    t = top_z()
    cs = [(q.bounding_box().center(), q.bounding_box().max.Z > t - 0.01) for q in parts]
    out = []
    for ref, pkg, x, y, rot, side in footprints():
        top = side == "top"
        hit = any(abs(c.X - x) < 1.0 and abs(c.Y + y) < 1.0 and is_top == top for c, is_top in cs)
        if not hit and (pkg in PACKAGES or pkg.startswith("PinHeader")):
            out.append(ref)
    return tuple(out)


def _package_body(pkg, ref):
    """(solid, material) of a package body in its footprint frame: base on z = 0, growing +z."""
    if pkg.startswith("PinHeader"):
        # KiCad pin headers have their origin on pin 1 and the row running +y (screen, y down) = -y here
        n = _pins(pkg)
        L = PITCH * n
        yc = -(n - 1) / 2 * PITCH
        h = lib.rbox(PITCH, L, HEADER_BASE, r=0.3, c=(0, yc, HEADER_BASE / 2))
        for k in range(n):
            h = h + lib.rbox(0.64, 0.64, HEADER_H - 0.01, r=0.0, c=(0, -k * PITCH, HEADER_H / 2))
        return h, "header"
    if pkg == "ESP32-S3-WROOM-1":
        lx, ly, hh, mat, _ = PACKAGES[pkg]
        pcb = lib.rbox(lx, ly, 0.8, r=0.3, c=(0, MODULE_OFFSET, 0.4))
        shield = lib.rbox(15.8, 17.6, hh - 0.8, r=0.6, c=(0, MODULE_OFFSET - ly / 2 + 17.6 / 2 + 1.0, 0.8 + (hh - 0.8) / 2))
        return pcb + shield, mat
    lx, ly, hh, mat, shape = PACKAGES[pkg]
    if shape == "can":
        base = lib.rbox(lx + 0.3, ly + 0.3, 0.5, r=1.0, c=(0, 0, 0.25))
        can = lib.revolve_profile([(0, 0.5), (lx / 2, 0.5), (lx / 2, hh - 0.5), (lx / 2 - 0.5, hh), (0, hh)])
        return base + can, mat
    if shape == "button":
        b = lib.rbox(lx, ly, hh * 0.6, r=0.3, c=(0, 0, hh * 0.3)) + lib.cyl(0.9, hh * 0.4, (0, 0, hh * 0.6))
        return b, mat
    return lib.rbox(lx, ly, hh, r=min(0.3, 0.2 * min(lx, ly)), c=(0, 0, hh / 2)), mat


def _pins(pkg) -> int:
    return int(pkg.split("_1x")[1][:2])


def header_centre(ref) -> tuple:
    """(x, y_down, rot_deg, n_pins) of a pin header's row centre in board coordinates (pos file: origin on pin 1)."""
    for r, pkg, x, y, rot, side in footprints():
        if r == ref:
            n = _pins(pkg)
            a = math.radians(rot)
            d = (n - 1) / 2 * PITCH                        # along the row: footprint +y_down -> board frame (0, -d)
            ox, oy = d * math.sin(a), -d * math.cos(a)     # (0, -d) rotated by rot (CCW, y up)
            return (x + ox, y - oy, rot, n)
    raise KeyError(ref)


def added_parts() -> list:
    """[(ref, solid, material)] package bodies for the footprints the STEP lacks, in the board frame."""
    t = top_z()
    fp = {r[0]: r for r in footprints()}
    out = []
    for ref in added_refs():
        _, pkg, x, y, rot, side = fp[ref]
        s, mat = _package_body(pkg, ref)
        s = s.moved(Rot(0, 0, rot))
        s = s.moved(Pos(x, -y, t)) if side == "top" else s.moved(Rot(180, 0, 0)).moved(Pos(x, -y, 0.0))
        out.append((ref, s, mat))
    return out


def board() -> dict:
    """{name: (solid or compound, material)} in the board frame."""
    p = PR.params()
    if STEP.exists():
        pcb, parts = _pcb_and_parts()
        add = added_parts()
        by_mat = {}
        for _, s, m in add:
            by_mat.setdefault(m, []).append(s)
        out = {"board_pcb": (pcb, "pcb"), "board_parts": (Compound(children=parts), "chip")}
        for m, lst in sorted(by_mat.items()):
            out[f"board_{m}"] = (Compound(children=lst), m)
        return out
    bx, by = p.board
    t = p.board_t
    pcb = lib.rbox(bx, by, t, r=2.0, c=(0, 0, t / 2))
    for sx in (-1, 1):
        for sy in (-1, 1):
            pcb = pcb - lib.cyl(p.board_hole_d / 2, t + 2, (sx * (bx / 2 - p.board_inset), sy * (by / 2 - p.board_inset), -1))
    parts = lib.rbox(18.0, 25.5, 3.1, r=0.5, c=(-22.0, 8.0, t + 1.55))
    return {"board_pcb": (pcb, "pcb"), "board_parts": (parts, "chip")}


def fan_mount_point(centre, board_top):
    """Vehicle position of the fan frame's underside centre."""
    xy = vehicle_xy("FAN", centre)
    return np.array([xy[0], xy[1], board_top + FAN_GAP])


def header_pin_top(key, centre, board_bottom_z) -> np.ndarray:
    """Vehicle point at the top of a header's pin row centre (where a lead's housing plugs on)."""
    xy = vehicle_xy(key, centre)
    return np.array([xy[0], xy[1], board_bottom_z + top_z() + HEADER_H])
