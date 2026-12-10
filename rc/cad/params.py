"""Apex RC mechanical CAD parameters (mm, ADR 0001 vehicle frame: x fwd, y left, z up, origin on the ground
below the front axle centre). Everything vehicle-level comes from spec/rc.yaml through `apex.spec`; the named
constants below are either bought-part dimensions (source cited) or design choices (reason given).
MODELLED: nothing here has been measured on a built car.
"""
from __future__ import annotations

import math
from dataclasses import dataclass, field
from functools import lru_cache

import numpy as np

from apex import spec as S

MM = 1000.0          # spec metres -> CAD millimetres (ADR 0001)


def mm(v):
    return np.asarray(v, dtype=float) * MM


# ------------------------------------------------------------------------------------------- hardware (bought)
# ISO 4762 M3 socket head cap screw: head 5.5 dia x 3.0 high; ISO 10642 M3 countersunk: head 6.72 dia, 90 deg.
M3_CLEAR = 3.3           # clearance hole (ISO 273 medium)
M3_TAP = 2.5             # self-tapping into PETG / tap drill
M3_HEAD_D = 5.5
M3_HEAD_H = 3.0
M3_CSK_D = 6.72
M3_NUT_AF = 5.5          # ISO 4032 M3 nut, across flats 5.5, height 2.4
M3_NUT_H = 2.4
M3_INSERT_D = 4.0        # M3 x 4 x 5 brass heat-set insert hole (typ. CNC Kitchen / Ruthex datasheet: 4.0 mm hole)
M3_INSERT_L = 5.0
HINGE_PIN_D = 3.0        # 3 mm steel hinge pins (spec print.hardware)
BALL_D = 5.0             # M3 ball stud, 5 mm ball (Tamiya BC5 / generic 5 mm pivot ball, typ.)
BALL_FLANGE_D = 5.5      # hex collar of the ball stud (5.5 AF), height 2.0
BALL_FLANGE_H = 2.0
BALL_CUP_OD = 7.6        # moulded ball-cup end (Tamiya 5 mm adjuster class, typ.)
BALL_CUP_LEN = 11.0      # ball centre to end of the threaded boss
TURNBUCKLE_D = 3.0       # M3 left/right turnbuckle (steel)
BEARING_SMALL = (5.0, 10.0, 4.0)   # 5x10x4 (MR105ZZ, spec print.hardware)
BEARING_BIG = (10.0, 15.0, 4.0)    # 10x15x4 (6700ZZ, spec print.hardware): diff case bearings
AXLE_D = 5.0             # front axle / rear CVD stub (1:10 touring standard)
HEX_AF = None            # wheel hex across flats: from spec wheels.hex (12 mm)
HEX_LEN = 5.0            # 12 mm hex hub thickness (typ. 1:10 touring, 5 mm wide hex)
HEX_PIN_D = 2.0          # 2 x 10 drive pin through the axle
WHEEL_NUT_AF = 7.0       # M4 serrated flange nut (7 mm AF, typ.)
WHEEL_NUT_H = 5.0

# Standard servo (MG996R class datasheet: 40.7 x 19.7 x 42.9 incl. spline; mount holes 49.5 x 10; ear 2.5 mm
# thick at 27 mm from the bottom; 25T spline 5.9 mm). Body box from spec steering.servo_body.
SERVO_EAR_T = 2.5
SERVO_EAR_Z = 27.5       # ear underside from the case bottom (MG996R drawing, typ.)
SERVO_EAR_LEN = 7.0      # ear overhang beyond the case on each end
SERVO_SHAFT_OFF = 10.2   # output axis to the near case end (MG996R drawing)
SERVO_TURRET_D = 12.0
SERVO_TURRET_H = 3.0
SERVO_SPLINE_D = 5.9
SERVO_SPLINE_H = 3.5
SERVO_MASS = 0.055       # kg, MG996R datasheet 55 g

# 540 can motor (Mabuchi RS-540 class drawing): can and shaft from spec, these from the drawing.
MOTOR_BOSS_D = 12.7      # front bushing boss
MOTOR_BOSS_H = 1.6
MOTOR_SHAFT_EXT = 11.0   # shaft stick-out from the front face
MOTOR_ENDBELL_L = 7.5    # plastic end bell incl. brush hoods
MOTOR_ENDBELL_D = 33.0
MOTOR_TAB_W = 4.8        # solder tabs
# 2S hardcase shorty LiPo (Gens Ace / Turnigy shorty class): case corner radius, lead.
BATT_CORNER_R = 3.0
XT60_BODY = (15.8, 8.2, 16.0)   # XT60 housing (Amass datasheet 15.8 x 8.2 x 16)
BATT_LEAD_D = 4.2        # 12 AWG silicone OD (typ.)

# Wheels/tyres (1:10 touring standard, 26 mm wide, 12 mm hex; typ. 52 mm bead seat, 5 spokes)
RIM_BEAD_D = 52.0
RIM_FLANGE_D = 54.0
RIM_BARREL_T = 1.6
RIM_SPOKES = 5
TYRE_TREAD_GROOVES = 2
TYRE_SIPES = 40

# Mini oil damper (Tamiya CVA Super Mini class, 45 mm nominal, typ.): the spec hardpoints give ~46 mm eye to
# eye, shorter than a 55-65 mm touring shock, so the M-chassis class mini damper is the bought part.
DAMPER_BODY_D = 10.5
DAMPER_BODY_L = 21.0
DAMPER_CAP_D = 11.5
DAMPER_SHAFT_D = 3.0
DAMPER_EYE_T = 3.6       # moulded eye thickness (along the ball-stud axis)
DAMPER_EYE_D = 7.0
DAMPER_SPRING_OD = 12.0
DAMPER_SPRING_WIRE = 0.9
DAMPER_SPRING_TURNS = 7
DAMPER_STUD_NECK = 2.0      # damper-top ball studs: 2 mm neck so the 11.5 mm damper cap clears the tower lug
DAMPER_MASS = 0.011

# Bevel gear diff (1:10 shaft-drive gear diff, TT-02 class: 40T ring / 15T pinion, case on 10x15x4)
DIFF_RING_Z = 40
DIFF_PINION_Z = 15
DIFF_MODULE = 0.8        # 40T x 0.8 = 32 mm pitch dia (fits a 1:10 diff housing, typ.)
DIFF_FACE_W = 5.0
DIFF_CASE_D = 22.0
DIFF_CASE_L = 30.0       # bearing seat to bearing seat
DIFF_OUTDRIVE_D = 9.0
DIFF_MASS = 0.035

# ------------------------------------------------------------------------------------------- design choices
PLATE_SPLIT_X = -128.0      # chassis plate splice line: between the motor and the battery tray, both halves < bed
PLATE_FRONT_X = 64.0        # plate nose: servo brackets + bumper mount ahead of the axle; body nose is at +82
PLATE_REAR_X = -292.0       # behind the rear arm mounts / rear body posts
PLATE_HALF_W_ARMS = 35.0     # at the arm mounts: the lower arms (pins y 26-28) droop 6 mm and stay > 0.8 mm above the plate
PLATE_HALF_W_MID = 58.0     # between the axles: battery and board trays
PLATE_RIB_H = 3.0           # underside? no: top-side perimeter ribs (keep the 6 mm ground clearance)
PLATE_RIB_W = 2.4
BLOCK_LEN = 9.0             # arm mount block length along the pin
BLOCK_GAP = 0.3             # arm sleeve to block face
BLOCK_W = 12.0              # across the pin (y)
ARM_SLEEVE_OD = 7.0         # printed sleeve around the 3 mm pin: 2 mm wall
ARM_T = 5.0                 # wishbone leg depth (z)
ARM_LEG_W = 4.6             # wishbone leg width
CLEAR = 1.5                 # swept-clearance requirement (task brief): wheels/arms/links to body/chassis/battery/servo
SWEEP_STEER_N = 7           # steer positions -lock..+lock in the swept-clearance check and in the body's arch cut
SWEEP_BUMP_N = 5            # bump positions droop..bump in the swept-clearance check
TOUCH_TOL = 0.08            # contact graph: B-rep distance at or below this is "touching" (ball-in-socket gaps are 0.05)
CLASH_TOL = 0.1             # mm^3, interference volume above this fails (task brief)
SPOKE_COUNT = RIM_SPOKES
GEAR_PA_DEG = 20.0          # involute pressure angle (module gears)
# As-printed PETG mass (slicer model): a skin PRINT_SKIN_T thick under every surface (3 perimeters of a 0.4 mm nozzle;
# 5-6 top / bottom layers at 0.2 mm is the same thickness) is solid, the core is PRINT_INFILL gyroid. Thin parts
# (body shell, glazing, tub floor) come out solid, as they print.
PRINT_SKIN_T = 1.2
PRINT_INFILL = 0.40         # rc/BUILD.md: 40 % gyroid on structural parts (trays and interior print at 15-20 %: conservative)

# body
BODY_WALL = 1.30            # printed body wall, measured along the skin normal: spec print.min_wall (1.2, 3 perimeters of a 0.4
#                             nozzle) + 0.10 for the loft and tessellation error of the two skins (0.08 along the front wing crest; 1.6 put the car 10 % over its mass target)
BODY_SECTIONS = 3           # split along x so every section fits the bed
BODY_FLANGE_T = 2.4         # joint flange thickness
BODY_ARCH_CLEAR = 2.2       # swept tyre envelope offset cut from the body (>= CLEAR)


@dataclass(frozen=True)
class P:
    """Spec-derived numbers in mm (read at build time: the sim agent may retune hardpoints)."""
    wb: float
    track_f: float
    track_r: float
    body_l: float
    body_w: float
    body_h: float
    ground: float
    plate_t: float
    wheel_d: float
    wheel_w: float
    hex_af: float
    motor_d: float
    motor_l: float
    motor_shaft_d: float
    motor_pcd: float
    pinion_z: int
    spur_z: int
    module: float
    batt: tuple
    servo: tuple
    servo_holes: tuple
    max_steer_deg: float
    board: tuple
    board_t: float
    board_hole_d: float
    board_inset: float
    board_top_h: float
    board_bot_h: float
    bed: tuple
    min_wall: float
    density: float          # kg/mm^3
    hp: dict = field(hash=False, compare=False)

    @property
    def plate_top(self):
        return self.ground + self.plate_t

    @property
    def wheel_r(self):
        return self.wheel_d / 2

    @property
    def centre_distance(self):
        return self.module * (self.pinion_z + self.spur_z) / 2


@lru_cache(maxsize=None)
def params() -> P:
    r = S.rc()
    d, w, pt, el, st = r["dimensions"], r["wheels"], r["powertrain"], r["electronics"], r["steering"]
    hp = {ax: {k: v * MM for k, v in S.hardpoints("rc", ax).items()} for ax in ("front", "rear")}
    for ax in ("front", "rear"):
        s = r["suspension"][ax]
        hp[ax]["travel_bump"] = s["travel_bump"] * MM
        hp[ax]["travel_droop"] = s["travel_droop"] * MM
        hp[ax]["static_camber_deg"] = s["static_camber_deg"]
        hp[ax]["static_toe_deg"] = s["static_toe_deg"]
    return P(
        wb=d["wheelbase"] * MM, track_f=d["track_front"] * MM, track_r=d["track_rear"] * MM,
        body_l=d["body_length"] * MM, body_w=d["body_width"] * MM, body_h=d["body_height"] * MM,
        ground=d["ground_clearance"] * MM, plate_t=d["chassis_plate_thickness"] * MM,
        wheel_d=w["diameter"] * MM, wheel_w=w["width"] * MM, hex_af=w["hex"] * MM,
        motor_d=pt["motor"]["can_diameter"] * MM, motor_l=pt["motor"]["can_length"] * MM,
        motor_shaft_d=pt["motor"]["shaft_diameter"] * MM, motor_pcd=pt["motor"]["mount_holes_pcd"] * MM,
        pinion_z=int(pt["pinion_teeth"]), spur_z=int(pt["spur_teeth"]), module=pt["gear_module"] * MM,
        batt=tuple(v * MM for v in pt["battery"]["dims"]),
        servo=tuple(v * MM for v in st["servo_body"]), servo_holes=tuple(v * MM for v in st["servo_mount_hole_spacing"]),
        max_steer_deg=float(st["max_road_wheel_angle_deg"]),
        board=tuple(v * MM for v in el["board_outline"]), board_t=el["board_thickness"] * MM,
        board_hole_d=el["board_holes"]["dia"] * MM, board_inset=el["board_holes"]["inset"] * MM,
        board_top_h=el["board_max_component_height_top"] * MM, board_bot_h=el["board_max_component_height_bottom"] * MM,
        bed=tuple(v * MM for v in r["print"]["printer_bed"]), min_wall=r["print"]["min_wall"] * MM,
        density=r["print"]["density"] / 1e9, hp=hp)


def masses() -> dict:
    """Bought-part masses (kg) from the spec where it has them, else typical datasheet values (cited)."""
    r = S.rc()
    return {
        "motor": r["powertrain"]["motor"]["mass"],
        "battery": r["powertrain"]["battery"]["mass"],
        "servo": SERVO_MASS,
        "wheel": 0.016,          # 1:10 touring 5-spoke nylon wheel (typ. 15-17 g)
        "tyre": 0.022,           # rubber touring tyre + foam insert (typ. 20-24 g)
        "damper": DAMPER_MASS,
        "diff": DIFF_MASS,
        "bearing_small": 0.0012,  # MR105ZZ 1.2 g
        "bearing_big": 0.0020,    # 6700ZZ 2.0 g
        "board": 0.028,           # 70 x 50 x 1.6 FR4 2 oz + parts (estimate)
        "steel": 7.85e-6,         # kg/mm^3 shafts, pins, screws (computed from volume)
        "aluminium": 2.70e-6,
        "brass": 8.5e-6,
        "rubber_foam": 0.0,       # body clips etc: negligible
    }


GEAR_PA = math.radians(GEAR_PA_DEG)
