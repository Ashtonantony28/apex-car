"""Placement of apex_rc: footprint positions, scripted high-current pours, keep-outs and silk text.

Pure data (no pcbnew) so that layout/place.py (KiCad), layout/preview.py, layout/thermal inputs and
check_layout.py read the same numbers. Coordinates: mm from the board centre, x right, y down, looking at
the top (board.py). PLACE values are (x, y, rotation in degrees counter-clockwise on screen, side).
Keys are the footprint "Path" field (module instance + part name, e.g. "BRG.Q1.X"), or the reference
for parts at the top level without a path (mounting holes).

Floorplan (top view; 70 x 50 mm):
  - ESP32-S3 module on the left edge, PCB antenna 6.75 mm over the edge (its keep-out lies off-board).
  - Power stage in the middle: bulk capacitors and the VBAT pour along the top edge, the high-side FET
    pairs below them (drains up), the motor pads J3/J4 between high and low side of each leg, the
    low-side pairs, then the MOT_SP pour and the 1 mohm shunt; DRV8701 in the corridor between the legs.
  - Battery pads on the right (BAT+ J1 top right, next to leg B whose high side is the PWM switch in
    forward, so the 30 A battery current crosses little VBAT copper; BAT- J2 bottom right on B.Cu
    ground), servo buck in the right column, servo / ESC headers on the bottom edge.
  - The 30 A return leaves the shunt's GND pad through a via array (SHUNT_GND island) into the B.Cu
    ground plane, which carries it to J2; that frees the top for a wide MOT_SP pour.
  - Lights, USB-C, RESET and the status LED along the bottom left; small parts mostly on the bottom.
  - B.Cu is ground everywhere a part or track does not need it (return plane under the 30 A loop).
"""

# ---------------------------------------------------------------------------------------------------
# helpers


def key_of(ref, path):
    """Placement key of a footprint: its Path field when present (module parts), else its reference."""
    return path or ref


def row(keys, x0, y0, dx, dy=0.0, rot=0, side="B"):
    """Parts in a line from (x0, y0) stepping (dx, dy); None leaves a gap."""
    return {k: (round(x0 + i * dx, 3), round(y0 + i * dy, 3), rot, side) for i, k in enumerate(keys) if k}


PLACE = {}

# ---------------------------------------------------------------------------------------------------
# MCU (top-left module, antenna over the left edge)

PLACE["MCU.U1.X"] = (-28.25, -3.0, 90, "F")
PLACE["MCU.SW2.X"] = (-31.3, 9.4, 0, "F")            # RESET, next to the EN pad
PLACE["MCU.SW1.X"] = (-18.0, -15.6, 0, "F")          # BOOT, above the IO0 pad
PLACE["MCU.D4.X"] = (-30.6, 14.6, 0, "F")            # status RGB LED
PLACE["MCU.J11.X"] = (-21.0, 21.35, 0, "F")          # USB-C, mouth at the bottom edge
PLACE["MCU.U6.X"] = (-21.0, 13.9, 0, "F")            # USB ESD, between the receptacle and the module
PLACE.update(row(["MCU.R_CC1.R", "MCU.C_VBUS.C", "MCU.R_CC2.R"], -24.2, 15.2, 3.2, 0.0, 0, "B"))
PLACE.update(row(["MCU.C_U1_BULK.C", "MCU.C_U1_HF.C"], -32.4, 7.7, 0.0, 2.6, 0, "B"))
PLACE.update(row(["MCU.R_EN.R", "MCU.C_EN.C"], -28.4, 8.0, 0.0, 1.8, 0, "B"))
PLACE["MCU.R_BOOT.R"] = (-13.9, -15.6, 90, "F")
PLACE.update(row(["MCU.R_LED_R.R", "MCU.R_LED_G.R", "MCU.R_LED_B.R"], -24.6, 9.6, 0.0, 1.8, 0, "B"))

# ---------------------------------------------------------------------------------------------------
# power stage: two CSD17573Q5B per switch, rotated so the drain faces up (-y) and the gate is at +x

HS_Y, LS_Y = -9.0, 6.0
LEG_A = (-9.0, -3.3)
LEG_B = (12.0, 17.7)
for ref, x, y in (("Q1", LEG_A[0], HS_Y), ("Q2", LEG_A[1], HS_Y), ("Q3", LEG_A[0], LS_Y), ("Q4", LEG_A[1], LS_Y),
                  ("Q5", LEG_B[0], HS_Y), ("Q6", LEG_B[1], HS_Y), ("Q7", LEG_B[0], LS_Y), ("Q8", LEG_B[1], LS_Y)):
    PLACE["BRG.%s.X" % ref] = (x, y, 90, "F")
PLACE["BRG.J3.X"] = (sum(LEG_A) / 2, -1.6, 0, "F")      # motor A, between the high and the low side
PLACE["BRG.J4.X"] = (sum(LEG_B) / 2, -1.6, 0, "F")
CORRIDOR_X = (LEG_A[1] + LEG_B[0]) / 2                 # DRV8701 between the legs
PLACE["BRG.U2.X"] = (CORRIDOR_X, -1.0, 180, "F")
PLACE["BRG.R_SHUNT.R"] = (CORRIDOR_X, 11.0, 270, "F")  # MOT_SP pad up, GND pad down
for i, x in enumerate((6.5 - 13.0, 6.4, 19.2)):
    PLACE["PWR.C%d.X" % (i + 1)] = (x, -19.3, 180, "F")  # polymer bulk: + pad toward +x
# bulk MLCCs on the bottom across the edge of the B.Cu VBAT island: VBAT pad on the island (thermal vias
# up to the drains), GND pad on the B.Cu ground just above it
for k, x in zip(("PWR.C_BULK_MLCC1.C", "PWR.C_BULK_MLCC2.C", "PWR.C_BULK_MLCC3.C", "PWR.C_BULK_MLCC4.C"),
                (LEG_A[0], LEG_A[1], LEG_B[0], LEG_B[1])):
    PLACE[k] = (x, -13.3, 90, "B")

# corridor, upper part: three rows of vertical 0603 (x columns 1.75 mm apart). The middle column of the
# first row stays empty: SO, SNSOUT and NFAULT leave the DRV8701's top row straight up through it (the
# IDRIVE strap resistor, a DC setting, sits in the third row instead)
_cx = [round(CORRIDOR_X - 4.05 + 1.75 * i, 3) for i in range(5)]
for y, names in ((-5.6, ["BRG.R_GH1B.R", "BRG.R_GH1A.R", None, "BRG.C_AVDD.C", "BRG.C_VCP.C"]),
                 (-9.0, ["BRG.R_GH2A.R", "BRG.R_GH2B.R", "BRG.R_VREF_T.R", "BRG.R_VREF_B.R", "BRG.C_VREF.C"]),
                 (-12.2, [None, "BRG.R_IDRIVE.R", "BRG.C_DVDD.C", "BRG.R_SO.R", "BRG.C_SO.C"])):
    for x, k in zip(_cx, names):
        if k:
            PLACE[k] = (x, y, 90, "F")
PLACE["BRG.C_CSW.C"] = (CORRIDOR_X + 3.8, -1.0, 90, "F")   # right of the driver, at CPH / CPL
# corridor, lower part: two columns of horizontal 0603, the middle left for the Kelvin pair
for y, left, right in ((2.6, None, "BRG.C_VM1.C"), (4.3, "BRG.R_GL1A.R", "BRG.R_GL2A.R"),
                       (6.0, "BRG.R_GL1B.R", "BRG.R_GL2B.R")):
    if left:
        PLACE[left] = (CORRIDOR_X - 3.25, y, 0, "F")
    PLACE[right] = (CORRIDOR_X + 3.25, y, 0, "F")
PLACE["BRG.C_VM2.C"] = (CORRIDOR_X + 3.0, 3.6, 90, "B")
PLACE["BRG.TH_FET.TH"] = (21.7, 6.0, 90, "F")            # NTC on the leg-B low-side drain copper
PLACE.update(row(["BRG.R_TH_FET.R", "BRG.C_TH_FET.C"], -29.4, 12.0, 0.0, 1.8, 0, "B"))
PLACE.update(row(["BRG.R_NFAULT.R", "BRG.R_SNSOUT.R", "BRG.R_NSLEEP.R"], -21.6, 8.2, 1.8, 0.0, 90, "B"))

# ---------------------------------------------------------------------------------------------------
# battery, TVS, switch, servo buck (right column)

PLACE["PWR.J1.X"] = (29.5, -13.4, 0, "F")    # BAT+
PLACE["PWR.D1.D"] = (29.5, -6.1, 270, "F")   # TVS, cathode (VBAT) up; 1.0 mm above U3 so that U3 EN can leave upwards
PLACE["PWR.J2.X"] = (20.4, 20.0, 0, "F")     # BAT-, through-hole into the B.Cu ground plane
PLACE["PWR.J10.X"] = (-14.8, -23.0, 0, "F")  # power switch header: pin 1 VBAT, pin 2 VSW
PLACE["PWR.U3.X"] = (30.0, 1.75, 270, "F")   # servo buck, VIN up toward the VBAT pour
PLACE["PWR.L1.X"] = (30.0, 10.15, 270, "F")
PLACE["PWR.C_SV_IN2.C"] = (26.4, 0.6, 90, "F")
PLACE["PWR.C_SV_IN1.C"] = (26.0, 5.6, 90, "B")
PLACE.update(row(["PWR.C_SV_BOOT.C", "PWR.C_SV_VCC.C", "PWR.R_SV_FBT.R", "PWR.R_SV_FBB.R"], 28.3, 6.3, 1.8, 0.0, 90, "B"))
# VCC cap 0.2 mm left of the row pitch: room for the SV_BOOT escape via below U3 pin 7 (preroute HAND_ESCAPES)
PLACE["PWR.C_SV_VCC.C"] = (28.3 + 1.8 - 0.2, 6.3, 90, "B")
PLACE.update(row(["PWR.R_SV_EN_T.R", "PWR.R_SV_EN_B.R"], 33.7, -1.0, 0.0, 3.4, 90, "B"))
PLACE.update(row(["PWR.C_V6_1.C", "PWR.C_V6_2.C", "PWR.C_V6_3.C", "PWR.C_V6_4.C"], 26.0, 9.6, 0.0, 2.6, 0, "B"))
PLACE["PER.J12.X"] = (23.8, -0.5, 0, "F")    # fan header (provision), beside the power stage
PLACE.update(row(["PWR.R_V6_T.R", "PWR.R_V6_B.R", "PWR.C_V6_S.C"], -21.8, 4.8, 1.7, 0.0, 90, "B"))

# logic buck on the bottom, under the module (clear of its ground-pad vias)
PLACE["PWR.U4.X"] = (-29.6, -8.6, 180, "B")
PLACE["PWR.L2.X"] = (-19.7, -8.4, 0, "B")
PLACE["PWR.C_LG_IN1.C"] = (-31.6, -3.6, 0, "B")
PLACE["PWR.C_LG_IN2.C"] = (-29.6, -12.3, 0, "B")
PLACE.update(row(["PWR.C_LG_VCC.C", "PWR.C_LG_BOOT.C"], -25.0, -10.6, 0.0, 3.4, 90, "B"))
PLACE.update(row(["PWR.C_3V3_1.C", "PWR.C_3V3_2.C", "PWR.C_3V3_3.C"], -20.0, -3.4, 0.0, 2.6, 0, "B"))
PLACE.update(row(["PWR.R_LG_FBT.R", "PWR.R_LG_FBB.R", "PWR.R_LG_EN_T.R", "PWR.R_LG_EN_B.R"], -33.8, 1.6, 1.7, 0.0, 90, "B"))
PLACE["PWR.D2.X"] = (-31.0, 4.9, 0, "B")
PLACE["PWR.D3.X"] = (-25.5, 4.9, 0, "B")
PLACE.update(row(["PWR.R_VBAT_T.R", "PWR.R_VBAT_B.R", "PWR.C_VBAT_S.C"], -31.5, -15.0, 1.8, 0.0, 90, "B"))

# ---------------------------------------------------------------------------------------------------
# peripherals

PLACE["PER.U5.X"] = (-15.0, -2.5, 90, "B")   # IMU: nearest point to the centre clear of the B_MOT_A island (x >= -12.2)
PLACE.update(row(["PER.C_IMU_VDD1.C", "PER.C_IMU_VDD2.C", "PER.C_IMU_VIO.C", "PER.R_IMU_CS.R"], -15.0, 0.6, 0.0, 1.7, 0, "B"))
# servo (J5) and external ESC (J6) on the bottom edge, pins left to right
PLACE["PER.J5.X"] = (9.4, 23.0, 90, "F")
PLACE["PER.J6.X"] = (0.5, 23.0, 90, "F")
PLACE.update(row(["PER.R_SERVO.R", "PER.R_ESC.R"], 13.0, 20.2, 2.0, 0.0, 90, "B"))
# lights: header on the bottom edge, four low-side switches above it, resistors underneath
PLACE["PER.J7.X"] = (-13.6, 23.0, 90, "F")
for i in range(4):
    x = -13.4 + 4.0 * i
    PLACE["PER.Q%d.X" % (i + 9)] = (x, 17.0, 0, "F")
    PLACE["PER.R_LED%d.R" % (i + 1)] = (x, 19.6, 0, "B")
    PLACE["PER.R_LG%d.R" % (i + 1)] = (x - 0.9, 16.0, 90, "B")
    PLACE["PER.R_LPD%d.R" % (i + 1)] = (x + 0.9, 16.0, 90, "B")
# hall and motor-NTC headers top left, their filters underneath
PLACE["PER.J8.X"] = (-25.8, -23.0, 90, "F")
PLACE["PER.J9.X"] = (-25.8, -19.0, 90, "F")
PLACE.update(row(["PER.R_HALL_PU.R", "PER.R_HALL.R", "PER.C_HALL.C"], -23.0, -16.0, 1.8, 0.0, 90, "B"))
PLACE.update(row(["PER.R_TH_MOT.R", "PER.C_TH_MOT.C"], -17.5, -16.0, 1.8, 0.0, 90, "B"))

# ---------------------------------------------------------------------------------------------------
# mounting holes and test points (bottom, probe from below)

for i, (hx, hy) in enumerate(((-31.5, -21.5), (31.5, -21.5), (31.5, 21.5), (-31.5, 21.5))):
    PLACE["H%d" % (i + 1)] = (hx, hy, 0, "F")
TP = {1: (24.0, -6.0), 2: (-12.8, -20.0), 3: (-25.6, 2.0), 4: (6.5, 16.8), 5: (-23.5, 2.0), 6: (13.0, 14.8),
      7: (-8.0, 13.3), 8: (-6.0, -16.8), 9: (-6.4, 9.4), 10: (-4.2, 9.4), 11: (-8.6, 9.4), 12: (13.0, 17.6),
      13: (-20.6, -19.8), 14: (-18.2, -19.8), 15: (-33.5, 12.6), 16: (-17.0, -13.1), 17: (-18.2, -22.4), 18: (-15.0, 13.0)}
for n, (x, y) in TP.items():
    PLACE["TP%d.TP" % n] = (x, y, 0, "B")

# ---------------------------------------------------------------------------------------------------
# scripted pours (place.py: solid pad connection, priority over the ground fill)

_X0, _X1 = -34.5, 34.5          # pours stay EDGE_INSET (0.5 mm) inside the outline
_Y0 = -24.5
VBAT_BOTTOM, MOT_TOP, MOT_BOTTOM = -12.6, -6.75, 8.1
SP_TOP, SP_BOTTOM = 8.35, 16.4
ZONES = [
    {"name": "VBAT_TOP", "net": "VBAT", "layer": "F", "priority": 10, "outline": [
        (-16.8, _Y0), (_X1, _Y0), (_X1, -1.7), (25.8, -1.7), (25.8, VBAT_BOTTOM),
        (LEG_B[1] + 2.6, VBAT_BOTTOM), (LEG_B[1] + 2.6, -7.0), (LEG_B[0] - 2.6, -7.0), (LEG_B[0] - 2.6, VBAT_BOTTOM),
        (LEG_A[1] + 2.6, VBAT_BOTTOM), (LEG_A[1] + 2.6, -7.0), (LEG_A[0] - 2.6, -7.0), (LEG_A[0] - 2.6, VBAT_BOTTOM),
        (-12.9, VBAT_BOTTOM), (-12.9, -20.8), (-16.8, -20.8)]},
    {"name": "MOT_A", "net": "MOT_A", "layer": "F", "priority": 10, "outline": [
        (LEG_A[0] - 3.2, MOT_TOP), (LEG_A[1] + 2.9, MOT_TOP), (LEG_A[1] + 2.9, MOT_BOTTOM), (LEG_A[0] - 3.2, MOT_BOTTOM)]},
    {"name": "MOT_B", "net": "MOT_B", "layer": "F", "priority": 10, "outline": [
        (LEG_B[0] - 3.1, MOT_TOP), (LEG_B[1] + 3.4, MOT_TOP), (LEG_B[1] + 3.4, MOT_BOTTOM), (LEG_B[0] - 3.1, MOT_BOTTOM)]},
    {"name": "MOT_SP", "net": "BRG.MOT_SP", "layer": "F", "priority": 10, "outline": [
        (LEG_A[0] - 3.2, SP_TOP), (LEG_B[1] + 3.4, SP_TOP), (LEG_B[1] + 3.4, SP_BOTTOM), (LEG_A[0] - 3.2, SP_BOTTOM)]},
    # bottom islands under the power stage, stitched to the top pours by thermal vias (via_pitch, mm):
    # VBAT under the high-side drains, the motor nodes under each leg (rc/ecad/thermal.py scenario S3)
    {"name": "B_VBAT_A", "net": "VBAT", "layer": "B", "priority": 10, "via_pitch": 1.2, "outline": [
        (LEG_A[0] - 2.6, VBAT_BOTTOM - 1.0), (LEG_A[1] + 2.6, VBAT_BOTTOM - 1.0), (LEG_A[1] + 2.6, -7.0),
        (LEG_A[0] - 2.6, -7.0)]},
    {"name": "B_VBAT_B", "net": "VBAT", "layer": "B", "priority": 10, "via_pitch": 1.2, "outline": [
        (LEG_B[0] - 2.6, VBAT_BOTTOM - 1.0), (LEG_B[1] + 2.6, VBAT_BOTTOM - 1.0), (LEG_B[1] + 2.6, -7.0),
        (LEG_B[0] - 2.6, -7.0)]},
    {"name": "B_MOT_A", "net": "MOT_A", "layer": "B", "priority": 10, "via_pitch": 1.2, "outline": [
        (LEG_A[0] - 3.2, MOT_TOP), (LEG_A[1] + 2.9, MOT_TOP), (LEG_A[1] + 2.9, MOT_BOTTOM), (LEG_A[0] - 3.2, MOT_BOTTOM)]},
    {"name": "B_MOT_B", "net": "MOT_B", "layer": "B", "priority": 10, "via_pitch": 1.2, "outline": [
        (LEG_B[0] - 3.1, MOT_TOP), (LEG_B[1] + 3.4, MOT_TOP), (LEG_B[1] + 3.4, MOT_BOTTOM), (LEG_B[0] - 3.1, MOT_BOTTOM)]},
    # 30 A return: the shunt's GND end sits in a ground island with a 1 mm via array down to the B.Cu
    # plane (via_pitch: layout/preroute.py fills the island with vias; thermal.py models them)
    {"name": "SHUNT_GND", "net": "GND", "layer": "F", "priority": 11, "via_pitch": 1.0, "outline": [
        (CORRIDOR_X - 3.4, 13.2), (CORRIDOR_X + 3.4, 13.2), (CORRIDOR_X + 3.4, SP_BOTTOM),
        (CORRIDOR_X - 3.4, SP_BOTTOM)]},
]

# inner planes (4-layer board, boards/apex_rc/apex_rc.zen stackup): In1 one solid ground plane; In2 split
# at MCU_SPLIT_X into VBAT under the power stage (a second 30 A path and heat spreader under the FETs) and
# 3V3 under the ESP32 module / IMU / logic buck. Every pad of a plane net in its region gets a via
# (layout/preroute.py), so the router treats these nets as joined through the plane there.
MCU_SPLIT_X = -13.4             # between the module's right end (-14.75) and the MOT_A pour (-12.2)
PLANE_GAP = 0.5                 # copper gap of the In2 split
_IX0, _IX1, _IY0, _IY1 = -34.5, 34.5, -24.5, 24.5
INNER_PLANES = [
    {"name": "L2_GND", "net": "GND", "layer": "In1", "outline": [(_IX0, _IY0), (_IX1, _IY0), (_IX1, _IY1), (_IX0, _IY1)]},
    {"name": "L3_VBAT", "net": "VBAT", "layer": "In2", "outline": [
        (MCU_SPLIT_X + PLANE_GAP / 2, _IY0), (_IX1, _IY0), (_IX1, _IY1), (MCU_SPLIT_X + PLANE_GAP / 2, _IY1)]},
    {"name": "L3_3V3", "net": "3V3", "layer": "In2", "outline": [
        (_IX0, _IY0), (MCU_SPLIT_X - PLANE_GAP / 2, _IY0), (MCU_SPLIT_X - PLANE_GAP / 2, _IY1), (_IX0, _IY1)]},
]

KEEPOUTS = []    # the antenna keep-out of the module footprint lies wholly past the left edge

TEXTS = [
    ("APEX RC v1", 0.0, 22.6, "F", 1.2, False),
    ("BAT+", 29.5, -17.7, "F", 1.0, False),
    ("BAT-", 20.4, 24.2, "F", 1.0, False),
    ("MOT A", -6.15, 2.4, "F", 1.0, False),
    ("MOT B", 14.85, 2.4, "F", 1.0, False),
    ("APEX RC main board  70x50  4L 2oz", 8.0, -22.6, "B", 1.0, True),   # clear of the header pins
]
