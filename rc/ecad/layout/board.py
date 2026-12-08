"""Board geometry and net classes shared by the layout scripts (pure Python, no pcbnew).

Coordinates are millimetres from the board centre, x to the right, y down, looking at the top.
On the KiCad sheet the board centre sits at ORIGIN. Outline, thickness and holes come from
spec/rc.yaml `electronics` (read here so that no script carries its own numbers).
"""
import os

import yaml

_HERE = os.path.dirname(os.path.abspath(__file__))
_SPEC = os.path.join(_HERE, "..", "..", "..", "spec", "rc.yaml")
with open(_SPEC, encoding="utf-8") as _f:
    ELEC = yaml.safe_load(_f)["electronics"]

ORIGIN = (100.0, 100.0)
W, H = ELEC["board_outline"][0] * 1000.0, ELEC["board_outline"][1] * 1000.0      # 70 x 50
CORNER_R = 0.0                                       # square corners: the outline is the spec rectangle
HOLE_D = ELEC["board_holes"]["dia"] * 1000.0          # 3.2
HOLE_INSET = ELEC["board_holes"]["inset"] * 1000.0    # 3.5 from each edge to the hole centre
HOLE_XY = (W / 2 - HOLE_INSET, H / 2 - HOLE_INSET)
HOLE_KEEPOUT_R = 3.6        # copper keep-out round the M3 holes (5.5 mm screw head + 0.85 mm)
EDGE_INSET = 0.5            # pours stop this far inside the outline (rule: copper to edge 0.4)
MAX_H_TOP = ELEC["board_max_component_height_top"] * 1000.0
MAX_H_BOT = ELEC["board_max_component_height_bottom"] * 1000.0

# rules (boards/apex_rc/apex_rc.zen): JLCPCB 4-layer, 2 oz outer, designed to 0.2 mm
CLR = 0.2
TRACK = 0.2
NARROW_POWER = 0.4          # supply nets (3V3, V6, VLOGIC, VSW, buck switch nodes)
WIDE = 1.0                  # VBAT spur tracks away from the pours
POWER_NETS = ("3V3", "V6", "VLOGIC", "VSW", "VBUS", "PWR.SV_SW", "PWR.LG_SW", "PWR.SV_BOOT", "PWR.LG_BOOT",
              "BRG.GH1", "BRG.GL1", "BRG.GH2", "BRG.GL2", "BRG.GH1A_G", "BRG.GH1B_G", "BRG.GL1A_G", "BRG.GL1B_G", "BRG.GH2A_G", "BRG.GH2B_G",
              "BRG.GL2A_G", "BRG.GL2B_G",
              "BRG.VCP")
# supply nets that carry amperes (servo rail, its switch node, battery after the switch, USB in): these
# neck to TRACK only within autoroute.NEAR_PAD of their own pads; the other POWER_NETS (gate drive, logic
# supply in, 3V3, bootstrap) may neck anywhere at a cost (each carries < 0.5 A average)
HIGH_I_NETS = ("V6", "VSW", "VBUS", "PWR.SV_SW", "PWR.LG_SW")
WIDE_NETS = ("VBAT",)
COPPER_LAYERS = 4           # F.Cu, In1.Cu (GND plane), In2.Cu (VBAT / 3V3 planes), B.Cu
PLANE_NETS = ("GND", "VBAT", "3V3")   # nets with an inner plane (placement.INNER_PLANES); F/B also get GND fills
# nets carried by the scripted pours of layout/placement.py ZONES (30 A path)
ZONE_NETS = ("VBAT", "MOT_A", "MOT_B", "BRG.MOT_SP", "GND")


def corner_holes():
    hx, hy = HOLE_XY
    return [(-hx, -hy), (hx, -hy), (hx, hy), (-hx, hy)]


def inside_outline(x, y, margin):
    """True if the point is at least `margin` inside the rectangular outline."""
    return abs(x) <= W / 2 - margin and abs(y) <= H / 2 - margin
