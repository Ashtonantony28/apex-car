"""Named CAD constants (mm unless stated) that the spec does not carry, each with its reason.

Dimensions that exist in spec/car.yaml are never repeated here: modules read them through apex.spec.
"""
# ---------------------------------------------------------------- frame weldment
TUBE_END_EXTENSION = 0.6      # x the largest OD at a node: how far a tube runs past the node before trimming
MITRE_BOX = 6000.0            # half-space box size for mitre cuts (larger than the car)
CLEVIS_TAB_T = 4.0            # suspension clevis tab thickness (4 mm 4130 plate)
CLEVIS_GAP = 36.0             # between the tabs: bushing sleeve length
CLEVIS_TAB_R = 19.0           # tab eye radius (M12 bolt + 13 mm land)
PIVOT_BOLT_R = 6.0            # M12 pivot bolts

# ---------------------------------------------------------------- body
# Wheel-arch outlines in side view, polar about the static wheel centre (theta 0 = forwards, 90 = up):
#   rho(theta) = unloaded tyre radius + a + b * |sin(theta)|,   straight down below the wheel centre.
# "lip" is the opening in the skin, "house" the liner behind it. Both are set from the audit's sweep grid (every
# steer x bump pose of the tyre envelope): the lip is >= 15 mm outside every swept tyre point within 60 mm of the
# skin, the house >= 15 mm outside every swept point (the tyre crown at lock + bump swings inboard of the lip, so
# the house is larger than the lip). The audit (car.cad.audit, ARCH_MIN) checks both at every pose.
ARCH_LIP = {"front": (38.0, 38.0), "rear": (27.0, 40.0)}
ARCH_HOUSE = {"front": (52.0, 35.0), "rear": (31.0, 42.0)}
ARCH_INNER_Y = 560.0          # arch cut-outs start this far from the centre plane (inboard of the tyre at lock)
BODY_LOFT_STATIONS = 60       # loft sections between the nose and tail run-outs (plus 16 clustered in them and the
#                               feature stations of body_lines.FEATURE_STATIONS)
UNDERSIDE_INSET = 88.0        # floor opening: plan outline inset from the widest line (keeps the sill returns; the sill tubes at
#                               y 722 stay inside the opening at the waist of the body, half width 828)
UNDERSIDE_TOP_Z = 400.0       # floor opening is cut up to this height inside the inset outline
UNDERSIDE_X = (-3050.0, 600.0)  # floor opening from the diffuser front edge to the splitter rear edge
INNER_SKIN_END = 0.35         # inner skin loft starts/ends at this fraction of the nose / tail run-out

# ---------------------------------------------------------------- wheel / hub axial stations
# All in the wheel frame: origin at the wheel centre, +a outboard along the spin axis, r radial (mm).
WHEEL_ET = 38.0               # wheel mounting pad inboard face (5x114.3 fitment, ET38)
WHEEL_PAD_T = 12.0
WHEEL_PCD = 114.3
WHEEL_STUD_R = 6.0            # M12x1.5 studs
WHEEL_CENTRE_BORE_R = 32.0    # 64 mm hub-centric bore
WHEEL_SPOKES = 10
WHEEL_PAIR_DEG = 11.0         # the ten spokes stand in five pairs: half angle between the two spokes of a pair
WHEEL_SPOKE_W = 26.0          # spoke width at the back of the dish
WHEEL_SPOKE_DRAFT_DEG = 3.0   # draft of the spoke flanks (windows open towards the wheel face)
WHEEL_WINDOW_R0, WHEEL_SLOT_R0 = 98.0, 126.0   # inner radius of the windows between pairs / of the slots inside a pair
WHEEL_NUT_AF, WHEEL_NUT_H = 19.0, 17.0         # M12 x 1.5 wheel nut (19 mm AF, typ.)
RIM_FLANGE_H = 17.5           # J flange height
RIM_WALL = 6.0
RIM_DROP = 20.0               # drop-centre depth
TYRE_WALL = 9.0
TREAD_GROOVES = (-56.0, -20.0, 20.0, 56.0)   # circumferential groove centres across the tread (mm)
TREAD_REF_HALF_WIDTH = 112.5  # groove stations above are for the 225 section; scaled with the section width
TREAD_GROOVE_W, TREAD_GROOVE_D = 9.0, 7.0
TREAD_SLOTS = 40              # lateral shoulder slots per side
HUB_FLANGE_R, HUB_FLANGE_T = 70.0, 10.0
HUB_SPINDLE_R = 30.0          # bearing inner race bore (60 mm)
BEARING_OUTER_R = 42.0        # 84 mm OD double-row unit
BEARING_A = (-40.0, 12.0)     # bearing axial extent
UPRIGHT_BOSS_R = 54.0
UPRIGHT_BOSS_A = (-46.0, 12.0)
DISC_HAT_T = 6.0              # hat flange sandwiched between hub flange and wheel pad
DISC_CENTRE_A = 20.0          # rotor mid-plane (clears the tie-rod end, which reaches a = -3)
DISC_PLATE_T = 8.0
DISC_INNER_R = 95.0
DISC_THICKNESS = {"front": 26.0, "rear": 22.0}
CALIPER_SPAN_DEG = 62.0
CALIPER_BRIDGE_T = 26.0
CALIPER_DEPTH = 52.0          # body reaches this far inside the disc edge (pad height 47 + abutment)
CALIPER_OUTER_LEG = 31.0      # outer half incl. pad backing (keeps the body inside the spokes: a <= 66)
CALIPER_INNER_LEG = 34.0
CALIPER_NOSE_CHAMFER = {"front": 12.0, "rear": 20.0}   # 45 deg relief on the outboard inner corner of the body: follows the
#                               spoke dish as it falls to the wheel pad (>= 3 mm to the rim; the rear disc is smaller, so its
#                               caliper sits further down the dish)
RIM_CALIPER_CLEAR_MIN = 3.0   # required caliper-to-rim clearance, checked by tests/test_car_corner.py and the audit
PAD_T = 11.0
PAD_RUNNING_CLEARANCE = 0.5

# ---------------------------------------------------------------- materials: key -> (density kg/m^3, render material)
# Densities: typical handbook values (steel 7850, cast Al 2700, grey iron 7200, rubber 1150, GFRP 1750,
# laminated glass 2500, polycarbonate 1200, PU foam + cover 250, HDPE 950, ABS 1050).
MATERIALS = {
    "steel": (7850.0, "steel"), "steel_dark": (7850.0, "steel_dark"), "frame": (7850.0, "frame_paint"),
    "zinc_steel": (7850.0, "zinc"), "bolt": (7850.0, "bolt"), "spring_steel": (7850.0, "spring"),
    "damper": (2700.0, "damper"), "chrome": (7850.0, "chrome"), "stainless": (7900.0, "stainless"),
    "header": (7900.0, "header"), "cast_al": (2700.0, "cast_al"), "cast_al_dark": (2700.0, "cast_al_dark"),
    "machined_al": (2700.0, "machined_al"), "sheet_al": (2700.0, "sheet_al"), "alloy_wheel": (2700.0, "alloy_wheel"),
    "cast_iron": (7200.0, "iron"), "disc": (7200.0, "disc"), "caliper": (2700.0, "caliper"),
    "pad": (2600.0, "steel_dark"), "rubber": (1150.0, "rubber"), "tyre": (1150.0, "tyre"),
    "grp": (1750.0, "paint"), "grp_black": (1750.0, "paint_black"), "carbon": (1550.0, "carbon"),
    "glass": (2500.0, "glass"), "lens": (1200.0, "lens_clear"), "lens_red": (1200.0, "lens_red"),
    "lamp": (1200.0, "lamp"), "plastic": (1050.0, "plastic"), "seat": (250.0, "seat"), "seat_accent": (250.0, "seat_accent"),
    "leather": (900.0, "leather"), "dash": (1050.0, "dash"), "radiator": (2700.0, "radiator"),
    "tank": (2700.0, "tank"), "battery": (2300.0, "battery"), "hdpe": (950.0, "plastic"), "copper": (8900.0, "copper"),
    "harness": (1100.0, "harness"), "red_plastic": (1050.0, "red_plastic"),
    "lamp_housing": (1200.0, "lamp_housing"), "drl": (1200.0, "drl"), "mesh": (1150.0, "mesh"),
}

# ---------------------------------------------------------------- suspension hardware (mm)
BUSH_HOUSING_R = 21.0         # wishbone inner eye OD/2 (frame.PICKUP_OFFSET assumes 21)
BUSH_R, BUSH_SLEEVE_R = 17.0, 9.0   # rubber bush OD/2 and steel crush-sleeve OD/2 (M12 bolt inside)
BUSH_LEN = 34.0               # bush length: CLEVIS_GAP less 1 mm side clearance each side
BOLT_CLEAR = 0.1              # radial clearance of a bolt in its hole
LCA_TUBE_R, LCA_TUBE_WALL = 14.0, 2.5   # 28 x 2.5 mm 4130 lower wishbone legs (carry spring + damper loads)
UCA_TUBE_R = 11.0             # 22 mm solid-forged upper wishbone legs
# Cranked wishbone legs. At full lock the inboard rim flange and tyre sidewall sweep across a straight leg (found by the
# swept-wheel audit: front LCA rear leg and both front UCA legs), so those legs leave the ball joint through the
# corridor the wheel leaves free and only then turn to their pivot. Via point per (axle, arm, leg) in the arm plane:
# (mm inboard of the ball joint square to the pivot axis, mm rearward along the pivot axis).
ARM_VIA = {
    ("front", "lca", "rear"): (138.0, 33.0),    # corridor at 100-140 mm inboard ends 55 mm rearward; leg edge stays 10 mm inside it
    ("front", "uca", "front"): (170.0, 12.0),   # both upper legs share a stem that passes 12 mm behind the damper body, then fork
    ("front", "uca", "rear"): (170.0, 12.0),    # inboard of the damper (a leg ahead of the damper would meet the tyre at full lock)
}
ARM_BEND_R = 60.0             # centre-line bend radius of a cranked leg
LCA_BAR_R = 12.0              # cranked lower leg: 24 mm solid forged bar (same bending stiffness as the 28 x 2.5 tube)
UCA_STEM_R = 13.0             # shared stem of a forked upper wishbone
ARM_FORK_GUSSET = 60.0        # web between the legs at the fork of a stemmed wishbone (leg length covered)
BJ_BALL_R, BJ_SOCKET_GAP = 14.0, 0.3    # 28 mm ball; running clearance modelled in the socket
BJ_HOUSING_R, BJ_HOUSING_H = 22.0, 14.0  # ball-joint housing radius and half height
BJ_STUD_R = 8.0               # stud shank (M16x1.5 taper simplified to a cylinder)
BJ_BOSS_R, BJ_BOSS_START, BJ_BOSS_END = 17.0, 20.0, 52.0   # upright clamp boss along the stud from the ball centre
TIE_BALL_R, TIE_ROD_R = 11.0, 8.0       # tie-rod / toe-link outer ball and rod (M16 thread)
TIE_INNER_BALL_R = 13.0       # axial inner tie-rod joint in the rack end
TIE_HOUSING_R, TIE_HOUSING_H = 17.0, 11.0
TIE_BOSS_R, TIE_BOSS_START, TIE_BOSS_END = 15.0, 14.0, 40.0
ROD_END_BALL_R, ROD_END_HOUSING_R, ROD_END_W = 13.0, 19.0, 14.0   # spherical bearings (dampers, toe-link inner)
ROD_END_GAP = 24.0            # clevis gap for a spherical bearing (ball width)
CLEVIS_TAB_T_DAMPER = 5.0     # damper clevis tabs (higher single-point load than a bush tab)
UPRIGHT_LIMB = ((23.0, 16.0), (15.0, 13.0))   # cast limb semi-axes at the hub boss and at the joint boss
CALIPER_LUG_R, CALIPER_LUG_HALF_DEG, CALIPER_LUG_T = 126.0, 26.0, 18.0
CALIPER_ANGLE_DEG = {"front": 180.0, "rear": 0.0}   # front calipers trail (tie rod is ahead), rear lead (toe link behind)
PAD_SPAN_DEG = 50.0
DISC_VANES = 36
DISC_SLOTS = 8
DAMPER_BODY_R, DAMPER_BORE_R, DAMPER_ROD_R = 23.0, 20.0, 8.0    # 46 mm body, 16 mm rod (monotube coil-over)
DAMPER_BODY_START, DAMPER_BODY_END = 30.0, 245.0   # body tube along the damper from the upper eye
DAMPER_ROD_LEN = 300.0        # rod + piston: keeps the piston inside the bore from full bump to full droop
DAMPER_NECK_R = 9.0           # lower eye shank (M18): 3 mm clear of each clevis tab over the damper's swing in the arm
DAMPER_LOWER_SEAT = 52.0      # lower spring seat above the lower eye
SPRING_MEAN_R, SPRING_WIRE_R, SPRING_COILS = 33.0, 5.5, 6.0     # 2.25 in ID spring, 11 mm wire
DAMPER_UCA_CLEAR = 12.0       # min gap wanted between the damper body and an upper-wishbone leg
ARB_BAR_R = {"front": 11.0, "rear": 9.0}   # solid bar radius (sized by the dynamics model's roll rates, not here)
ARB_HALF_SPAN = 330.0         # bar end (arm hub) from the centre plane: inside the steered tyre envelope
ARB_BLOCK_OFFSET = 35.0       # bar axis from the tube it is mounted on (pillow block height)
ARB_LINK_Y = {"front": 400.0, "rear": 520.0}   # drop-link foot on the LCA (rear: outboard of the toe link crossing)
ARB_LINK_LEN, ARB_LINK_R, ARB_LINK_BALL_R = 96.0, 5.0, 9.0
ARB_X = {"front": 279.0, "rear": -2711.0}   # bar axis stations (beside N1-U1 / R2-RE2), see docs/CAR-CAD.md
ARB_Z = {"front": 266.0, "rear": 308.0}
RACK_BAR_R, RACK_HOUSING_R = 13.0, 22.0
RACK_HOUSING_HALF = 215.0     # housing half length (inner ball at full lock stays outside it)
RACK_PINION_Y = 140.0         # pinion station on the rack (LHD: left of centre)
RACK_PINION_OFFSET = 22.0     # pinion axis above the rack axis (rack r 13 + pinion shaft r 8 + 1 mesh clearance)
RACK_CLAMP_Y = 185.0
BELLOWS_R = (19.0, 23.5)      # gaiter valley / crest radius: 1.3 mm above the F1-F2 rail under it
COLUMN_SHAFT_R, COLUMN_TUBE_R = 9.5, 22.0
COLUMN_TUBE_S = (60.0, 165.0)  # column tube along the column from the wheel centre
COLUMN_UJ1_S = 200.0          # upper UJ along the column from the wheel centre
COLUMN_UJ2 = (-720.0, 330.0, 509.0)   # second UJ: directly under the dash bar D1-TU1 (the column axis meets that tube)
COLUMN_UJ_SCALE = 0.55        # steering UJ size relative to the propshaft UJ
PINION_DIR = (-0.86, 0.12, 0.50)   # pinion input axis (rearward, up), ~11 deg from the lower shaft
PINION_UJ3_DIST = 110.0
STEERING_WHEEL_TUBE_R = 14.0
CV_BALL_R, CV_HOUSING_R = 24.0, 42.0
CV_OUTER_A = -88.0            # outer CV joint centre along the spin axis from the wheel centre
CV_SHAFT_R = 13.0
HUB_STUB_R = 13.0             # splined CV stub through the rear hub
CONTACT_FIT = 0.3             # modelled running clearance in spherical joints

# ---------------------------------------------------------------- driveline (mm)
DIFF_Z = 318.0                # diff centre height: 10 mm above the rear wheel centre, clears the exhaust under the inner CV
DIFF_CV_Y = 165.0             # inner (plunging) CV joint centre from the centre plane at static
BACKPLATE_T = 12.0            # engine back-plate (layout.driveline_stations uses the same 12 mm)
BELL_R_FRONT, BELL_R_REAR, BELL_WALL = 160.0, 112.0, 8.0   # bellhousing inside radius at the engine / gearbox end
GEARBOX_SECTIONS = ((0.0, 118.0, 122.0), (0.12, 112.0, 124.0), (0.48, 98.0, 112.0), (0.66, 74.0, 84.0), (1.0, 56.0, 58.0))
#                    ^ (fraction of GEARBOX_LENGTH, half width, half height) of the cast casing
GEARBOX_FLANGE_R = 50.0       # output flange
SHIFTER_X_FROM_REAR = 70.0    # shift turret ahead of the gearbox rear face
PROP_TUBE_R, PROP_TUBE_WALL = 30.0, 2.0   # 60 x 2 mm propshaft tube
DIFF_CARRIER_R, DIFF_HALF_WIDTH = 105.0, 96.0
DIFF_NOSE_LEN = 250.0         # pinion flange face ahead of the diff centre
ENGINE_MOUNT_X = -95.0        # isolator station on the F1-F2 rails: ahead of the LCA rear pickup clevis (x -222 .. -178)
ENGINE_MOUNT_R, ENGINE_MOUNT_H = 30.0, 35.0
ENGINE_BRACKET_X = (-262.0, -198.0)   # bracket flange on the block skirt: below the header primaries, behind the water inlet
ENGINE_BRACKET_TOP = 335.0    # header is at z >= 343 over this flange
STARTER_R, STARTER_LEN = 38.0, 160.0
DIFF_MASS = 24.0              # kg, typ. 7.5 in LSD final-drive unit with oil (bought-in; the solid casing would overstate it)

# ---------------------------------------------------------------- cooling, exhaust, fuel, electrics (mm)
RAD_CORE_X = (520.0, 560.0)   # core between the fan pack (behind) and the nose intake; nose bulkhead tubes end at x = 479
RAD_HALF_W = 290.0
RAD_CORE_Z = (250.0, 470.0)   # top tank port must clear N2-N2 (top at 459), bottom port N1-N1 (top at 189)
RAD_TANK_H = (45.0, 35.0)     # bottom / top tank heights
RAD_PORT_Y = 170.0            # top port on the left (+y), bottom port on the right (-y): clear of the N1L-N2R diagonal
HOSE_R, HOSE_WALL = 19.0, 3.5
EXH_R, EXH_WALL = 27.0, 1.5   # 54 x 1.5 mm stainless (header outlet bore 55 mm)
EXH_TUNNEL_Y, EXH_TUNNEL_Z = -105.0, 203.0   # pipe station in the tunnel: above the floor cross tubes, beside the propshaft
EXH_REAR_Y, EXH_REAR_Z = -192.0, 226.0       # under the right inner CV joint, over R1-R1 / RM-RM
CAT_R, CAT_X = 42.0, (-1330.0, -1570.0)      # catalyst body between the T2 and T2b floor crossmembers
MUFFLER_C = (-2962.0, 320.0)  # transverse muffler centre (x, z) behind the tail bulkhead, inside the diffuser opening
MUFFLER_AB = (80.0, 70.0)     # oval semi-axes (x, z)
MUFFLER_HALF = 310.0
TAILPIPE_Y, TAILPIPE_Z, TAILPIPE_R, TAILPIPE_END_X = 95.0, 298.0, 30.0, -3222.0
TANK_X, TANK_HALF_W, TANK_Z = (-2285.0, -1995.0), 330.0, (470.0, 680.0)   # above the diff nose, between hoop and rear towers
TANK_SHELL_MASS = 6.5         # kg: 2.5 mm 5083 shell of this size incl. baffles (the solid is not hollowed)
BATTERY_X, BATTERY_Y, BATTERY_H = (-1915.0, -1836.0), (-540.0, -355.0), 170.0   # 185 x 79 x 170 mm AGM (Odyssey PC680 size), behind the passenger seat
BATTERY_MASS = 7.0            # kg: 16 Ah AGM of that size (EnerSys Odyssey PC680 datasheet: 7.0 kg)
FLOOR_T = 2.0                 # aluminium floor panels (5754), riveted to the top of the floor tubes
FLOOR_EDGE_INSET = 22.0       # floor panel edge inside the tube axes (clears posts and diagonals rising from the nodes)
PEDAL_Y = {"clutch": 455.0, "brake": 360.0, "throttle": 275.0}   # LHD, brake on the spec heel-point line
PEDAL_PIVOT = (-560.0, 195.0)  # pedal pivot (x, z): floor-hinged pedals
PEDAL_PAD = (-512.0, 345.0)    # pad centre (x, z) at rest
MASTER_CYL_R, MASTER_CYL_LEN = 16.0, 120.0

# ---------------------------------------------------------------- interior (mm)
SEAT_HALF_W = 163.0           # cushion half width: between the tunnel truss (y 189) and the sill, centred on the H-point
SEAT_RAIL_H = 25.0            # seat rails on the floor panel
SEAT_RECLINE_DEG = 20.0       # back angle from vertical (head restraint stays ahead of the main hoop)
SEAT_BACK_LEN = 720.0         # along the back from the seat base to the top of the head restraint
HPOINT_ABOVE_CUSHION = 78.0   # H-point above the compressed cushion surface (thin race-seat pad)
SEAT_MASS = 9.0               # kg per seat: GRP shell + pad + rails, typ. (the solid is not hollowed)
DASH_HALF_W = 628.0           # between the scuttle hoop legs (y 660)
DASH_PROFILE = ((-932.0, 842.0), (-840.0, 856.0), (-750.0, 850.0), (-752.0, 780.0), (-800.0, 702.0), (-900.0, 642.0),
                (-958.0, 652.0), (-952.0, 780.0))   # closed (x, z) section behind the cowl tube DL-DL, above the tunnel top
DASH_MASS = 6.0               # kg: moulded shell, typ. (the solid is not hollowed)
CONSOLE_T = 3.0               # tunnel top panel
CONSOLE_OVERHANG = 15.0       # panel edge outside the upper tunnel rail axes
GEAR_KNOB_Z = 705.0           # knob centre height (a hand's reach below the wheel rim)

# ---------------------------------------------------------------- body panels (mm)
GAP_OPENING, GAP_FIXED = 3.5, 2.0     # shut-line width of opening panels (doors, bonnet, boot lid) / fixed joints
NOSE_SPLIT_X = 455.0          # front clip joint: ahead of the front arch lip (arch front edge at x = 346)
SCUTTLE_X = -695.0            # bonnet rear edge = door front edge = windscreen base station
TAIL_SPLIT_X = -2860.0        # rear clip joint: behind the rear arch lip
SILL_Z = 265.0                # sill / door joint height
BONNET_EDGE = 0.78            # bonnet side shut line as a fraction of the local body half width
ROOF_X = (-1150.0, -1940.0)   # roof panel front / rear edge (windscreen header, backlight top)
BACKLIGHT_X = -2350.0         # rear window base
# Seam between the body side and the top panels as the section parameter t (control index of the section
# B-spline: 7 = shoulder / wing crest, 8 = glass base / bonnet valley, 10 = cant rail, 12 = centre line) against station x:
# bonnet edge in the valley inboard of the wing crest, up the A-pillar to the cant rail, down the C-pillar to the boot-lid edge.
TOP_EDGE_T = ((455.0, 8.25), (-695.0, 8.25), (-1150.0, 10.3), (-1940.0, 10.3), (-2350.0, 8.9), (-2530.0, 8.25), (-2860.0, 8.25))
T_FLOOR = 2.1                 # lower edge of the body side: the floor opening starts at the rocker tuck-under (at 2.0 the
#                               sill's return lip reached y 715, into the S1-D1 / S2-W1 uprights at y 700 +- 19)
GLASS_BOND_GAP = 0.4          # bonded glass / roof joints: adhesive line (below the audit contact tolerance)
PANEL_STATION_PITCH = 90.0    # loft sections of a panel are at most this far apart (the one-piece skin uses 88 mm)
PANEL_T_STEP = 0.1            # section-parameter spacing of the points each panel arc is interpolated through
T_SIDE_MAX, T_TOP_MIN = 10.6, 7.9   # the side / top lofts run to these fixed parameters and are then trimmed to the seam in plan
SEAM_Z = 450.0                # the plan-view seam trim only acts above this height (the seam is always higher)
PANEL_SLIVER_MM3 = 3000.0     # offcuts smaller than this where two shut lines cross are discarded
NOSE_TIP_SOLID = 0.30         # the same at the nose: deeper (15 mm), because the leading edge turns under into the intake face
CLIP_TIP_SOLID = 0.12         # the last fraction of the nose / tail run-out is a solid fascia (the skin is too steep to offset)
SILL_JOINT_X = (-330.0, -2120.0)   # sill / door joint runs from inside the front arch to inside the rear arch
BODY_PAD_R = 9.0              # ball pad on the end of a panel post, bonded to the inner skin
BODY_SIDED = ("wing", "door", "sill", "bodyside")
TAIL_SPLIT_T = 4.35           # tail panel (ducktail) above / rear bumper below: section parameter of the joint (z ~ 620)
TAIL_SPLIT_Z = 620.0          # nominal height of that joint (aim height for posts)
BELT = ((-700.0, 905.0), (-1880.0, 908.0))        # door top / side-glass base line (x, z)
DOOR_X = (-695.0, -1850.0)    # door front (= scuttle joint) / rear edge
SIDE_GLASS = ((-790.0, 0.0), (-1235.0, 1140.0), (-1500.0, 1165.0), (-1790.0, 1150.0), (-1850.0, 0.0))  # (x, z); z = 0: on the belt
# Nose intakes, (y, z) outlines cut along x through the intake face (left half; mirrored): the centre opening feeds the
# radiator (core 580 x 220 behind it), the outboard pair are the front brake ducts.
INTAKE_MAIN = ((0.0, 205.0), (300.0, 205.0), (345.0, 338.0), (0.0, 338.0))
INTAKE_SIDE = ((395.0, 212.0), (520.0, 222.0), (545.0, 320.0), (405.0, 330.0))
INTAKE_FILLET = 26.0
GRILLE_X = (744.0, 748.0)     # nose grille carrier: a moulded bulkhead plate across the nose behind the intake face
GRILLE_Z_MAX = 372.0          # top edge of the grille carrier (below the leading-edge fascia)
MESH_HOLE, MESH_PITCH = 15.0, 21.0   # grille mesh: diamond hole across flats / diagonal pitch (6 mm bars)
MESH_T = 4.0                  # moulded mesh thickness
RADIATOR_FACE_X = 566.0       # front face of the radiator core (car.cad.ancillaries; checked by the audit's contact graph)
INTAKE_DUCT = (14.0, 2.0, 0.5, 640.0)   # black duct behind each nose intake: outline grown by, wall, end gap to the grille
#                                         carrier / radiator face, and the closed back of the two side (brake) ducts (x)
BONNET_VENT_X = (330.0, 180.0)   # bonnet heat-extraction louvres each side of the power dome: front / rear station
BONNET_VENT_Y = (430.0, 560.0)   # inboard / outboard edge
BONNET_VENT_SLOTS = (4, 18.0)    # slots across the car, each this long (x)
BONNET_VENT_TRAY = (14.0, 24.0, 2.0)   # dark tray bonded under the louvres: margin round the slots, depth, wall
SIDE_INTAKE = ((-1882.0, 485.0), (-1992.0, 520.0), (-1972.0, 705.0), (-1882.0, 672.0))   # (x, z) on the scallop's return wall
#                               ahead of the rear arch (rear-brake / oil-cooler duct)
TAILPIPE_HOLE_R = 42.0        # round cut-out in the valance round each tailpipe (pipe radius 30 + 12 running clearance)
# Headlamp lens outline on the nose as (x, t): a slim blade that follows the wing crest (t = 7) back from the leading
# edge, swept back at its outer rear corner. Rounded in (x, HEADLAMP_T_MM x t) space.
HEADLAMP_LOOP = ((474.0, 7.02), (522.0, 8.50), (752.0, 8.12), (792.0, 7.74), (742.0, 7.22))
HEADLAMP_T_MM, HEADLAMP_FILLET = 90.0, 20.0
HEADLAMP_HOUSING = (9.0, 22.0, 60.0, 42.0)   # housing outline inside the lens outline, pocket inside the housing outline (mm),
#                               housing depth and pocket depth below the lens
HEADLAMP_PROJ = ((0.32, 7.78, 25.0), (0.60, 7.72, 21.0))   # projector lenses: (fraction of the lamp length from the rear, t, radius)
HEADLAMP_PROJ_DEPTH = 31.0    # projector centre below the outer skin
HEADLAMP_DRL = (0.16, 0.86, 0.19, 0.11)   # LED strip: from / to (fractions of the lamp length), offset inboard of the outer
#                               edge and width (both in t)
# Tail: a full-width light band in the cut-off tail face, (y, z) outlines (left half; mirrored about y = 0)
TAIL_BAND = ((0.0, 742.0), (575.0, 742.0), (600.0, 812.0), (0.0, 812.0))       # gloss-black band
TAIL_LAMP = ((0.0, 766.0), (330.0, 766.0), (352.0, 754.0), (552.0, 754.0), (570.0, 800.0), (352.0, 800.0), (330.0, 788.0), (0.0, 788.0))
#                               red lens: a slim strip across the car that thickens into the lamp clusters at each end
PLATE_RECESS = (260.0, (520.0, 640.0), 14.0, 3.0)   # number plate: half width, z range, recess depth, tray wall
MIRROR_FOOT, MIRROR_HEAD = (-800.0, 690.0, 890.0), (-812.0, 852.0, 946.0)   # stalk root inside the door skin, head centre
DIFFUSER_X, DIFFUSER_Z, DIFFUSER_HALF_W = (-2690.0, -3185.0), (120.0, 215.0), 560.0   # underside on the spec ground clearance;
#                               front edge behind the rear lower wishbone (rear leg, bush housing and tabs reach x -2671): at
#                               full droop the wishbone swings down through the height of a plate under it (extreme-pose audit)
DIFFUSER_FIN_Y, DIFFUSER_FIN_H = (165.0, 420.0), 70.0   # strake stations (clear of the R2-RE1 rails at y 250) and exit height
MIRROR_TRIM_T = (0.8, 1.6)    # mirror stalk root is trimmed to the skin over this section-parameter range below / above the foot
#                               (the root straddles the door, the A-pillar foot and the door glass)
SKIN_TRIM_DEPTH = 150.0       # depth of the local under-skin solid that trims a bonded pod (mirror, handle, cap) to the skin
ARCH_LINER_T, ARCH_LINER_FIT = 2.0, 0.3     # wheel-arch liner wall, and its fit under the cut edge of the arch lip
ARCH_LINER_Y = 580.0          # liner inner edge from the centre plane (outboard of the damper tops and their clevis tabs)
ARCH_LINER_LIP_INSET = 1.0    # the liner ends this far inside the outer skin surface (within the 2.5 mm skin)
ARCH_LINER_SECTIONS = 37      # loft sections over the upper half of the arch (every 5 deg)
ARCH_LINER_RETURN = 20.0      # the liner follows the lip this far inboard of the skin, then steps out to the house radius
ARCH_LINER_WALL_R = {"front": 346.0, "rear": 300.0}   # inner wall of the liner (closes the view through the arch): an
#                               annulus at y ARCH_LINER_Y from this radius out to the house. Rear: coil-over, arms, links and
#                               half-shaft all pass inside r 255 there. Front: no swept tyre point beyond r 340 comes
#                               inboard of y 604 at any steer x bump pose, and the damper top stays inside r 326
DOOR_HANDLE_AT, DOOR_HANDLE_SEMI = (-1740.0, 900.0, 800.0), (70.0, 24.0, 24.0)   # aim point near the skin; recess semi-axes (x, across) and depth
DOOR_HANDLE_BLADE = (62.0, 9.0, 7.0)   # flush pull blade across the top of the recess: half length, half height, thickness
FILLER_AT, FILLER_R, FILLER_PROUD = (-2185.0, 900.0, 830.0), 62.0, 3.0           # fuel filler flap on the rear quarter, over the tank
FILLER_GAP, FILLER_BACK = 3.0, (14.0, 10.0)   # shut line round the flush flap; backing ring: overlap behind the skin, depth
BODY_STAY_R = 6.0             # body mounting posts (12 mm tube)
MIRROR_HEAD_R, MIRROR_HEAD_SCALE = 84.0, (0.52, 1.0, 0.62)   # ellipsoidal mirror head: radius and (x, y, z) semi-axis ratios
MIRROR_STALK = ((44.0, 17.0), (36.0, 15.0))                     # stalk elliptical semi-axes at foot and head (mm)
MIRROR_POCKET, MIRROR_POCKET_INSET = 14.0, 0.86               # mirror-glass recess depth (mm) and rim inset ratio
# backrest loft sections (fraction of SEAT_BACK_LEN, half width, half thickness): half widths up to SEAT_BACK_REL_MAX
# are offsets from the cushion half width (torso, shoulder wings), larger ones are absolute (neck, head restraint)
SEAT_BACK_REL_MAX = 60.0
SEAT_BACK_SECTIONS = ((0.0, -8.0, 30.0), (0.12, 0.0, 34.0), (0.34, 2.0, 32.0), (0.50, 16.0, 33.0), (0.60, 28.0, 34.0),
                      (0.68, 22.0, 34.0), (0.74, 152.0, 35.0), (0.80, 128.0, 36.0), (0.87, 116.0, 36.0), (0.94, 108.0, 34.0),
                      (1.0, 96.0, 28.0))
DIFF_NOSE_MOUNT = (34.0, 6.0, 26.0)   # diff nose saddle: half width (y), plate thickness, half length (x), mm

# ---------------------------------------------------------------- mass roll-up (car/cad/build.py)
# Items with no solid in the CAD, lumped at a point (kg, (x, y, z) mm in the car frame, basis). All are ESTIMATES
# for a 1.1 t two-seat coupe, listed one by one in out/car/mass.json; they are not tuned to hit the spec curb mass.
FUEL_DENSITY = 745.0          # kg/m^3 petrol (EN 228 mid-range)
FUEL_FILL = 0.90              # spec curb condition: 90 % fuel
TANK_USABLE = 0.92            # usable share of the tank's outer volume (wall, baffles, ullage)
LUMPED = (
    ("coolant",                 6.5, (-100.0, 0.0, 400.0), "6 l water/glycol at 1.07 kg/l, between radiator and engine"),
    ("wiring loom, ECU, lamps units", 14.0, (-1100.0, 0.0, 500.0), "typ. loom 9 kg + ECU/fuses 2 kg + four lamp units 3 kg"),
    ("brake + clutch hydraulics, fuel lines, pump", 6.0, (-1300.0, 0.0, 250.0), "lines, fluid, reservoirs, in-tank pump: typ."),
    ("door internals, hinges, latches, seals", 24.0, (-1280.0, 0.0, 600.0), "2 x 12 kg: side-impact beam is frame; glass lifter, hinges, latch"),
    ("trim, carpet, heater, wipers, harnesses", 30.0, (-1150.0, 0.0, 450.0), "minimal trimmed cabin: heater 6, wipers 4, harnesses 5, trim 15"),
    ("bonded panel returns, flanges, paint", 22.0, (-1300.0, 0.0, 600.0), "skin solids are the 2.5 mm outer surface only: returns ~ 20 % + paint 5 kg"),
    ("fasteners, brackets, sealant not modelled", 10.0, (-1225.0, 0.0, 350.0), "allowance, ~ 1 % of curb"),
)
# Panel posts: panel -> [(frame node or "A-B@fraction" along a member, aim point (x, y, z) mm near the skin)].
# The post runs to the inner skin at the section point nearest the aim; left side listed for the sided panels.
BODY_STAYS = {
    "nose": [("N2L", (560.0, 325.0, 600.0)), ("N2R", (560.0, -325.0, 600.0)), ("N1L", (640.0, 330.0, 150.0)), ("N1R", (640.0, -330.0, 150.0))],
    "bonnet": [("STL", (20.0, 478.0, 900.0)), ("STR", (20.0, -478.0, 900.0)), ("DLL", (-610.0, 250.0, 1000.0)), ("DLR", (-610.0, -250.0, 1000.0))],
    "wing": [("N2L", (420.0, 800.0, 560.0)), ("E2L", (-425.0, 900.0, 520.0)), ("D2L", (-640.0, 830.0, 800.0))],
    "door": [("S1L-D1L@0.55", (-745.0, 900.0, 338.0)), ("D1L-D2L@0.35", (-745.0, 900.0, 626.0)), ("S3L-H1L@0.7", (-1820.0, 900.0, 434.0))],
    "sill": [("S2L-W1L@0.22", (-1200.0, 900.0, 232.0)), ("S3L-H1L@0.17", (-1950.0, 900.0, 232.0)), ("S1L-D1L@0.2", (-720.0, 900.0, 232.0))],
    "bodyside": [("WHL", (-1225.0, 580.0, 1250.0)), ("H3L", (-1960.0, 540.0, 1260.0)), ("H2L", (-2040.0, 900.0, 860.0)), ("RE2L", (-2800.0, 900.0, 610.0))],
    "roof": [("WHL", (-1260.0, 380.0, 1300.0)), ("WHR", (-1260.0, -380.0, 1300.0)), ("H3L", (-1900.0, 360.0, 1300.0)), ("H3R", (-1900.0, -360.0, 1300.0))],
    "boot_lid": [("RU2L", (-2620.0, 365.0, 1100.0)), ("RU2R", (-2620.0, -365.0, 1100.0)), ("RE2L", (-2830.0, 300.0, 1000.0)), ("RE2R", (-2830.0, -300.0, 1000.0))],
    "tail_panel": [("RE1L-RE2L@0.8", (-3060.0, 330.0, 950.0)), ("RE1R-RE2R@0.8", (-3060.0, -330.0, 950.0))],
    "rear_bumper": [("RE1L", (-2960.0, 850.0, 440.0)), ("RE1R", (-2960.0, -850.0, 440.0)), ("RE1L-RE2L@0.6", (-3010.0, 800.0, 570.0)), ("RE1R-RE2R@0.6", (-3010.0, -800.0, 570.0))],
}
CLIP_SPLIT = 0.4             # moulding split on the bottom centre line of the nose / tail clip skins (mm)
DIFFUSER_FLAT, DIFFUSER_T = 30.0, 4.0    # flat lip ahead of the ramp and plate thickness
SPLITTER_X, SPLITTER_Z, SPLITTER_OUT = (440.0, 768.0), (122.0, 130.0), 22.0   # front splitter blade: rear / front edge, underside /
#                               top (2 mm above the spec ground-clearance line; the spec clearance excludes the splitter), and how far
#                               it stands outboard of the body's floor edge
SPLITTER_STAY_Y = 150.0       # the blade hangs on two stays from the N1L-N1R nose cross tube (clear of the N1 nodes at +-250)
HEADLAMP_DRL_CLEAR = 3.0      # gap between the DRL light guide and the projector lenses
DIFFUSER_STAY_INSET = 15.0    # a stay lands at least this far behind the plate's front edge
STUD_NUT_H = 9.0              # ball-joint / tie-rod stud nut height
TAB_RELIEF, BOLT_HEAD_ALLOW = 0.5, 14.0   # wishbone leg relief beside a clevis tab: side clearance, bolt head / nut height
DAMPER_CLEAR_START, DAMPER_CLEAR_LEN = 20.0, 150.0   # LCA relief cone for the coil-over: starts above the clevis tabs
DAMPER_CLEAR_R = (6.0, 16.0)  # relief radius over the spring seat radius at its start / end (damper swings ~5 deg in the arm)
SPRING_END_GAP = 0.2          # modelled gap between a ground spring end and its seat (contact tolerance 0.6)
CV_CUFF_T = 3.0               # CV boot wall thickness
CV_PLUNGE = (8.0, 5.0)        # inner (tripod) joint plunge allowance inboard / outboard of the static centre (modelled plunge
#                               is -5.1 .. +2.6 mm over the wheel travel: tests/test_car_corner.py)
CV_INNER_MOUTH = 14.0         # open end of the inner CV housing outboard of the static joint centre
CV_BOOT_LEN = 96.0            # inner boot small end along the shaft from the joint centre
CV_BOOT_PLEATS, CV_BOOT_PLEAT_H = 5, 2.0   # convolutions of the inner boot and their half height
CV_BOOT_FIT = 0.2             # modelled gap between the boot cuff and the housing it is clamped on (contact tolerance 0.6)
CV_BOOT_CUFF_LEN, CV_BOOT_CLAMP_LEN = 14.0, 12.0   # clamped lengths on the housing and on the shaft
RACK_SOCKET_BACK = 20.0       # inner tie-rod socket on the rack end reaches this far inboard of the ball centre (7 mm wall
#                               behind the 13 mm ball); at full lock its face stays 5 mm outside the housing
RACK_CLAMP_FOOT = (5.0, 10.0)  # rack clamp foot: starts this far below the housing, top radius (clears the gaiter at lock)
ENGINE_PEDESTAL_HALF = (34.0, 22.0)   # engine-mount pedestal half length (x) / half width (y): clear of the LCA bush housing
BRACKET_TUBE_CLEAR = 3.0      # fabricated brackets / moulded shells are relieved this far from frame tubes they pass
COPE_RESIDUAL_MM3 = 0.5       # frame joints: two tubes sharing more than this after mitre + cope get an extra trim
