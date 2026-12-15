"""Scale interior of the RC body (MODELLED): a printed tub (floor, dash, transmission tunnel, one bucket seat), a
1:10 driver bust, a steering wheel on its column, and the helmet visor. It hangs in the body: the floor and the dash
are trimmed by the body's inner skin, so their edges land on it (glued in; the interior comes off with the body).

Packaging (vehicle frame, mm): right-hand drive, because the board fan and its roof vent sit on the left (rc/ecad
parts.yaml `fan`, rc.cad.body.fan_vent). The floor stays above every chassis part in the cabin (wires, battery
leads, motor, fan bracket) and has an opening over the fan, so the fan still draws from the roof vent through the
cabin (audit `fan`: air column from the fan intake to the roof). The bust is the usual RC figure: torso and head at
scale, legs shortened so they stay above the floor."""
from __future__ import annotations

import numpy as np
from build123d import Axis, Pos

from . import lib

FLOOR_Z = 64.0             # tub floor underside: above the hall/servo leads (<= 57) and the battery pigtails (<= 52)
FLOOR_T = 1.2              # floor / dash thickness (= print.min_wall, 3 perimeters; 2.0 left the car 10 % heavy)
FLOOR_X = (-172.0, -76.0)  # just behind the seat back to the dash (the strip behind the seat was hidden weight)
VENT_HOLE_R = 16.0         # floor opening over the 30 mm fan (radius > the fan's 14.4 mm venturi bore)
SEAT_Y = -30.0             # driver centreline: right half of the cabin (RHD)
HIP_X = -152.0             # hip point (1:10 of a low GT seating position behind the B-pillar line)
DASH_X = (-96.0, -80.0)    # dash under the windscreen base (windscreen cut starts at x = -71.5)
DASH_TOP = 88.0            # just under the belt line at the scuttle (89 at 1:10)
DASH_LIP_R = 1.6           # rounded dash top edge (a 3 mm rod was 5 g of the 10 % overweight)
TUNNEL_W = 12.0            # centre console width
TUNNEL_H = 10.0
SEAT_W = 26.0              # bucket seat width (1:10 of a 0.5 m race seat, + shell)
HELMET_SEAT_GAP = 0.05     # neck-to-helmet glue gap (inside the audit's 0.08 mm contact tolerance)
HELMET_R = 11.0            # 1:10 helmet (0.22 m)
WHEEL_R = 7.5              # 1:10 of a 350 mm wheel, + rim section below
WHEEL_RIM_R = 1.2            # rim section 2.4 mm
COLUMN_R = 1.2
HAND_R = 2.6               # fist
HAND_GAP = 0.1             # the fists rest against the back of the rim (wrapped round it, the rim cut left 0.8 mm shells)
TORSO_HALF_H = 11.0        # torso top stays 1.5 mm under the chin bar (it ran into it and left a feather ring)
SEAT_PAN = (15.0, 13.0, 0.5)   # flat underside of the figure: behind / ahead of the cushion centre, and each side (mm)


def _hip():
    return np.array([HIP_X, SEAT_Y, FLOOR_Z + FLOOR_T])


def tub(inner_skin):
    """Floor + dash + tunnel + bucket seat, one printed part, trimmed by the body's inner skin."""
    x0, x1 = FLOOR_X
    big = 200.0
    floor = lib.rbox(x1 - x0, big, FLOOR_T, c=((x0 + x1) / 2, 0.0, FLOOR_Z + FLOOR_T / 2))
    # dash: a hollow moulding (2 mm face toward the driver + 2 mm top), open at the front under the scuttle
    dash = lib.rbox(FLOOR_T, big, DASH_TOP - FLOOR_Z, c=(DASH_X[0] + FLOOR_T / 2, 0.0, (DASH_TOP + FLOOR_Z) / 2))
    dash = dash + lib.rbox(DASH_X[1] - DASH_X[0], big, FLOOR_T, c=(sum(DASH_X) / 2, 0.0, DASH_TOP - FLOOR_T / 2))
    # dash: rounded top lip toward the driver, binnacle in front of the wheel
    dash = dash + lib.cyl(DASH_LIP_R, big, (DASH_X[0], -big / 2, DASH_TOP - DASH_LIP_R), (0, 1, 0))
    dash = dash + lib.rbox(8.0, 18.0, 6.0, r=3.0, c=(DASH_X[0] - 1.0, SEAT_Y, DASH_TOP - 1.0))
    s = (floor + dash) & inner_skin
    s = s - lib.cyl(VENT_HOLE_R, 20.0, tuple(_fan_xy()) + (FLOOR_Z - 5.0,))
    zt = FLOOR_Z + FLOOR_T
    tl = DASH_X[0] - x0 - 2.0
    tunnel = lib.rbox(tl, TUNNEL_W, TUNNEL_H, r=3.0, c=(x0 + 2.0 + tl / 2, 0.0, zt + TUNNEL_H / 2))
    # hollow console, open underneath (walls 1.5 mm)
    tunnel = tunnel - lib.rbox(tl - 3.0, TUNNEL_W - 3.0, TUNNEL_H - 1.5, r=1.5,
                               c=(x0 + 2.0 + tl / 2, 0.0, zt - 0.01 + (TUNNEL_H - 1.5) / 2))
    s = s + tunnel
    s = s + seat()
    return s


def _fan_xy():
    from . import chassis as C
    f0 = C.fan_mount_dims()["f0"]
    return np.array([f0[0], f0[1]])


def seat():
    """Bucket seat on the floor: cushion, raked back with side bolsters and a head restraint."""
    h = _hip()
    zt = h[2]
    cushion = lib.rbox(24.0, SEAT_W, 4.0, r=4.0, c=(h[0] + 6.0, SEAT_Y, zt + 2.0))
    back = lib.rbox(4.0, SEAT_W, 34.0, r=3.0, c=(0, 0, 17.0))
    for sg in (1, -1):                                           # side bolsters
        back = back + lib.rbox(7.0, 3.0, 26.0, r=1.2, c=(3.5, sg * (SEAT_W / 2 - 1.5), 13.0))
    back = back.rotate(Axis.Y, -14.0).moved(Pos(h[0] - 9.0, SEAT_Y, zt))
    for sg in (1, -1):                                           # cushion bolsters
        cushion = cushion + lib.rbox(20.0, 3.0, 5.0, r=1.2, c=(h[0] + 6.0, SEAT_Y + sg * (SEAT_W / 2 - 1.5), zt + 2.5))
    return cushion + back


def driver_raw():
    """Driver bust (before it is trimmed to the seat): torso, arms to the wheel, thighs and shins, neck, helmet."""
    h = _hip()
    y = SEAT_Y
    sh = h + np.array([-4.0, 0.0, 28.0])                         # shoulder line centre
    torso = lib.ellipsoid(tuple(h + np.array([-1.0, 0.0, 15.0])), (6.5, 10.5, TORSO_HALF_H), z_dir=(0.24, 0, 1))
    pelvis = lib.ellipsoid(tuple(h + np.array([2.0, 0.0, 4.5])), (8.0, 9.5, 5.0))
    s = torso + pelvis
    wc = wheel_centre()
    for sg in (1, -1):
        sp = sh + np.array([0.0, sg * 9.5, 0.0])
        el = np.array([sh[0] + 18.0, y + sg * 11.5, sh[2] - 11.0])
        hand = wc + np.array([0.0, sg * WHEEL_R, 0.0]) - wheel_axis() * (HAND_R + WHEEL_RIM_R + HAND_GAP)
        s = s + lib.limb(sp, el, 3.4, 2.8) + lib.limb(el, hand, 2.8, 2.2) + lib.sphere(HAND_R, tuple(hand))
        hp = h + np.array([4.0, sg * 5.0, 4.0])
        kn = np.array([HIP_X + 30.0, y + sg * 6.5, h[2] + 9.0])
        ft = np.array([DASH_X[0] - 6.0, y + sg * 7.0, h[2] + 4.0])
        s = s + lib.limb(hp, kn, 4.2, 3.2) + lib.limb(kn, ft, 3.0, 2.4)
        s = s + lib.ellipsoid(tuple(ft + np.array([1.5, 0, 0.5])), (4.0, 2.4, 2.6))
    neck = lib.limb(sh + np.array([0.5, 0, -2.0]), helmet_centre() + np.array([0.0, 0, -6.0]), 3.4, 3.2)
    return s + neck


def helmet_centre():
    h = _hip()
    return h + np.array([-2.0, 0.0, 39.0])


def helmet(grow=0.0):
    c = helmet_centre()
    s = lib.sphere(HELMET_R + grow, tuple(c))
    s = s + lib.ellipsoid(tuple(c + np.array([2.0, 0, -7.5])),
                          (HELMET_R * 0.9 + grow, HELMET_R * 0.85 + grow, 4.0 + grow))   # chin bar
    return s


def visor():
    """Dark visor band on the helmet front (separate part; its inner face lies on the helmet)."""
    c = helmet_centre()
    shell = lib.sphere(HELMET_R + 0.6, tuple(c)) - lib.sphere(HELMET_R, tuple(c))
    band = lib.rbox(HELMET_R, 2 * HELMET_R * 0.8, 5.5, r=0.0, c=(c[0] + HELMET_R * 0.75, c[1], c[2] - 0.5))
    return shell & band


def wheel_centre():
    return np.array([DASH_X[0] - 17.0, SEAT_Y, DASH_TOP + 2.0])


def wheel_axis():
    ax = np.array([1.0, 0.0, 0.45])
    return ax / np.linalg.norm(ax)


def steering_wheel():
    """Wheel rim + 3 spokes + column into the dash binnacle."""
    wc = wheel_centre()
    ax = wheel_axis()
    # one revolve (rim section as splines + a 1.5 mm web), then three windows cut from the web leave the spokes
    # (OCCT fuses of round spokes into a torus came out inverted, so the wheel is built this way)
    R, r, w = WHEEL_R, WHEEL_RIM_R, 0.75          # web 1.5 mm (>= print.min_wall)
    c = np.cos(np.radians(np.arange(-150, 151, 30)))
    sn = np.sin(np.radians(np.arange(-150, 151, 30)))
    arc = [(R + r * ci, r * si) for ci, si in zip(c, sn)]
    prof = [("l", [(0.0, -w), arc[0]]), ("s", arc), ("l", [arc[-1], (0.0, w)])]
    disc = lib.revolve_spline(prof)
    for k in range(3):
        a0 = np.radians(90.0 + 120.0 * k + 18.0)
        a1 = np.radians(90.0 + 120.0 * (k + 1) - 18.0)
        ts = np.linspace(a0, a1, 9)
        pts = [(2.8 * np.cos(t), 2.8 * np.sin(t)) for t in ts[::-1]] + [((R - r + 0.2) * np.cos(t), (R - r + 0.2) * np.sin(t)) for t in ts]
        disc = disc - lib.prism(lib.round_poly(pts, 0.8, 3), 4.0, z0=-2.0)
    disc = disc + lib.cyl(2.2, 2.0, (0, 0, -1.0))
    s = lib.loc_from_matrix(lib.frame_matrix(tuple(wc), tuple(ax), (0, 0, 1))) * disc
    col_end = np.array([DASH_X[0] - 1.0, SEAT_Y, wc[2] + (DASH_X[0] - 1.0 - wc[0]) * ax[2] / ax[0]])
    return s + lib.rod(wc, col_end + ax * 2.0, COLUMN_R)


def parts(inner_skin):
    """[(name, solid, material, printed)] in vehicle coordinates."""
    t = tub(inner_skin)
    sw = steering_wheel() - t
    hm = helmet()
    vz = visor()
    drv = driver_raw() - t - sw - helmet(HELMET_SEAT_GAP)    # glued seat: touching, not overlapping
    # the figure sits flat on the cushion: without this the pelvis and thighs wrapped round the cushion's rounded
    # front and rear edges in slivers under 0.6 mm (print.min_wall 1.2)
    h = _hip()
    drv = drv - lib.rbox(SEAT_PAN[0] + SEAT_PAN[1], SEAT_W + 2 * SEAT_PAN[2], 40.0, r=0.0,
                         c=(h[0] + 6.0 + (SEAT_PAN[1] - SEAT_PAN[0]) / 2, SEAT_Y, h[2] + 4.0 - 20.0))
    drv = max(drv.solids(), key=lambda q: q.volume)
    sw = max(sw.solids(), key=lambda q: q.volume)
    return [("interior_tub", t, "interior", True), ("driver_figure", drv, "suit", True),
            ("driver_helmet", hm, "helmet", True), ("driver_visor", vz, "visor", False),
            ("steering_wheel", sw, "interior", True)]


MASS_VISOR = 0.0003        # kg, vacuum-formed smoke PETG visor (estimate)
