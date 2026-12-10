"""Suspension parts (mm, vehicle frame, LEFT side, static pose = spec hardpoints).

Ball joints: the upright carries M3 ball studs (lower stud points down into a socket in the lower-arm end,
upper stud points up into a socket in the upper-arm end); a printed retaining cap closes each socket. Lower
arms hinge on 3 mm pins in the arm blocks, upper arms on 3 mm pins in the shock tower legs. The damper eyes
ride on ball studs along x (lower arm window wall, tower lug)."""
from __future__ import annotations

import math

import numpy as np
from build123d import Axis, Box, Plane, Pos, fillet

from . import layout as LY
from . import lib
from . import params as PR
from . import steering as ST

SOCKET_R = 5.5         # arm-end socket boss radius
SOCKET_H = 4.5         # half-height of the socket boss around the ball centre
TAB_R = 3.2           # steering / toe arm half-width
AXLE_HEAD_R = 3.4     # front stub-axle head: on the 5x10x4 inner race (race OD ~7), clear of the damper spring
AXLE_HEAD_T = 0.6
UPR_BOSS_H = 3.5      # upright ball-stud boss height (M3 thread length 3.5): keeps the bosses clear of the rim hub
STUD_NECK_UP = 0.5     # upright ball studs: 1 mm neck for steering/bump swivel room
GAP = 0.05             # ball to socket clearance
LCA_ROOT_L = PR.CLEAR + 2.5   # lower-arm root length kept inside the sleeve band (see lower_arm)
UCA_LUG_HALF = 2.0     # upper-arm hinge sleeve reaches 2 mm past each hinge hardpoint (tower legs start 2 mm further)
HEX_SHIM = 0.4         # shim between the outer knuckle bearing and the wheel hex
BRG_SHOULDER = 0.0     # knuckle bearings back to back in a straight 10 mm bore (press fit + retaining compound):
                       # a 0.4 mm ridge was under print.min_wall and a 1.2 mm one pushed the hub into the front spring


def hp(axle):
    return PR.params().hp[axle]


def _tilted_plane(origin, x_dir, toward):
    """Plane at origin, x along x_dir, y toward `toward` (orthogonalised)."""
    x = np.asarray(x_dir, float)
    x /= np.linalg.norm(x)
    v = np.asarray(toward, float) - np.asarray(origin, float)
    v = v - x * (v @ x)
    v /= np.linalg.norm(v)
    z = np.cross(x, v)
    return Plane(origin=tuple(map(float, origin)), x_dir=tuple(x), z_dir=tuple(z)), x, v


def _local2(plane_o, x, v, P):
    d = np.asarray(P, float) - plane_o
    return (float(d @ x), float(d @ v))


def socket(center, opening_dir):
    """Ball socket boss (cylinder along z) with the ball cavity and a conical neck opening toward opening_dir
    (+1 = opening up, -1 = opening down). Returns (boss, cavity_cut)."""
    c = np.asarray(center, float)
    boss = lib.cyl(SOCKET_R, 2 * SOCKET_H, (c[0], c[1], c[2] - SOCKET_H))
    cut = lib.sphere(PR.BALL_D / 2 + GAP, tuple(c))
    cut = cut + lib.cone(1.9, 3.6, SOCKET_H + 0.2, tuple(c), (0, 0, opening_dir))
    cut = cut + lib.cyl(PR.BALL_D / 2 + GAP, SOCKET_H + 0.2, tuple(c), (0, 0, -opening_dir))   # cap bore
    return boss, cut


def socket_cap(center, opening_dir):
    """Printed retaining cap pressed into the socket's cap bore (holds the ball)."""
    c = np.asarray(center, float)
    sgn = -opening_dir
    # the cap skirt starts high enough on the ball that its lip is >= print.min_wall (0.55 R left a 0.4 mm lip)
    r = PR.BALL_D / 2 + GAP
    h0 = math.sqrt(max(r * r - (r - PR.params().min_wall - 0.2) ** 2, 0.0))
    cap = lib.cyl(PR.BALL_D / 2 + GAP - 0.02, SOCKET_H - h0, (c[0], c[1], c[2] + sgn * h0), (0, 0, sgn))
    cap = cap + lib.cyl(PR.BALL_D / 2 + 1.0, PR.params().min_wall, (c[0], c[1], c[2] + sgn * SOCKET_H), (0, 0, sgn))
    return cap - lib.sphere(PR.BALL_D / 2 + GAP, tuple(c))


# ------------------------------------------------------------------------------------------------ lower arm
def lower_arm(axle):
    """Flat PETG lower wishbone: hinge sleeve on the 3 mm pin, socket at the outer ball, window for the damper eye
    with the damper ball-stud wall."""
    h = hp(axle)
    b = LY.blocks(axle)
    xs0, xs1 = b["sleeve"]
    yp, zp = b["yp"], b["zp"]
    LO, DL = h["lca_outer"], h["damper_lower"]
    hs = lib.ball_stud_height(ST.STUD_NECK)
    zc = 0.5 * (zp + LO[2])
    t = PR.ARM_T
    wall_x = DL[0] - hs                     # damper stud collar seats on this face
    # root: the plate stays within the sleeve band for LCA_ROOT_L past each sleeve end, so its corners clear the
    # tower foot flanges by the swept clearance at full bump (they came within 1.13 mm)
    pts = [(xs1, yp - 3.0), (xs1, yp + 3.5), (xs1 - LCA_ROOT_L, yp + 3.5), (DL[0] + 6.5, DL[1] - 7.0), (LO[0] + 5.0, LO[1] - 4.0),
           (LO[0] + 3.0, LO[1] + 3.0), (LO[0] - 4.0, LO[1] + 3.0), (wall_x - 5.0, DL[1] + 5.0),
           (wall_x - 5.0, DL[1] - 7.0), (xs0 + LCA_ROOT_L, yp + 3.5), (xs0, yp + 3.5), (xs0, yp - 3.0)]
    s = lib.prism(lib.round_poly(pts, 3.0, 4), t, z0=zc - t / 2)
    s = s + lib.cyl(PR.ARM_SLEEVE_OD / 2, xs1 - xs0, (xs0, yp, zp), (1, 0, 0))
    boss, cut = socket(LO, +1)              # upright stud comes from above
    s = s + boss
    # damper window + stud boss on its rear wall
    win = lib.rbox(DL[0] + 3.4 - wall_x, 10.0, 20.0, r=1.5, c=((wall_x + DL[0] + 3.4) / 2, DL[1], zc))
    s = s - win
    s = s + lib.cyl(3.6, 5.0, (wall_x - 5.0, DL[1], DL[2]), (1, 0, 0)) - lib.cyl(PR.M3_TAP / 2, 7.0, (wall_x - 6.0, DL[1], DL[2]), (1, 0, 0))
    # lightening pocket between the legs
    tri = [(xs1 - 6.0, yp + 8.5), (DL[0] + 2.5, DL[1] - 10.5), (wall_x - 1.5, DL[1] - 10.5), (xs0 + 6.0, yp + 8.5)]
    s = s - lib.prism(lib.round_poly(tri, 2.5, 4), 20.0, z0=zc - 10.0)
    s = s - cut
    s = s - lib.cyl(PR.HINGE_PIN_D / 2 + 0.08, xs1 - xs0 + 2, (xs0 - 1, yp, zp), (1, 0, 0))
    return s


def lower_arm_cap(axle):
    return socket_cap(hp(axle)["lca_outer"], +1)


# ------------------------------------------------------------------------------------------------ upper arm
def upper_arm(axle):
    """Upper wishbone: two pin lugs, legs bowed around the damper body, socket at the outer ball."""
    h = hp(axle)
    UF, UR, UO, DL, DU = h["uca_front_inner"], h["uca_rear_inner"], h["uca_outer"], h["damper_lower"], h["damper_upper"]
    origin = 0.5 * (UF + UR)
    pl, ex, ev = _tilted_plane(origin, UR - UF if UR[0] > UF[0] else UF - UR, UO)
    # damper axis point at the arm plane height
    za = 0.5 * (origin[2] + UO[2])
    tdam = (za - DL[2]) / (DU[2] - DL[2])
    Dz = DL + tdam * (DU - DL)
    off = PR.DAMPER_BODY_D / 2 + 1.6 + PR.ARM_LEG_W / 2
    q = lambda P: _local2(origin, ex, ev, P)
    o2 = q(UO)
    d2 = q(Dz)
    legs = []
    for P_in, sg in ((UF, 1.0), (UR, -1.0)):
        i2 = q(P_in)
        path = [i2, (d2[0] + sg * off, d2[1] - 6.5), (d2[0] + sg * off, d2[1] + 5.0),
                (o2[0] + sg * 3.2, o2[1] - 4.0), o2]
        for a, b in zip(path[:-1], path[1:]):
            legs.append(lib.prism(lib.slot2d(a, b, PR.ARM_LEG_W / 2, 6), 4.0, plane=pl, z0=-2.0))
    s = legs[0]
    for l in legs[1:]:
        s = s + l
    # hinge sleeve: one continuous sleeve lug to lug on the hinge axis (the legs run along the pin line near the
    # lugs, so separate eyes left 0.03-0.4 mm skins round the pin bore), then trim the leg end caps that poked past
    # the outer lug faces
    xa, xb = min(UF[0], UR[0]) - UCA_LUG_HALF, max(UF[0], UR[0]) + UCA_LUG_HALF
    s = s + lib.cyl(PR.ARM_SLEEVE_OD / 2, xb - xa, (xa, UF[1], UF[2]), (1, 0, 0))
    trim = PR.ARM_LEG_W + PR.ARM_SLEEVE_OD
    s = s - lib.cyl(trim, trim, (xb, UF[1], UF[2]), (1, 0, 0)) - lib.cyl(trim, trim, (xa - trim, UF[1], UF[2]), (1, 0, 0))
    boss, cut = socket(UO, -1)             # upright stud comes from below
    s = s + boss
    s = s - cut
    s = s - lib.cyl(PR.HINGE_PIN_D / 2 + 0.08, 200, (UF[0] - 100, UF[1], UF[2]), (1, 0, 0))
    return s


def upper_arm_cap(axle):
    return socket_cap(hp(axle)["uca_outer"], -1)


# ------------------------------------------------------------------------------------------------ uprights
def upright(axle):
    """Front knuckle / rear hub carrier: bearing housing (2 x 5x10x4) on the wheel axis, lower and upper stud
    bosses, steering (front) or toe (rear) arm with a down-pointing ball stud."""
    p = PR.params()
    h = hp(axle)
    W, LO, UO = h["wheel_centre"], h["lca_outer"], h["uca_outer"]
    TO = h["tie_rod_outer"] if axle == "front" else h["toe_link_outer"]
    hsu = lib.ball_stud_height(STUD_NECK_UP)
    hs = lib.ball_stud_height(ST.STUD_NECK)
    d, D, B = PR.BEARING_SMALL
    yb0, yb1 = bearing_y(axle)
    r_h = D / 2 + 1.6
    hub = lib.cyl(r_h, yb1 - yb0, (W[0], yb0, W[2]), (0, 1, 0))
    # side-view web (x-z) from the lower boss to the upper boss, between y_w0 and yb1
    z_lo = LO[2] + hsu                     # lower stud collar face (stud points down)
    z_up = UO[2] - hsu                     # upper stud collar face (stud points up)
    y_w0 = yb1 - 6.5
    pts = [(LO[0] - 4.5, z_lo), (LO[0] + 4.5, z_lo), (W[0] + r_h, W[2] - 2.0), (W[0] + r_h, W[2] + 2.0),
           (UO[0] + 4.0, z_up), (UO[0] - 4.0, z_up), (W[0] - r_h, W[2] + 2.0), (W[0] - r_h, W[2] - 2.0)]
    pl = Plane(origin=(0, yb1, 0), x_dir=(1, 0, 0), z_dir=(0, -1, 0))
    web = lib.prism(lib.round_poly(pts, 2.5, 4), yb1 - y_w0, plane=pl)
    lo_boss = lib.cyl(4.2, UPR_BOSS_H, (LO[0], LO[1], z_lo))
    up_boss = lib.cyl(4.2, UPR_BOSS_H, (UO[0], UO[1], z_up - UPR_BOSS_H))
    # bridges from the web to the bosses (the bosses sit outboard of the web)
    # (start 4.2 mm outboard of the web's inner face: the damper rod end swings just inboard of it)
    lo_br = lib.prism(lib.slot2d((LO[0], y_w0 + 4.2), (LO[0], LO[1]), 4.2), UPR_BOSS_H, z0=z_lo)
    up_br = lib.prism(lib.slot2d((UO[0], y_w0 + 4.2), (UO[0], UO[1]), 4.2), UPR_BOSS_H, z0=z_up - UPR_BOSS_H)
    s = hub + web + lo_boss + up_boss + lo_br + up_br
    # steering / toe arm: horizontal tab above the outer link ball, stud pointing down
    # routed in two legs (out along x inside the hub face, then outboard along y) so the part of the arm past
    # the hex face stays > 9.7 mm from the axle: clear of the wheel's hub boss (r 9.2) and the hex
    z_tab = TO[2] + hs
    corner = (TO[0], yb1 - 3.5)
    tab = lib.prism(lib.slot2d((W[0], yb1 - 3.5), corner, TAB_R), 3.5, z0=z_tab)
    tab = tab + lib.prism(lib.slot2d(corner, (TO[0], TO[1]), TAB_R), 3.5, z0=z_tab)
    tab = tab + lib.cyl(TAB_R, 3.5, (corner[0], corner[1], z_tab))
    # gusset from the hub down to the tab
    gus = lib.prism(lib.slot2d((W[0] + np.sign(TO[0] - W[0]) * 3.0, yb1 - 3.0),
                               (W[0] + np.sign(TO[0] - W[0]) * (r_h + 1.0), yb1 - 3.0), 2.0), W[2] - z_tab, z0=z_tab)
    s = s + tab + gus
    # bores
    s = s - lib.cyl(D / 2 + 0.05, B + 0.01, (W[0], yb1 - B, W[2]), (0, 1, 0))
    s = s - lib.cyl(D / 2 + 0.05, B + 0.01, (W[0], yb0 - 0.01, W[2]), (0, 1, 0))
    s = s - lib.cyl(d / 2 + 1.2, yb1 - yb0 + 2, (W[0], yb0 - 1, W[2]), (0, 1, 0))
    s = s - lib.cyl(PR.M3_TAP / 2, 6.0, (LO[0], LO[1], z_lo - 0.5))
    s = s - lib.cyl(PR.M3_TAP / 2, 6.0, (UO[0], UO[1], z_up - 6.0 + 0.5))
    s = s - lib.cyl(PR.M3_TAP / 2, 6.0, (TO[0], TO[1], z_tab - 0.5))
    return s


def bearing_y(axle):
    """(inner bearing inner face, outer bearing outer face) along y for the two knuckle bearings."""
    B = PR.BEARING_SMALL[2]
    yb1 = hex_inner_y(axle) - HEX_SHIM
    return yb1 - 2 * B - BRG_SHOULDER, yb1


def hex_inner_y(axle):
    """Inboard face of the 12 mm hex (= wheel centre plane minus the hex length, 0 offset wheel)."""
    return hp(axle)["wheel_centre"][1] - PR.HEX_LEN


def axle_shaft(axle):
    """Front: 5 mm stub axle with M4 end through the knuckle bearings. Rear: CVD-type axle with the dogbone cup
    on its inner end."""
    h = hp(axle)
    W = h["wheel_centre"]
    p = PR.params()
    yb0 = bearing_y(axle)[0]
    y_in = yb0 - (AXLE_HEAD_T if axle == "front" else 1.0)
    y_out = W[1] + p.wheel_w / 2 - 1.0
    y_m4 = W[1] + 2.6                     # M4 thread starts at the wheel-nut flange face
    prof = [(0, y_in), (PR.AXLE_D / 2, y_in), (PR.AXLE_D / 2, y_m4), (2.0, y_m4), (2.0, y_out), (0, y_out)]
    s = lib.revolve_profile([(r, z) for r, z in prof], (W[0], 0, W[2]), (0, 1, 0))
    if axle == "front":
        s = s + lib.cyl(AXLE_HEAD_R, AXLE_HEAD_T, (W[0], y_in, W[2]), (0, 1, 0))   # head on the inner race
    else:
        cup = lib.cyl(LY.CUP_D / 2, LY.CUP_L, (W[0], y_in - LY.CUP_L + 0.01, W[2]), (0, 1, 0))
        cup = cup - lib.cyl(2.75, LY.CUP_L - 2.0, (W[0], y_in - LY.CUP_L - 0.01, W[2]), (0, 1, 0))
        cup = cup - Pos(W[0], y_in - LY.CUP_L + 2.5, W[2]) * Box(1.7, 5.0, LY.CUP_D + 1)
        s = s + cup
    pin = lib.cyl(PR.HEX_PIN_D / 2, PR.params().hex_af - 1.0, (W[0], hex_inner_y(axle) + 1.0, W[2] - (PR.params().hex_af - 1.0) / 2), (0, 0, 1))
    return s + pin


def dogbone(p0, p1):
    """Dogbone from ball centre p0 to p1: 5 mm bar, 5.5 mm ball ends with 2 mm cross pins."""
    p0, p1 = np.asarray(p0, float), np.asarray(p1, float)
    u = (p1 - p0) / np.linalg.norm(p1 - p0)
    s = lib.rod(p0, p1, 2.2) + lib.sphere(2.7, tuple(p0)) + lib.sphere(2.7, tuple(p1))
    for c in (p0, p1):
        s = s + lib.rod(c - 3.8 * _perp(u), c + 3.8 * _perp(u), 0.9)
    return s


def _perp(u):
    a = np.array([0.0, 0.0, 1.0])
    v = a - u * (a @ u)
    return v / np.linalg.norm(v)


def link(a, b, open_dir_a=(0, 0, 1), open_dir_b=(0, 0, 1), turnbuckle=True):
    """Two ball cups (balls at a and b, stud entries toward open_dir_*) joined by an M3 turnbuckle.
    Returns (cups, rod)."""
    a, b = np.asarray(a, float), np.asarray(b, float)
    cups = None
    for c, o, other in ((a, open_dir_a, b), (b, open_dir_b, a)):
        z = other - c
        z /= np.linalg.norm(z)
        o = np.asarray(o, float)
        ydir = -(o - z * (o @ z))
        ydir /= np.linalg.norm(ydir)
        xdir = np.cross(ydir, z)
        M = np.eye(4)
        M[:3, 0], M[:3, 1], M[:3, 2], M[:3, 3] = xdir, ydir, z, c
        cup = lib.loc_from_matrix(M) * lib.ball_cup()
        cups = cup if cups is None else cups + cup
    u = (b - a) / np.linalg.norm(b - a)
    r0, r1 = a + u * (PR.BALL_CUP_LEN - 5.0), b - u * (PR.BALL_CUP_LEN - 5.0)
    rod = lib.rod(r0, r1, PR.TURNBUCKLE_D / 2)
    if turnbuckle and np.linalg.norm(r1 - r0) > 8:
        mid = 0.5 * (r0 + r1)
        rr = 2.6 / math.cos(math.pi / 6)
        hexs = lib.prism([(rr * math.cos(t), rr * math.sin(t)) for t in np.linspace(0, 2 * math.pi, 7)[:-1]], 5.0,
                         plane=lib.plane_z(tuple(mid - 2.5 * u), tuple(u)))
        rod = rod + hexs
    return cups, rod
