"""Double-wishbone corners, brakes, coil-overs, anti-roll bars: built from the spec hardpoints and posed with
sim.kinematics.corner_pose, so the CAD moves exactly as the kinematic model does.

    corner(axle, side, bump, steer)  -> [Part]   one corner at a wheel travel (m) and rack travel (m)
    antiroll(axle, bump_left, bump_right) -> [Part]
    build(steer, bumps)              -> [Part]   all four corners + bars (bumps = FL, FR, RL, RR in m)

Every solid is built once for the LEFT corner at static ride height in car coordinates (mm) and belongs to a
motion group: `fixed` (frame brackets), `upright` (moves with corner_pose R, t), `lca` / `uca` (rotate about
their inner axes). Links of constant length between two moving points (tie rod, drop link, damper, half-shaft)
are placed per pose. The right corner is the mirror image of the left one at the mirrored steer (ADR 0001).
Joints that articulate in 3D are modelled as a ball in a spherical socket with CONTACT_FIT clearance, so a
posed assembly never overlaps itself in a joint.
"""
from __future__ import annotations

import math
import sys
from functools import lru_cache

import numpy as np
from build123d import (Axis, Box, Circle, Cone, Cylinder, Helix, Location, Plane, PolarLocations, Polygon, Pos, Rot,
                       Sphere, extrude, revolve, sweep)

from apex import spec as apex_spec
from car import frame as fr
from car.cad import params as P
from car.cad import util as U
from car.cad import wheels as W
from car.cad.util import Part
from sim import kinematics as K

_ME = sys.modules[__name__]
SIDES = ("left", "right")
CORNERS = (("front", "left"), ("front", "right"), ("rear", "left"), ("rear", "right"))   # ADR 0001 order


def _key(tag: str) -> str:
    return U.source_hash(_ME, W, extra=tag + str(sorted((k, str(v)) for k, v in vars(P).items() if k.isupper())))


def hp(axle: str) -> dict:
    """Left-side hardpoints in mm."""
    return {k: v * U.MM for k, v in apex_spec.hardpoints("car", axle).items()}


def tie_keys(axle: str):
    return ("tie_rod_inner", "tie_rod_outer") if axle == "front" else ("toe_link_inner", "toe_link_outer")


def static_pose(axle: str) -> dict:
    return K.corner_pose("car", axle, "left", 0.0, 0.0)


def wheel_frame(axle: str):
    """(B, wc): rotation whose columns are the wheel-frame axes (x forward, y down, z = spin axis outboard) and
    the wheel centre (mm), left corner at static."""
    p = static_pose(axle)
    return U.basis_from_z(p["spin_axis"], (1.0, 0.0, 0.0)), p["wheel_centre"] * U.MM


def kingpin(axle: str) -> np.ndarray:
    h = hp(axle)
    return U.unit(h["uca_outer"] - h["lca_outer"])


# ------------------------------------------------------------------------------------- wheel-frame parts
def _hub(axle: str):
    a_fl0 = P.WHEEL_ET - P.DISC_HAT_T - P.HUB_FLANGE_T
    a_fl1 = P.WHEEL_ET - P.DISC_HAT_T
    a_nose = P.WHEEL_ET + P.WHEEL_PAD_T - 8.0
    r_in = P.HUB_STUB_R + P.BOLT_CLEAR if axle == "rear" else 0.0
    pts = [(r_in, P.BEARING_A[0]), (P.HUB_SPINDLE_R, P.BEARING_A[0]), (P.HUB_SPINDLE_R, a_fl0 - 6.0),
           (P.HUB_SPINDLE_R + 8.0, a_fl0), (P.HUB_FLANGE_R, a_fl0), (P.HUB_FLANGE_R, a_fl1),
           (P.WHEEL_CENTRE_BORE_R - P.BOLT_CLEAR, a_fl1), (P.WHEEL_CENTRE_BORE_R - P.BOLT_CLEAR, a_nose), (r_in, a_nose)]
    if axle == "front":
        pts = [(0.0, P.BEARING_A[0])] + pts[1:-1] + [(0.0, a_nose)]
    hub = revolve(U.ra_poly(pts), Axis.Z)
    stud_end = P.WHEEL_ET + P.WHEEL_PAD_T + 16.0
    studs = [Rot(0, 0, 72.0 * k) * Pos(P.WHEEL_PCD / 2, 0, a_fl0) * Cylinder(P.WHEEL_STUD_R, stud_end - a_fl0, align=U.BOTTOM)
             for k in range(5)]
    return hub.fuse(*studs)


def _bearing():
    return revolve(U.ra_poly([(P.HUB_SPINDLE_R, P.BEARING_A[0]), (P.BEARING_OUTER_R, P.BEARING_A[0]),
                              (P.BEARING_OUTER_R, P.BEARING_A[1]), (P.HUB_SPINDLE_R, P.BEARING_A[1])]), Axis.Z)


def disc_radius(axle: str) -> float:
    return apex_spec.car()["brakes"][f"{axle}_disc_diameter"] * U.MM / 2


def _disc(axle: str):
    """Vented, slotted rotor with an integral hat. Rotor between a0 and a1, hat flange under the wheel pad."""
    ro, t = disc_radius(axle), P.DISC_THICKNESS[axle]
    a0, a1 = P.DISC_CENTRE_A - t / 2, P.DISC_CENTRE_A + t / 2
    pt = P.DISC_PLATE_T
    ah0, ah1 = P.WHEEL_ET - P.DISC_HAT_T, P.WHEEL_ET
    ri, rh = P.DISC_INNER_R, P.HUB_FLANGE_R + 12.0
    inner = revolve(U.ra_poly([(ri, a0), (ro, a0), (ro, a0 + pt), (ri, a0 + pt)]), Axis.Z)
    outer = revolve(U.ra_poly([(rh, a1 - pt), (ro, a1 - pt), (ro, a1), (ri - 3.0, a1), (ri - 3.0, ah1),
                               (P.WHEEL_CENTRE_BORE_R, ah1), (P.WHEEL_CENTRE_BORE_R, ah0), (rh, ah0)]), Axis.Z)
    vane = Pos((ri + ro) / 2, 0, (a0 + a1) / 2) * Rot(0, 0, 18.0) * Box(ro - ri - 6.0, 4.0, t - 2 * pt + 1.0)
    body = inner.fuse(outer, *[Rot(0, 0, 360.0 * k / P.DISC_VANES) * vane for k in range(P.DISC_VANES)])
    cuts = [Rot(0, 0, 72.0 * k) * Pos(P.WHEEL_PCD / 2, 0, ah0 - 1) * Cylinder(P.WHEEL_STUD_R + P.BOLT_CLEAR, 30.0, align=U.BOTTOM)
            for k in range(5)]
    slot = Pos((ri + ro) / 2 + 3.0, 0, 0) * Rot(0, 0, 28.0) * Box(ro - ri - 22.0, 3.0, 3.0)
    for k in range(P.DISC_SLOTS):
        cuts.append(Rot(0, 0, 360.0 * k / P.DISC_SLOTS) * Pos(0, 0, a0) * slot)
        cuts.append(Rot(0, 0, 360.0 * (k + 0.5) / P.DISC_SLOTS) * Pos(0, 0, a1) * slot)
    return U.largest(body.cut(*cuts))


def _sector(r0, r1, a0, a1, half_deg, round_r=0.0):
    """Annular sector about local +x between radii r0..r1 and axial stations a0..a1."""
    n = 14
    ang = np.radians(np.linspace(-half_deg, half_deg, n))
    pts = [(r1 * math.cos(t), r1 * math.sin(t)) for t in ang] + [(r0 * math.cos(t), r0 * math.sin(t)) for t in ang[::-1]]
    return extrude(Pos(0, 0, a0) * Polygon(*pts, align=None), amount=a1 - a0, dir=(0, 0, 1))


def caliper_section(axle: str) -> list:
    """Outline [(r, a)] of the caliper body of revolution (before the pad slot and window are cut): inboard face,
    bridge, outboard face with the spoke relief on its inner corner."""
    ro, t = disc_radius(axle), P.DISC_THICKNESS[axle]
    ai, ao = P.DISC_CENTRE_A - t / 2 - P.CALIPER_INNER_LEG, P.DISC_CENTRE_A + t / 2 + P.CALIPER_OUTER_LEG
    r_in, r_out, c = ro - P.CALIPER_DEPTH, ro + P.CALIPER_BRIDGE_T, P.CALIPER_NOSE_CHAMFER[axle]
    return [(r_in, ai), (r_out, ai), (r_out, ao), (r_in + c, ao), (r_in, ao - c)]


def _caliper(axle: str):
    """Fixed 4-piston caliper (one cast body) and its two pads, centred on local +x; returns (body, pad_in, pad_out)."""
    ro, t = disc_radius(axle), P.DISC_THICKNESS[axle]
    a0, a1 = P.DISC_CENTRE_A - t / 2, P.DISC_CENTRE_A + t / 2
    gap = P.PAD_RUNNING_CLEARANCE
    ai, ao = a0 - P.CALIPER_INNER_LEG, a1 + P.CALIPER_OUTER_LEG
    r_in, r_out = ro - P.CALIPER_DEPTH, ro + P.CALIPER_BRIDGE_T
    half = P.CALIPER_SPAN_DEG / 2
    body = _sector(r_in, r_out, ai, ao, half)
    body = U.try_fillet(body, body.edges().filter_by(Axis.Z), 9.0)
    slot = _sector(r_in - 5.0, ro + 4.0, a0 - gap - P.PAD_T - 0.6, a1 + gap + P.PAD_T + 0.6, half + 5.0)
    window = _sector(ro - 2.0, r_out + 5.0, a0 - 4.0, a1 + 4.0, half - 14.0)
    c = P.CALIPER_NOSE_CHAMFER[axle]                # spoke relief on the outboard inner corner (see params)
    nose = revolve(U.ra_poly([(r_in - 2.0, ao - c - 2.0), (r_in + c + 2.0, ao + 2.0), (r_in - 2.0, ao + 2.0)]), Axis.Z)
    body = body.cut(slot, window, nose)
    rp = ro - 26.0
    for da in (-half * 0.42, half * 0.42):          # piston bosses on the inboard half
        c = (rp * math.cos(math.radians(da)), rp * math.sin(math.radians(da)))
        body = body.fuse(Pos(c[0], c[1], ai - 4.0) * Cylinder(17.0, 5.0, align=U.BOTTOM))
    pad_in = _sector(max(ro - 48.0, P.DISC_INNER_R + 1.0), ro - 1.0, a0 - gap - P.PAD_T, a0 - gap, P.PAD_SPAN_DEG / 2)
    pad_out = _sector(max(ro - 48.0, P.DISC_INNER_R + 1.0), ro - 1.0, a1 + gap, a1 + gap + P.PAD_T, P.PAD_SPAN_DEG / 2)
    return U.largest(body), pad_in, pad_out


def _local(axle: str, pt) -> np.ndarray:
    B, wc = wheel_frame(axle)
    return B.T @ (np.asarray(pt, float) - wc)


def _upright(axle: str):
    """Cast aluminium upright in the wheel frame: hub boss, limbs to the two ball-joint clamp bosses, steering
    (toe) arm and caliper lugs."""
    h = hp(axle)
    B, wc = wheel_frame(axle)
    k = B.T @ kingpin(axle)
    Lo, Uo, T = _local(axle, h["lca_outer"]), _local(axle, h["uca_outer"]), _local(axle, h[tie_keys(axle)[1]])
    s = tie_stud_dir_local(axle)
    boss = Pos(0, 0, P.UPRIGHT_BOSS_A[0]) * Cylinder(P.UPRIGHT_BOSS_R, P.UPRIGHT_BOSS_A[1] - P.UPRIGHT_BOSS_A[0], align=U.BOTTOM)
    a_mid = (P.UPRIGHT_BOSS_A[0] + 4.0) / 2
    pos = [boss]
    ends = {"lower": (Lo + k * P.BJ_BOSS_START, Lo + k * P.BJ_BOSS_END), "upper": (Uo - k * P.BJ_BOSS_START, Uo - k * P.BJ_BOSS_END)}
    for name, (p0, p1) in ends.items():
        pos.append(U.rod(p0, p1, P.BJ_BOSS_R))
        mid = (p0 + p1) / 2
        root = np.array([0.0, 0.0, a_mid]) + U.unit(np.array([mid[0], mid[1], 0.0])) * (P.UPRIGHT_BOSS_R - 22.0)
        pos.append(U.ellipse_limb(root, mid, P.UPRIGHT_LIMB[0], P.UPRIGHT_LIMB[1], up=(0, 0, 1)))
    t0, t1 = T + s * P.TIE_BOSS_START, T + s * P.TIE_BOSS_END
    pos.append(U.rod(t0, t1, P.TIE_BOSS_R))
    tm = (t0 + t1) / 2
    root = np.array([0.0, 0.0, min(a_mid, tm[2] + 6.0)]) + U.unit(np.array([tm[0], tm[1], 0.0])) * (P.UPRIGHT_BOSS_R - 20.0)
    pos.append(U.ellipse_limb(root, tm, (20.0, 13.0), (13.0, 11.0), up=(0, 0, 1)))
    ro, t = disc_radius(axle), P.DISC_THICKNESS[axle]
    a_cal = P.DISC_CENTRE_A - t / 2 - P.CALIPER_INNER_LEG
    lug = _sector(P.UPRIGHT_BOSS_R - 8.0, ro - 24.0, a_cal - P.CALIPER_LUG_T, a_cal, P.CALIPER_LUG_HALF_DEG)
    light = _sector(P.UPRIGHT_BOSS_R + 8.0, ro - 44.0, a_cal - P.CALIPER_LUG_T - 1, a_cal + 1, P.CALIPER_LUG_HALF_DEG - 11.0)
    pos.append(Rot(0, 0, P.CALIPER_ANGLE_DEG[axle]) * (lug - light))
    body = U.fuse_all(pos)
    neg = [Pos(0, 0, P.BEARING_A[0]) * Cylinder(P.BEARING_OUTER_R, 80.0, align=U.BOTTOM),
           Pos(0, 0, P.UPRIGHT_BOSS_A[0] - 1) * Cylinder(P.BEARING_OUTER_R - 6.0, 20.0, align=U.BOTTOM),
           U.rod(Lo, Lo + k * 80.0, P.BJ_STUD_R), U.rod(Uo, Uo - k * 80.0, P.BJ_STUD_R), U.rod(T, T + s * 60.0, P.TIE_ROD_R - 1.0)]
    # spot faces for the stud nuts beyond the clamp bosses (the limbs and the toe arm carry on past the boss ends)
    nut = lambda p, d, e, r: U.rod(p + d * e, p + d * (e + P.STUD_NUT_H + 8.0), r * 1.7 + 3.0)
    neg += [nut(Lo, k, P.BJ_BOSS_END, P.BJ_STUD_R), nut(Uo, -k, P.BJ_BOSS_END, P.BJ_STUD_R), nut(T, s, P.TIE_BOSS_END, P.TIE_ROD_R - 1.0)]
    return U.healed(U.largest(body.cut(*neg)))


def tie_stud_dir_local(axle: str) -> np.ndarray:
    """Outer tie-rod stud direction in the wheel frame: towards the wheel-centre height (keeps the clamp boss
    inside the rim barrel)."""
    T = _local(axle, hp(axle)[tie_keys(axle)[1]])
    return np.array([0.0, -1.0 if T[1] > 0 else 1.0, 0.0])


def _ball_stud(ball_r, shank_r, length):
    """Ball at the origin with a shank along +z through the clamp boss (which ends at z = length) and a nut
    seated on the boss end face."""
    hexn = __import__("build123d").RegularPolygon
    return (Sphere(ball_r) + Cylinder(shank_r, length + P.STUD_NUT_H + 2.0, align=U.BOTTOM)
            + Pos(0, 0, length) * extrude(hexn(shank_r * 1.7, 6), amount=P.STUD_NUT_H, dir=(0, 0, 1)))


def _cv_outer():
    """Outer CV joint housing with its splined stub, wheel frame (joint centre at a = CV_OUTER_A)."""
    c = P.CV_OUTER_A
    r = P.CV_HOUSING_R
    bell = revolve(U.ra_poly([(0, c + 30.0), (P.HUB_STUB_R, c + 30.0), (P.HUB_STUB_R + 9.0, c + 22.0), (r, c + 10.0),
                              (r, c - 12.0), (0, c - 12.0)]), Axis.Z)
    stub = Pos(0, 0, c + 20.0) * Cylinder(P.HUB_STUB_R, P.WHEEL_ET - c - 20.0, align=U.BOTTOM)
    cav = Pos(0, 0, c) * Sphere(P.CV_BALL_R + P.CONTACT_FIT)
    flare = Pos(0, 0, c - 13.0) * Cone(P.CV_BALL_R + 12.0, P.CV_BALL_R - 4.0, 14.0, align=U.BOTTOM)
    return U.largest((bell + stub).cut(cav, flare))


# ------------------------------------------------------------------------------------- arms
def _leg_path(a, b, avoid, need):
    """Chord a-b, or a via point if `avoid` (a point the damper passes through) is closer than `need`."""
    d, q = U.point_segment(avoid, a, b)
    if d >= need:
        return None
    away = U.unit(q - avoid) if d > 1e-6 else U.unit(np.cross(b - a, (0, 0, 1)))
    return q + away * (need - d) * 1.25


def _damper_crossing(axle: str, plane_pts) -> np.ndarray:
    """Point where the static damper axis crosses the plane of an arm."""
    h = hp(axle)
    n = U.unit(np.cross(plane_pts[1] - plane_pts[0], plane_pts[2] - plane_pts[0]))
    d = h["damper_upper"] - h["damper_lower"]
    t = ((plane_pts[0] - h["damper_lower"]) @ n) / (d @ n)
    return h["damper_lower"] + t * d


def arm_axis(axle: str, which: str):
    h = hp(axle)
    f, r = h[f"{which}_front_inner"], h[f"{which}_rear_inner"]
    return f, U.unit(r - f)


def arb_foot(axle: str) -> tuple:
    """(point on the LCA leg axis carrying the drop-link post, unit normal of the arm plane pointing up)."""
    h = hp(axle)
    inner = h["lca_front_inner"] if axle == "front" else h["lca_rear_inner"]
    O = h["lca_outer"]
    t = (P.ARB_LINK_Y[axle] - inner[1]) / (O[1] - inner[1])
    n = U.unit(np.cross(h["lca_rear_inner"] - h["lca_front_inner"], O - h["lca_front_inner"]))
    return inner + t * (O - inner), n if n[2] > 0 else -n


def arb_link_lower(axle: str) -> np.ndarray:
    p, n = arb_foot(axle)
    return p + n * 40.0


def arm_plane(axle: str, which: str) -> tuple:
    """(O, w, ax, n): ball joint, in-plane unit vector pointing inboard square to the pivot axis, pivot axis
    (front -> rear), plane normal pointing up; static, mm."""
    h = hp(axle)
    F, R, O = h[f"{which}_front_inner"], h[f"{which}_rear_inner"], h[f"{which}_outer"]
    _, ax = arm_axis(axle, which)
    n = U.unit(np.cross(R - F, O - F))
    n = n if n[2] > 0 else -n
    w = U.unit(np.cross(n, ax))
    return O, (w if w @ ((F + R) / 2 - O) > 0 else -w), ax, n


def leg_path(axle: str, which: str, end: str) -> tuple:
    """(centre-line points from the inner pivot to the ball joint, style) of one wishbone leg. style: "straight",
    "cranked" (params.ARM_VIA: polyline with ARM_BEND_R bends) or "spline" (an upper leg bowed round the damper)."""
    h = hp(axle)
    inner, O = h[f"{which}_{end}_inner"], h[f"{which}_outer"]
    via = P.ARM_VIA.get((axle, which, end))
    if via is not None:
        _, w, ax, _ = arm_plane(axle, which)
        return [inner, O + w * via[0] + ax * via[1], O], "cranked"
    if which == "uca":
        F, R = h["uca_front_inner"], h["uca_rear_inner"]
        need = P.DAMPER_BODY_R + P.UCA_TUBE_R + P.DAMPER_UCA_CLEAR
        v = _leg_path(inner, O, _damper_crossing(axle, (F, R, O)), need)
        if v is not None:
            return [inner, v, O], "spline"
    return [inner, O], "straight"


def damper_brace(axle: str):
    """(brace axis point under the damper eye, lo, hi) along the LCA inner axis; the damper clevis hangs off it."""
    h = hp(axle)
    F, ax = arm_axis(axle, "lca")
    R, O, E = h["lca_rear_inner"], h["lca_outer"], h["damper_lower"]
    n = U.unit(np.cross(R - F, O - F))
    w = U.unit(np.cross(n, ax))
    if w @ (F - O) < 0:
        w = -w                                     # in the arm plane, pointing inboard
    bp = E + w * 40.0
    bp = bp - ((bp - F) @ n) * n                   # on the arm plane

    def cross(end):                                # s where the leg centre line meets the line bp + s ax
        pts, _ = leg_path(axle, "lca", end)
        for a, b in zip(pts[:-1], pts[1:]):
            A = np.column_stack([ax, -(b - a)])
            (s, t), *_ = np.linalg.lstsq(A, a - bp, rcond=None)
            if -1e-6 <= t <= 1.0 + 1e-6:
                return float(s)
        raise ValueError(f"{axle} lca {end} leg does not cross the damper brace line")
    sf, sr = cross("front"), cross("rear")
    return bp, min(sf, -32.0), max(sr, 32.0)


def _arm(axle: str, which: str):
    """One wishbone (welded 4130 tube / forged legs) at static, car coordinates. Returns the solid."""
    h = hp(axle)
    F, R, O = h[f"{which}_front_inner"], h[f"{which}_rear_inner"], h[f"{which}_outer"]
    _, ax = arm_axis(axle, which)
    k = kingpin(axle) * (1.0 if which == "lca" else -1.0)       # towards the upright boss
    r = P.LCA_TUBE_R if which == "lca" else P.UCA_TUBE_R
    half = P.BUSH_LEN / 2
    pos = [U.rod(F - ax * half, F + ax * half, P.BUSH_HOUSING_R), U.rod(R - ax * half, R + ax * half, P.BUSH_HOUSING_R),
           U.rod(O - k * P.BJ_HOUSING_H, O + k * P.BJ_HOUSING_H, P.BJ_HOUSING_R)]
    neg = [U.rod(F - ax * (half + 1), F + ax * (half + 1), P.BUSH_R), U.rod(R - ax * (half + 1), R + ax * (half + 1), P.BUSH_R),
           U.sphere(O, P.BJ_BALL_R + P.BJ_SOCKET_GAP),
           U.loc_z(O + k * 4.0, O + k * 5.0) * Cone(P.BJ_STUD_R + 2.5, P.BJ_STUD_R + 7.0, P.BJ_HOUSING_H, align=U.BOTTOM)]
    leave = []                                     # (point the leg heads for from the ball joint, style)
    for end, inner in (("front", F), ("rear", R)):
        pts, style = leg_path(axle, which, end)
        leave.append(pts[-2])
        if style == "straight":
            pos.append(U.rod(inner, O, r))
            if which == "lca":
                u = U.unit(O - inner)
                neg.append(U.rod(inner + u * 45.0, O - u * 45.0, r - P.LCA_TUBE_WALL))
        elif style == "cranked":
            pos.append(U.pipe(pts, P.LCA_BAR_R if which == "lca" else r, bend=P.ARM_BEND_R))
        else:
            pos.append(U.pipe(pts, r, spline=True))
    n = U.unit(np.cross(R - F, O - F))
    R3 = U.basis_from_z(n, (F + R) / 2 - O)
    pl = Plane(origin=tuple(O - n * 2.5), x_dir=tuple(R3[:, 0]), z_dir=tuple(n))
    loc2 = lambda q: (float((q - O) @ R3[:, 0]), float((q - O) @ R3[:, 1]))
    web = lambda apex, a, b, g: extrude(pl * Polygon(loc2(apex), loc2(apex + U.unit(a - apex) * g), loc2(apex + U.unit(b - apex) * g),
                                                     align=None), amount=5.0, dir=tuple(n))
    if np.linalg.norm(leave[0] - leave[1]) < 1e-6:  # both legs share a stem from the ball joint: sleeve it, web the fork
        K = leave[0]
        pos.append(U.rod(K, O, P.UCA_STEM_R))
        pos.append(U.sphere(K, P.UCA_STEM_R))
        pos.append(web(K, F, R, P.ARM_FORK_GUSSET))
    else:
        pos.append(web(O, leave[0], leave[1], 110.0 if which == "lca" else 70.0))
    if which == "lca":
        bp, lo, hi = damper_brace(axle)
        pos.append(U.rod(bp + ax * (lo - 4.0), bp + ax * (hi + 4.0), 12.0))
        E = h["damper_lower"]
        for sgn in (-1.0, 1.0):
            off = ax * sgn * (P.ROD_END_GAP / 2 + P.CLEVIS_TAB_T_DAMPER / 2)
            pos.append(U.stadium_plate(E + off, 17.0, bp + off, 12.0, ax, P.CLEVIS_TAB_T_DAMPER))
        neg.append(U.rod(E - ax * 30.0, E + ax * 30.0, P.PIVOT_BOLT_R + P.BOLT_CLEAR))
        foot, nu = arb_foot(axle)
        pos.append(U.rod(foot, arb_link_lower(axle) - nu * P.ARB_LINK_BALL_R, 6.0))
    # the legs leave the bush housings at an angle: relieve them where they would enter the clevis tab planes
    # (a body of revolution about the pivot axis, so the relief holds at every wheel travel)
    for inner in (F, R):
        for sgn in (-1.0, 1.0):
            c0 = inner + ax * sgn * (P.CLEVIS_GAP / 2 - P.TAB_RELIEF)
            neg.append(U.rod(c0, c0 + ax * sgn * (P.CLEVIS_TAB_T + 2 * P.TAB_RELIEF + P.BOLT_HEAD_ALLOW), P.CLEVIS_TAB_R + 2.0))
    if which == "lca":
        E = h["damper_lower"]
        u = U.unit(h["damper_upper"] - E)
        # pocket for the spherical bearing between the clevis tabs, and a cone for the spring seat and spring
        neg.append(U.rod(E - ax * (P.ROD_END_GAP / 2), E + ax * (P.ROD_END_GAP / 2), P.ROD_END_HOUSING_R + 3.0))
        for sgn in (-1.0, 1.0):                    # spanner room for the clevis bolt head and nut
            c0 = E + ax * sgn * (P.ROD_END_GAP / 2 + P.CLEVIS_TAB_T_DAMPER)
            neg.append(U.rod(c0, c0 + ax * sgn * (P.BOLT_HEAD_ALLOW + 4.0), P.PIVOT_BOLT_R * 1.75 + 3.0))
        seat_r = P.SPRING_MEAN_R + P.SPRING_WIRE_R + 2.0
        neg.append(U.loc_z(E + u * P.DAMPER_CLEAR_START, E + u * (P.DAMPER_CLEAR_START + 1.0))
                   * Cone(seat_r + P.DAMPER_CLEAR_R[0], seat_r + P.DAMPER_CLEAR_R[1], P.DAMPER_CLEAR_LEN, align=U.BOTTOM))
    return U.healed(U.largest(U.fuse_all(pos).cut(*neg)))


def _bush(p, ax):
    half = P.BUSH_LEN / 2
    return U.rod(p - ax * half, p + ax * half, P.BUSH_R) - U.rod(p - ax * (half + 1), p + ax * (half + 1), P.BUSH_SLEEVE_R)


def _sleeve(p, ax, gap, r_out):
    return U.rod(p - ax * gap / 2, p + ax * gap / 2, r_out) - U.rod(p - ax * (gap / 2 + 1), p + ax * (gap / 2 + 1),
                                                                    P.PIVOT_BOLT_R + P.BOLT_CLEAR)


def _rod_end_ball(p, ax):
    """Truncated ball of a spherical bearing, clamped between the clevis tabs."""
    g = P.ROD_END_GAP
    b = (Sphere(P.ROD_END_BALL_R) & Cylinder(P.ROD_END_BALL_R + 1, g)) - Cylinder(P.PIVOT_BOLT_R + P.BOLT_CLEAR, g + 2)
    return U.loc_z(p, p + ax) * b


def _rod_end_housing():
    """Eye of a spherical bearing: ring about local x at the origin."""
    return Rot(0, 90, 0) * (Cylinder(P.ROD_END_HOUSING_R, P.ROD_END_W) - Sphere(P.ROD_END_BALL_R + P.CONTACT_FIT))


def clevis(p, ax, toward, gap, tab_t, eye_r=P.CLEVIS_TAB_R, base_r=24.0):
    """Two welded clevis tabs about pivot p (bolt axis ax), reaching `toward` (a point on a frame tube axis)
    and trimmed to the tube surfaces. Returns [tab, tab]."""
    out = []
    for sgn in (-1.0, 1.0):
        off = ax * sgn * (gap / 2 + tab_t / 2)
        tab = U.stadium_plate(p + off, eye_r, toward + off, base_r, ax, tab_t)
        tab = tab - U.rod(p + off - ax * tab_t, p + off + ax * tab_t, P.PIVOT_BOLT_R + P.BOLT_CLEAR)
        out.append(U.weld(tab, [toward + off, toward], reach=base_r))
    return out


# ------------------------------------------------------------------------------------- coil-over
def _damper_body():
    """Upper half of the coil-over along +z from the upper eye centre: eye, body tube, threaded spring perch."""
    eye = _rod_end_housing()
    neck = Pos(0, 0, P.ROD_END_HOUSING_R - 3.0) * Cylinder(11.0, P.DAMPER_BODY_START - P.ROD_END_HOUSING_R + 4.0, align=U.BOTTOM)
    z0, z1 = P.DAMPER_BODY_START, P.DAMPER_BODY_END
    perch_r = P.SPRING_MEAN_R + P.SPRING_WIRE_R + 2.0
    body = revolve(U.ra_poly([(0, z0), (P.DAMPER_BODY_R, z0), (P.DAMPER_BODY_R, z1 - 20.0), (perch_r, z1 - 20.0), (perch_r, z1 - 8.0),
                              (P.SPRING_MEAN_R - P.SPRING_WIRE_R - 0.5, z1 - 8.0), (P.SPRING_MEAN_R - P.SPRING_WIRE_R - 0.5, z1),
                              (P.DAMPER_ROD_R + P.BOLT_CLEAR, z1), (P.DAMPER_ROD_R + P.BOLT_CLEAR, z1 - 10.0),
                              (P.DAMPER_BORE_R, z1 - 10.0), (P.DAMPER_BORE_R, z0 + 8.0), (0, z0 + 8.0)]), Axis.Z)
    return U.largest(eye + neck + body)


def _damper_rod():
    """Lower half along -z from the lower eye centre (origin): eye, lower spring seat, rod, piston."""
    eye = _rod_end_housing()
    seat_r = P.SPRING_MEAN_R + P.SPRING_WIRE_R + 2.0
    s = P.DAMPER_LOWER_SEAT
    L = P.DAMPER_ROD_LEN
    nk = P.DAMPER_NECK_R
    prof = [(0, -(P.ROD_END_HOUSING_R - 3.0)), (nk, -(P.ROD_END_HOUSING_R - 3.0)), (nk, -(s - 12.0)), (seat_r, -(s - 12.0)),
            (seat_r, -s), (P.DAMPER_ROD_R, -s), (P.DAMPER_ROD_R, -(L - 10.0)), (P.DAMPER_BORE_R - 0.2, -(L - 10.0)),
            (P.DAMPER_BORE_R - 0.2, -L), (0, -L)]
    return U.largest(eye + revolve(U.ra_poly(prof), Axis.Z))


@lru_cache(maxsize=256)
def _spring(length_tenths: int):
    """Coil spring with ground ends, along +z from z = 0, free of its seats by construction."""
    L = length_tenths / 10.0
    pitch = L / P.SPRING_COILS
    turns_extra = 1.0
    helix = Pos(0, 0, -pitch * turns_extra / 2) * Helix(pitch, L + pitch * turns_extra, P.SPRING_MEAN_R)
    t = helix.tangent_at(0)
    R = U.basis_from_z((t.X, t.Y, t.Z))
    p0 = helix.position_at(0)
    prof = Plane(origin=(p0.X, p0.Y, p0.Z), x_dir=tuple(R[:, 0]), z_dir=tuple(R[:, 2])) * Circle(P.SPRING_WIRE_R)
    coil = sweep(prof, path=helix, is_frenet=True)
    return U.largest(coil & Cylinder(P.SPRING_MEAN_R + P.SPRING_WIRE_R + 2.0, L, align=U.BOTTOM))


def damper_parts(axle: str, upper, lower, tag: str) -> list:
    """Coil-over between two eye centres (mm)."""
    D = float(np.linalg.norm(lower - upper))
    loc = U.loc_z(upper, lower, (1.0, 0.0, 0.0))
    Ls = D - P.DAMPER_LOWER_SEAT - P.DAMPER_BODY_END
    return [Part(f"{tag}/damper_body", loc * _damper_body(), "damper", "suspension"),
            Part(f"{tag}/damper_rod", loc * Pos(0, 0, D) * _damper_rod(), "chrome", "suspension"),
            Part(f"{tag}/spring", loc * Pos(0, 0, P.DAMPER_BODY_END + P.SPRING_END_GAP) * _spring(int(Ls * 10 - 2 * P.SPRING_END_GAP * 10)),
                 "spring_steel", "suspension")]


# ------------------------------------------------------------------------------------- links
def _tie_rod(axle: str, length: float):
    """Tie rod / toe link along +z from the inner joint centre; outer ball-joint housing axis along local x."""
    out_h = Pos(0, 0, length) * Rot(0, 90, 0) * (Cylinder(P.TIE_HOUSING_R, 2 * P.TIE_HOUSING_H)
                                                 - Sphere(P.TIE_BALL_R + P.CONTACT_FIT)
                                                 - Pos(0, 0, 3.0) * Cone(P.TIE_ROD_R + 1.0, P.TIE_ROD_R + 7.0, P.TIE_HOUSING_H, align=U.BOTTOM))
    z_end = length - P.TIE_HOUSING_R + 3.0
    if axle == "front":
        inner = Sphere(P.TIE_INNER_BALL_R) + Cylinder(9.0, 46.0, align=U.BOTTOM)
        z0 = 40.0
    else:
        inner = _rod_end_housing() + Pos(0, 0, P.ROD_END_HOUSING_R - 3.0) * Cylinder(P.TIE_ROD_R, 30.0, align=U.BOTTOM)   # shank no wider than the rod: it tilts ~7 deg between the clevis tabs
        z0 = P.ROD_END_HOUSING_R + 20.0
    rod = Pos(0, 0, z0) * Cylinder(P.TIE_ROD_R, z_end - z0, align=U.BOTTOM)
    hexn = __import__("build123d").RegularPolygon
    adj = Pos(0, 0, z_end - 70.0) * extrude(hexn(P.TIE_ROD_R + 5.0, 6), amount=34.0, dir=(0, 0, 1))
    jam = Pos(0, 0, z_end - 30.0) * extrude(hexn(P.TIE_ROD_R + 6.0, 6), amount=8.0, dir=(0, 0, 1))
    return U.largest(inner + rod + adj + jam + out_h)


@lru_cache(maxsize=None)
def _drop_link():
    L = P.ARB_LINK_LEN
    return Sphere(P.ARB_LINK_BALL_R) + Cylinder(P.ARB_LINK_R, L, align=U.BOTTOM) + Pos(0, 0, L) * Sphere(P.ARB_LINK_BALL_R)


def half_shaft_inner(side_sign: float = 1.0) -> np.ndarray:
    """Nominal inner CV joint centre (mm) of the left half-shaft: on the differential output axis."""
    from car.cad import driveline as D
    return D.diff_output_centre()


def _half_shaft(length: float):
    """Half-shaft along +z between the two joint centres, with the joint balls and boots."""
    prof = [(0, 0), (P.CV_SHAFT_R, 0), (P.CV_SHAFT_R, length), (0, length)]
    shaft = revolve(U.ra_poly(prof), Axis.Z) + Sphere(P.CV_BALL_R) + Pos(0, 0, length) * Sphere(P.CV_BALL_R)
    return U.largest(shaft)


def _boot(length: float = 70.0):
    """Rubber boot of the outer (fixed-centre) CV joint along +z: small end at z = length clamped on the shaft,
    big end 30 mm from the joint centre. Rigid with the shaft."""
    z0, z1 = 30.0, 30.0 + length
    n = 5
    outer, inner = [], []
    for i in range(2 * n + 1):
        f = i / (2 * n)
        r = 31.0 + (P.CV_SHAFT_R + 4.0 - 31.0) * f + (4.0 if i % 2 else 0.0)
        outer.append((r, z0 + (z1 - z0) * f))
        inner.append((max(r - 3.0, P.CV_SHAFT_R), z0 + (z1 - z0) * f))
    inner[-1] = (P.CV_SHAFT_R, z1)
    inner[-2] = (P.CV_SHAFT_R, inner[-2][1])
    return revolve(U.ra_poly(outer + inner[::-1]), Axis.Z)


def boot_inner(c, ji, jo):
    """Flexible boot of the inner (plunging) CV joint at one pose, car coordinates (left): the cuff is clamped on
    the rim of the housing (centre c on the diff output axis, fixed to the car) and the small end on the shaft
    (joint centre ji, towards jo). The convoluted body is revolved about the line from the housing mouth to the
    shaft clamp, so it leans and shortens with the shaft angle and the plunge, and is trimmed to the housing
    and the shaft it seals on."""
    yv = np.array([0.0, 1.0, 0.0])
    c, ji, jo = (np.asarray(v, float) for v in (c, ji, jo))
    d = U.unit(jo - ji)
    p0 = c + yv * P.CV_INNER_MOUTH
    p1 = ji + d * P.CV_BOOT_LEN
    L = float(np.linalg.norm(p1 - p0))
    rh, r1, t = P.CV_HOUSING_R + P.CV_BOOT_FIT, P.CV_SHAFT_R + 2.0, P.CV_CUFF_T
    n = P.CV_BOOT_PLEATS
    lap = P.CV_BOOT_CUFF_LEN / 2                     # the body starts inside the cuff so the two always fuse
    inner = [(rh, -lap)]
    for i in range(2 * n + 1):
        f = i / (2 * n)
        r = rh + (r1 - rh) * f
        if 0 < i < 2 * n:
            r += P.CV_BOOT_PLEAT_H if i % 2 else -P.CV_BOOT_PLEAT_H
        inner.append((r, L * f))
    outer = [(r + t, z) for r, z in inner]
    body = U.loc_z(p0, p1) * revolve(U.ra_poly(outer + inner[::-1]), Axis.Z)
    cuff = U.rod(p0 - yv * P.CV_BOOT_CUFF_LEN, p0, rh + t)
    clamp = U.rod(p1 - d * 2.0, p1 + d * P.CV_BOOT_CLAMP_LEN, r1 + t)
    seal = [U.rod(p0 - yv * (P.CV_BOOT_CUFF_LEN + 20.0), p0, rh), U.rod(ji, p1 + d * (P.CV_BOOT_CLAMP_LEN + 5.0), P.CV_SHAFT_R)]
    return U.healed(U.largest(body.fuse(cuff, clamp).cut(*seal)))


def _rail_point(p, ax, node_name: str) -> np.ndarray:
    """Point on the axis of the frame rail that carries a wishbone pickup: the member at the pickup node that
    runs most nearly parallel to the pivot axis, at the station of the pivot."""
    best = None
    for a, b, r, name in U.frame_segments():
        if node_name not in name.split("-"):
            continue
        par = abs(U.unit(b - a) @ ax)
        if best is None or par > best[0]:
            best = (par, U.point_segment(np.asarray(p, float), a, b)[1])
    return best[1]


# ------------------------------------------------------------------------------------- static corner kit
def _corner_static(axle: str) -> list:
    """[(name, solid, material, group)] for the LEFT corner at static, car coordinates."""
    h = hp(axle)
    B, wc = wheel_frame(axle)
    Lw = U.loc_from_matrix(B, wc)
    k = kingpin(axle)
    out = []
    add = lambda name, shape, mat, group: out.append((name, shape, mat, group))
    add("upright", Lw * _upright(axle), "cast_al", "upright")
    add("wheel_bearing", Lw * _bearing(), "steel", "upright")
    add("hub", Lw * _hub(axle), "steel_dark", "upright")
    add("brake_disc", Lw * _disc(axle), "disc", "upright")
    cal, pin, pout = _caliper(axle)
    Lc = Lw * Rot(0, 0, P.CALIPER_ANGLE_DEG[axle])
    add("caliper", U.largest((Lc * cal).cut(out[0][1])), "caliper", "upright")       # mounting bosses seat on the upright lugs
    add("pad_inner", Lc * pin, "pad", "upright")
    add("pad_outer", Lc * pout, "pad", "upright")
    add("rim", Lw * W.rim(axle), "alloy_wheel", "upright")
    add("tyre", Lw * W.tyre(axle), "tyre", "upright")
    for i, s in enumerate(W.wheel_nuts().solids()):
        add(f"wheel_nut_{i + 1}", Lw * s, "zinc_steel", "upright")
    add("centre_cap", Lw * W.centre_cap(), "plastic", "upright")
    add("ball_stud_lower", U.loc_z(h["lca_outer"], h["lca_outer"] + k) * _ball_stud(P.BJ_BALL_R, P.BJ_STUD_R, P.BJ_BOSS_END), "steel", "upright")
    add("ball_stud_upper", U.loc_z(h["uca_outer"], h["uca_outer"] - k) * _ball_stud(P.BJ_BALL_R, P.BJ_STUD_R, P.BJ_BOSS_END), "steel", "upright")
    T = h[tie_keys(axle)[1]]
    s = B @ tie_stud_dir_local(axle)
    add("tie_stud", U.loc_z(T, T + s) * _ball_stud(P.TIE_BALL_R, P.TIE_ROD_R - 1.0, P.TIE_BOSS_END), "steel", "upright")
    if axle == "rear":
        add("cv_outer", Lw * _cv_outer(), "steel_dark", "upright")
    nodes = fr.pickup_nodes()
    for which in ("lca", "uca"):
        add(which, _arm(axle, which), "steel_dark", which)
        _, ax = arm_axis(axle, which)
        for end in ("front", "rear"):
            key = f"{which}_{end}_inner"
            p = h[key]
            add(f"{key}_bush", _bush(p, ax), "rubber", which)
            add(f"{key}_sleeve", _sleeve(p, ax, P.CLEVIS_GAP, P.BUSH_SLEEVE_R), "zinc_steel", "fixed")
            nd = _rail_point(p, ax, nodes[(axle, "left", key)])
            for j, tab in enumerate(clevis(p, ax, nd, P.CLEVIS_GAP, P.CLEVIS_TAB_T)):
                add(f"{key}_tab_{'ab'[j]}", tab, "frame", "fixed")
            add(f"{key}_bolt", U.bolt(p, ax, P.CLEVIS_GAP + 2 * P.CLEVIS_TAB_T), "bolt", "fixed")
    # damper: upper clevis on the frame, lower clevis is part of the LCA
    up = h["damper_upper"]
    axd = np.array([1.0, 0.0, 0.0])
    nd = U.node(nodes[(axle, "left", "damper_upper")])
    for j, tab in enumerate(clevis(up, axd, nd, P.ROD_END_GAP, P.CLEVIS_TAB_T_DAMPER)):
        add(f"damper_upper_tab_{'ab'[j]}", tab, "frame", "fixed")
    grip = P.ROD_END_GAP + 2 * P.CLEVIS_TAB_T_DAMPER
    add("damper_upper_bolt", U.bolt(up, axd, grip), "bolt", "fixed")
    add("damper_upper_ball", _rod_end_ball(up, axd), "chrome", "fixed")
    _, axl = arm_axis(axle, "lca")
    add("damper_lower_bolt", U.bolt(h["damper_lower"], axl, grip), "bolt", "lca")
    add("damper_lower_ball", _rod_end_ball(h["damper_lower"], axl), "chrome", "lca")
    if axle == "rear":
        ti = h["toe_link_inner"]
        axz = np.array([0.0, 0.0, 1.0])
        nd = U.node(nodes[(axle, "left", "toe_link_inner")])
        for j, tab in enumerate(clevis(ti, axz, nd, P.ROD_END_GAP, P.CLEVIS_TAB_T_DAMPER)):
            add(f"toe_link_tab_{'ab'[j]}", tab, "frame", "fixed")
        add("toe_link_bolt", U.bolt(ti, axz, grip), "bolt", "fixed")
        add("toe_link_ball", _rod_end_ball(ti, axz), "chrome", "fixed")
    return out


@lru_cache(maxsize=None)
def corner_static(axle: str) -> tuple:
    return tuple(U.cached_parts(f"corner_{axle}", _key(axle), lambda: _corner_static(axle)))


# ------------------------------------------------------------------------------------- posing
def _signed_angle(axis_pt, ax, p0, p1) -> float:
    a = p0 - axis_pt
    b = p1 - axis_pt
    a = a - (a @ ax) * ax
    b = b - (b @ ax) * ax
    return math.atan2(np.cross(a, b) @ ax, a @ b)


def group_locations(axle: str, bump: float, steer: float) -> tuple:
    """({group: Location}, pose dict in mm) of the LEFT corner."""
    h = hp(axle)
    pose = K.corner_pose("car", axle, "left", bump, steer)
    locs = {"fixed": Location(), "upright": U.loc_from_matrix(pose["R"], pose["t"] * U.MM)}
    for which in ("lca", "uca"):
        f, ax = arm_axis(axle, which)
        ang = _signed_angle(f, ax, h[f"{which}_outer"], pose[f"{which}_outer"] * U.MM)
        locs[which] = U.rot_about_axis(f, ax, ang)
    return locs, pose


def _apply(loc: Location, pt) -> np.ndarray:
    from build123d import Vector
    v = loc * Pos(*map(float, pt))
    return np.array(tuple(v.position))


def corner_left(axle: str, bump: float, steer: float, tag: str, skip_groups=()) -> list:
    """Parts of the left corner at a pose (named with `tag`, e.g. 'FL'); skip_groups leaves motion groups out."""
    h = hp(axle)
    locs, pose = group_locations(axle, bump, steer)
    parts = [Part(f"{tag}/{name}", U.placed(shape, locs[group]), mat, "wheels" if name in ("rim", "tyre", "centre_cap") or name.startswith("wheel_nut") else "suspension",
                  note=group)
             for name, shape, mat, group in corner_static(axle) if group not in skip_groups]
    # tie rod / toe link
    ti, to = pose["tie_inner"] * U.MM, pose["tie_outer"] * U.MM
    B, _ = wheel_frame(axle)
    stud = pose["R"] @ (B @ tie_stud_dir_local(axle))
    L0 = float(np.linalg.norm(h[tie_keys(axle)[1]] - h[tie_keys(axle)[0]]))
    parts.append(Part(f"{tag}/{'tie_rod' if axle == 'front' else 'toe_link'}", U.loc_z(ti, to, stud) * _tie_rod_cached(axle, round(L0, 3)),
                      "zinc_steel", "suspension", note="link"))
    lower = _apply(locs["lca"], h["damper_lower"])
    parts += damper_parts(axle, h["damper_upper"], lower, tag)
    if axle == "rear":
        from car.cad import driveline as D
        B0, wc0 = wheel_frame(axle)
        jo = _apply(locs["upright"], wc0 + B0[:, 2] * P.CV_OUTER_A)
        L = D.half_shaft_length()
        c = D.diff_output_centre()
        s = jo[1] - math.sqrt(max(L * L - (jo[0] - c[0]) ** 2 - (jo[2] - c[2]) ** 2, 0.0))
        ji = np.array([c[0], s, c[2]])
        loc = U.loc_z(ji, jo)
        parts.append(Part(f"{tag}/half_shaft", loc * _half_shaft_cached(round(L, 3)), "steel", "powertrain", note="link"))
        parts.append(Part(f"{tag}/cv_boot_inner", boot_inner(c, ji, jo), "rubber", "powertrain", note="link"))
        parts.append(Part(f"{tag}/cv_boot_outer", loc * Pos(0, 0, L) * Rot(180, 0, 0) * _boot_cached(), "rubber", "powertrain", note="link"))
    return parts


@lru_cache(maxsize=None)
def _tie_rod_cached(axle, L):
    return _tie_rod(axle, L)


@lru_cache(maxsize=None)
def _half_shaft_cached(L):
    return _half_shaft(L)


@lru_cache(maxsize=None)
def _boot_cached():
    return _boot()


def mirror_parts(parts: list, old: str, new: str) -> list:
    return [Part(p.name.replace(old, new, 1), U.mirror_y(p.shape), p.material, p.system, p.mass_override, p.note) for p in parts]


def corner(axle: str, side: str, bump: float = 0.0, steer: float = 0.0, skip_groups=()) -> list:
    tag = ("F" if axle == "front" else "R") + ("L" if side == "left" else "R")
    if side == "left":
        return corner_left(axle, bump, steer, tag, skip_groups)
    return mirror_parts(corner_left(axle, bump, -steer, "@@", skip_groups), "@@", tag)


# ------------------------------------------------------------------------------------- anti-roll bars
def arb_geometry(axle: str) -> dict:
    """Static geometry (mm, left side): bar axis point at the arm hub, arm end ball E0, mounting-tube name."""
    x, z = P.ARB_X[axle], P.ARB_Z[axle]
    c = np.array([x, P.ARB_HALF_SPAN, z])
    a0 = arb_link_lower(axle)
    _, n = arb_foot(axle)
    e0 = a0 + n * P.ARB_LINK_LEN
    return {"c": c, "e0": e0, "a0": a0}


def _arb_arm(axle: str):
    """Blade arm clamped on the splined bar end: hub ring about y, tapered blade to a pad under the drop-link
    ball (static, left)."""
    g = arb_geometry(axle)
    c, e0 = g["c"], g["e0"]
    r = P.ARB_BAR_R[axle]
    yv = np.array([0.0, 1.0, 0.0])
    hub = U.rod(c - yv * 11.0, c + yv * 11.0, r + 8.0)
    _, n = arb_foot(axle)
    pad_c = e0 + n * (P.ARB_LINK_BALL_R + 4.0)
    blade = U.ellipse_limb(c, pad_c, (r + 6.0, 5.0), (9.0, 4.0), up=n)
    pad = U.rod(e0 + n * P.ARB_LINK_BALL_R, e0 + n * (P.ARB_LINK_BALL_R + 8.0), 10.0)
    socket = U.sphere(e0, P.ARB_LINK_BALL_R + P.CONTACT_FIT)
    swing = U.loc_z(e0, e0 - n) * Cone(P.ARB_LINK_R + 2.0, P.ARB_LINK_R + 12.0, 40.0, align=U.BOTTOM)   # drop-link articulation
    return U.largest((hub + blade + pad) - U.rod(c - yv * 40.0, c + yv * 40.0, r) - socket - swing)


def _arb_static(axle: str) -> list:
    r = P.ARB_BAR_R[axle]
    g = arb_geometry(axle)
    c = g["c"]
    half = P.ARB_HALF_SPAN + 11.0
    bar = U.rod((c[0], -half, c[2]), (c[0], half, c[2]), r)
    out = [("bar", bar, "spring_steel", "bar"), ("arm", _arb_arm(axle), "steel_dark", "arm")]
    member = ("N1L-U1L", "N1R-U1R") if axle == "front" else ("R2L-RE2L", "R2R-RE2R")
    for name, sgn in zip(member, (1.0, -1.0)):
        q, rt, _ = U.nearest_on_frame((c[0], sgn * 300.0, c[2]), [name])
        yb = q[1]
        centre = np.array([c[0], yb, c[2]])
        block = U.rod(centre - (0, 13, 0), centre + (0, 13, 0), r + 9.0) + U.stadium_plate(centre, r + 9.0, q, rt + 4.0, (0, 1, 0), 26.0)
        block = block - U.rod(centre - (0, 20, 0), centre + (0, 20, 0), r)
        out.append((f"block_{'L' if sgn > 0 else 'R'}", U.weld(block, [q], reach=rt + 6.0), "machined_al", "fixed"))
    return out


@lru_cache(maxsize=None)
def arb_static(axle: str) -> tuple:
    return tuple(U.cached_parts(f"arb_{axle}", _key("arb" + axle), lambda: _arb_static(axle)))


def _arb_angle(axle: str, bump: float, steer: float = 0.0) -> tuple:
    """(arm rotation about +y, posed lower ball centre) for the LEFT side at a wheel travel and rack travel (the
    lower wishbone angle at a given wheel travel changes a little with steer, and the drop link stands on it)."""
    from scipy.optimize import brentq
    g = arb_geometry(axle)
    locs, _ = group_locations(axle, bump, steer)
    a = _apply(locs["lca"], g["a0"])
    c, e0 = g["c"], g["e0"]
    yv = np.array([0.0, 1.0, 0.0])

    def f(th):
        e = _apply(U.rot_about_axis(c, yv, th), e0)
        return np.linalg.norm(e - a) - P.ARB_LINK_LEN
    th = brentq(f, -0.6, 0.6) if abs(bump) > 1e-9 or abs(steer) > 1e-9 else 0.0
    return th, a


def antiroll(axle: str, bump_left: float = 0.0, bump_right: float = 0.0, steer: float = 0.0) -> list:
    """Bar, blocks, arms and drop links; steer = rack travel (m) seen by the left corner (the right one is the
    mirror image at -steer, as in corner())."""
    g = arb_geometry(axle)
    c, e0 = g["c"], g["e0"]
    yv = np.array([0.0, 1.0, 0.0])
    thl, al = _arb_angle(axle, bump_left, steer)
    thr, ar = _arb_angle(axle, bump_right, -steer)
    tag = "ARB_F" if axle == "front" else "ARB_R"
    parts = []
    for name, shape, mat, group in arb_static(axle):
        if group == "bar":
            parts.append(Part(f"{tag}/bar", U.placed(shape, U.rot_about_axis(c, yv, (thl + thr) / 2)), mat, "suspension"))
        elif group == "fixed":
            parts.append(Part(f"{tag}/{name}", shape, mat, "suspension"))
        else:
            for sd, th, a in (("L", thl, al), ("R", thr, ar)):
                rot = U.rot_about_axis(c, yv, th)
                arm = U.placed(shape, rot)
                e = _apply(rot, e0)
                link = U.loc_z(a, e) * _drop_link()
                if sd == "R":
                    arm, link = U.mirror_y(arm), U.mirror_y(link)
                parts.append(Part(f"{tag}/arm_{sd}", arm, mat, "suspension"))
                parts.append(Part(f"{tag}/drop_link_{sd}", link, "zinc_steel", "suspension"))
    return parts


def build(steer: float = 0.0, bumps=(0.0, 0.0, 0.0, 0.0)) -> list:
    """All four corners and both anti-roll bars at a rack travel (m) and per-corner wheel travel (m, FL FR RL RR)."""
    parts = []
    for (axle, side), b in zip(CORNERS, bumps):
        parts += corner(axle, side, b, steer if axle == "front" else 0.0)
    parts += antiroll("front", bumps[0], bumps[1], steer) + antiroll("rear", bumps[2], bumps[3])
    return parts


if __name__ == "__main__":
    import time
    t = time.time()
    ps = build()
    print(len(ps), "parts", round(time.time() - t, 1), "s")
    bad = [p.name for p in ps if not p.shape.is_valid]
    print("invalid:", bad)
    t = time.time()
    ps = build(K.rack_lock("car"), (0.05, -0.05, 0.05, -0.05))
    print("posed", len(ps), round(time.time() - t, 1), "s")
