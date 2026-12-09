"""Rack-and-pinion steering and the steering column, posed with the rack travel used by sim.kinematics.

    build(steer) -> [Part]      steer = rack travel in m (+ = wheels turn left), as in corner_pose

The rack axis runs along y through the spec inner tie-rod balls. The column leaves the steering wheel at the
spec angle; its axis meets the dash bar D1-TU1 of the frame, so the upper shaft ends in a universal joint
behind that tube, a short intermediate shaft dips under it to a second joint (params.COLUMN_UJ2), and the lower
shaft runs through the engine bay to a third joint on the pinion. Each joint works at 11-13 deg.
"""
from __future__ import annotations

import math
import sys
from functools import lru_cache

import numpy as np
from build123d import Axis, Box, Cone, Cylinder, Location, Pos, Rot, Sphere, Torus, revolve

from apex import spec as apex_spec
from car import layout
from car.cad import params as P
from car.cad import util as U
from car.cad.util import Part
from sim import kinematics as K

_ME = sys.modules[__name__]
YV = np.array([0.0, 1.0, 0.0])


def _key() -> str:
    return U.source_hash(_ME, extra=str(sorted((k, str(v)) for k, v in vars(P).items() if k.isupper())))


def rack_axis():
    """(point on the rack axis at y = 0, inner ball y) in mm."""
    ti = apex_spec.hardpoints("car", "front")["tie_rod_inner"] * U.MM
    return np.array([ti[0], 0.0, ti[2]]), float(ti[1])


def pinion():
    """(point on the pinion axis above the rack, unit direction towards the column)."""
    c, _ = rack_axis()
    return c + np.array([0.0, P.RACK_PINION_Y, P.RACK_PINION_OFFSET]), U.unit(P.PINION_DIR)


def column_points() -> dict:
    """Steering wheel centre, column direction and the three joint centres (mm)."""
    it = layout.interior()
    w = it["steering_wheel_centre"] * U.MM
    a = math.radians(apex_spec.car()["interior"]["steering_column_angle_deg"])
    c = np.array([math.cos(a), 0.0, -math.sin(a)])
    pp, dp = pinion()
    return {"wheel": w, "dir": c, "uj1": w + c * P.COLUMN_UJ1_S, "uj2": np.array(P.COLUMN_UJ2), "uj3": pp + dp * P.PINION_UJ3_DIST,
            "pinion": pp, "pinion_dir": dp}


# ------------------------------------------------------------------------------------------ universal joint
def _yoke(s: float, length: float, hub_r: float):
    """Yoke in its own frame: joint centre at the origin, shaft side at z < 0, ears along x."""
    ear = Pos(22.0 * s, 0, -17.0 * s) * Box(8.0 * s, 24.0 * s, 34.0 * s) + Pos(22.0 * s, 0, 0) * Rot(0, 90, 0) * Cylinder(12.0 * s, 8.0 * s)
    ears = ear + ear.mirror(__import__("build123d").Plane.YZ)
    base = Pos(0, 0, -38.0 * s) * Cylinder(28.0 * s, 8.0 * s, align=U.BOTTOM)
    hub = Pos(0, 0, -length) * Cylinder(hub_r, length - 34.0 * s, align=U.BOTTOM)
    hole = Rot(0, 90, 0) * Cylinder(7.0 * s + 0.05, 80.0 * s)
    return U.largest((ears + base + hub) - hole)


def _cross(s: float):
    return Rot(0, 90, 0) * Cylinder(7.0 * s, 52.0 * s) + Rot(90, 0, 0) * Cylinder(7.0 * s, 52.0 * s) + Sphere(10.0 * s)


def ujoint(centre, d_in, d_out, s: float, length: float, hub_r: float) -> list:
    """Universal joint at `centre` between a shaft arriving along d_in and one leaving along d_out.
    Returns [yoke_in, cross, yoke_out] (the yoke hubs end `length` from the centre)."""
    d_in, d_out = U.unit(d_in), U.unit(d_out)
    e1 = np.cross(d_in, d_out)
    e1 = U.unit(e1) if np.linalg.norm(e1) > 1e-6 else U.basis_from_z(d_in)[:, 0]
    e2 = U.unit(np.cross(d_out, e1))
    ya = U.loc_from_matrix(U.basis_from_z(d_in, e1), centre) * _yoke(s, length, hub_r)
    yb = U.loc_from_matrix(U.basis_from_z(-d_out, e2), centre) * _yoke(s, length, hub_r)
    cr = U.loc_from_matrix(np.column_stack([e1, e2, np.cross(e1, e2)]), centre) * _cross(s)
    return [ya, cr, yb]


UJ_LEN = 60.0     # joint centre to yoke hub end, x scale


# ------------------------------------------------------------------------------------------ rack
def _rack_bar():
    c, yi = rack_axis()
    half = yi - 24.0
    bar = U.rod(c - YV * half, c + YV * half, P.RACK_BAR_R)
    for sgn in (-1.0, 1.0):
        b = c + YV * sgn * yi
        sock = U.rod(b - YV * sgn * P.RACK_SOCKET_BACK, b + YV * sgn * 6.0, 18.0)
        bar = bar + sock
    for sgn in (-1.0, 1.0):
        b = c + YV * sgn * yi
        bar = bar - U.sphere(b, P.TIE_INNER_BALL_R + P.CONTACT_FIT) - U.rod(b, b + YV * sgn * 8.0, 11.5)
    return U.largest(bar)


def _rack_housing():
    c, _ = rack_axis()
    pp, dp = pinion()
    h = P.RACK_HOUSING_HALF
    body = U.rod(c - YV * h, c + YV * h, P.RACK_HOUSING_R) + U.rod(pp - dp * 24.0, pp + dp * 55.0, 21.0)
    for sgn in (-1.0, 1.0):                         # end collars for the gaiters
        e = c + YV * sgn * h
        body = body + U.rod(e - YV * sgn * 14.0, e, P.RACK_HOUSING_R + 2.0)
    body = body - U.rod(c - YV * (h + 5), c + YV * (h + 5), P.RACK_BAR_R + P.CONTACT_FIT) - U.rod(pp - dp * 16.0, pp + dp * 60.0, 8.2)
    return U.largest(body)


def _rack_clamp(sgn: float):
    c, _ = rack_axis()
    p = c + YV * sgn * P.RACK_CLAMP_Y
    q, rt, _ = U.nearest_on_frame(p, ["F1L-F2L" if sgn > 0 else "F1R-F2R"])
    q = q + YV * 0.0
    ring = U.rod(p - YV * 11.0, p + YV * 11.0, P.RACK_HOUSING_R + 7.0)
    drop, r_top = P.RACK_CLAMP_FOOT
    foot = U.stadium_plate(p - np.array([0, 0, P.RACK_HOUSING_R + drop]), r_top, q, 13.0, (1, 0, 0), 30.0)
    body = (ring + foot) - U.rod(p - YV * 30.0, p + YV * 30.0, P.RACK_HOUSING_R)
    return U.weld(U.clear_of(body, [_rack_housing()]), [q], reach=rt + 8.0)


def _bellows(length: float):
    """Rack gaiter along +z from the housing end face, `length` long, end cap with a hole for the tie rod."""
    r0, r1 = P.BELLOWS_R
    n = max(4, int(length / 14.0))
    outer, inner = [], []
    for i in range(2 * n + 1):
        z = (length - 2.0) * i / (2 * n)
        outer.append((r1 if i % 2 else r1 - 2.5, z))
        inner.append((r0 + (2.0 if i % 2 else 0.0), z))
    prof = outer + [(r1 - 2.5, length), (12.5, length), (12.5, length - 2.0)] + inner[::-1]
    return revolve(U.ra_poly(prof), Axis.Z)


# ------------------------------------------------------------------------------------------ column
def _wheel():
    """Steering wheel in its own frame: rim plane z = 0, +z towards the driver, hub boss at z < 0."""
    d = apex_spec.car()["steering"]["steering_wheel_diameter"] * U.MM
    R = d / 2 - P.STEERING_WHEEL_TUBE_R
    rim = Torus(R, P.STEERING_WHEEL_TUBE_R)
    hub = Pos(0, 0, -50.0) * Cylinder(32.0, 50.0, align=U.BOTTOM) + Pos(0, 0, -8.0) * Cylinder(48.0, 14.0, align=U.BOTTOM)
    spokes = []
    for ang in (0.0, 180.0, 270.0):
        spokes.append(Rot(0, 0, ang) * U.ellipse_limb((40.0, 0, -2.0), (R, 0, 0), (16.0, 4.0), (11.0, 5.0), up=(0, 1, 0)))
    return U.largest(rim + hub + U.fuse_all(spokes))


def _static() -> list:
    cp = column_points()
    w, c = cp["wheel"], cp["dir"]
    sc = P.COLUMN_UJ_SCALE
    ly = UJ_LEN * sc
    rs = P.COLUMN_SHAFT_R
    out = []
    add = lambda n, s, m, g="fixed": out.append((n, s, m, g))
    add("steering_wheel", U.loc_z(w, w - c, (0, 1, 0)) * _wheel(), "leather", "wheel")
    d1 = U.unit(cp["uj2"] - cp["uj1"])
    d2 = U.unit(cp["uj3"] - cp["uj2"])
    d3 = -cp["pinion_dir"]
    add("column_shaft_upper", U.rod(w + c * 50.0, cp["uj1"] - c * ly, rs), "steel")
    for i, (ctr, din, dout) in enumerate(((cp["uj1"], c, d1), (cp["uj2"], d1, d2), (cp["uj3"], d2, d3))):
        ya, cr, yb = ujoint(ctr, din, dout, sc, ly, rs + 3.0)
        add(f"column_uj{i + 1}_yoke_a", ya, "steel_dark")
        add(f"column_uj{i + 1}_cross", cr, "steel")
        add(f"column_uj{i + 1}_yoke_b", yb, "steel_dark")
    add("column_shaft_intermediate", U.rod(cp["uj1"] + d1 * ly, cp["uj2"] - d1 * ly, rs), "steel")
    add("column_shaft_lower", U.rod(cp["uj2"] + d2 * ly, cp["uj3"] - d2 * ly, rs), "steel")
    rc_, _ = rack_axis()
    mesh = U.rod(rc_ - YV * 400.0, rc_ + YV * 400.0, P.RACK_BAR_R + P.CONTACT_FIT)     # rack envelope: the pinion teeth run in it
    add("pinion_shaft", U.largest(U.rod(cp["uj3"] + d3 * ly, cp["pinion"] + d3 * 14.0, 8.0) - mesh), "steel")
    # column tube with a bush at each end, hung from the dash bar by a drop bracket
    s0, s1 = P.COLUMN_TUBE_S
    L = s1 - s0
    rt = P.COLUMN_TUBE_R
    prof = [(rs + 0.2, 0), (rt, 0), (rt, L), (rs + 0.2, L), (rs + 0.2, L - 14.0), (rt - 3.0, L - 14.0), (rt - 3.0, 14.0), (rs + 0.2, 14.0)]
    add("column_tube", U.loc_z(w + c * s0, w + c * s1) * revolve(U.ra_poly(prof), Axis.Z), "steel_dark")
    side = np.array([0.0, rt - 1.0, 0.0])
    p0 = w + c * (s0 + L * 0.5) + side
    bar_pt, rb, _ = U.nearest_on_frame(np.array([-720.0, p0[1], 560.0]), ["D1L-TU1L"])
    plate = U.stadium_plate(p0, rt + 4.0, bar_pt + np.array([0, 0, 0]), rb + 3.0, (0, 1, 0), 6.0)
    plate = plate - U.rod(w + c * (s0 - 30), w + c * (s1 + 30), rt)
    add("column_bracket", U.weld(plate, [bar_pt], reach=rb + 6.0), "frame")
    # support bearing for the lower shaft on the dash bar
    pb = cp["uj2"] + d2 * (ly + 14.0)
    bar_pt, rb, _ = U.nearest_on_frame(pb, ["D1L-TU1L"])
    ring = U.rod(pb - d2 * 8.0, pb + d2 * 8.0, rs + 7.0)
    web = U.stadium_plate(pb, rs + 7.0, bar_pt, rb, d2, 10.0)
    add("column_support_bearing", U.weld((ring + web) - U.rod(pb - d2 * 30, pb + d2 * 30, rs + 0.2), [bar_pt], reach=rb + 6.0), "machined_al")
    add("rack_housing", _rack_housing(), "cast_al")
    add("rack_bar", _rack_bar(), "steel", "rack")
    add("rack_clamp_L", _rack_clamp(1.0), "machined_al")
    add("rack_clamp_R", _rack_clamp(-1.0), "machined_al")
    return out


@lru_cache(maxsize=None)
def static_parts() -> tuple:
    return tuple(U.cached_parts("steering", _key(), _static))


def pinion_pitch_radius() -> float:
    """mm of rack travel per radian of steering wheel: lock-to-lock rack travel over lock-to-lock wheel angle."""
    turns = apex_spec.car()["steering"]["lock_to_lock_turns"]
    return 2 * K.rack_lock("car") * U.MM / (turns * 2 * math.pi)


def build(steer: float = 0.0) -> list:
    cp = column_points()
    c, yi = rack_axis()
    dy = steer * U.MM
    ang = dy / pinion_pitch_radius()           # + rack travel (left turn) = wheel turned anticlockwise for the driver
    parts = []
    for name, shape, mat, group in static_parts():
        if group == "rack":
            shape = U.placed(shape, Location((0, dy, 0)))
        elif group == "wheel":
            shape = U.placed(shape, U.rot_about_axis(cp["wheel"], -cp["dir"], ang))
        parts.append(Part(f"steering/{name}", shape, mat, "steering"))
    h = P.RACK_HOUSING_HALF
    for sd, sgn in (("L", 1.0), ("R", -1.0)):
        length = (yi + sgn * dy) - h + 10.0
        e = c + YV * sgn * h
        parts.append(Part(f"steering/rack_gaiter_{sd}", U.loc_z(e, e + YV * sgn) * _bellows(round(length, 2)), "rubber", "steering"))
    return parts


if __name__ == "__main__":
    ps = build()
    print(len(ps), [p.name for p in ps if not p.shape.is_valid])
    cp = column_points()
    for a, b, d in (("dir", None, None),):
        pass
    d0 = cp["dir"]
    d1 = U.unit(cp["uj2"] - cp["uj1"]); d2 = U.unit(cp["uj3"] - cp["uj2"]); d3 = -cp["pinion_dir"]
    for n, (u, v) in {"uj1": (d0, d1), "uj2": (d1, d2), "uj3": (d2, d3)}.items():
        print(n, np.round(cp[n], 1), "angle deg", round(math.degrees(math.acos(np.clip(u @ v, -1, 1))), 1))
