"""Cabin: two bucket seats on rails at the spec H-point, dash with instrument binnacle, tunnel top panels with the
gear lever. (Steering wheel and column: steering.py; pedals and floor: ancillaries.py; the main hoop, harness
bar H2-H2 and side-impact rails are frame members.)
"""
from __future__ import annotations

import math
import sys
from functools import lru_cache

import numpy as np
from build123d import Axis, Cylinder, Plane, Polygon, Pos, Rot, Solid, Sphere, Spline, Wire, extrude, revolve
from OCP.BRepOffsetAPI import BRepOffsetAPI_ThruSections

from apex import spec as apex_spec
from car import layout
from car.cad import ancillaries as A
from car.cad import driveline as D
from car.cad import params as P
from car.cad import steering as ST
from car.cad import util as U
from car.cad.driveline import _superellipse
from car.cad.util import Part

_ME = sys.modules[__name__]
XV, YV, ZV = np.eye(3)


def _key() -> str:
    return U.source_hash(_ME, A, D, ST, extra=str(sorted((k, str(v)) for k, v in vars(P).items() if k.isupper())))


def _loft(frames, smooth=True):
    """Loft closed sections: frames = [(origin, u, v, pts2d)] -> solid."""
    b = BRepOffsetAPI_ThruSections(True, not smooth, 1e-3)
    for o, u, v, pts in frames:
        b.AddWire(Wire([Spline(*[tuple(o + u * q[0] + v * q[1]) for q in pts], periodic=True)]).wrapped)
    b.CheckCompatibility(False)
    b.Build()
    return Solid(b.Shape())


def seat_rail_top() -> float:
    return A.floor_top() + P.SEAT_RAIL_H


def _seat():
    """Left (driver) bucket seat: one moulded shell (cushion, bolsters, backrest with shoulder wings, head restraint)."""
    hip = layout.interior()["seat_hip_point"] * U.MM
    y0 = hip[1]
    z0 = seat_rail_top()
    w = P.SEAT_HALF_W
    zc = hip[2] - P.HPOINT_ABOVE_CUSHION                       # cushion surface under the H-point
    # cushion: sections along x (front -> rear), u = y, v = z
    frames = []
    for x, top, hw in ((hip[0] + 330.0, zc + 34.0, w - 18.0), (hip[0] + 250.0, zc + 42.0, w - 4.0), (hip[0] + 120.0, zc + 22.0, w),
                       (hip[0], zc, w), (hip[0] - 110.0, zc + 6.0, w), (hip[0] - 170.0, zc + 30.0, w - 6.0)):
        h = (top - z0) / 2
        frames.append((np.array([x, y0, z0 + h]), YV, ZV, _superellipse(hw, h, 4.0, 36)))
    cushion = _loft(frames)
    parts = [cushion]
    for sgn in (-1.0, 1.0):                                   # thigh / hip bolsters
        parts.append(U.ellipse_limb((hip[0] + 300.0, y0 + sgn * (w - 30.0), zc + 30.0), (hip[0] - 150.0, y0 + sgn * (w - 28.0), zc + 78.0),
                                    (30.0, 24.0), (44.0, 26.0), up=ZV, mid=((hip[0] + 60.0, y0 + sgn * (w - 26.0), zc + 62.0), (40.0, 26.0))))
    # backrest: sections along the reclined back axis; u = y, v = normal (pointing forward / up)
    a = math.radians(P.SEAT_RECLINE_DEG)
    d = np.array([-math.sin(a), 0.0, math.cos(a)])
    nrm = np.array([math.cos(a), 0.0, math.sin(a)])
    b0 = np.array([hip[0] - 150.0, y0, z0 + 22.0])
    L = P.SEAT_BACK_LEN
    back = []
    for s, hw, th in P.SEAT_BACK_SECTIONS:
        hw = hw + w if hw <= P.SEAT_BACK_REL_MAX else hw       # torso sections are relative to the cushion width
        back.append((b0 + d * L * s, YV, nrm, _superellipse(hw, th, 3.2, 36)))
    parts.append(_loft(back))
    for sgn in (-1.0, 1.0):                                   # torso and shoulder wings
        p0 = b0 + d * L * 0.08 + YV * sgn * (w - 26.0) + nrm * 30.0
        p1 = b0 + d * L * 0.70 + YV * sgn * (w + 6.0) + nrm * 44.0
        pm = b0 + d * L * 0.40 + YV * sgn * (w - 22.0) + nrm * 58.0
        parts.append(U.ellipse_limb(p0, p1, (34.0, 24.0), (30.0, 22.0), up=nrm, mid=(pm, (44.0, 24.0))))
    seat = parts[0]
    for q in parts[1:]:
        seat = seat.fuse(q)
    seat = seat & U.box(-3000, 0, -1000, 1000, z0, 2000)
    return U.healed(U.largest(seat))


def _seat_rail(y: float):
    z0 = A.floor_top()
    x0 = U.node("S2L")[0] + 20.0
    x1 = U.node("S2bL")[0] - 30.0
    rail = U.box(x1, x0, y - 16.0, y + 16.0, z0, z0 + P.SEAT_RAIL_H) - U.box(x1 + 40.0, x0 - 40.0, y - 10.0, y + 10.0, z0 + 6.0, z0 + P.SEAT_RAIL_H + 1)
    for x in np.linspace(x1 + 70.0, x0 - 70.0, 5):
        rail = rail - U.rod((x, y - 20.0, z0 + 15.0), (x, y + 20.0, z0 + 15.0), 5.0)
    return U.largest(rail)


def _dash():
    pts = P.DASH_PROFILE
    w = P.DASH_HALF_W
    prof = Wire([Spline(*[(q[0], -w, q[1]) for q in pts], periodic=True)])
    from build123d import Face
    body = extrude(Face(prof), amount=2 * w, dir=(0, 1, 0))
    wheel = layout.interior()["steering_wheel_centre"] * U.MM
    yb = wheel[1]
    hood = _loft([(np.array([-944.0, yb, 842.0]), YV, ZV, _superellipse(150.0, 62.0, 2.6, 36)),
                  (np.array([-880.0, yb, 850.0]), YV, ZV, _superellipse(168.0, 66.0, 2.6, 36)),
                  (np.array([-790.0, yb, 852.0]), YV, ZV, _superellipse(120.0, 26.0, 2.6, 36))])
    body = body.fuse(hood)
    cut = []
    for dy in (-66.0, 66.0):                                   # two dial recesses facing the driver
        cut.append(U.rod((-960.0, yb + dy, 856.0), (-932.0, yb + dy, 856.0), 50.0))
    cp = ST.column_points()
    cut.append(U.rod(cp["wheel"], cp["wheel"] + cp["dir"] * 500.0, P.COLUMN_TUBE_R + 10.0))
    for sd, sgn in (("L", 1.0), ("R", -1.0)):
        a, b = U.node(f"TU2{sd}"), U.node(f"DL{sd}")
        cut.append(U.rod(a, b, 22.25 + 5.0))
        cut.append(U.rod((-900.0, sgn * 470.0, 760.0), (-970.0, sgn * 470.0, 760.0), 38.0))       # air vents
    cut.append(U.box(-975.0, -940.0, -150.0, 150.0, 690.0, 800.0))                                   # centre stack recess
    body = U.largest(body.cut(*cut))
    dials = [U.rod((-942.0, yb + dy, 856.0), (-936.0, yb + dy, 856.0), 46.0) for dy in (-66.0, 66.0)]
    return U.healed(U.largest(body.fuse(*dials)))


def _console(front: bool):
    """Tunnel top panel on the upper tunnel rails (front: scuttle to seat-front crossmember; rear: to the hoop)."""
    r = apex_spec.car()["chassis"]["main_tube"]["od"] * U.MM / 2
    a, b = (U.node("TU1L"), U.node("TU2L")) if front else (U.node("TU2L"), U.node("TU3L"))
    ac, bc = a * np.array([1, 0, 1]), b * np.array([1, 0, 1])
    xd = U.unit(bc - ac)
    n = np.cross(xd, YV)
    n = n if n[2] > 0 else -n
    o = ac + n * r
    L = float(np.linalg.norm(bc - ac))
    s0 = 26.0 if front else 4.0
    s1 = L - 4.0 if front else L - 24.0
    wa, wb = a[1] + P.CONSOLE_OVERHANG, b[1] + P.CONSOLE_OVERHANG
    w = lambda s: wa + (wb - wa) * s / L
    pl = Plane(origin=tuple(o), x_dir=tuple(xd), z_dir=tuple(n))
    sk = Polygon((s0, -w(s0)), (s1, -w(s1)), (s1, w(s1)), (s0, w(s0)), align=None)
    panel = extrude(pl * sk, amount=P.CONSOLE_T, dir=tuple(n))
    cut = []
    for sd in "LR":
        cut.append(U.rod(U.node(f"TU2{sd}"), U.node(f"DL{sd}"), 22.25 + 4.0))
        cut.append(U.rod(U.node(f"TU1{sd}"), U.node(f"DL{sd}"), r + 4.0))
    sh = D.shifter_top()
    if not front:
        cut.append(U.rod(sh - ZV * 50.0, sh + ZV * 200.0, 26.0))
    return U.largest(panel.cut(*cut)), (o, xd, n)


def _gear_lever():
    sh = D.shifter_top()
    top = np.array([sh[0] + 25.0, 0.0, P.GEAR_KNOB_Z])
    lever = U.rod(sh, top, 7.0) + U.sphere(top, 25.0) + U.rod(sh, sh + ZV * 10.0, 16.0)
    return U.largest(lever)


def _gear_boot(frame):
    o, xd, n = frame
    sh = D.shifter_top()
    t = ((o - sh) @ n) / (ZV @ n)
    foot = sh + ZV * t + n * P.CONSOLE_T              # lever axis on the panel top face
    boot = revolve(U.ra_poly([(34.0, 0.0), (62.0, 0.0), (62.0, 5.0), (52.0, 9.0), (20.0, 82.0), (13.0, 82.0), (13.0, 74.0)]), Axis.Z)
    return U.loc_from_matrix(np.column_stack([xd, np.cross(n, xd), n]), foot) * boot


def _static() -> list:
    out = []
    add = lambda nme, sh, m, mass=None: out.append((nme, sh, m, mass))
    cf, _ = _console(True)
    cr, frame = _console(False)
    # the seat shell is moulded around the tunnel panel and relieved where it passes the tunnel rails
    seat = U.clear_of(_seat(), [cr, cf], grow_tubes=P.BRACKET_TUBE_CLEAR)
    hip = layout.interior()["seat_hip_point"] * U.MM
    add("seat_L", seat, "seat", P.SEAT_MASS)
    add("seat_R", U.mirror_y(seat), "seat", P.SEAT_MASS)
    for sd, sgn in (("L", 1.0), ("R", -1.0)):
        for k, dy in enumerate((-115.0, 115.0)):
            add(f"seat_rail_{sd}{k + 1}", _seat_rail(sgn * (hip[1] + dy)), "steel_dark")
    steer = {n: sh for n, sh, *_ in ST.static_parts()}
    dash = U.clear_of(_dash(), [steer["column_bracket"], steer["column_support_bearing"]])
    add("dash", dash, "dash", P.DASH_MASS)
    for name, y, mem in (("C", 0.0, "DLL-DLR"), ("L", 450.0, "D2L-DLL"), ("R", -450.0, "D2R-DLR")):
        q, rt, _ = U.nearest_on_frame(np.array([-720.0, y, 860.0]), [mem])
        add(f"dash_bracket_{name}", A.stay((-790.0, y, 832.0), q, dash, 13.0, [mem], plate=(YV, 5.0)), "frame")
    add("tunnel_panel_front", cf, "carbon")
    add("tunnel_panel_rear", cr, "carbon")
    drive = {n: sh for n, sh, *_ in D.static_parts()}
    lever = U.clear_of(_gear_lever(), [drive["gearbox"]])            # the lever socket seats on the shifter turret
    add("gear_lever", lever, "machined_al")
    add("gear_boot", U.clear_of(_gear_boot(frame), [lever, cf, cr]), "leather")
    return out


@lru_cache(maxsize=None)
def static_parts() -> tuple:
    return tuple(U.cached_parts("interior", _key(), _static))


def build() -> list:
    return [Part(f"interior/{n}", sh, m, "interior", mass) for n, sh, m, mass in static_parts()]


if __name__ == "__main__":
    ps = build()
    print(len(ps), [p.name for p in ps if not p.shape.is_valid])
    for p in ps:
        bb = p.shape.bounding_box()
        print(p.name, np.round([*bb.min]), np.round([*bb.max]), round(p.shape.volume / 1e6, 2), len(p.shape.faces()))
