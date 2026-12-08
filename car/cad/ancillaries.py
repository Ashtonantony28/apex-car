"""Cooling, exhaust, fuel tank, battery, floor panels and pedal box: everything bolted to the frame that is not
suspension, driveline or trim. All positions are packaging decisions recorded in params.py with their reason.
"""
from __future__ import annotations

import math
import sys
from functools import lru_cache

import numpy as np
from build123d import Axis, Box, Cylinder, Plane, Polygon, Pos, Rot, Sphere, extrude, revolve

from apex import spec as apex_spec
from car import layout
from car.cad import params as P
from car.cad import util as U
from car.cad.util import Part

_ME = sys.modules[__name__]
XV, YV, ZV = np.eye(3)


def _key() -> str:
    return U.source_hash(_ME, extra=str(sorted((k, str(v)) for k, v in vars(P).items() if k.isupper())))


def stay(p_part, frame_hint, part, r: float = 7.0, members=None, plate=None):
    """Welded stay from a point inside `part` to the nearest frame tube near `frame_hint`: a round bar (or a flat
    plate if plate = (normal, thickness)) trimmed to the part's surface and to the tube surface."""
    q, rt, _ = U.nearest_on_frame(np.asarray(frame_hint, float), members)
    p = np.asarray(p_part, float)
    if plate:
        s = U.stadium_plate(p, r, q, r, plate[0], plate[1])
    else:
        s = U.rod(p, q + U.unit(q - p) * (rt * 0.5), r)
    s = s.cut(part) if part is not None else s
    s = min(s.solids(), key=lambda so: np.linalg.norm(np.array(tuple(so.center())) - q))
    return U.weld(s, [q], reach=rt + r)


def rounded_box(x0, x1, y0, y1, z0, z1, r):
    b = U.box(x0, x1, y0, y1, z0, z1)
    return U.try_fillet(b, b.edges(), r)


# ------------------------------------------------------------------------------------------ cooling
def _radiator():
    x0, x1 = P.RAD_CORE_X
    z0, z1 = P.RAD_CORE_Z
    w = P.RAD_HALF_W
    hb, ht = P.RAD_TANK_H
    core = U.box(x0, x1, -w, w, z0, z1)
    slots = [U.box(x, x + 3.0, -w + 14.0, w - 14.0, z, z + 5.0) for z in np.arange(z0 + 8.0, z1 - 8.0, 11.0) for x in (x0 - 1.0, x1 - 2.0)]
    core = core.cut(*slots)
    tb = rounded_box(x0 - 6.0, x1 + 6.0, -w - 8.0, w + 8.0, z0 - hb, z0, 9.0)
    tt = rounded_box(x0 - 6.0, x1 + 6.0, -w - 8.0, w + 8.0, z1, z1 + ht, 9.0)
    zt, zb = z1 + ht / 2, z0 - hb / 2
    port_t = U.rod((x0 - 4.0, P.RAD_PORT_Y, zt), (x0 - 25.0, P.RAD_PORT_Y, zt), P.HOSE_R)
    port_b = U.rod((x0 - 4.0, -P.RAD_PORT_Y, zb), (x0 - 25.0, -P.RAD_PORT_Y, zb), P.HOSE_R)
    cap = Pos((x0 + x1) / 2, -w + 70.0, z1 + ht) * Cylinder(22.0, 16.0, align=U.BOTTOM)
    return U.largest(core + tb + tt + port_t + port_b + cap), (np.array([x0 - 25.0, P.RAD_PORT_Y, zt]), np.array([x0 - 25.0, -P.RAD_PORT_Y, zb]))


def _fan_pack():
    x0 = P.RAD_CORE_X[0]
    z0, z1 = P.RAD_CORE_Z
    zc = (z0 + z1) / 2
    r = (z1 - z0) / 2 - 12.0
    shroud = U.box(x0 - 36.0, x0, -r - 40.0, r + 40.0, z0 + 4.0, z1 - 4.0) - U.rod((x0 - 60.0, 0, zc), (x0 + 10.0, 0, zc), r)
    struts = [Pos(x0 - 33.0, 0, zc) * Rot(a, 0, 0) * Box(6.0, 12.0, 2 * r + 10.0) for a in (0.0, 60.0, 120.0)]
    motor = U.rod((x0 - 42.0, 0, zc), (x0 - 20.0, 0, zc), 34.0)
    body = U.largest(shroud.fuse(motor, *struts))
    hub = U.rod((x0 - 20.0, 0, zc), (x0 - 6.0, 0, zc), 40.0)
    blade = Pos(x0 - 13.0, 0, zc + (r + 30.0) / 2) * Rot(0, 0, 28.0) * Box(3.0, 44.0, r - 38.0)
    blades = [Rot(360.0 * k / 7, 0, 0) * (Pos(0, 0, -zc) * blade) for k in range(7)]
    fan = hub.fuse(*[Pos(0, 0, zc) * b for b in blades])
    return body, U.largest(fan)


def _hose(points, bend=42.0):
    h = U.pipe(points, P.HOSE_R, P.HOSE_R - P.HOSE_WALL, bend=bend)
    return h


def _clamp_ring(p, d):
    d = U.unit(d)
    return U.rod(p, p + d * 10.0, P.HOSE_R + 2.0) - U.rod(p - d, p + d * 11.0, P.HOSE_R - 0.01)


# ------------------------------------------------------------------------------------------ exhaust
def header_outlet(eng: dict):
    """(centre of the header outlet flange face, bore radius) from the Redline header solid: its rearmost planar face."""
    h = eng["engine/exhaust_header"]
    from build123d import GeomType
    f = min((f for f in h.faces() if f.geom_type == GeomType.PLANE), key=lambda f: f.center().X)
    c = f.center()
    return np.array([c.X, c.Y, c.Z])


def exhaust_path(outlet) -> list:
    ty, tz = P.EXH_TUNNEL_Y, P.EXH_TUNNEL_Z
    ry, rz = P.EXH_REAR_Y, P.EXH_REAR_Z
    mx, mz = P.MUFFLER_C
    xr = U.node("R1L")[0]                       # the pipe is at its rear height before it crosses the R1-R1 tube
    return [outlet, outlet - XV * 60.0, np.array([-1150.0, ty - 12.0, tz - 3.0]), np.array([-1260.0, ty, tz]), np.array([-1950.0, ty, tz + 2.0]),
            np.array([xr + 115.0, ry + 22.0, rz - 6.0]), np.array([xr - 5.0, ry, rz]), np.array([-2650.0, ry, rz]),
            np.array([-2850.0, ry, mz - 22.0]), np.array([mx + P.MUFFLER_AB[0] - 12.0, ry, mz - 10.0])]


def _muffler():
    mx, mz = P.MUFFLER_C
    a, b = P.MUFFLER_AB
    from car.cad.driveline import _superellipse
    from OCP.BRepOffsetAPI import BRepOffsetAPI_ThruSections
    from build123d import Solid, Spline, Wire
    tb = BRepOffsetAPI_ThruSections(True, False, 1e-3)
    h = P.MUFFLER_HALF
    ys = [(-h, 0.80), (-h + 14.0, 0.97), (-h + 30.0, 1.0)] + [(y, 1.0) for y in np.linspace(-h + 60.0, h - 60.0, 9)] \
        + [(h - 30.0, 1.0), (h - 14.0, 0.97), (h, 0.80)]
    for y, f in ys:
        pts = _superellipse(a * f, b * f, 2.3)
        tb.AddWire(Wire([Spline(*[(mx + q[0], y, mz + q[1]) for q in pts], periodic=True)]).wrapped)
    tb.Build()
    case = Solid(tb.Shape())
    seam = []
    for y in (-h + 60.0, h - 60.0):
        tb2 = BRepOffsetAPI_ThruSections(True, True, 1e-3)
        for yy in (y - 6.0, y + 6.0):
            pts = _superellipse(a + 2.0, b + 2.0, 2.3)
            tb2.AddWire(Wire([Spline(*[(mx + q[0], yy, mz + q[1]) for q in pts], periodic=True)]).wrapped)
        tb2.Build()
        seam.append(Solid(tb2.Shape()))
    return U.largest(case.fuse(*seam))


# ------------------------------------------------------------------------------------------ floor
def inset_polygon(pts, d: float):
    """Offset a simple polygon inwards by d (edges moved along their inward normals, corners re-intersected)."""
    pts = [np.asarray(p, float) for p in pts]
    n = len(pts)
    area = 0.5 * sum(pts[i][0] * pts[(i + 1) % n][1] - pts[(i + 1) % n][0] * pts[i][1] for i in range(n))
    lines = []
    for i in range(n):
        a, b = pts[i], pts[(i + 1) % n]
        t = U.unit(b - a)
        nrm = np.array([-t[1], t[0]]) * (1.0 if area > 0 else -1.0)
        lines.append((a + nrm * d, t))
    out = []
    for i in range(n):
        (p1, t1), (p2, t2) = lines[i - 1], lines[i]
        A = np.column_stack([t1, -t2])
        s = np.linalg.solve(A, p2 - p1)
        out.append(p1 + s[0] * t1)
    return out


def floor_outline() -> list:
    """Left floor panel outline (x, y) through the floor node axes, front to rear."""
    N = U.node
    names = ["EAL", "E1L", "S1L", "S3L", "T3L", "T2L", "T1L"]
    return [N(n)[:2] for n in names]


def floor_top() -> float:
    return U.node("S1L")[2] + apex_spec.car()["chassis"]["main_tube"]["od"] * U.MM / 2 + P.FLOOR_T


def _floor(sgn: float):
    pts = inset_polygon(floor_outline(), P.FLOOR_EDGE_INSET)
    z1 = floor_top()
    sk = Polygon(*[(p[0], sgn * p[1]) for p in pts], align=None)
    panel = extrude(Pos(0, 0, z1 - P.FLOOR_T) * sk, amount=P.FLOOR_T, dir=(0, 0, 1))
    return panel


# ------------------------------------------------------------------------------------------ pedal box
def _pedal_box():
    z0 = floor_top()
    ys = sorted(P.PEDAL_Y.values())
    y0, y1 = ys[0] - 32.0, ys[-1] + 32.0
    px, pz = P.PEDAL_PIVOT
    base = U.box(-615.0, -452.0, y0, y1, z0, z0 + 6.0)
    bulk = U.box(-476.0, -468.0, y0, y1, z0, z0 + 150.0)
    gus = [U.stadium_plate((-474.0, y, z0 + 120.0), 10.0, (-560.0, y, z0 + 4.0), 6.0, YV, 5.0) for y in (y0 + 2.5, y1 - 2.5)]
    lugs = []
    for y in ys:
        for dy in (-17.0, 17.0):
            lugs.append(U.stadium_plate((px, y + dy, pz), 13.0, (px, y + dy, z0 + 3.0), 15.0, YV, 5.0))
    shaft = U.rod((px, y0 + 6.0, pz), (px, y1 - 6.0, pz), 6.0)
    heel = U.box(-612.0, -540.0, y0 + 20.0, y1 - 20.0, z0 + 6.0, z0 + 9.0)
    return U.largest(base.fuse(bulk, shaft, heel, *gus, *lugs) & U.box(-700, -300, 0, 900, z0, 900))


def _pedal(name: str):
    y = P.PEDAL_Y[name]
    px, pz = P.PEDAL_PIVOT
    ax, az = P.PEDAL_PAD
    w = 22.0 if name == "throttle" else 34.0
    boss = U.rod((px, y - 14.4, pz), (px, y + 14.4, pz), 14.0) - U.rod((px, y - 20, pz), (px, y + 20, pz), 6.05)
    arm = U.stadium_plate((px, y, pz), 12.0, (ax, y, az - 10.0), 8.0, YV, 8.0) - U.rod((px, y - 20, pz), (px, y + 20, pz), 13.0)
    d = U.unit(np.array([ax - px, 0.0, az - pz]))
    n = np.array([-d[2], 0.0, d[0]])                      # pad normal, facing the driver (rearward / up)
    if n[0] > 0:
        n = -n
    c = np.array([ax, y, az]) + n * 5.0
    R = U.basis_from_z(n, YV)
    pad = U.loc_from_matrix(R, c) * rounded_box(-w, w, -(34.0 if name != "throttle" else 60.0), (34.0 if name != "throttle" else 60.0), -4.0, 4.0, 3.0)
    return U.largest(boss + arm + pad)


def _master_cylinder(y: float, z: float):
    x0 = -468.0
    body = U.rod((x0, y, z), (x0 + P.MASTER_CYL_LEN, y, z), P.MASTER_CYL_R) + U.box(x0, x0 + 8.0, y - 24.0, y + 24.0, z - 24.0, z + 24.0) \
        + U.rod((x0 + 60.0, y, z + 10.0), (x0 + 60.0, y, z + 62.0), 15.0) + U.rod((x0 + 60.0, y, z + 62.0), (x0 + 60.0, y, z + 70.0), 17.0)
    return U.largest(body)


# ------------------------------------------------------------------------------------------ assembly
def _static() -> list:
    from car.cad import engine as E
    eng = {n: sh for n, sh, _ in E.instances()}
    out = []
    add = lambda n, sh, m, sysm="powertrain", mass=None: out.append((n, sh, m, sysm, mass))
    # ---- radiator, fan, hoses
    rad, (pt, pb) = _radiator()
    add("radiator", rad, "radiator", "powertrain", 5.5)
    shroud, fan = _fan_pack()
    add("fan_shroud", shroud, "plastic")
    add("fan", fan, "plastic")
    x0, x1 = P.RAD_CORE_X
    z0, z1 = P.RAD_CORE_Z
    for sd, sgn in (("L", 1.0), ("R", -1.0)):
        add(f"radiator_stay_top_{sd}", stay((x0 + 10.0, sgn * 255.0, z1 + 18.0), U.node(f"N2{sd}"), rad, 7.0, [f"N2{sd}-U1{sd}", "N2L-N2R"]), "frame")
        add(f"radiator_stay_bottom_{sd}", stay((x0 + 10.0, sgn * 215.0, z0 - 22.0), U.node(f"N1{sd}") - YV * sgn * 40.0, rad, 7.0, ["N1L-N1R"]), "frame")
    block, head = eng["engine/block"], eng["engine/head"]
    up = [np.array([-165.0, 60.0, 545.0]), np.array([-165.0, 168.0, 545.0]), np.array([-60.0, 172.0, 545.0]), np.array([20.0, 175.0, 546.0]),
          np.array([300.0, 175.0, 522.0]), np.array([430.0, P.RAD_PORT_Y, pt[2]]), pt]
    hose = _hose(up).cut(block, rad)
    hose = max(hose.solids(), key=lambda s: s.volume)
    add("coolant_hose_upper", U.largest((hose + _clamp_ring(pt, XV) + _clamp_ring(up[1] + YV * -45.0, YV)).cut(rad)), "rubber")
    lo = [np.array([-165.0, -60.0, 350.0]), np.array([-165.0, -168.0, 350.0]), np.array([-40.0, -178.0, 335.0]), np.array([144.0, -180.0, 283.0]),
          np.array([279.0, -175.0, 222.0]), np.array([430.0, -P.RAD_PORT_Y, pb[2]]), pb]
    hose = _hose(lo).cut(block, eng["engine/oil_pan"], rad)
    hose = max(hose.solids(), key=lambda s: s.volume)
    add("coolant_hose_lower", U.largest((hose + _clamp_ring(pb, XV) + _clamp_ring(lo[1] + YV * 45.0, -YV)).cut(rad)), "rubber")
    # ---- exhaust
    o = header_outlet(eng)
    path = exhaust_path(o)
    pipe = U.pipe(path, P.EXH_R, P.EXH_R - P.EXH_WALL, bend=90.0)
    flange = U.rod(o, o - XV * 10.0, 40.0) - U.rod(o + XV, o - XV * 11.0, P.EXH_R - P.EXH_WALL)
    cx0, cx1 = P.CAT_X
    cy, cz = P.EXH_TUNNEL_Y + 7.0, P.EXH_TUNNEL_Z + 1.0
    cat = U.loc_z((cx0, cy, cz), (cx1, cy, cz)) * revolve(U.ra_poly([(P.EXH_R - 1.0, 0), (P.CAT_R, 40.0), (P.CAT_R, abs(cx1 - cx0) - 40.0),
                                                                    (P.EXH_R - 1.0, abs(cx1 - cx0)), (P.EXH_R - P.EXH_WALL, abs(cx1 - cx0)), (P.EXH_R - P.EXH_WALL, 0)]), Axis.Z)
    muff = _muffler()
    front = U.largest((pipe + flange + cat).cut(muff))
    add("exhaust_front_pipe", front, "stainless", "powertrain")
    add("muffler", muff, "stainless", "powertrain", 7.0)
    mx, mz = P.MUFFLER_C
    for sd, sgn in (("L", 1.0), ("R", -1.0)):
        y = sgn * P.TAILPIPE_Y
        tp = U.pipe([(mx, y, P.TAILPIPE_Z), (P.TAILPIPE_END_X + 70.0, y, P.TAILPIPE_Z)], P.EXH_R, P.EXH_R - P.EXH_WALL) \
            + U.pipe([(P.TAILPIPE_END_X + 80.0, y, P.TAILPIPE_Z), (P.TAILPIPE_END_X, y, P.TAILPIPE_Z)], P.TAILPIPE_R + 4.0, P.TAILPIPE_R)
        tip = revolve(U.ra_poly([(P.EXH_R - P.EXH_WALL, 0), (P.EXH_R, 0), (P.TAILPIPE_R + 4.0, 14.0), (P.TAILPIPE_R, 14.0)]), Axis.Z)
        tp = tp + U.loc_z((P.TAILPIPE_END_X + 94.0, y, P.TAILPIPE_Z), (P.TAILPIPE_END_X, y, P.TAILPIPE_Z)) * tip
        add(f"tailpipe_{sd}", U.largest(tp.cut(muff)), "chrome", "powertrain")
        add(f"muffler_hanger_{sd}", stay((mx + 20.0, sgn * 230.0, mz + 40.0), (-2850.0, sgn * 230.0, 460.0), muff, 6.0, ["RE2L-RE2R"]), "frame")
    q_h = np.array([-1620.0, P.EXH_TUNNEL_Y, 140.0])
    add("exhaust_hanger_mid", stay((-1622.0, P.EXH_TUNNEL_Y, P.EXH_TUNNEL_Z), q_h, front, 6.0, ["T2bL-T2bR"]), "frame")
    # ---- fuel tank
    tx0, tx1 = P.TANK_X
    tz0, tz1 = P.TANK_Z
    w = P.TANK_HALF_W
    tank = rounded_box(tx0, tx1, -w, w, tz0, tz1, 28.0)
    tank = tank + Pos((tx0 + tx1) / 2, 240.0, tz1 - 2.0) * Cylinder(27.0, 50.0, align=U.BOTTOM) + Pos((tx0 + tx1) / 2, 240.0, tz1 + 48.0) * Cylinder(34.0, 14.0, align=U.BOTTOM) \
        + Pos((tx0 + tx1) / 2, -150.0, tz1 - 2.0) * Cylinder(60.0, 10.0, align=U.BOTTOM)
    for y in (-200.0, 0.0, 200.0):
        tank = tank - U.box(tx0 - 5, tx1 + 5, y - 9.0, y + 9.0, tz1 - 4.0, tz1 + 5.0) - U.box(tx0 - 5, tx0 + 4.0, y - 9.0, y + 9.0, tz0 + 30, tz1 - 30)
    tank = U.largest(tank)
    add("fuel_tank", tank, "tank", "powertrain", P.TANK_SHELL_MASS)
    for sd, sgn in (("L", 1.0), ("R", -1.0)):
        add(f"fuel_tank_stay_front_{sd}", stay((tx1 - 30.0, sgn * 120.0, tz0 + 30.0), (-1950.0, sgn * 120.0, 500.0), tank, 14.0, ["TU3L-TU3R"], plate=(YV, 6.0)), "frame")
        add(f"fuel_tank_stay_rear_{sd}", stay((tx0 + 30.0, sgn * 200.0, tz0 + 30.0), (-2320.0, sgn * 200.0, 440.0), tank, 14.0, ["RU1L-RU1R"], plate=(YV, 6.0)), "frame")
    # ---- floor panels, battery, pedal box
    for sd, sgn in (("L", 1.0), ("R", -1.0)):
        add(f"floor_panel_{sd}", _floor(sgn), "sheet_al", "interior")
    zf = floor_top()
    bx0, bx1 = P.BATTERY_X
    by0, by1 = P.BATTERY_Y
    bat = rounded_box(bx0, bx1, by0, by1, zf, zf + P.BATTERY_H, 6.0)
    for y in (by0 + 40.0, by1 - 40.0):
        bat = bat + Pos((bx0 + bx1) / 2 + 50.0, y, zf + P.BATTERY_H) * Cylinder(9.0, 16.0, align=U.BOTTOM)
    bat = bat - U.box(bx0 - 1, bx1 + 1, by0 - 1, by1 + 1, zf + P.BATTERY_H - 30.0, zf + P.BATTERY_H - 26.0).cut(U.box(bx0 + 3, bx1 - 3, by0 + 3, by1 - 3, 0, 900))
    add("battery", U.largest(bat), "battery", "electrics", P.BATTERY_MASS)
    cl = U.box(bx0 - 14.0, bx1 + 14.0, (by0 + by1) / 2 - 12.0, (by0 + by1) / 2 + 12.0, zf + P.BATTERY_H, zf + P.BATTERY_H + 5.0)
    for x in (bx0 - 8.0, bx1 + 8.0):
        cl = cl + U.rod((x, (by0 + by1) / 2, zf), (x, (by0 + by1) / 2, zf + P.BATTERY_H + 12.0), 4.0)
    add("battery_clamp", U.largest(cl), "zinc_steel", "electrics")
    add("pedal_box", _pedal_box(), "sheet_al", "interior")
    for name in P.PEDAL_Y:
        add(f"pedal_{name}", _pedal(name), "machined_al", "interior")
    for name, y, z in (("brake_front", P.PEDAL_Y["brake"] - 26.0, zf + 100.0), ("brake_rear", P.PEDAL_Y["brake"] + 26.0, zf + 100.0),
                       ("clutch", P.PEDAL_Y["clutch"], zf + 100.0)):
        add(f"master_cylinder_{name}", _master_cylinder(y, z), "machined_al", "interior")
    return out


@lru_cache(maxsize=None)
def static_parts() -> tuple:
    from car.cad import engine as E
    return tuple(U.cached_parts("ancillaries", _key() + U.source_hash(E), _static))


def build() -> list:
    return [Part(f"anc/{n}", sh, m, sysm, mass) for n, sh, m, sysm, mass in static_parts()]


if __name__ == "__main__":
    ps = build()
    print(len(ps), [p.name for p in ps if not p.shape.is_valid])
    for p in ps:
        bb = p.shape.bounding_box()
        print(p.name, np.round([*bb.min]), np.round([*bb.max]), round(p.shape.volume / 1e6, 2), len(p.shape.faces()))
