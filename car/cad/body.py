"""Spline-surfaced composite body of the Apex GT.

Public API (importable without building the rest of the car; results are cached as BREP in out/car/cache):

    body_solid(scale=1.0, arches=True)      closed outer-skin solid (mm x scale); wheel wells cut if arches
    body_shell(scale=1.0, thickness=None)   hollow skin, underside open, wheel arches cut; thickness in mm of
                                            the SCALED part (default: spec body.panel_thickness x scale)
    panels(scale=1.0)                       {name: solid}: the shell split into panels, glass and lamps
    panel(name, scale=1.0)                  one of them

Coordinates: car frame (ADR 0001: x forward, y left, z up, origin on the ground under the front axle), mm,
multiplied by `scale` about the origin (so the 1:10 shell sits on the same origin).

The skin is ONE smooth B-spline surface lofted through the closed C2 sections of car/cad/body_lines.py
(no ruled or faceted surfaces); overall length / width / height equal the spec exactly by construction.
"""
from __future__ import annotations

import numpy as np
from build123d import Box, Cylinder, Compound, Plane, Polygon, Pos, Rot, Solid, Spline, Wire, extrude
from OCP.BRepOffsetAPI import BRepOffsetAPI_ThruSections

from apex import spec as apex_spec
from car.cad import body_lines as bl
from car.cad import params as P
from car.cad import util as U

_ME = __import__("sys").modules[__name__]


SKIN_REV = "1"       # bump when the loft / shell construction below changes (the skin cache key ignores this file)
_SKIN_PARAMS = ("ARCH_CLEARANCE", "ARCH_INNER_Y", "BODY_LOFT_STATIONS", "UNDERSIDE_INSET", "UNDERSIDE_TOP_Z", "UNDERSIDE_X",
                "INNER_SKIN_END")


def _key() -> str:
    """Cache key of the bare skin (outer / inner loft, solid, shell): spec, section lines and the params they
    read. It deliberately leaves out this file, so editing the panel code does not re-loft the 1:10 shell."""
    return U.source_hash(bl, extra=SKIN_REV + str([getattr(P, k) for k in _SKIN_PARAMS]))


def _pkey() -> str:
    """Cache key of the panel set: this file, the section lines and every param this file reads."""
    import re
    from pathlib import Path
    used = sorted(set(re.findall(r"\bP\.([A-Z][A-Z0-9_]+)", Path(__file__).read_text())))
    return U.source_hash(_ME, bl, extra=str([(k, getattr(P, k)) for k in used]))


def _loft(stations, inset: float = 0.0) -> Solid:
    b = BRepOffsetAPI_ThruSections(True, False, 1e-3)
    for s in stations:
        x = bl.x_of_s(s)
        sec = bl.section(x, inset=inset) * U.MM
        b.AddWire(Wire([Spline(*[(x * U.MM, q[0], q[1]) for q in sec], periodic=True)]).wrapped)
    b.CheckCompatibility(False)
    b.Build()
    return Solid(b.Shape())


def _outer() -> Solid:
    return U.cached("body_outer", _key(), lambda: _loft(bl.station_list(P.BODY_LOFT_STATIONS)))


def arch_radius(axle: str) -> float:
    """Wheel-arch radius (mm)."""
    c = apex_spec.car()
    return (apex_spec.tyre_radius("car", axle) + c["suspension"][axle]["travel_bump"]) * U.MM + P.ARCH_CLEARANCE


def _arch_cutters():
    out = []
    for axle in ("front", "rear"):
        wc = apex_spec.hardpoints("car", axle)["wheel_centre"] * U.MM
        r = arch_radius(axle)
        for sgn in (1.0, -1.0):
            y0 = sgn * P.ARCH_INNER_Y
            out.append(Pos(wc[0], y0 + sgn * 250.0, wc[2]) * Rot(90, 0, 0) * Cylinder(r, 500.0))
            # below the wheel centre the opening runs straight down (no return under the tyre)
            out.append(U.box(wc[0] - r, wc[0] + r, min(y0, y0 + sgn * 500.0), max(y0, y0 + sgn * 500.0), -50.0, wc[2]))
    return out


def _underside_cutter():
    x0, x1 = P.UNDERSIDE_X
    xs = np.linspace(x0, x1, 60)
    w = [bl.half_section(x / U.MM, 97)[:, 0].max() * U.MM - P.UNDERSIDE_INSET for x in xs]
    pts = [(x, y) for x, y in zip(xs, w)] + [(x, -y) for x, y in zip(xs[::-1], w[::-1])]
    return Solid.extrude(Pos(0, 0, -100.0) * Polygon(*pts, align=None).face(), (0, 0, P.UNDERSIDE_TOP_Z + 100.0))


def body_solid(scale: float = 1.0, arches: bool = True):
    """Closed solid bounded by the outer skin (optionally with the four wheel wells cut out)."""
    def build():
        s = _outer()
        if arches:
            s = s.cut(*_arch_cutters())
        return U.healed(U.scaled(s, scale))
    return U.cached(f"body_solid_{scale:g}_{int(arches)}", _key(), build)


def _inner_skin(thickness: float) -> Solid:
    st = bl.station_list(P.BODY_LOFT_STATIONS)
    lo, hi = bl.NOSE_CLOSE * P.INNER_SKIN_END, 1.0 - bl.TAIL_CLOSE * P.INNER_SKIN_END
    return _loft([s for s in st if lo <= s <= hi], inset=thickness / U.MM)


def _shell_full(thickness: float):
    """Shell of the given wall (mm, full scale) with the underside opened and the arches cut."""
    s = _outer().cut(_inner_skin(thickness))
    s = s.cut(_underside_cutter(), *_arch_cutters())
    out = U.healed(s)
    if not out.solids():           # ShapeFix can return an empty compound for this skin: keep the boolean result
        out = s
    return max(out.solids(), key=lambda q: q.volume)


def body_shell(scale: float = 1.0, thickness: float | None = None):
    """Hollow body skin. `thickness` is the wall in mm of the scaled part (default spec panel thickness x scale)."""
    t_full = apex_spec.car()["body"]["panel_thickness"] * U.MM if thickness is None else thickness / scale
    return U.cached(f"body_shell_{scale:g}_{t_full:g}", _key(), lambda: U.scaled(_shell_full(t_full), scale))


if __name__ == "__main__":
    import sys
    import time
    from build123d import export_brep
    t = time.time()
    s = body_solid()
    bb = s.bounding_box(optimal=True)
    print("solid", round(time.time() - t, 1), "s valid", s.is_valid, "bbox", bb.min, bb.max)
    sh = body_shell()
    print("shell", round(time.time() - t, 1), "s valid", sh.is_valid, "volume l", sh.volume / 1e6, len(sh.solids()))
    if len(sys.argv) > 1:
        export_brep(sh, sys.argv[1])


# =============================================================================================== panels
# The car's own skin. Every panel is lofted DIRECTLY as a thin solid from sub-arcs of the same section curves
# as the outer skin (body_lines), between two section parameters t (the control index of the section B-spline:
# 2 = floor edge, 6 = shoulder, 7 = glass base, 9.3 = cant rail, 11 = top centre), so shut lines along the car
# are iso-parameter lines of the surface with a real gap, and there is no boolean on the 27 MB one-piece skin.
# Shut lines across the car are section planes. Only local features (wheel arches, door and glass outlines,
# lamp lenses, intake slots) are cut from the small panel lofts.
from build123d import Face, ThreePointArc, Line, Polyline, Sphere
from car.cad.util import Part

XV, YV, ZV = np.eye(3)
BIG = 1500.0
N_DENSE = 441                               # samples of the half section used to place panel edges
T_MAX = float(len(bl.half_control(0.5)) - 1)


def half_width(x: float) -> float:
    return float(bl.half_section(x / U.MM, 97)[:, 0].max() * U.MM)


def _inner():
    t = apex_spec.car()["body"]["panel_thickness"] * U.MM
    return U.cached("body_inner", _key(), lambda: _inner_skin(t))


from functools import lru_cache


@lru_cache(maxsize=4096)
def _dense(x: float, inset: float):
    """Closed dense section at x (mm) and the same curve inset by `inset` mm, both (2 N_DENSE - 2, 2) in mm."""
    h = bl.half_section(x / U.MM, N_DENSE)
    full = np.vstack([h, h[-2:0:-1] * np.array([-1.0, 1.0])])
    return full * U.MM, bl._inset(full, inset / U.MM) * U.MM


def _at(closed: np.ndarray, f) -> np.ndarray:
    f = np.atleast_1d(np.asarray(f, float))
    n = len(closed)
    i = np.floor(f).astype(int)
    u = (f - i)[:, None]
    return closed[i % n] * (1 - u) + closed[(i + 1) % n] * u


def top_edge_t(x: float) -> float:
    """Section parameter of the seam between the side of the body and the top panels at station x (mm)."""
    xs, ts = zip(*sorted(P.TOP_EDGE_T))
    return float(np.interp(x, xs, ts))


def skin_point(x: float, t: float, inset: float = 0.0):
    """(point, unit normal pointing into the car) on the skin inset by `inset` mm at station x, parameter t."""
    k = (N_DENSE - 1) / T_MAX

    def pt(xx, tt):
        q = _at(_dense(round(float(xx), 3), max(inset, 1.0))[1 if inset else 0], tt * k)[0]
        return np.array([xx, q[0], q[1]])
    p = pt(x, t)
    tx = pt(x + 4.0, t) - pt(x - 4.0, t)
    tt = pt(x, t + 0.02) - pt(x, t - 0.02)
    n = U.unit(np.cross(tx, tt))                      # x forward, t anticlockwise from the front: inward normal
    return p, n


def param_of(x: float, y: float, z: float) -> float:
    """Section parameter t (0 .. 2 T_MAX) of the skin point nearest to (y, z) at station x."""
    full = _dense(round(float(x), 3), 1.0)[0]
    i = int(np.argmin(np.hypot(full[:, 0] - y, full[:, 1] - z)))
    return i * T_MAX / (N_DENSE - 1)


def top_param_at_y(x: float, y: float) -> float:
    """Section parameter t of the point on the upper surface (above the widest line) at station x with the given |y|."""
    h = _dense(round(float(x), 3), 1.0)[0][:N_DENSE]
    iw = int(np.argmax(h[:, 0]))
    i = iw + int(np.argmin(np.abs(h[iw:, 0] - abs(y))))
    return i * T_MAX / (N_DENSE - 1)


def _speed(closed: np.ndarray, t: float) -> float:
    """|dP/dt| of a section curve at parameter t (mm per unit t)."""
    k = (N_DENSE - 1) / T_MAX
    return float(np.linalg.norm(_at(closed, (t + 0.05) * k)[0] - _at(closed, (t - 0.05) * k)[0]) / 0.1)


def _breaks(x: float, ta: float, tb: float, trim_a: float, trim_b: float, pivots, inset: float) -> list:
    outer = _dense(round(float(x), 3), inset)[0]
    return [ta + trim_a / _speed(outer, ta), *pivots, tb - trim_b / _speed(outer, tb)]


def _arc(x: float, breaks, counts, inset: float):
    """Outer and inner arc points (n, 3) at station x: uniform in the section parameter t inside each segment
    of `breaks`, with the same point count per segment at every station. Segments between two pivots therefore
    use identical parameters at every station (their loft is the iso-parametric skin itself); only the end
    segments stretch to follow a moving panel edge."""
    outer, inner = _dense(round(float(x), 3), inset)
    k = (N_DENSE - 1) / T_MAX
    ts = np.concatenate([np.linspace(breaks[i], breaks[i + 1], counts[i] + 1)[(1 if i else 0):] for i in range(len(counts))])
    o, i = _at(outer, ts * k), _at(inner, ts * k)
    X = np.full((len(ts), 1), float(x))
    return np.hstack([X, o]), np.hstack([X, i])


def strip(x0: float, x1: float, ta, tb, trim_a: float = 0.0, trim_b: float = 0.0, inset: float | None = None, pivots=()) -> Solid:
    """Thin solid of the skin between stations x0, x1 (mm) and section parameters ta(x) < tb(x) (numbers or
    functions of x), shortened at the edges by trim_a / trim_b mm of arc (negative lengthens): a smooth loft
    of [outer arc, edge, inner arc, edge] profiles. `pivots`: fixed parameters between ta and tb (see _arc)."""
    inset = apex_spec.car()["body"]["panel_thickness"] * U.MM if inset is None else inset
    fa = ta if callable(ta) else (lambda x: ta)
    fb = tb if callable(tb) else (lambda x: tb)
    x0, x1 = max(x0, x1), min(x0, x1)             # always loft front to rear: consistent solid orientation
    xs = np.linspace(x0, x1, max(4, int(np.ceil(abs(x1 - x0) / P.PANEL_STATION_PITCH)) + 1))
    brk = [_breaks(x, fa(x), fb(x), trim_a, trim_b, pivots, inset) for x in xs]
    if any(np.any(np.diff(b) <= 0.02) for b in brk):
        raise ValueError(f"strip {x0:.0f}..{x1:.0f}: pivots {pivots} not inside the panel at every station")
    counts = [max(3, int(np.ceil(max(b[i + 1] - b[i] for b in brk) / P.PANEL_T_STEP))) for i in range(len(brk[0]) - 1)]
    b = BRepOffsetAPI_ThruSections(True, False, 1e-3)
    T = lambda q: tuple(map(float, q))
    for x, bk in zip(xs, brk):
        o, i = _arc(x, bk, counts, inset)
        w = Wire([Spline(*map(T, o)), Line(T(o[-1]), T(i[-1])), Spline(*map(T, i[::-1])), Line(T(i[0]), T(o[0]))])
        b.AddWire(w.wrapped)
    b.CheckCompatibility(False)
    b.Build()
    return Solid(b.Shape())


def _part_loft(x_from: float, x_to: float, inset: float, extra: float = 0.0) -> Solid:
    """Closed-section loft of the (inset) skin from station x_from to the nose or tail tip side x_to (mm)."""
    L = apex_spec.car()["dimensions"]["overall_length"]
    s0, s1 = sorted((bl.s_of_x(x_from / U.MM), bl.s_of_x(x_to / U.MM)))
    st = [s for s in bl.station_list(P.BODY_LOFT_STATIONS) if s0 + 0.008 < s < s1 - 0.008]
    b = BRepOffsetAPI_ThruSections(True, False, 1e-3)
    for sv in [s0] + st + [s1]:
        x = bl.x_of_s(sv)
        sec = bl.section(x, inset=inset / U.MM) * U.MM
        b.AddWire(Wire([Spline(*[(x * U.MM, q[0], q[1]) for q in sec], periodic=True)]).wrapped)
    b.CheckCompatibility(False)
    b.Build()
    return Solid(b.Shape())


def _clip(which: str) -> tuple:
    """(skin, fascia) of the nose or tail clip. The skin is one strip right round the section (moulding split
    of CLIP_SPLIT mm on the bottom centre line) with the floor opening cut; the fascia is the solid last
    CLIP_TIP_SOLID of the run-out, where the surface is too steep to offset, butted against the skin's end.
    Both are lofted directly: booleans between the closed lofts are not robust on the run-out."""
    d = apex_spec.car()["dimensions"]
    if which == "nose":
        x_cut, x_tip = P.NOSE_SPLIT_X + P.GAP_FIXED / 2, d["front_overhang"] * U.MM
        x_in = bl.x_of_s(bl.NOSE_CLOSE * P.CLIP_TIP_SOLID) * U.MM
    else:
        x_cut, x_tip = P.TAIL_SPLIT_X - P.GAP_FIXED / 2, (d["front_overhang"] - d["overall_length"]) * U.MM
        x_in = bl.x_of_s(1.0 - bl.TAIL_CLOSE * P.CLIP_TIP_SOLID) * U.MM
    bond = P.GLASS_BOND_GAP if which == "tail" else -P.GLASS_BOND_GAP      # adhesive line between skin and fascia
    ring = strip(x_cut, x_in + bond, 0.0, 2 * T_MAX, P.CLIP_SPLIT / 2, P.CLIP_SPLIT / 2)
    return U.largest(ring.cut(_underside_cutter())), _part_loft(x_in, x_tip, 0.0)


def _wire(pts, fillet: float = 0.0) -> Wire:
    """Closed planar wire through pts; corners rounded by true arcs of radius `fillet` (mm), reduced where an
    adjacent edge is too short to carry it."""
    p = np.array([tuple(map(float, q)) for q in pts])
    n = len(p)
    if not fillet:
        return Wire(Polyline(*map(tuple, p), close=True).edges())
    ins, outs, mids = [], [], []
    for i in range(n):
        a, v, b = p[i - 1], p[i], p[(i + 1) % n]
        ua, ub = U.unit(a - v), U.unit(b - v)
        half = np.arccos(np.clip(ua @ ub, -1.0, 1.0)) / 2       # half the interior angle
        if half > np.pi / 2 - 1e-3:                             # straight through: no arc
            ins.append(v); outs.append(v); mids.append(None)
            continue
        dd = min(fillet / np.tan(half), 0.45 * np.linalg.norm(a - v), 0.45 * np.linalg.norm(b - v))
        r = dd * np.tan(half)
        c = v + U.unit(ua + ub) * (r / np.sin(half))
        ins.append(v + ua * dd); outs.append(v + ub * dd); mids.append(c - U.unit(ua + ub) * r)
    edges = []
    for i in range(n):
        if mids[i] is not None:
            edges.append(ThreePointArc(tuple(ins[i]), tuple(mids[i]), tuple(outs[i])))
        j = (i + 1) % n
        if np.linalg.norm(ins[j] - outs[i]) > 1e-6:
            edges.append(Line(tuple(outs[i]), tuple(ins[j])))
    return Wire(edges)


def _prism_xz(poly_xz, y0, y1, fillet=0.0):
    """Extrude a closed (x, z) outline along y from y0 to y1."""
    return Solid.extrude(Face(_wire([(p[0], y0, p[1]) for p in poly_xz], fillet)), (0, y1 - y0, 0))


def _prism_xy(poly_xy, z0, z1, fillet=0.0):
    return Solid.extrude(Face(_wire([(p[0], p[1], z0) for p in poly_xy], fillet)), (0, 0, z1 - z0))


def _prism_yz(poly_yz, x0, x1, fillet=0.0):
    return Solid.extrude(Face(_wire([(x0, p[0], p[1]) for p in poly_yz], fillet)), (x1 - x0, 0, 0))


def _ring(prism_fn, loop, gap, a, b, fillet):
    """Gap of width `gap` along a closed outline: outer prism minus inner prism (outline offset both ways)."""
    from car.cad.ancillaries import inset_polygon
    p = np.asarray(loop, float)
    return prism_fn(inset_polygon(p, -gap / 2), a, b, fillet + gap / 2) - prism_fn(inset_polygon(p, gap / 2), a - 1, b + 1, max(fillet - gap / 2, 1.0))


def belt_z(x: float) -> float:
    (x0, z0), (x1, z1) = P.BELT
    return z0 + (z1 - z0) * (x - x0) / (x1 - x0)


def door_loop() -> list:
    """Closed side-view outline (x, z) of a door with its frameless glass."""
    pts = [(P.DOOR_X[0], P.SILL_Z), (P.DOOR_X[0], belt_z(P.DOOR_X[0]))]
    for x, z in P.SIDE_GLASS:
        pts.append((x, z if z else belt_z(x)))
    pts.append((P.DOOR_X[1], P.SILL_Z))
    return pts


def seam_xy(offset: float = 0.0, step: float = 15.0) -> list:
    """Plan-view polyline [(x, y)] of the left side / top seam, front to rear, moved `offset` mm outboard
    (negative = inboard), running a little past both clip joints."""
    xs = np.arange(P.NOSE_SPLIT_X + 30.0, P.TAIL_SPLIT_X - 30.0 - 1e-6, -step)
    return [(float(x), float(skin_point(x, top_edge_t(x))[0][1] + offset)) for x in xs]


def _side_pieces() -> dict:
    """Left side of the body between the clips: wing, sill, door, door glass, body side (pillars, cant rail,
    rear quarter)."""
    go, gf, gb = P.GAP_OPENING, P.GAP_FIXED, P.GLASS_BOND_GAP
    # lofted on fixed section parameters (the iso-parametric skin itself), then trimmed to the seam in plan view
    side = strip(P.NOSE_SPLIT_X - gf / 2, P.TAIL_SPLIT_X + gf / 2, P.T_FLOOR, P.T_SIDE_MAX)
    seam = seam_xy(-go / 2)
    side = U.largest(side.cut(_prism_xy([(seam[0][0] + 50.0, 0.0), (seam[0][0] + 50.0, seam[0][1])] + seam +
                                        [(seam[-1][0] - 50.0, seam[-1][1]), (seam[-1][0] - 50.0, 0.0)], P.SEAM_Z, 1500.0)))
    arch = [c for c in _arch_cutters() if c.center().Y > 0]
    side = side.cut(*arch, _prism_xz(P.SIDE_INTAKE, 300.0, BIG, fillet=22.0))
    side = U.largest(side)
    xs, xa = P.SCUTTLE_X, P.DOOR_X[1]
    tools = [
        U.box(xs - go / 2, xs + go / 2, 300.0, BIG, belt_z(xs) - go, 1500.0),                 # wing top / A-pillar base
        U.box(P.SILL_JOINT_X[1], P.SILL_JOINT_X[0], 300.0, BIG, P.SILL_Z - gf / 2, P.SILL_Z + gf / 2),   # sill joint
        U.box(xs - go / 2, xs + go / 2, 300.0, BIG, P.SILL_Z - gf / 2, belt_z(xs)),           # wing rear edge below the door line
        _ring(_prism_xz, door_loop(), go, 300.0, BIG, 18.0),
    ]
    cut = side.cut(*tools)
    out = {}
    for sdl in cut.solids():
        if sdl.volume < P.PANEL_SLIVER_MM3:
            continue
        bb = sdl.bounding_box()
        if bb.min.X > xs - go:
            name = "wing"
        elif bb.max.Z < P.SILL_Z + gf:
            name = "sill"
        elif bb.min.X > xa - go - 40.0 and bb.max.X < xs + go and bb.min.Z > P.SILL_Z - gf:
            name = "door_glass"
        else:
            name = "bodyside"
        if name in out:
            raise RuntimeError(f"two side pieces classified as {name}: {out[name].volume:.0f} and {sdl.volume:.0f} mm^3")
        out[name] = sdl
    missing = [n for n in ("wing", "sill", "door_glass", "bodyside") if n not in out]
    if missing:
        raise RuntimeError(f"side split did not produce {missing}; got {sorted(out)}")
    # frameless door glass above the belt, bonded into its channel in the door
    dg = out.pop("door_glass")
    (x0, _), (x1, _) = P.BELT
    slit = _prism_xz([(x0 + 300.0, belt_z(x0 + 300.0) - gb / 2), (x1 - 300.0, belt_z(x1 - 300.0) - gb / 2),
                      (x1 - 300.0, belt_z(x1 - 300.0) + gb / 2), (x0 + 300.0, belt_z(x0 + 300.0) + gb / 2)], 300.0, BIG)
    two = sorted(dg.cut(slit).solids(), key=lambda q: -q.volume)[:2]
    two.sort(key=lambda q: q.center().Z)
    out["door"], out["side_glass"] = two
    return out


def _top_panels() -> dict:
    go, gf, gb = P.GAP_OPENING, P.GAP_FIXED, P.GLASS_BOND_GAP
    seams = [(P.NOSE_SPLIT_X, gf), (P.SCUTTLE_X, go), (P.ROOF_X[0], gb), (P.ROOF_X[1], gb), (P.BACKLIGHT_X, go), (P.TAIL_SPLIT_X, gf)]
    names = [("bonnet", go), ("windscreen", gb), ("roof", gb), ("backlight", gb), ("boot_lid", go)]
    out = {}
    for k, (name, side_gap) in enumerate(names):
        (xf, gfr), (xr, grr) = seams[k], seams[k + 1]
        x0, x1 = xf - gfr / 2, xr + grr / 2
        # the side strip stops go / 2 inboard of the seam line; this panel stops its own joint gap short of that
        seam = [q for q in seam_xy(-go / 2 - side_gap) if x1 - 60.0 <= q[0] <= x0 + 60.0]
        keep = _prism_xy(seam + [(x, -y) for x, y in seam[::-1]], P.SEAM_Z, 1500.0)
        out[name] = U.largest(strip(x0, x1, P.T_TOP_MIN, 2 * T_MAX - P.T_TOP_MIN) & keep)
    return out


def _nose_pieces() -> dict:
    nose, fascia = _clip("nose")
    z0, z1 = P.GRILLE_Z
    n = P.GRILLE_SLOTS
    h = (z1 - z0 - (n - 1) * P.GRILLE_BAR) / n
    w = P.GRILLE_HALF_W
    slots = [_prism_yz([(-w, z0 + k * (h + P.GRILLE_BAR)), (w, z0 + k * (h + P.GRILLE_BAR)), (w, z0 + k * (h + P.GRILLE_BAR) + h),
                        (-w, z0 + k * (h + P.GRILLE_BAR) + h)], 640.0, 900.0, fillet=h / 2 - 0.5) for k in range(n)]
    nose = U.largest(nose.cut(*slots))
    out = {"nose_fascia": U.largest(fascia.cut(*slots))}
    for sd, sgn in (("L", 1.0), ("R", -1.0)):
        cx, cy = P.HEADLAMP_C
        a, b = P.HEADLAMP_AB
        ang = np.linspace(0, 2 * np.pi, 40, endpoint=False)
        lens = Solid.extrude(Face(Wire([Spline(*[(cx + a * np.cos(t), sgn * (cy + b * np.sin(t)), 380.0) for t in ang], periodic=True)])),
                             (0, 0, 500.0))
        out[f"headlamp_lens_{sd}"] = U.largest(nose & lens)
        nose = U.largest(nose.cut(lens))
    out["nose"] = nose
    return out


def _tail_pieces() -> dict:
    """Tail clip: tail panel over the top and rear bumper under it (split on an iso-parameter line each side),
    the solid fascia with the lamp lenses."""
    gf = P.GAP_FIXED
    d = apex_spec.car()["dimensions"]
    x_cut, x_tip = P.TAIL_SPLIT_X - gf / 2, (d["front_overhang"] - d["overall_length"]) * U.MM
    x_in = bl.x_of_s(1.0 - bl.TAIL_CLOSE * P.CLIP_TIP_SOLID) * U.MM
    ts = P.TAIL_SPLIT_T
    x_skin = x_in + P.GLASS_BOND_GAP               # the skins stop one adhesive line short of the solid fascia
    out = {"tail_panel": strip(x_cut, x_skin, ts, 2 * T_MAX - ts, gf / 2, gf / 2)}
    bumper = strip(x_cut, x_skin, 2 * T_MAX - ts, 2 * T_MAX + ts, gf / 2, gf / 2)
    hw, zt = P.EXHAUST_CUTOUT_HALF_W, P.EXHAUST_CUTOUT_Z
    notch = _prism_yz([(-hw, 100.0), (hw, 100.0), (hw, zt), (-hw, zt)], P.TAIL_SPLIT_X, -3400.0, fillet=45.0)
    out["rear_bumper"] = U.largest(bumper.cut(_underside_cutter(), notch))
    fascia = _part_loft(x_in, x_tip, 0.0)
    for sd, sgn in (("L", 1.0), ("R", -1.0)):
        (y0, y1), (za, zb) = P.TAIL_LAMP_Y, P.TAIL_LAMP_Z
        tl = _prism_yz([(sgn * y0, za), (sgn * y1, za), (sgn * y1, zb), (sgn * y0, zb)], -2900.0, -3400.0, fillet=20.0)
        out[f"tail_lamp_{sd}"] = U.largest(fascia & tl)
        fascia = U.largest(fascia.cut(tl))
    out["tail_fascia"] = fascia
    return out


def _skin() -> list:
    """[(name, solid, material)] of the skin: panels, glass and lenses."""
    out = []
    add = lambda n, sh, m: out.append((n, sh, m))
    glass = {"windscreen": "glass", "backlight": "glass", "side_glass": "glass"}
    for n, sh in _top_panels().items():
        add(n, sh, glass.get(n, "grp"))
    for n, sh in _side_pieces().items():
        add(f"{n}_L", sh, glass.get(n, "grp"))
        add(f"{n}_R", U.mirror_y(sh), glass.get(n, "grp"))
    for n, sh in {**_nose_pieces(), **_tail_pieces()}.items():
        add(n, sh, "lens" if n.startswith("headlamp") else "lens_red" if n.startswith("tail_lamp") else
            "grp_black" if n == "tail_fascia" else "grp")
    return out


def _ellipsoid(r: float, k) -> Solid:
    from OCP.gp import gp_GTrsf, gp_Mat
    from OCP.BRepBuilderAPI import BRepBuilderAPI_GTransform
    g = gp_GTrsf()
    g.SetVectorialPart(gp_Mat(k[0], 0, 0, 0, k[1], 0, 0, 0, k[2]))
    return Solid(BRepBuilderAPI_GTransform(Sphere(r).solids()[0].wrapped, g, True).Shape()).solids()[0]


def _mirror(sgn: float):
    """Door mirror: elliptical stalk from inside the door skin to an ellipsoidal head with a recessed glass."""
    f = np.array(P.MIRROR_FOOT) * np.array([1.0, sgn, 1.0])
    h = np.array(P.MIRROR_HEAD) * np.array([1.0, sgn, 1.0])
    stalk = U.ellipse_limb(f, h, P.MIRROR_STALK[0], P.MIRROR_STALK[1], up=XV)
    k = P.MIRROR_HEAD_SCALE
    head = Pos(*h) * _ellipsoid(P.MIRROR_HEAD_R, k)
    small = Pos(*h) * _ellipsoid(P.MIRROR_HEAD_R * P.MIRROR_POCKET_INSET, k)
    xr = h[0] - P.MIRROR_HEAD_R * k[0]                      # rearmost point of the head
    pocket = U.box(xr - 1.0, xr + P.MIRROR_POCKET, h[1] - 200.0, h[1] + 200.0, h[2] - 200.0, h[2] + 200.0) & small
    return U.largest((stalk + head) - pocket)


def _under_block(x0: float, x1: float, ta: float, tb: float, inset: float, depth: float, n_dir) -> Solid:
    """Local solid under the skin: bounded above by the skin inset by `inset` mm between section parameters ta, tb
    and stations x0 > x1, and reaching `depth` mm below it along n_dir (projected into the section plane). Lofted
    directly from the section curves like the panels, so there is no boolean on the one-piece skin."""
    d = np.array([0.0, n_dir[1], n_dir[2]])
    d = d / np.linalg.norm(d) * depth
    k = (N_DENSE - 1) / T_MAX
    ts = np.linspace(ta, tb, max(8, int(np.ceil((tb - ta) / P.PANEL_T_STEP))))
    T = lambda q: tuple(map(float, q))
    b = BRepOffsetAPI_ThruSections(True, False, 1e-3)
    for x in np.linspace(x0, x1, max(4, int(np.ceil(abs(x1 - x0) / P.PANEL_STATION_PITCH * 2)) + 1)):
        o = np.hstack([np.full((len(ts), 1), float(x)), _at(_dense(round(float(x), 3), inset)[1], ts * k)])
        w = Wire([Spline(*map(T, o)), Line(T(o[-1]), T(o[-1] + d)), Line(T(o[-1] + d), T(o[0] + d)), Line(T(o[0] + d), T(o[0]))])
        b.AddWire(w.wrapped)
    b.CheckCompatibility(False)
    b.Build()
    return Solid(b.Shape())


def _on_skin(shape, x: float, t: float, half_x: float = 120.0, half_t: float = 1.0) -> Solid:
    """The part of `shape` outside the skin near (x, t): the local solid under the skin is cut away, so the part
    sits on the outer surface with exact contact (bonded pods: mirrors, handles, caps)."""
    return U.largest(shape.cut(_under_block(x + half_x, x - half_x, t - half_t, t + half_t, 0.0, P.SKIN_TRIM_DEPTH, skin_point(x, t)[1])))


def _oriented(p, n, x_hint=XV):
    return U.loc_from_matrix(U.basis_from_z(-np.asarray(n, float), x_hint), p)        # local +z = outward


def _door_handle(sgn: float) -> Solid:
    """Flush-style pull: a slim ellipsoidal blade bonded on the door skin below the belt, near the rear edge."""
    x, y, z = P.DOOR_HANDLE_AT
    t = param_of(x, y, z)
    p, n = skin_point(x, t)
    blade = _oriented(p, n) * _ellipsoid(1.0, P.DOOR_HANDLE_SEMI)
    h = _on_skin(blade, x, t)
    return U.mirror_y(h) if sgn < 0 else h


def _skin_boss(at, sgn: float, r: float, proud: float) -> Solid:
    """Round cap standing `proud` mm off the skin (fuel filler flap on the left rear quarter)."""
    x, y, z = at
    t = param_of(x, y, z)
    p, n = skin_point(x, t)
    cap = _oriented(p, n) * _ellipsoid(1.0, (r, r, proud))
    h = _on_skin(cap, x, t, half_x=r + 40.0)
    return U.mirror_y(h) if sgn < 0 else h


def _headlamp_unit(sgn: float) -> Solid:
    """Lamp unit behind the clear lens: a reflector bowl bonded under the lens with a projector sphere on its floor."""
    cx, cy = P.HEADLAMP_C
    a, b = P.HEADLAMP_AB
    t_skin = apex_spec.car()["body"]["panel_thickness"] * U.MM
    t = top_param_at_y(cx, cy)
    p, n = skin_point(cx, t, t_skin)
    block = _under_block(cx + a + 15.0, cx - a - 15.0, t - P.HEADLAMP_BLOCK_T, t + P.HEADLAMP_BLOCK_T,
                         t_skin + P.GLASS_BOND_GAP, P.HEADLAMP_DEPTH, n)
    k = P.HEADLAMP_UNIT_INSET
    ang = np.linspace(0, 2 * np.pi, 40, endpoint=False)
    outline = Solid.extrude(Face(Wire([Spline(*[(cx + k * a * np.cos(q), cy + k * b * np.sin(q), 0.0) for q in ang], periodic=True)])),
                            (0, 0, 1500.0))
    plug = U.largest(block & outline)
    kb = P.HEADLAMP_BOWL
    bowl = Pos(*p) * _ellipsoid(1.0, (kb * a, kb * b, P.HEADLAMP_BOWL_DEPTH))
    c = p + n * P.HEADLAMP_PROJECTOR[0]
    unit = U.largest(plug.cut(bowl) + U.sphere(c, P.HEADLAMP_PROJECTOR[1]))
    return U.mirror_y(unit) if sgn < 0 else unit


def arch_lip_y(x: float, z: float) -> float:
    """Outer-skin half width where the left half section at station x first reaches height z (from the floor edge
    upwards): the y of the wheel-arch lip at that point of the arch circle."""
    h = _dense(round(float(x), 3), 1.0)[0][:N_DENSE]
    above = np.nonzero(h[:, 1] >= z)[0]
    return float(h[above[0], 0]) if len(above) else float("nan")


def _arch_liner(axle: str) -> Solid:
    """Left wheel-arch liner: a moulded band just inside the arch radius over the upper half of the arch, from
    ARCH_LINER_Y out to the lip (it ends inside the skin thickness, ARCH_LINER_FIT under the cut edge, bonded).
    The rear liner also carries an inner wall (an annulus outside everything that moves with the suspension) that
    closes the view through the arch; the front one cannot: the steered tyre sweeps that zone at full lock."""
    wc = apex_spec.hardpoints("car", axle)["wheel_centre"] * U.MM
    r1 = arch_radius(axle) - P.ARCH_LINER_FIT
    r0 = r1 - P.ARCH_LINER_T
    y0 = P.ARCH_LINER_Y
    rw = P.ARCH_LINER_WALL_R.get(axle)
    ths = np.linspace(0.0, np.pi, P.ARCH_LINER_SECTIONS)
    ye = np.array([arch_lip_y(wc[0] + arch_radius(axle) * np.cos(th), wc[2] + arch_radius(axle) * np.sin(th)) for th in ths])
    if np.isnan(ye).any():
        raise RuntimeError(f"{axle} arch liner: the arch circle leaves the skin")
    ye = ye - P.ARCH_LINER_LIP_INSET
    b = BRepOffsetAPI_ThruSections(True, False, 1e-3)
    for th, y1 in zip(ths, ye):
        e = np.array([np.cos(th), 0.0, np.sin(th)])
        prof = [(y0, r0), (y1, r0), (y1, r1), (y0, r1)] if rw is None else \
            [(y0, rw), (y0 + P.ARCH_LINER_T, rw), (y0 + P.ARCH_LINER_T, r0), (y1, r0), (y1, r1), (y0, r1)]
        pts = [tuple(map(float, np.array([wc[0], y, wc[2]]) + e * r)) for y, r in prof]
        b.AddWire(Wire(Polyline(*pts, close=True).edges()).wrapped)
    b.CheckCompatibility(False)
    b.Build()
    return Solid(b.Shape())


def _diffuser():
    (x0, x1), (z0, z1), w = P.DIFFUSER_X, P.DIFFUSER_Z, P.DIFFUSER_HALF_W
    t = P.DIFFUSER_T
    prof = [(x0, z0), (x0 - P.DIFFUSER_FLAT, z0), (x1, z1), (x1, z1 + t), (x0 - P.DIFFUSER_FLAT, z0 + t), (x0, z0 + t)]
    plate = _prism_xz(prof, -w, w)
    fins = []
    xr = x0 - P.DIFFUSER_FLAT
    for y in [sg * v for sg in (-1.0, 1.0) for v in P.DIFFUSER_FIN_Y]:
        # strakes under the ramp only: top edge 1 mm inside the plate, lower edge from the ramp start down to the exit
        fins.append(_prism_xz([(xr, z0 + 1.0), (x1, z1 + 1.0), (x1, z1 - P.DIFFUSER_FIN_H), (xr - P.DIFFUSER_FIN_H, z0)], y - 3.0, y + 3.0))
    return U.largest(plate.fuse(*fins))


BODY_STAYS = P.BODY_STAYS


def _frame_point(ref: str) -> np.ndarray:
    if "@" in ref:
        mem, f = ref.split("@")
        a, b = mem.split("-")
        return U.node(a) + float(f) * (U.node(b) - U.node(a))
    return U.node(ref)


def _mirror_ref(ref: str) -> str:
    import re
    return re.sub(r"L(?=-|@|$)", "R", ref)


def _post(ref: str, aim) -> Solid:
    """Panel post: tube from a frame node / member to a ball pad bonded to the inner skin nearest `aim`."""
    t_skin = apex_spec.car()["body"]["panel_thickness"] * U.MM
    a = _frame_point(ref)
    p, n = skin_point(aim[0], param_of(*aim), t_skin)
    r = P.BODY_STAY_R
    c = p + n * (P.BODY_PAD_R + P.CONTACT_FIT)
    post = U.largest(U.rod(a, c, r) + U.sphere(c, P.BODY_PAD_R))
    # welded to the tubes as built (mitred and coped at the node), not to idealised node-to-node cylinders: a post
    # trimmed to those stopped up to 10 mm short of the real tube wall
    from car.cad import assembly as A
    out = U.clear_of(post, [p.shape for p in A.frame_parts()])
    if not out.is_valid or float(np.linalg.norm(np.array(tuple(out.center())) - c)) > float(np.linalg.norm(a - c)):
        raise RuntimeError(f"post {ref}: trim to the frame failed")
    return out


def _stays() -> list:
    out = []
    for panel, lst in BODY_STAYS.items():
        sided = panel in P.BODY_SIDED
        for sd, sgn in ((("L", 1.0), ("R", -1.0)) if sided else (("", 1.0),)):
            for k, (ref, tgt) in enumerate(lst):
                ref2 = _mirror_ref(ref) if sgn < 0 else ref
                aim = np.array(tgt) * np.array([1.0, sgn, 1.0])
                out.append((f"post_{panel}{'_' + sd if sd else ''}_{k + 1}", _post(ref2, aim), "frame"))
    return out


def _body_parts() -> list:
    out = _skin()
    skin = {n: sh for n, sh, _ in out}
    # Bonded pods (mirror, handle, filler flap, lamp unit): trimmed first to a local under-skin solid, then to the
    # panels they sit on, so they touch the panels as lofted (two lofts of the same sections through different
    # stations differ by a few tenths of a mm, which over a stalk root is a few hundred mm^3 of overlap).
    seat = lambda shape, names: U.largest(shape.cut(*[skin[n] for n in names]))
    f = np.array(P.MIRROR_FOOT)
    t = param_of(*f)
    chunk = _under_block(f[0] + 120.0, f[0] - 120.0, t - P.MIRROR_TRIM_T[0], t + P.MIRROR_TRIM_T[1], 0.0, P.SKIN_TRIM_DEPTH,
                         skin_point(f[0], t)[1])
    pods = [("mirror", seat(U.largest(_mirror(1.0).cut(chunk)), ("bodyside_L", "side_glass_L", "door_L")), "grp"),
            ("door_handle", seat(_door_handle(1.0), ("door_L",)), "chrome"),
            ("headlamp_unit", seat(_headlamp_unit(1.0), ("headlamp_lens_L", "nose")), "lamp")]
    for n, sh, m in pods:
        out.append((f"{n}_L", sh, m))
        out.append((f"{n}_R", U.mirror_y(sh), m))
    out.append(("fuel_filler", seat(_skin_boss(P.FILLER_AT, 1.0, P.FILLER_R, P.FILLER_PROUD), ("bodyside_L",)), "grp_black"))
    for axle, tag in (("front", "F"), ("rear", "R")):
        liner = _arch_liner(axle)
        out.append((f"arch_liner_{tag}L", liner, "hdpe"))
        out.append((f"arch_liner_{tag}R", U.mirror_y(liner), "hdpe"))
    dif = _diffuser()
    out.append(("diffuser", dif, "carbon"))
    from car.cad.ancillaries import stay
    for k, (y, mem) in enumerate(((200.0, "R2L-R2R"), (-200.0, "R2L-R2R"), (200.0, "RE1L-RE1R"), (-200.0, "RE1L-RE1R"))):
        q, rt, _ = U.nearest_on_frame(np.array([U.node(mem.split("-")[0])[0], y, 150.0]), [mem])
        xs = min(q[0], P.DIFFUSER_X[0] - P.DIFFUSER_STAY_INSET)
        zs = np.interp(xs, [P.DIFFUSER_X[1], P.DIFFUSER_X[0] - P.DIFFUSER_FLAT], [P.DIFFUSER_Z[1], P.DIFFUSER_Z[0]])
        out.append((f"diffuser_stay_{k + 1}", stay((xs, y, zs + P.DIFFUSER_T / 2), q, dif, 6.0, [mem]), "frame"))
    out += _stays()
    return out


def parts(scale: float = 1.0) -> list:
    """[Part] of the body at full scale: panels, glass, lenses, mirrors, diffuser, mounting posts."""
    if scale != 1.0:
        raise ValueError("panels are built at full scale; scale the result if needed")
    items = U.cached_parts("body_parts", _pkey(), _body_parts)
    out = []
    for n, s, m in items:
        system = "glass" if m in ("glass", "lens", "lens_red") else ("chassis" if m == "frame" else "body")
        out.append(Part(f"body/{n}", s, m, system))
    return out


def panels(scale: float = 1.0) -> dict:
    """{name: solid} of the skin pieces (panels, glass, lenses), scaled about the origin."""
    return {p.name.split("/", 1)[1]: U.scaled(p.shape, scale) for p in parts() if p.material != "frame"}


def panel(name: str, scale: float = 1.0):
    return panels(scale)[name]
