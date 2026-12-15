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
from build123d import Box, Cylinder, Compound, Edge, Plane, Polygon, Pos, Rot, Solid, Spline, Wire, extrude
from OCP.BRepOffsetAPI import BRepOffsetAPI_ThruSections

from apex import spec as apex_spec
from car.cad import body_lines as bl
from car.cad import params as P
from car.cad import util as U

_ME = __import__("sys").modules[__name__]


SKIN_REV = "4"       # bump when the loft / shell construction below changes (the skin cache key ignores this file)
_SKIN_PARAMS = ("ARCH_LIP", "ARCH_INNER_Y", "BODY_LOFT_STATIONS", "UNDERSIDE_INSET", "UNDERSIDE_TOP_Z", "UNDERSIDE_X",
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


def spl(pts, periodic: bool = False) -> Edge:
    """Cubic spline through pts with UNIFORM parameters (0, 1, 2, ...). Every curve built from the same number of
    points then has the same knot vector, so a loft through such curves needs no knot insertion: the surface has
    (points x sections) poles. (Chord-length parameters gave every section its own knots; the loft merged them all
    and the one-piece skin was a 27 MB face.) The points are sampled uniformly in the section parameter, for which
    the uniform parametrisation is the natural one."""
    pts = [tuple(map(float, q)) for q in pts]
    return Edge.make_spline(pts, periodic=periodic, parameters=[float(k) for k in range(len(pts) + (1 if periodic else 0))])


def section_wire(x: float, inset: float = 0.0, scale: float = 1.0, n_half: int = bl.N_HALF) -> Wire:
    """Closed section wire at station x (m). The outer skin (inset 0) is the exact periodic cubic B-spline of the
    section's poles; an inset section (mm of the scaled part) is interpolated through its samples."""
    k = U.MM * scale
    if inset:
        sec = bl.section(x, n_half, inset=inset / k) * k
        return Wire([spl([(x * k, q[0], q[1]) for q in sec], periodic=True)])
    poles = bl.section_poles(x) * k
    n = len(poles)
    return Wire([Edge.make_bspline([(x * k, q[0], q[1]) for q in poles], [float(i) for i in range(n + 1)], 3, periodic=True)])


def loft_wires(wires, ruled: bool = False) -> Solid:
    b = BRepOffsetAPI_ThruSections(True, ruled, 1e-3)
    for w in wires:
        b.AddWire(w.wrapped)
    b.CheckCompatibility(False)
    b.Build()
    return Solid(b.Shape())


def _loft(stations, inset: float = 0.0) -> Solid:
    return loft_wires([section_wire(bl.x_of_s(s), inset) for s in stations])


def _outer() -> Solid:
    return U.cached("body_outer", _key(), lambda: _loft(bl.station_list(P.BODY_LOFT_STATIONS)))


ARCH_N = 61                 # samples of an arch outline over the wheel (0 .. 180 deg)


def arch_rho(axle: str, th: float, which: str = "lip") -> float:
    """Radius (mm) of the wheel-arch outline about the static wheel centre at angle th (rad; 0 forwards, pi / 2 up):
    the opening in the skin ("lip") or the liner behind it ("house"). See params.ARCH_LIP."""
    a, b = (P.ARCH_LIP if which == "lip" else P.ARCH_HOUSE)[axle]
    return apex_spec.tyre_radius("car", axle) * U.MM + a + b * abs(float(np.sin(th)))


def arch_radius(axle: str) -> float:
    """Largest radius of the arch opening (over the top of the wheel), mm."""
    return arch_rho(axle, np.pi / 2)


def _arch_cutters():
    """One prism per wheel: the lip outline over the wheel centre, straight down below it, from ARCH_INNER_Y outwards."""
    out = []
    for axle in ("front", "rear"):
        wc = apex_spec.hardpoints("car", axle)["wheel_centre"] * U.MM
        ths = np.linspace(0.0, np.pi, ARCH_N)
        arc = [(wc[0] + arch_rho(axle, t) * np.cos(t), P.ARCH_INNER_Y, wc[2] + arch_rho(axle, t) * np.sin(t)) for t in ths]
        low = [(arc[-1][0], P.ARCH_INNER_Y, -50.0), (arc[0][0], P.ARCH_INNER_Y, -50.0)]
        face = Face(Wire([spl(arc), *Polyline(arc[-1], *low, arc[0]).edges()]))
        left = Solid.extrude(face, (0.0, 500.0, 0.0))
        out += [left, U.mirror_y(left)]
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
    return _loft([s for s in st if lo <= s <= hi], inset=thickness)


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
# 2 = floor edge, 4 = widest line, 7 = shoulder / wing crest, 8 = glass base / bonnet valley, 10 = cant rail,
# 12 = top centre), so shut lines along the car are iso-parameter lines of the surface with a real gap, and there
# is no boolean on the one-piece skin. Shut lines across the car are section planes. Only local features (wheel
# arches, door and glass outlines, lamp lenses, intakes) are cut from the small panel lofts.
from build123d import Face, ThreePointArc, Line, Polyline, Sphere
from car.cad.util import Part

XV, YV, ZV = np.eye(3)
BIG = 1500.0
T_MAX = float(len(bl.half_control(0.5)) - 1)
N_DENSE = int(T_MAX) * 80 + 1               # samples of the half section used to place panel edges (~2.3 mm apart)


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


def param_at_z(x: float, z: float, t_lo: float = 2.5, t_hi: float = 10.6) -> float:
    """Section parameter t in [t_lo, t_hi] (left side of the body) where the skin at station x is at height z."""
    h = _dense(round(float(x), 3), 1.0)[0][:N_DENSE]
    k = (N_DENSE - 1) / T_MAX
    i0, i1 = int(round(t_lo * k)), int(round(t_hi * k))
    i = i0 + int(np.argmin(np.abs(h[i0:i1 + 1, 1] - z)))
    return i / k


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
    T = lambda q: tuple(map(float, q))
    wires = []
    for x, bk in zip(xs, brk):
        o, i = _arc(x, bk, counts, inset)
        wires.append(Wire([spl(o), Line(T(o[-1]), T(i[-1])), spl(i[::-1]), Line(T(i[0]), T(o[0]))]))
    return loft_wires(wires)


def _part_loft(x_from: float, x_to: float, inset: float, extra: float = 0.0) -> Solid:
    """Closed-section loft of the (inset) skin from station x_from to the nose or tail tip side x_to (mm)."""
    s0, s1 = sorted((bl.s_of_x(x_from / U.MM), bl.s_of_x(x_to / U.MM)))
    st = [s for s in bl.station_list(P.BODY_LOFT_STATIONS) if s0 + 0.0008 < s < s1 - 0.0008]
    return loft_wires([section_wire(bl.x_of_s(sv), inset) for sv in [s0] + st + [s1]])


def _clip(which: str) -> tuple:
    """(skin, fascia) of the nose or tail clip. The skin is one strip right round the section (moulding split
    of CLIP_SPLIT mm on the bottom centre line) with the floor opening cut; the fascia is the solid last
    CLIP_TIP_SOLID of the run-out, where the surface is too steep to offset, butted against the skin's end.
    Both are lofted directly: booleans between the closed lofts are not robust on the run-out."""
    d = apex_spec.car()["dimensions"]
    if which == "nose":
        x_cut, x_tip = P.NOSE_SPLIT_X + P.GAP_FIXED / 2, d["front_overhang"] * U.MM
        x_in = bl.x_of_s(bl.NOSE_CLOSE * P.NOSE_TIP_SOLID) * U.MM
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


def _sym(half_yz) -> list:
    """Closed (y, z) outline from its left half (points with y >= 0, starting and ending on y = 0)."""
    h = [tuple(map(float, q)) for q in half_yz]
    return h[1:-1] + [(-y, z) for y, z in h[-2:0:-1]] if h[0][0] == 0.0 and h[-1][0] == 0.0 else h


def _ring(prism_fn, loop, gap, a, b, fillet):
    """Gap of width `gap` along a closed outline: outer prism minus inner prism (outline offset both ways)."""
    from car.cad.ancillaries import inset_polygon
    p = np.asarray(loop, float)
    return prism_fn(inset_polygon(p, -gap / 2), a, b, fillet + gap / 2) - prism_fn(inset_polygon(p, gap / 2), a - 1, b + 1, max(fillet - gap / 2, 1.0))


# ------------------------------------------------------------------------------------- outlines on the skin
# A feature outline is a closed loop of (x, t) points on the left side of the skin (x in mm at full scale, t the
# section parameter). skin_cutter() turns one into a cutter whose walls follow the SKIN NORMAL, so a part cut out
# of a shell with it has square edges at any scale: the 1:10 RC shell cuts its lamp lenses, glazing and grilles
# with these same loops (vertical cutters sliced the curved 1.2 mm skin at a slant and left knife edges).
def round_poly(pts, r: float, n: int = 6) -> np.ndarray:
    """Polygon with every corner replaced by an arc of radius r (reduced on short edges), n + 1 points per arc."""
    p = np.asarray(pts, float)
    m = len(p)
    out = []
    for i in range(m):
        a, v, b = p[i - 1], p[i], p[(i + 1) % m]
        ua, ub = U.unit(a - v), U.unit(b - v)
        half = np.arccos(np.clip(ua @ ub, -1.0, 1.0)) / 2
        if half > np.pi / 2 - 0.02 or r <= 0:
            out.append(v)
            continue
        dd = min(r / np.tan(half), 0.45 * np.linalg.norm(a - v), 0.45 * np.linalg.norm(b - v))
        rr = dd * np.tan(half)
        c = v + U.unit(ua + ub) * (rr / np.sin(half))
        a0, a1 = v + ua * dd - c, v + ub * dd - c
        ang = np.arctan2(a0[0] * a1[1] - a0[1] * a1[0], a0 @ a1)
        for k in range(n + 1):
            th = ang * k / n
            out.append(c + np.array([a0[0] * np.cos(th) - a0[1] * np.sin(th), a0[0] * np.sin(th) + a0[1] * np.cos(th)]))
    return np.array(out)


def densify(pts, step: float) -> np.ndarray:
    """Closed polygon resampled so that no two neighbours are more than `step` apart (vertices kept)."""
    p = np.asarray(pts, float)
    out = []
    for i in range(len(p)):
        a, b = p[i], p[(i + 1) % len(p)]
        k = max(1, int(np.ceil(np.linalg.norm(b - a) / step)))
        out += [a + (b - a) * j / k for j in range(k)]
    return np.array(out)


def loop_xt(poly_xt, fillet: float, t_mm: float = 90.0, step: float = 12.0, grow: float = 0.0) -> np.ndarray:
    """(n, 2) loop (x, t) from a polygon in (x, t): moved outwards by `grow` mm (negative: inwards), corners
    rounded to `fillet` mm and resampled every `step` mm, all measured with one unit of t taken as t_mm mm."""
    from car.cad.ancillaries import inset_polygon
    q = np.asarray(poly_xt, float) * np.array([1.0, t_mm])
    if grow:
        q = np.asarray(inset_polygon(q, -grow))
    q = densify(round_poly(q, fillet), step)
    return q / np.array([1.0, t_mm])


def loop_from_xz(poly_xz, fillet: float, t_lo: float = 2.5, t_hi: float = 10.6, step: float = 12.0, grow: float = 0.0) -> np.ndarray:
    """(x, t) loop of a side-view outline (x, z) drawn on the left body side between parameters t_lo and t_hi."""
    from car.cad.ancillaries import inset_polygon
    q = np.asarray(poly_xz, float)
    if grow:
        q = np.asarray(inset_polygon(q, -grow))
    q = densify(round_poly(q, fillet), step)
    return np.array([(x, param_at_z(x, z, t_lo, t_hi)) for x, z in q])


def face_x(y: float, z: float, end: str = "nose") -> float:
    """Station x (mm) at which the nose (or tail) surface passes through the point (y, z) of the front (rear) view:
    where the section first contains the point, coming from the tip."""
    from matplotlib.path import Path as MPath
    d = apex_spec.car()["dimensions"]
    tip = d["front_overhang"] * U.MM if end == "nose" else (d["front_overhang"] - d["overall_length"]) * U.MM
    sg = -1.0 if end == "nose" else 1.0
    inside = lambda x: bool(MPath(_dense(round(float(x), 3), 1.0)[0][::4]).contains_point((y, z)))
    lo, hi = 0.0, 600.0                              # distance behind the tip
    if inside(tip + sg * 0.01):
        return tip
    if not inside(tip + sg * hi):
        raise ValueError(f"({y}, {z}) is not on the {end} face")
    for _ in range(40):
        mid = (lo + hi) / 2
        lo, hi = (lo, mid) if inside(tip + sg * mid) else (mid, hi)
    return tip + sg * hi


def loop_from_yz(poly_yz, fillet: float, end: str = "nose", step: float = 10.0, grow: float = 0.0) -> np.ndarray:
    """(x, t) loop of a front- (or rear-) view outline (y, z) projected along x onto the nose (tail) surface."""
    from car.cad.ancillaries import inset_polygon
    q = np.asarray(poly_yz, float)
    if grow:
        q = np.asarray(inset_polygon(q, -grow))
    q = densify(round_poly(q, fillet), step)
    out = []
    for y, z in q:
        x = face_x(y, z, end)
        out.append((x, param_of(x, y, z)))
    return np.array(out)


def top_loop(xa: float, xb: float, margin: float, fillet: float, step: float = 12.0, t_mm: float = 90.0) -> np.ndarray:
    """(x, t) loop of a top panel between stations xa > xb (mm) and the side / top seams, `margin` mm inside its
    edges, running right across the car (t from the left seam over the centre line to the right seam)."""
    mt = margin / t_mm
    xs = np.linspace(xa - margin, xb + margin, max(3, int(np.ceil((xa - xb) / 40.0))))
    left = [(x, top_edge_t(x) + mt) for x in xs]
    right = [(x, 2 * T_MAX - top_edge_t(x) - mt) for x in xs]
    return loop_xt(right + left[::-1], fillet, t_mm, step)       # anticlockwise seen from outside


def mirror_loop(loop) -> np.ndarray:
    """The same loop on the right side of the car (t -> 2 T_MAX - t)."""
    q = np.asarray(loop, float)
    return np.column_stack([q[:, 0], 2 * T_MAX - q[:, 1]])[::-1]


def skin_loop(loop, inset: float = 0.0):
    """Points (n, 3) and inward unit normals (n, 3) of an (x, t) loop on the skin (full scale, mm)."""
    pn = [skin_point(float(x), float(t), inset) for x, t in loop]
    return np.array([p for p, _ in pn]), np.array([n for _, n in pn])


def normal_cutter(p, n, out: float = 40.0, inn: float = 40.0, pad: float = 20.0) -> Solid:
    """Cutter through a skin along a closed loop of surface points p (m, 3) with inward unit normals n: a ruled
    solid through four closed curves: the loop moved `out` outside the skin and `inn` inside it along the normal at
    every point, closed by two planar end curves `pad` beyond them. Its walls through the skin are the normals."""
    p, n = np.asarray(p, float), np.asarray(n, float)
    b, c = p - out * n, p + inn * n
    m = -U.unit(n.mean(axis=0))                                   # mean outward direction
    da, dd = float((b @ m).max()) + pad, float((c @ m).min()) - pad
    a = b + (da - b @ m)[:, None] * m
    d = c + (dd - c @ m)[:, None] * m
    s = loft_wires([Wire([spl(q, periodic=True)]) for q in (a, b, c, d)], ruled=True)
    if not s.is_valid or s.volume <= 0:
        raise RuntimeError("normal_cutter: invalid cutter (loop too tight for its depth?)")
    return s


def skin_cutter(loop, out: float = 40.0, inn: float = 40.0, scale: float = 1.0, pad: float = 20.0) -> Solid:
    """normal_cutter along an (x, t) loop of the body skin, scaled about the origin by `scale` (out, inn in mm of
    the scaled part; the planar ends stand pad x sqrt(scale) beyond)."""
    p, n = skin_loop(loop)
    return normal_cutter(p * scale, n, out, inn, pad * scale ** 0.5)


def _prism_n(pts3, n, a: float, b: float) -> Solid:
    """Prism of a loop of 3D points projected on the plane through their centroid normal to n, from a to b along n."""
    n = U.unit(np.asarray(n, float))
    p = np.asarray(pts3, float)
    c = p.mean(axis=0)
    q = p - ((p - c) @ n)[:, None] * n + a * n
    return Solid.extrude(Face(Wire([spl(q, periodic=True)])), tuple(map(float, n * (b - a))))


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


def side_glass_xz() -> list:
    return [(x, z if z else belt_z(x)) for x, z in P.SIDE_GLASS]


def seam_xy(offset: float = 0.0, step: float = 15.0) -> list:
    """Plan-view polyline [(x, y)] of the left side / top seam, front to rear, moved `offset` mm outboard
    (negative = inboard), running a little past both clip joints."""
    xs = np.arange(P.NOSE_SPLIT_X + 30.0, P.TAIL_SPLIT_X - 30.0 - 1e-6, -step)
    return [(float(x), float(skin_point(x, top_edge_t(x))[0][1] + offset)) for x in xs]


# Feature loops shared with the 1:10 RC body (rc/cad/body.py), left side, full scale.
def headlamp_loop(grow: float = 0.0) -> np.ndarray:
    return loop_xt(P.HEADLAMP_LOOP, P.HEADLAMP_FILLET, P.HEADLAMP_T_MM, grow=grow)


def intake_loops(grow: float = 0.0) -> dict:
    """{name: (x, t) loop} of the nose intakes: main (across the centre line), side_L, side_R."""
    f = P.INTAKE_FILLET
    side = loop_from_yz(P.INTAKE_SIDE, f, grow=grow)
    return {"main": loop_from_yz(_sym(P.INTAKE_MAIN), f, grow=grow), "side_L": side, "side_R": mirror_loop(side)}


def side_intake_loop(grow: float = 0.0) -> np.ndarray:
    return loop_from_xz(P.SIDE_INTAKE, 22.0, 3.0, 7.0, grow=grow)


def side_glass_loop(margin: float = 0.0) -> np.ndarray:
    return loop_from_xz(side_glass_xz(), 30.0, 7.0, 10.6, grow=-margin)


def _side_pieces(filler: bool = True) -> dict:
    """Left side of the body between the clips: wing, sill, door, door glass, body side (pillars, cant rail,
    rear quarter) and, if `filler`, the disc of the flush fuel flap cut out of the rear quarter."""
    go, gf, gb = P.GAP_OPENING, P.GAP_FIXED, P.GLASS_BOND_GAP
    # lofted on fixed section parameters (the iso-parametric skin itself), then trimmed to the seam in plan view
    side = strip(P.NOSE_SPLIT_X - gf / 2, P.TAIL_SPLIT_X + gf / 2, P.T_FLOOR, P.T_SIDE_MAX)
    seam = seam_xy(-go / 2)
    side = U.largest(side.cut(_prism_xy([(seam[0][0] + 50.0, 0.0), (seam[0][0] + 50.0, seam[0][1])] + seam +
                                        [(seam[-1][0] - 50.0, seam[-1][1]), (seam[-1][0] - 50.0, 0.0)], P.SEAM_Z, 1500.0)))
    arch = [c for c in _arch_cutters() if c.center().Y > 0]
    # one tool at a time: OCC's cut with all tools as one argument list came back with the side unsplit after the
    # front wing was raised (each single cut is fine)
    for tool in (*arch, _prism_xz(P.SIDE_INTAKE, 300.0, BIG, fillet=22.0), _handle_cutter(), *([_filler_ring()] if filler else [])):
        side = side.cut(tool)
    xs, xa = P.SCUTTLE_X, P.DOOR_X[1]
    tools = [
        U.box(xs - go / 2, xs + go / 2, 300.0, BIG, belt_z(xs) - go, 1500.0),                 # wing top / A-pillar base
        U.box(P.SILL_JOINT_X[1], P.SILL_JOINT_X[0], 300.0, BIG, P.SILL_Z - gf / 2, P.SILL_Z + gf / 2),   # sill joint
        U.box(xs - go / 2, xs + go / 2, 300.0, BIG, P.SILL_Z - gf / 2, belt_z(xs)),           # wing rear edge below the door line
        _ring(_prism_xz, door_loop(), go, 300.0, BIG, 18.0),
    ]
    cut = side
    for tool in tools:
        cut = cut.cut(tool)
    out = {}
    fx, fz = P.FILLER_AT[0], P.FILLER_AT[2]
    for sdl in cut.solids():
        if sdl.volume < P.PANEL_SLIVER_MM3:
            continue
        bb = sdl.bounding_box()
        if bb.size.X < 2.5 * P.FILLER_R and abs(sdl.center().X - fx) < P.FILLER_R and abs(sdl.center().Z - fz) < P.FILLER_R:
            name = "fuel_flap"
        elif bb.min.X > xs - go:
            name = "wing"
        elif bb.max.Z < P.SILL_Z + gf:
            name = "sill"
        elif bb.min.X > xa - go - 40.0 and bb.max.X < xs + go and bb.min.Z > P.SILL_Z - gf:
            name = "door_glass"
        else:
            name = "bodyside"
        if name in out:
            raise RuntimeError(f"two side pieces classified as {name}: {out[name].volume:.0f} and {sdl.volume:.0f} mm^3")
        out[name] = sdl if sdl.is_valid else U.healed(sdl)     # the sill comes back from the arch cuts needing a heal
    missing = [n for n in ("wing", "sill", "door_glass", "bodyside") + (("fuel_flap",) if filler else ()) if n not in out]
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
    slots = _bonnet_vent_slots()
    for tool in slots + [U.mirror_y(c) for c in slots]:
        out["bonnet"] = U.largest(out["bonnet"].cut(tool))
    return out


def _intake_cutters() -> list:
    """Nose intake openings as prisms along x (through the nose skin; the leading-edge fascia is above them)."""
    f = P.INTAKE_FILLET
    side = _prism_yz(P.INTAKE_SIDE, 560.0, 900.0, fillet=f)
    return [_prism_yz(_sym(P.INTAKE_MAIN), 560.0, 900.0, fillet=f), side, U.mirror_y(side)]


def _nose_pieces() -> dict:
    nose, fascia = _clip("nose")
    nose = U.largest(nose.cut(*_intake_cutters()))
    out = {"nose_fascia": fascia}
    lens = skin_cutter(headlamp_loop(), 30.0, 30.0)
    for sd, ct in (("L", lens), ("R", U.mirror_y(lens))):
        out[f"headlamp_lens_{sd}"] = U.largest(nose & ct)
        nose = U.largest(nose.cut(ct))
    out["nose"] = nose
    return out


def _tail_pieces() -> dict:
    """Tail clip: tail panel over the top and rear bumper under it (split on an iso-parameter line each side), and
    the solid cut-off tail face split into the body-colour fascia, the gloss-black light band and the red lens."""
    gf = P.GAP_FIXED
    d = apex_spec.car()["dimensions"]
    x_cut, x_tip = P.TAIL_SPLIT_X - gf / 2, (d["front_overhang"] - d["overall_length"]) * U.MM
    x_in = bl.x_of_s(1.0 - bl.TAIL_CLOSE * P.CLIP_TIP_SOLID) * U.MM
    ts = P.TAIL_SPLIT_T
    x_skin = x_in + P.GLASS_BOND_GAP               # the skins stop one adhesive line short of the solid fascia
    out = {"tail_panel": strip(x_cut, x_skin, ts, 2 * T_MAX - ts, gf / 2, gf / 2)}
    bumper = strip(x_cut, x_skin, 2 * T_MAX - ts, 2 * T_MAX + ts, gf / 2, gf / 2)
    # valance: closed under the silencer; a round hole round each tailpipe is all that is cut (the diffuser runs
    # under the valance, not through it)
    pipes = [Pos(-3400.0, sg * P.TAILPIPE_Y, P.TAILPIPE_Z) * Rot(0, 90, 0) * Pos(0, 0, 300.0) * Cylinder(P.TAILPIPE_HOLE_R, 600.0)
             for sg in (1.0, -1.0)]
    out["rear_bumper"] = U.largest(bumper.cut(_underside_cutter(), *pipes))
    fascia = U.largest(_part_loft(x_in, x_tip, 0.0).cut(*pipes))
    band = _prism_yz(_sym(P.TAIL_BAND), -2900.0, -3400.0, fillet=16.0)
    lamp = _prism_yz(_sym(P.TAIL_LAMP), -2900.0, -3400.0, fillet=8.0)
    hwp, (z0, z1), dep, wall = P.PLATE_RECESS
    plate = _prism_yz([(-hwp, z0), (hwp, z0), (hwp, z1), (-hwp, z1)], -2900.0, -3400.0, fillet=12.0)
    out["tail_lamp"] = U.largest(fascia & lamp)
    out["tail_band"] = U.largest((fascia & band).cut(lamp))
    out["tail_fascia"] = U.largest(fascia.cut(band, plate))
    # number-plate recess: a tray bonded on the back of the fascia behind the opening
    tray = _prism_yz([(-hwp - wall - 8.0, z0 - wall - 8.0), (hwp + wall + 8.0, z0 - wall - 8.0), (hwp + wall + 8.0, z1 + wall + 8.0),
                      (-hwp - wall - 8.0, z1 + wall + 8.0)], x_in, x_tip + dep + wall, fillet=18.0)
    tray = tray.cut(_prism_yz([(-hwp, z0), (hwp, z0), (hwp, z1), (-hwp, z1)], x_in + 1.0, x_tip + dep, fillet=12.0))
    out["plate_recess"] = U.largest(tray)
    return out


SKIN_MATERIAL = {"windscreen": "glass", "backlight": "glass", "side_glass": "glass", "headlamp_lens": "lens",
                 "tail_lamp": "lens_red", "tail_band": "grp_black", "plate_recess": "grp_black"}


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
    wires = []
    for x in np.linspace(x0, x1, max(4, int(np.ceil(abs(x1 - x0) / P.PANEL_STATION_PITCH * 2)) + 1)):
        o = np.hstack([np.full((len(ts), 1), float(x)), _at(_dense(round(float(x), 3), max(inset, 1e-9))[1], ts * k)])
        wires.append(Wire([spl(o), Line(T(o[-1]), T(o[-1] + d)), Line(T(o[-1] + d), T(o[0] + d)), Line(T(o[0] + d), T(o[0]))]))
    return loft_wires(wires)


def _layer(x0: float, x1: float, ta: float, tb: float, inset_a: float, inset_b: float) -> Solid:
    """Thin solid under the skin between the skin inset by inset_a and by inset_b (mm), stations x0 > x1 and section
    parameters ta < tb: lofted like a panel (a moulded patch that lies against the inside of the skin)."""
    k = (N_DENSE - 1) / T_MAX
    ts = np.linspace(ta, tb, max(8, int(np.ceil((tb - ta) / P.PANEL_T_STEP)))) * k
    T = lambda q: tuple(map(float, q))
    wires = []
    for x in np.linspace(x0, x1, max(4, int(np.ceil(abs(x1 - x0) / P.PANEL_STATION_PITCH * 2)) + 1)):
        X = np.full((len(ts), 1), float(x))
        o = np.hstack([X, _at(_dense(round(float(x), 3), inset_a)[1], ts)])
        i = np.hstack([X, _at(_dense(round(float(x), 3), inset_b)[1], ts)])
        wires.append(Wire([spl(o), Line(T(o[-1]), T(i[-1])), spl(i[::-1]), Line(T(i[0]), T(o[0]))]))
    return loft_wires(wires)


def _on_skin(shape, x: float, t: float, half_x: float = 120.0, half_t: float = 1.0) -> Solid:
    """The part of `shape` outside the skin near (x, t): the local solid under the skin is cut away, so the part
    sits on the outer surface with exact contact (bonded pods: mirrors, handles, caps)."""
    return U.largest(shape.cut(_under_block(x + half_x, x - half_x, t - half_t, t + half_t, 0.0, P.SKIN_TRIM_DEPTH, skin_point(x, t)[1])))


def _oriented(p, n, x_hint=XV):
    return U.loc_from_matrix(U.basis_from_z(-np.asarray(n, float), x_hint), p)        # local +z = outward


def _handle_at():
    x, y, z = P.DOOR_HANDLE_AT
    t = param_of(x, y, z)
    p, n = skin_point(x, t)
    return x, t, p, n


def _handle_outline(grow: float = 0.0) -> Solid:
    """Prism through the door skin along the skin normal: the stadium-shaped mouth of the door-handle recess."""
    x, t, p, n = _handle_at()
    a, b, _ = P.DOOR_HANDLE_SEMI
    a, b = a + grow, b + grow
    q = densify(round_poly([(-a, -b), (a, -b), (a, b), (-a, b)], 0.98 * b, 8), 8.0)
    R = U.basis_from_z(-np.asarray(n, float), XV)
    pts = [p + R @ np.array([u, v, 0.0]) for u, v in q]
    return _prism_n(pts, n, -70.0, 70.0)


def _handle_cutter() -> Solid:
    return _handle_outline(0.0)


def _door_handle() -> tuple:
    """(cup, blade): the recess behind the door skin (a moulded cup bonded inside the door, scooped out through the
    mouth in the skin) and the flush pull blade bridging the top of the recess."""
    x, t, p, n = _handle_at()
    a, b, depth = P.DOOR_HANDLE_SEMI
    t_skin = apex_spec.car()["body"]["panel_thickness"] * U.MM
    block = _under_block(x + a + 40.0, x - a - 40.0, t - 0.9, t + 0.9, t_skin + P.GLASS_BOND_GAP, depth + 14.0, n)
    cup = U.largest(block & _handle_outline(10.0))
    scoop = _oriented(p, n) * _ellipsoid(1.0, (a - 2.0, b - 2.0, depth))
    cup = U.largest(cup.cut(scoop))
    bl_, bh, bt = P.DOOR_HANDLE_BLADE
    blade = _oriented(p, n) * Pos(0.0, b - bh - 3.0, -t_skin - P.GLASS_BOND_GAP - bt / 2 - 0.2) * U.box(-bl_ - 14.0, bl_ + 14.0, -bh, bh, -bt / 2, bt / 2)
    blade = U.largest(blade.cut(cup))
    blade = max(blade.solids(), key=lambda q: q.volume)
    return cup, blade


def _filler_ring() -> Solid:
    """Shut line round the flush fuel flap: a ring cut through the rear quarter along the skin normal."""
    x, y, z = P.FILLER_AT
    t = param_of(x, y, z)
    p, n = skin_point(x, t)
    loc = _oriented(p, n)
    r, g = P.FILLER_R, P.FILLER_GAP
    ring = Cylinder(r + g / 2, 80.0) - Cylinder(r - g / 2, 82.0)
    return loc * ring


def _fuel_flap(disc: Solid) -> Solid:
    """Flush fuel flap: the disc of skin inside the shut line on a backing ring bonded behind the rear quarter."""
    x, y, z = P.FILLER_AT
    t = param_of(x, y, z)
    p, n = skin_point(x, t)
    t_skin = apex_spec.car()["body"]["panel_thickness"] * U.MM
    ov, dep = P.FILLER_BACK
    r = P.FILLER_R
    block = _under_block(x + r + 50.0, x - r - 50.0, t - 1.2, t + 1.2, t_skin - 0.6, dep + 3.0, n)
    back = U.largest(block & (_oriented(p, n) * Cylinder(r + ov, 200.0)))
    back = U.largest(back.cut(_oriented(p, n) * Cylinder(r - 16.0, 220.0)))       # a ring: the filler neck passes through
    return U.largest(disc.fuse(back))


def _headlamp_unit() -> dict:
    """Left lamp unit behind the clear lens: {name: solid}. A housing bucket (outline inside the lens outline, pocket
    open to the lens), two projector lenses standing on barrels on the pocket floor, and an LED daytime-running
    strip along the outboard edge of the pocket."""
    lp = np.asarray(P.HEADLAMP_LOOP, float)
    t_skin = apex_spec.car()["body"]["panel_thickness"] * U.MM
    xr, xf = lp[:, 0].min(), lp[:, 0].max()
    ta, tb = lp[:, 1].min(), lp[:, 1].max()
    xc, tc = (xr + xf) / 2, (ta + tb) / 2
    p, n = skin_point(xc, tc, t_skin)
    edge, pocket_in, depth, pocket = P.HEADLAMP_HOUSING
    top = t_skin + P.GLASS_BOND_GAP
    block = _under_block(xf + 15.0, xr - 15.0, ta - 0.35, tb + 0.35, top, depth, n)
    outline = lambda grow: _prism_n(skin_loop(headlamp_loop(grow))[0], n, -250.0, 250.0)
    plug = U.largest(block & outline(-edge))
    room = _under_block(xf + 15.0, xr - 15.0, ta - 0.35, tb + 0.35, top - 1.0, pocket + 1.0, n) & outline(-edge - pocket_in)
    housing = plug.cut(room)
    out = {}
    floor_n = np.array([0.0, n[1], n[2]]) / np.linalg.norm(n[1:])
    for k, (f, t, r) in enumerate(P.HEADLAMP_PROJ):
        x = xr + f * (xf - xr)
        q, nq = skin_point(x, t, t_skin)
        c = q + floor_n * P.HEADLAMP_PROJ_DEPTH
        barrel = U.rod(c + floor_n * 2.0, c + floor_n * (pocket + 6.0), r + 3.5)
        ball = U.sphere(c, r)
        housing = housing.fuse(barrel.cut(ball) & block)
        out[f"headlamp_projector_{'ab'[k]}"] = ball
    housing = U.largest(housing)
    for k in range(len(P.HEADLAMP_PROJ)):
        nm = f"headlamp_projector_{'ab'[k]}"
        out[nm] = U.largest(out[nm].cut(housing))
    f0, f1, off, wd = P.HEADLAMP_DRL
    # the strip follows the outboard edge of the lens outline: t of that edge against x from the loop itself
    lo = headlamp_loop(-edge - pocket_in - 2.0)
    xs = np.linspace(xr + f0 * (xf - xr), xr + f1 * (xf - xr), 9)
    t_edge = np.array([lo[np.abs(lo[:, 0] - x) < 14.0][:, 1].min() for x in xs])
    k = (N_DENSE - 1) / T_MAX
    wires = []
    T = lambda q: tuple(map(float, q))
    dvec = floor_n * (pocket - 5.0)
    for x, te in zip(xs, t_edge):
        ts = np.linspace(te + off * 0.2, te + off * 0.2 + wd, 6)
        o = np.hstack([np.full((len(ts), 1), float(x)), _at(_dense(round(float(x), 3), top + 5.0)[1], ts * k)])
        wires.append(Wire([spl(o), Line(T(o[-1]), T(o[-1] + dvec)), Line(T(o[-1] + dvec), T(o[0] + dvec)), Line(T(o[0] + dvec), T(o[0]))]))
    drl = loft_wires(wires)
    drl = U.largest(drl.cut(housing))
    for k, (f, t, r) in enumerate(P.HEADLAMP_PROJ):          # the light guide is notched round the projector lenses
        ball = out[f"headlamp_projector_{'ab'[k]}"]
        drl = U.largest(drl.cut(U.sphere(np.array(tuple(ball.center())), r + P.HEADLAMP_DRL_CLEAR)))
    out["headlamp_drl"] = drl
    out["headlamp_unit"] = housing
    return out


def _mesh_cutters(outline_fn, plane: str, a: float, b: float, c0, extent) -> list:
    """Diamond-mesh hole prisms over a rectangle centred on c0 with half extents `extent` in the given plane
    ('yz': holes along x from a to b; 'xz': holes along y from a to b)."""
    hole, pitch = P.MESH_HOLE, P.MESH_PITCH
    r = hole / np.sqrt(2.0)
    out = []
    nu, nv = int(extent[0] / pitch) + 1, int(extent[1] / (pitch / 2)) + 1
    for j in range(-nv, nv + 1):
        v = c0[1] + j * pitch / 2
        for i in range(-nu, nu + 1):
            u = c0[0] + i * pitch + (pitch / 2 if j % 2 else 0.0)
            if not outline_fn(u, v):
                continue
            d = [(u + r, v), (u, v + r), (u - r, v), (u, v - r)]
            out.append((_prism_yz if plane == "yz" else _prism_xz)(d, a, b))
    return out


def _cut_each(shape, tools):
    """Cut the tools one at a time, checking each result (one boolean with a compound of some sixty mesh holes
    returned an inverted solid after minutes; one hole at a time takes 0.1 s and is checked)."""
    v = shape.volume
    for tool in tools:
        nxt = shape.cut(tool)
        if not nxt.is_valid or not 0.0 < nxt.volume <= v + 1e-6:
            raise RuntimeError("mesh hole cut failed")
        shape, v = nxt, nxt.volume
    return shape


def _poly_contains(poly, margin: float):
    from matplotlib.path import Path as MPath
    from car.cad.ancillaries import inset_polygon
    path = MPath(np.asarray(inset_polygon(np.asarray(poly, float), margin)))
    return lambda u, v: bool(path.contains_point((u, v)))


def _nose_grille(nose: Solid) -> Solid:
    """Grille carrier: a moulded plate across the nose behind the intake face, its edge bonded to the inside of
    the nose skin all round, with a diamond mesh behind each of the three openings."""
    x0, x1 = P.GRILLE_X
    # the plate is the section of the inner skin at its front face, extruded rearwards (the nose widens to the rear, so
    # only the front edge meets the skin: one bond line all round) and cut off level below the leading-edge fascia
    t_skin = apex_spec.car()["body"]["panel_thickness"] * U.MM
    sec = bl.section(x1 / U.MM, 97, inset=(t_skin + P.GLASS_BOND_GAP) / U.MM) * U.MM   # (half the gap left the plate 0.05 mm
    #                                                                 inside the lofted skin in places)
    plate = Solid.extrude(Face(Wire([spl([(x1, q[0], q[1]) for q in sec], periodic=True)])), (x0 - x1, 0, 0))
    plate = U.largest(plate & U.box(x0 - 1.0, x1 + 1.0, -BIG, BIG, 0.0, P.GRILLE_Z_MAX))
    holes = []
    for poly in (_sym(P.INTAKE_MAIN), P.INTAKE_SIDE, [(-y, z) for y, z in P.INTAKE_SIDE][::-1]):
        q = np.asarray(poly, float)
        c0, ext = (q.min(0) + q.max(0)) / 2, (q.max(0) - q.min(0)) / 2
        holes += _mesh_cutters(_poly_contains(poly, 9.0), "yz", x0 - 5.0, x1 + 5.0, c0, ext)
    plate = U.largest(U.largest(_cut_each(plate, holes)).cut(nose))
    # where the lofted skin runs inside the section the cut leaves the plate edge coincident with the skin (zero
    # gap, which the audit's sampled check reads as a touch-through): relieve it by half the bond line all round
    r = P.GLASS_BOND_GAP / 2
    for k in range(8):
        a = k * np.pi / 4
        plate = U.largest(plate.cut(Pos(0.0, r * np.cos(a), r * np.sin(a)) * nose))
    return plate


def _side_mesh(bodyside: Solid) -> Solid:
    """Mesh panel behind the side intake: a moulded patch bonded to the inside of the rear quarter over the opening."""
    q = np.asarray(P.SIDE_INTAKE, float)
    c0, ext = (q.min(0) + q.max(0)) / 2, (q.max(0) - q.min(0)) / 2
    t_skin = apex_spec.car()["body"]["panel_thickness"] * U.MM
    tc = param_at_z(c0[0], c0[1], 3.0, 7.0)
    _, n = skin_point(c0[0], tc)
    ta, tb = param_at_z(c0[0], q[:, 1].min() - 40.0, 3.0, 7.0), param_at_z(c0[0], q[:, 1].max() + 40.0, 3.0, 7.0)
    block = _layer(q[:, 0].max() + 30.0, q[:, 0].min() - 30.0, ta, tb, t_skin + P.GLASS_BOND_GAP, t_skin + P.GLASS_BOND_GAP + P.MESH_T)
    from car.cad.ancillaries import inset_polygon
    patch = U.largest(block & _prism_xz(inset_polygon(q, -22.0), 300.0, BIG, fillet=30.0))
    holes = _mesh_cutters(_poly_contains(P.SIDE_INTAKE, 9.0), "xz", 300.0, BIG, c0, ext)
    return U.largest(U.largest(_cut_each(patch, holes)).cut(bodyside))


def _bonnet_vent_slots() -> list:
    """Cutters of the left bank of bonnet louvres (slots across the car between the power dome and the wing crest)."""
    (xf, xr), (yi, yo), (n, w) = P.BONNET_VENT_X, P.BONNET_VENT_Y, P.BONNET_VENT_SLOTS
    pitch = (xf - xr - w) / (n - 1)
    return [_prism_xy([(xf - k * pitch, yi), (xf - k * pitch, yo), (xf - k * pitch - w, yo), (xf - k * pitch - w, yi)], 300.0, 1500.0,
                      fillet=w / 2 - 1.0) for k in range(n)]


def _bonnet_vent_tray(bonnet: Solid) -> Solid:
    """Dark tray bonded under the left louvres (rim against the inside of the bonnet): nothing under the bonnet shows
    through the slots. (A real one would be ducted to the radiator exit; here it is a closed tray.)"""
    (xf, xr), (yi, yo), _ = P.BONNET_VENT_X, P.BONNET_VENT_Y, P.BONNET_VENT_SLOTS
    m, depth, wall = P.BONNET_VENT_TRAY
    t_skin = apex_spec.car()["body"]["panel_thickness"] * U.MM
    a = t_skin + P.GLASS_BOND_GAP
    xm = (xf + xr) / 2
    t = lambda y, grow: top_param_at_y(xm, y + grow)
    block = _layer(xf + m + wall, xr - m - wall, t(yo, m + wall), t(yi, -m - wall), a, a + depth)
    pocket = _layer(xf + m, xr - m, t(yo, m), t(yi, -m), a - 1.0, a + depth - wall)
    return U.largest(U.largest(block.cut(pocket)).cut(bonnet))


def _intake_ducts(nose: Solid) -> dict:
    """Black ducts behind the nose intakes: the main one runs from the grille carrier to the radiator face, the two
    outboard (brake) ducts are stubs with a closed back, so the mesh reads against a dark surface."""
    from car.cad.ancillaries import inset_polygon
    grow, wall, gap, x_back = P.INTAKE_DUCT
    x0 = P.GRILLE_X[0] - gap
    out = {}
    for name, poly, x1, closed in (("intake_duct_main", _sym(P.INTAKE_MAIN), P.RADIATOR_FACE_X + gap, False),
                                   ("intake_duct_L", P.INTAKE_SIDE, x_back, True)):
        q = np.asarray(poly, float)
        tube = _prism_yz(inset_polygon(q, -grow - wall), x0, x1, fillet=P.INTAKE_FILLET + grow)
        bore = _prism_yz(inset_polygon(q, -grow), x0 + 1.0, x1 + (wall if closed else -1.0), fillet=P.INTAKE_FILLET + grow - wall)
        out[name] = U.largest(U.largest(tube.cut(bore)).cut(nose))
    return out


def arch_lip_y(x: float, z: float) -> float:
    """Outer-skin half width where the left half section at station x first reaches height z (from the floor edge
    upwards): the y of the wheel-arch lip at that point of the arch circle."""
    h = _dense(round(float(x), 3), 1.0)[0][:N_DENSE]
    above = np.nonzero(h[:, 1] >= z)[0]
    return float(h[above[0], 0]) if len(above) else float("nan")


def _arch_liner(axle: str) -> Solid:
    """Left wheel-arch liner over the upper half of the arch. In section (y, radius): a return that follows the lip
    radius for ARCH_LINER_RETURN inboard of the skin (it ends inside the skin thickness, ARCH_LINER_FIT under the cut
    edge, bonded), a step out to the house radius, the house band in to ARCH_LINER_Y and there an inner wall (an
    annulus from ARCH_LINER_WALL_R out to the band) that closes the view through the arch."""
    wc = apex_spec.hardpoints("car", axle)["wheel_centre"] * U.MM
    T, W, y0 = P.ARCH_LINER_T, P.ARCH_LINER_RETURN, P.ARCH_LINER_Y
    rw = P.ARCH_LINER_WALL_R[axle]
    ths = np.linspace(0.0, np.pi, P.ARCH_LINER_SECTIONS)
    rl = np.array([arch_rho(axle, th) for th in ths])
    rh = np.array([arch_rho(axle, th, "house") for th in ths])
    ye = np.array([arch_lip_y(wc[0] + r * np.cos(th), wc[2] + r * np.sin(th)) for th, r in zip(ths, rl)])
    if np.isnan(ye).any():
        raise RuntimeError(f"{axle} arch liner: the arch outline leaves the skin")
    ye = ye - P.ARCH_LINER_LIP_INSET
    b = BRepOffsetAPI_ThruSections(True, False, 1e-3)
    for th, y1, r_lip, r_house in zip(ths, ye, rl - P.ARCH_LINER_FIT, rh):
        e = np.array([np.cos(th), 0.0, np.sin(th)])
        ys = y1 - W
        r_house = max(r_house, r_lip + 2 * T)                      # the step is at least one wall high
        prof = [(y0, rw), (y0 + T, rw), (y0 + T, r_house - T), (ys - T, r_house - T), (ys - T, r_lip - T), (y1, r_lip - T),
                (y1, r_lip), (ys, r_lip), (ys, r_house), (y0, r_house)]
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


def splitter_outline() -> list:
    """Plan outline [(x, y)] of the left half of the front splitter blade, rear edge to front centre: the body's floor
    edge moved SPLITTER_OUT outboard, closed across the front by the blade's leading edge."""
    xr, xf = P.SPLITTER_X
    xs = np.linspace(xr, xf - 60.0, 14)
    k = (N_DENSE - 1) / T_MAX
    edge = [(float(x), float(_dense(round(float(x), 3), 1.0)[0][int(round(2.6 * k)), 0] + P.SPLITTER_OUT)) for x in xs]
    x1, y1 = edge[-1]
    # leading edge: a quarter-ellipse-like sweep from the side to the centre line
    arc = [(x1 + (xf - x1) * np.sin(a), y1 * (0.62 + 0.38 * np.cos(a))) for a in np.linspace(0.0, np.pi / 2, 9)[1:]]
    return edge + arc + [(xf, 0.0)]


def _splitter() -> Solid:
    half = splitter_outline()
    z0, z1 = P.SPLITTER_Z
    left = [(x, y, z0) for x, y in half]
    right = [(x, -y, z0) for x, y in half[::-1]][1:]
    close = Line(tuple(map(float, right[-1])), tuple(map(float, left[0])))
    return Solid.extrude(Face(Wire([spl(left + right), close])), (0, 0, z1 - z0))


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
    side = _side_pieces()
    flap_disc = side["fuel_flap"]
    out = _skin_from(side)
    skin = {n: sh for n, sh, _ in out}
    # Bonded pods (mirror, handle cup, filler flap, lamp unit, grilles): trimmed first to a local under-skin solid,
    # then to the panels they sit on, so they touch the panels as lofted (two lofts of the same sections through
    # different stations differ by a few tenths of a mm, which over a stalk root is a few hundred mm^3 of overlap).
    seat = lambda shape, names: U.largest(shape.cut(*[skin[n] for n in names]))
    f = np.array(P.MIRROR_FOOT)
    t = param_of(*f)
    chunk = _under_block(f[0] + 120.0, f[0] - 120.0, t - P.MIRROR_TRIM_T[0], t + P.MIRROR_TRIM_T[1], 0.0, P.SKIN_TRIM_DEPTH,
                         skin_point(f[0], t)[1])
    cup, blade = _door_handle()
    cup = seat(cup, ("door_L",))
    pods = [("mirror", seat(U.largest(_mirror(1.0).cut(chunk)), ("bodyside_L", "side_glass_L", "door_L")), "grp"),
            ("door_handle_cup", cup, "grp_black"),
            ("door_handle", U.largest(seat(blade, ("door_L",)).cut(cup)), "chrome"),
            ("intake_mesh", _side_mesh(skin["bodyside_L"]), "mesh")]
    lamp = _headlamp_unit()
    lamp_mat = {"headlamp_unit": "lamp_housing", "headlamp_drl": "drl"}
    for n in ("headlamp_unit", "headlamp_drl", "headlamp_projector_a", "headlamp_projector_b"):
        sh = seat(lamp[n], ("headlamp_lens_L", "nose")) if n == "headlamp_unit" else lamp[n]
        pods.append((n, sh, lamp_mat.get(n, "lens")))
    for n, sh, m in pods:
        out.append((f"{n}_L", sh, m))
        out.append((f"{n}_R", U.mirror_y(sh), m))
    out.append(("fuel_flap", seat(_fuel_flap(flap_disc), ("bodyside_L",)), "grp"))
    out.append(("nose_grille", _nose_grille(skin["nose"]), "mesh"))
    for n, sh in _intake_ducts(skin["nose"]).items():
        out.append((n, sh, "grp_black"))
        if n.endswith("_L"):
            out.append((n[:-1] + "R", U.mirror_y(sh), "grp_black"))
    tray = _bonnet_vent_tray(skin["bonnet"])
    out += [("bonnet_vent_tray_L", tray, "grp_black"), ("bonnet_vent_tray_R", U.mirror_y(tray), "grp_black")]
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
    spl_ = _splitter()
    out.append(("splitter", spl_, "carbon"))
    from car.cad import assembly as A
    tubes = [p.shape for p in A.frame_parts()]
    for k, y in enumerate((P.SPLITTER_STAY_Y, -P.SPLITTER_STAY_Y)):
        q, rt, _ = U.nearest_on_frame(np.array([U.node("N1L")[0], y, U.node("N1L")[2]]), ["N1L-N1R"])
        # trimmed to the blade and to the tubes as built (like _post: the idealised node-to-node cylinders of the
        # other tubes at the N1 node stopped the stay 10 mm short of the cross tube)
        rod = U.rod(np.array([q[0], y, sum(P.SPLITTER_Z) / 2]), q, P.BODY_STAY_R).cut(spl_)
        rod = min(rod.solids(), key=lambda so: np.linalg.norm(np.array(tuple(so.center())) - q))
        out.append((f"splitter_stay_{k + 1}", U.clear_of(rod, tubes), "frame"))
    out += _stays()
    return out


def _skin_from(side: dict) -> list:
    """[(name, solid, material)] of the skin: panels, glass and lenses (side pieces passed in: built once)."""
    out = []
    mat = lambda n: next((m for k, m in SKIN_MATERIAL.items() if n.startswith(k)), "grp")
    for n, sh in _top_panels().items():
        out.append((n, sh, mat(n)))
    plain = _side_pieces(filler=False)["bodyside"]   # the right rear quarter has no filler flap
    for n, sh in side.items():
        if n == "fuel_flap":                       # one filler, on the left: the flap is added with its backing ring
            continue
        out.append((f"{n}_L", sh, mat(n)))
        out.append((f"{n}_R", U.mirror_y(plain if n == "bodyside" else sh), mat(n)))
    for n, sh in {**_nose_pieces(), **_tail_pieces()}.items():
        out.append((n, sh, mat(n)))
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
