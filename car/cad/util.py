"""Shared helpers for the car CAD (CAD units: mm, converted from the SI spec at the boundary, ADR 0001)."""
from __future__ import annotations

import hashlib
import math
import os
import sys
from dataclasses import dataclass, field
from pathlib import Path

import numpy as np
from build123d import (Align, Axis, Box, Compound, Cylinder, Location, Plane, Pos, Solid, Vector, export_brep,
                       import_brep)
from OCP.gp import gp_Ax3, gp_Dir, gp_Pnt, gp_Trsf, gp_Vec, gp_GTrsf, gp_Mat, gp_XYZ
from OCP.BRepBuilderAPI import BRepBuilderAPI_GTransform, BRepBuilderAPI_Transform

from apex.spec import ROOT

MM = 1000.0                      # mm per metre
OUT = ROOT / "out" / "car"
CACHE = OUT / "cache"
CENTER = (Align.CENTER, Align.CENTER, Align.CENTER)
BOTTOM = (Align.CENTER, Align.CENTER, Align.MIN)
REDLINE_ROOT = Path(os.environ.get("REDLINE_ENGINE_ROOT", "/home/user/redline-engine"))


def redline_path() -> None:
    """Make the Redline engine repo importable (`cad`, `redline`, `kin` packages)."""
    p = str(REDLINE_ROOT)
    if p not in sys.path:
        sys.path.insert(0, p)


def mm(p) -> np.ndarray:
    """Spec point or length (m) -> mm."""
    return np.asarray(p, float) * MM


def unit(v) -> np.ndarray:
    v = np.asarray(v, float)
    return v / np.linalg.norm(v)


def loc_from_matrix(R, t) -> Location:
    """Location from a 3x3 rotation and a translation (mm)."""
    tr = gp_Trsf()
    tr.SetValues(R[0][0], R[0][1], R[0][2], t[0], R[1][0], R[1][1], R[1][2], t[1], R[2][0], R[2][1], R[2][2], t[2])
    return Location(tr)


def basis_from_z(z, x_hint=(1.0, 0.0, 0.0)) -> np.ndarray:
    """Right-handed rotation matrix whose third column is unit(z) and first column is close to x_hint."""
    z = unit(z)
    x = np.asarray(x_hint, float)
    if abs(x @ z) > 0.95:
        x = np.array([0.0, 1.0, 0.0]) if abs(z[1]) < 0.9 else np.array([0.0, 0.0, 1.0])
    x = unit(x - (x @ z) * z)
    y = np.cross(z, x)
    return np.column_stack([x, y, z])


def loc_z(a, b, x_hint=(1.0, 0.0, 0.0)) -> Location:
    """Location with origin at a (mm) and local +z pointing to b."""
    a, b = np.asarray(a, float), np.asarray(b, float)
    return loc_from_matrix(basis_from_z(b - a, x_hint), a)


def rod(a, b, r: float, x_hint=(1.0, 0.0, 0.0)):
    """Solid cylinder of radius r from a to b (mm)."""
    L = float(np.linalg.norm(np.asarray(b, float) - np.asarray(a, float)))
    return loc_z(a, b, x_hint) * Cylinder(r, L, align=BOTTOM)


def tube(a, b, r_out: float, r_in: float):
    L = float(np.linalg.norm(np.asarray(b, float) - np.asarray(a, float)))
    return loc_z(a, b) * (Cylinder(r_out, L, align=BOTTOM) - Cylinder(r_in, L, align=BOTTOM))


def rot_about_axis(p0, axis, angle_rad: float) -> Location:
    """Rotation by angle about the line through p0 (mm) along axis."""
    tr = gp_Trsf()
    from OCP.gp import gp_Ax1
    tr.SetRotation(gp_Ax1(gp_Pnt(*map(float, p0)), gp_Dir(*map(float, unit(axis)))), float(angle_rad))
    return Location(tr)


def placed(shape, loc: Location):
    """`shape` at `loc` WITHOUT copying its geometry: the result shares the underlying TShape (and its cached
    triangulation) with the original. build123d's shape.moved() deep-copies the B-rep; posing the whole
    suspension that way for every step of a sweep costs ~80 MB per pose."""
    return shape.__class__(shape.wrapped.Moved(loc.wrapped))


def mirror_y(shape):
    """Mirror a shape through the car centre plane y = 0 (left part -> right part)."""
    return shape.mirror(Plane.XZ)


def scaled(shape, s: float):
    """Uniform scale about the origin."""
    return shape if s == 1.0 else shape.scale(s)


def solids_of(shape) -> list:
    return list(shape.solids())


def box(x0, x1, y0, y1, z0, z1):
    return Pos((x0 + x1) / 2, (y0 + y1) / 2, (z0 + z1) / 2) * Box(abs(x1 - x0), abs(y1 - y0), abs(z1 - z0))


def healed(shape):
    """Return the shape, repaired with OCCT ShapeFix if a boolean left it invalid."""
    if shape.is_valid:
        return shape
    from OCP.ShapeFix import ShapeFix_Shape
    from OCP.ShapeUpgrade import ShapeUpgrade_UnifySameDomain
    fx = ShapeFix_Shape(shape.wrapped)
    fx.Perform()
    out = shape.__class__(fx.Shape())
    if out.is_valid:
        return out
    un = ShapeUpgrade_UnifySameDomain(shape.wrapped, True, True, True)
    un.Build()
    out2 = shape.__class__(un.Shape())
    return out2 if out2.is_valid else out


def ra_face(segments):
    """Planar face in the (r, a) half-plane (global x = r, z = a, y = 0) from a closed chain of segments:
    ("L", p0, p1) lines and ("S", [points], t0, t1) splines with end tangents; revolve it about Axis.Z."""
    from build123d import Face, Line, Spline, Wire
    P3 = lambda q: (float(q[0]), 0.0, float(q[1]))
    edges = []
    for seg in segments:
        if seg[0] == "L":
            edges.append(Line(P3(seg[1]), P3(seg[2])))
        else:
            edges.append(Spline(*[P3(q) for q in seg[1]], tangents=[P3(seg[2]), P3(seg[3])]))
    return Face(Wire(edges))


def ra_poly(pts):
    """Planar polygon face in the (r, a) half-plane (see ra_face)."""
    return ra_face([("L", pts[i], pts[(i + 1) % len(pts)]) for i in range(len(pts))])


# ------------------------------------------------------------------------------------------------ cache
def source_hash(*modules, extra: str = "") -> str:
    """Cache key for built solids: hash of the spec, car/layout.py, car/frame.py and the given module files
    (plus `extra`, e.g. the values of the params a builder reads)."""
    h = hashlib.sha256()
    files = [ROOT / "spec" / "car.yaml", ROOT / "car" / "layout.py", ROOT / "car" / "frame.py"]
    for m in modules:
        files.append(Path(m.__file__) if hasattr(m, "__file__") else Path(m))
    for f in files:
        h.update(f.read_bytes())
    h.update(extra.encode())
    return h.hexdigest()[:12]


def cached(name: str, key: str, builder):
    """Build a shape once and keep its BREP in out/car/cache/<name>-<key>.brep."""
    CACHE.mkdir(parents=True, exist_ok=True)
    f = CACHE / f"{name}-{key}.brep"
    if f.exists():
        return import_brep(f)
    shape = builder()
    for old in CACHE.glob(f"{name}-*.brep"):
        old.unlink()
    export_brep(shape, f)
    return shape


@dataclass
class Part:
    """One placed part of the car. `shape` is in car coordinates (mm) at the built pose."""
    name: str
    shape: object
    material: str
    system: str = "chassis"            # chassis / suspension / wheels / powertrain / interior / body / glass
    mass_override: float | None = None  # kg, for bought-in items whose solid is a shell or a simplification
    note: str = ""


# ------------------------------------------------------------------------------------------- shape helpers
def sphere(c, r: float):
    from build123d import Sphere
    return Pos(*map(float, c)) * Sphere(r)


def ellipse_limb(a, b, sa, sb, up=(0.0, 0.0, 1.0), mid=None):
    """Smooth tapered limb (cast / forged look): loft of ellipses from a to b (mm). sa, sb = (semi-axis along
    `up`, semi-axis across). `mid` = optional (point, (semi, semi)) for a curved limb."""
    from build123d import Ellipse, Plane, loft
    a, b = np.asarray(a, float), np.asarray(b, float)
    stations = [(a, sa)] + ([(np.asarray(mid[0], float), mid[1])] if mid else []) + [(b, sb)]
    faces = []
    for i, (p, s) in enumerate(stations):
        q0 = stations[max(i - 1, 0)][0]
        q1 = stations[min(i + 1, len(stations) - 1)][0]
        R = basis_from_z(q1 - q0, up)
        pl = Plane(origin=tuple(p), x_dir=tuple(R[:, 0]), z_dir=tuple(R[:, 2]))
        faces.append(pl * Ellipse(s[0], s[1]))
    return loft(faces, ruled=len(faces) == 2)


def pipe(points, r: float, r_in: float = 0.0, bend: float | None = None, spline: bool = False):
    """Round bar / tube swept along a path through `points` (mm): a polyline with filleted corners of radius
    `bend`, or an interpolating spline. Hollow if r_in > 0."""
    from build123d import Circle, FilletPolyline, Plane, Polyline, Spline, sweep
    pts = [tuple(map(float, p)) for p in points]
    if spline:
        path = Spline(*pts)
    elif bend and len(pts) > 2:
        path = FilletPolyline(*pts, radius=bend)
    else:
        path = Polyline(*pts)
    t = path.tangent_at(0)
    R = basis_from_z((t.X, t.Y, t.Z))
    pl = Plane(origin=pts[0], x_dir=tuple(R[:, 0]), z_dir=tuple(R[:, 2]))
    prof = pl * Circle(r)
    if r_in > 0:
        prof = prof - pl * Circle(r_in)
    return sweep(prof, path=path)


def stadium_plate(c0, r0: float, c1, r1: float, normal, t: float):
    """Flat tab of thickness t (centred on the plane through c0 with the given normal): the hull of a circle
    r0 at c0 and a circle r1 at c1 (mm)."""
    from build123d import Circle, Plane, Polygon, extrude
    c0, c1 = np.asarray(c0, float), np.asarray(c1, float)
    n = unit(normal)
    d = c1 - c0
    d = d - (d @ n) * n
    L = float(np.linalg.norm(d))
    R = basis_from_z(n, d)
    pl = Plane(origin=tuple(c0 - n * t / 2), x_dir=tuple(R[:, 0]), z_dir=tuple(n))
    from build123d import make_hull
    if L < 1e-6:
        sk = Circle(max(r0, r1))
    else:
        sk = make_hull(list(Circle(r0).edges()) + list((Pos(L, 0, 0) * Circle(r1)).edges()))
    return extrude(pl * sk, amount=t, dir=tuple(n))


def bolt(p, axis, grip: float, r: float = 6.0, head: float = 8.0, nut: float = 10.0):
    """Hex-head bolt with nut as one solid: shank of radius r along `axis` centred on p, clamping `grip` mm."""
    from build123d import RegularPolygon, extrude
    hexa = lambda h: extrude(RegularPolygon(r * 1.75, 6), amount=h, dir=(0, 0, 1))
    s = (Pos(0, 0, -grip / 2 - head) * hexa(head) + Pos(0, 0, -grip / 2) * Cylinder(r, grip + nut + 3.0, align=BOTTOM)
         + Pos(0, 0, grip / 2) * hexa(nut))
    return loc_z(p, np.asarray(p, float) + unit(axis)) * s


def largest(shape):
    """Largest solid of a shape (booleans can leave slivers)."""
    return max(shape.solids(), key=lambda s: s.volume)


def fuse_all(shapes):
    out = shapes[0]
    if len(shapes) > 1:
        out = out.fuse(*shapes[1:])
    return out


def try_fillet(shape, edges, r: float):
    """Fillet if OCCT can, else return the shape unchanged (cast edges are cosmetic)."""
    try:
        out = shape.fillet(r, list(edges))
        return out if out.is_valid and len(out.solids()) == 1 else shape
    except Exception:
        return shape


# ------------------------------------------------------------------------------------------- frame welds
_FRAME_SEGS = None


def frame_segments():
    """[(a, b, radius)] of every frame member in mm (node to node)."""
    global _FRAME_SEGS
    if _FRAME_SEGS is None:
        from car import frame as fr
        nodes, members = fr.frame_members()
        _FRAME_SEGS = [(mm(nodes[a]), mm(nodes[b]), fr.tube(t)["od"] * MM / 2, f"{a}-{b}") for a, b, t in members]
    return _FRAME_SEGS


def point_segment(p, a, b):
    """(distance, closest point) from p to segment a-b."""
    d = b - a
    t = float(np.clip((p - a) @ d / (d @ d), 0.0, 1.0))
    q = a + t * d
    return float(np.linalg.norm(p - q)), q


def frame_rods(points, reach: float, grow: float = 0.0, extend: float = 30.0):
    """Solid cylinders of the frame members passing within `reach` mm of any of `points` (radius + grow)."""
    out = []
    for a, b, r, _ in frame_segments():
        if any(point_segment(np.asarray(p, float), a, b)[0] - r < reach for p in points):
            d = unit(b - a)
            out.append(rod(a - d * extend, b + d * extend, r + grow))
    return out


def weld(shape, points, reach: float = 25.0):
    """Trim a bracket where it meets the frame: remove the tube volumes near `points` so it touches the tube
    surfaces without overlapping them (a welded joint). Returns the largest remaining solid."""
    rods = frame_rods(points, reach)
    if not rods:
        raise ValueError(f"no frame tube within {reach} mm of {points}")
    return largest(shape.cut(*rods))


def clear_of(shape, others, grow_tubes: float | None = None):
    """Cut from `shape` every solid of `others` whose bounding box meets it (and, if grow_tubes is given, the
    frame tubes near it grown by that many mm); returns the largest remaining solid. For moulded or fabricated
    parts that are shaped around their neighbours (seat shells, brackets, panels, boots)."""
    bb = shape.bounding_box()
    lo, hi = np.array(tuple(bb.min)), np.array(tuple(bb.max))
    tools = []
    for o in others:
        ob = o.bounding_box()
        if np.all(np.array(tuple(ob.min)) <= hi) and np.all(np.array(tuple(ob.max)) >= lo):
            tools.append(o)
    if grow_tubes is not None:
        for a, b, r, _ in frame_segments():
            d = unit(b - a)
            seg_lo, seg_hi = np.minimum(a, b) - r - grow_tubes, np.maximum(a, b) + r + grow_tubes
            if np.all(seg_lo <= hi) and np.all(seg_hi >= lo):
                tools.append(rod(a - d * 30.0, b + d * 30.0, r + grow_tubes))
    return largest(shape.cut(*tools)) if tools else shape


def nearest_on_frame(p, members=None):
    """(closest point on a member axis, radius, member name) nearest to p (mm); `members` restricts by name."""
    best = None
    for a, b, r, name in frame_segments():
        if members and name not in members:
            continue
        d, q = point_segment(np.asarray(p, float), a, b)
        if best is None or d - r < best[0]:
            best = (d - r, q, r, name)
    return best[1], best[2], best[3]


def node(name: str) -> np.ndarray:
    from car import frame as fr
    return mm(fr.frame_members()[0][name])


# ------------------------------------------------------------------------------------------- part cache
def cached_parts(name: str, key: str, builder):
    """Cache a list of (part name, solid, *meta) as one BREP compound + JSON index. The builder returns the
    list; every shape must be a single solid."""
    import json
    CACHE.mkdir(parents=True, exist_ok=True)
    f, fi = CACHE / f"{name}-{key}.brep", CACHE / f"{name}-{key}.json"
    if f.exists() and fi.exists():
        comp, index = import_brep(f), json.loads(fi.read_text())
        solids = list(comp.solids())
        if len(solids) == len(index):
            return [(row[0], s, *row[1:]) for s, row in zip(solids, index)]
    items = builder()
    solids = []
    for row in items:
        ss = row[1].solids()
        if len(ss) != 1:
            raise RuntimeError(f"{name}: part {row[0]} has {len(ss)} solids")
        solids.append(ss[0])
    for old in list(CACHE.glob(f"{name}-*.brep")) + list(CACHE.glob(f"{name}-*.json")):
        old.unlink()
    export_brep(Compound(children=solids), f)
    fi.write_text(json.dumps([[row[0], *row[2:]] for row in items]))
    return [(row[0], s, *row[2:]) for s, row in zip(solids, items)]
