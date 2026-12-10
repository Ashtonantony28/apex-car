"""Geometry helpers for the Apex RC CAD (mm). Small, exact B-rep builders shared by the part modules."""
from __future__ import annotations

import math

import numpy as np
from build123d import (Transition, Axis, Box, Cylinder, Edge, Face, Location, Plane, Polyline, Pos, Rot, Solid, Sphere, Spline,
                       Wire, extrude, fillet, loft, make_face, revolve, sweep, Helix, Circle)

from . import params as PR


# ------------------------------------------------------------------------------------------------ transforms
def plane_z(origin, z_dir, x_hint=(1, 0, 0)) -> Plane:
    """Plane at origin whose normal is z_dir; x axis = x_hint projected (fallbacks when parallel)."""
    z = np.asarray(z_dir, float)
    z /= np.linalg.norm(z)
    x = np.asarray(x_hint, float)
    x = x - z * x.dot(z)
    if np.linalg.norm(x) < 1e-6:
        x = np.array([0.0, 1.0, 0.0]) - z * z[1]
        if np.linalg.norm(x) < 1e-6:
            x = np.array([0.0, 0.0, 1.0]) - z * z[2]
    x /= np.linalg.norm(x)
    return Plane(origin=tuple(map(float, origin)), x_dir=tuple(x), z_dir=tuple(z))


def loc_from_matrix(M) -> Location:
    """4x4 (mm) -> build123d Location."""
    from OCP.gp import gp_Trsf
    M = np.asarray(M, float)
    t = gp_Trsf()
    t.SetValues(*M[0, :4], *M[1, :4], *M[2, :4])
    return Location(t)


def matrix_from_loc(loc: Location) -> np.ndarray:
    t = loc.wrapped.Transformation()
    M = np.eye(4)
    for r in range(3):
        for c in range(4):
            M[r, c] = t.Value(r + 1, c + 1)
    return M


def frame_matrix(origin, z_dir, x_hint=(1, 0, 0)) -> np.ndarray:
    p = plane_z(origin, z_dir, x_hint)
    M = np.eye(4)
    M[:3, 0] = tuple(p.x_dir)
    M[:3, 1] = tuple(p.y_dir)
    M[:3, 2] = tuple(p.z_dir)
    M[:3, 3] = origin
    return M


def mirror_y_matrix() -> np.ndarray:
    return np.diag([1.0, -1.0, 1.0, 1.0])


# ------------------------------------------------------------------------------------------------ primitives
def rod(p0, p1, r: float) -> Solid:
    """Cylinder of radius r from p0 to p1."""
    p0, p1 = np.asarray(p0, float), np.asarray(p1, float)
    d = p1 - p0
    L = float(np.linalg.norm(d))
    return Solid.make_cylinder(r, L, plane_z(p0, d))


def cyl(r, h, origin=(0, 0, 0), axis=(0, 0, 1)) -> Solid:
    return Solid.make_cylinder(r, h, plane_z(origin, axis))


def cone(r0, r1, h, origin=(0, 0, 0), axis=(0, 0, 1)) -> Solid:
    return Solid.make_cone(r0, r1, h, plane_z(origin, axis))


def sphere(r, c=(0, 0, 0)) -> Solid:
    return Pos(*c) * Sphere(r)


def ellipsoid(c, axes, z_dir=(0, 0, 1), x_hint=(1, 0, 0)) -> Solid:
    """Ellipsoid with semi-axes (a, b, c) along the local x, y, z of the frame (origin c, z along z_dir)."""
    from OCP.gp import gp_GTrsf, gp_Mat
    from OCP.BRepBuilderAPI import BRepBuilderAPI_GTransform
    g = gp_GTrsf()
    g.SetVectorialPart(gp_Mat(axes[0], 0, 0, 0, axes[1], 0, 0, 0, axes[2]))
    e = Solid(BRepBuilderAPI_GTransform(Sphere(1.0).solids()[0].wrapped, g, True).Shape()).solids()[0]
    return loc_from_matrix(frame_matrix(c, z_dir, x_hint)) * e


def limb(p0, p1, r0, r1) -> Solid:
    """Tapered round limb from p0 (radius r0) to p1 (radius r1) with spherical ends (figure arms, legs)."""
    p0, p1 = np.asarray(p0, float), np.asarray(p1, float)
    d = p1 - p0
    return cone(r0, r1, float(np.linalg.norm(d)), tuple(p0), tuple(d)) + sphere(r0, tuple(p0)) + sphere(r1, tuple(p1))


def rbox(lx, ly, lz, r=0.0, c=(0, 0, 0), r_all=0.0):
    """Box centred at c, vertical edges rounded by r (and all edges by r_all)."""
    b = Box(lx, ly, lz)
    r = min(r, 0.49 * min(lx, ly))
    if r > 0.05:
        b = fillet(b.edges().filter_by(Axis.Z), r)
    if r_all > 0:
        b = fillet(b.edges(), r_all)
    return Pos(*c) * b


def revolve_profile(pts_rz, axis_origin=(0, 0, 0), axis_dir=(0, 0, 1)) -> Solid:
    """Solid of revolution from a closed (r, z) profile, revolved about the given axis."""
    face = make_face(Polyline(*[(float(r), 0.0, float(z)) for r, z in pts_rz], close=True))
    s = revolve(face, Axis.Z)
    M = frame_matrix(axis_origin, axis_dir)
    return loc_from_matrix(M) * s


def revolve_spline(pts_rz, axis_origin=(0, 0, 0), axis_dir=(0, 0, 1)) -> Solid:
    """Revolve a profile given as a list of segments: ('l', [(r,z),...]) polyline or ('s', [(r,z),...]) spline."""
    edges = []
    for kind, seg in pts_rz:
        p3 = [(float(r), 0.0, float(z)) for r, z in seg]
        if kind == "s":
            edges.append(Spline(*p3))
        else:
            edges += Polyline(*p3).edges()
    w = Wire(edges)
    if (w.start_point() - w.end_point()).length > 1e-6:
        edges += Polyline(w.end_point(), w.start_point()).edges()
        w = Wire(edges)
    s = revolve(make_face(w), Axis.Z)
    return loc_from_matrix(frame_matrix(axis_origin, axis_dir)) * s


def prism(pts2d, h, plane: Plane | None = None, z0=0.0, fillet_r=0.0) -> Solid:
    """Extrude a closed 2D polygon (x, y) by h along the plane normal (starting at z0)."""
    plane = plane or Plane.XY
    face = make_face(Polyline(*[(float(x), float(y), 0.0) for x, y in pts2d], close=True))
    s = extrude(face, h)
    if fillet_r > 0:
        try:
            s = fillet(s.edges().filter_by(Axis.Z), fillet_r)
        except Exception:
            pass
    return plane.location * (Pos(0, 0, z0) * s)


def prism_spline(pts2d, h, plane: Plane | None = None, z0=0.0) -> Solid:
    """Extrude a closed periodic spline through pts2d."""
    plane = plane or Plane.XY
    sp = Spline(*[(float(x), float(y), 0.0) for x, y in pts2d], periodic=True)
    s = extrude(make_face(Wire([sp])), h)
    return plane.location * (Pos(0, 0, z0) * s)


def slot2d(p0, p1, r, n=12):
    """Stadium outline between 2D points p0 and p1 (radius r) as polygon points."""
    p0, p1 = np.asarray(p0, float), np.asarray(p1, float)
    d = p1 - p0
    a = math.atan2(d[1], d[0])
    pts = []
    for i in range(n + 1):
        t = a - math.pi / 2 - math.pi * i / n
        pts.append(p0 + r * np.array([math.cos(t), math.sin(t)]))
    for i in range(n + 1):
        t = a + math.pi / 2 - math.pi * i / n
        pts.append(p1 + r * np.array([math.cos(t), math.sin(t)]))
    return pts


def round_poly(pts2d, r, n=6):
    """Polygon with each corner replaced by a circular fillet of radius r (approximated by n points)."""
    P = [np.asarray(p, float) for p in pts2d]
    out = []
    m = len(P)
    for i in range(m):
        a, b, c = P[i - 1], P[i], P[(i + 1) % m]
        u, v = a - b, c - b
        lu, lv = np.linalg.norm(u), np.linalg.norm(v)
        u, v = u / lu, v / lv
        ang = math.acos(max(-1.0, min(1.0, float(u.dot(v)))))
        if ang < 1e-3 or ang > math.pi - 1e-3:
            out.append(b)
            continue
        t = min(r / math.tan(ang / 2), 0.45 * lu, 0.45 * lv)
        rr = t * math.tan(ang / 2)
        p0, p1 = b + u * t, b + v * t
        bis = (u + v) / np.linalg.norm(u + v)
        ctr = b + bis * (rr / math.sin(ang / 2))
        a0 = math.atan2(*(p0 - ctr)[::-1])
        a1 = math.atan2(*(p1 - ctr)[::-1])
        da = (a1 - a0 + math.pi) % (2 * math.pi) - math.pi
        for k in range(n + 1):
            t_ = a0 + da * k / n
            out.append(ctr + rr * np.array([math.cos(t_), math.sin(t_)]))
    return out


def tube_through(points, r) -> Solid:
    """Swept circular tube along a spline through 3D points (wires, cables). Callers give short straight first /
    last segments so the ends sit (near) square on what they plug into. (Forcing end tangents on the spline makes
    sweeps whose B-rep distance queries stall, so it is not done.)"""
    P = [np.asarray(p, float) for p in points]
    keep = [P[0]]
    for p in P[1:]:
        if np.linalg.norm(p - keep[-1]) >= 2.0 * r or p is P[-1]:
            keep.append(p)
    if len(keep) > 2 and np.linalg.norm(keep[-1] - keep[-2]) < 2.0 * r:
        del keep[-2]          # close points make the interpolating spline loop
    P = keep
    path = Spline(*[tuple(p) for p in P])
    poly = sum(np.linalg.norm(b - a) for a, b in zip(P[:-1], P[1:]))
    if path.length > 1.25 * poly:
        raise ValueError(f"tube_through: spline overshoots ({path.length:.0f} vs polyline {poly:.0f} mm)")
    d = path.tangent_at(0)
    prof = plane_z(tuple(path.start_point()), tuple(d))
    circ = Wire([Edge.make_circle(r, prof)])
    return sweep(make_face(circ), path, transition=Transition.ROUND)


def tube_polyline(points, r, bend_r=None) -> Solid:
    """Cable along a polyline through 3D points: straight cylinders joined by torus bends of radius bend_r (default
    3 x r, reduced where the segments are short). Analytic faces only, so B-rep distance queries stay fast (spline
    sweeps made the pairwise audit stall)."""
    P = [np.asarray(p, float) for p in points]
    keep = [P[0]]
    for p in P[1:]:
        if np.linalg.norm(p - keep[-1]) > 1e-6:
            keep.append(p)
    P = keep
    R0 = 3.0 * r if bend_r is None else bend_r
    starts, ends, bends = [P[0]], [], []
    for k in range(1, len(P) - 1):
        u = P[k] - P[k - 1]
        v = P[k + 1] - P[k]
        lu, lv = np.linalg.norm(u), np.linalg.norm(v)
        u, v = u / lu, v / lv
        c = float(np.clip(u @ v, -1.0, 1.0))
        th = math.acos(c)
        if th < 1e-3:
            ends.append(P[k])
            starts.append(P[k])
            continue
        t_max = 0.49 * min(lu if k == 1 else lu / 2, lv if k == len(P) - 2 else lv / 2)
        R = min(R0, t_max / math.tan(th / 2))
        R = max(R, 1.05 * r)
        t = R * math.tan(th / 2)
        A, B = P[k] - u * t, P[k] + v * t
        n = v - u * c
        n /= np.linalg.norm(n)
        C = A + n * R
        z = np.cross(u, v)
        z /= np.linalg.norm(z)
        x = (A - C) / R
        bends.append(Solid.make_torus(R, r, Plane(origin=tuple(C), x_dir=tuple(x), z_dir=tuple(z)), 0, 360, math.degrees(th)))
        ends.append(A)
        starts.append(B)
    ends.append(P[-1])
    pieces = [rod(a, b, r) for a, b in zip(starts, ends) if np.linalg.norm(b - a) > 1e-3] + bends
    out = pieces[0]
    if len(pieces) > 1:
        out = out.fuse(*pieces[1:]).clean()
    sols = out.solids()
    return sols[0] if len(sols) == 1 else out


def spring(od, wire_d, length, turns, closed_ends=True) -> Solid:
    """Helical compression spring along +z from z=0 to z=length (mean dia od - wire_d)."""
    R = (od - wire_d) / 2
    pitch = (length - wire_d) / turns
    h = Helix(pitch=pitch, height=length - wire_d, radius=R)
    prof = plane_z(tuple(h.start_point()), tuple(h.tangent_at(0)))
    s = sweep(make_face(Wire([Edge.make_circle(wire_d / 2, prof)])), h, is_frenet=True)
    return Pos(0, 0, wire_d / 2) * s


# ------------------------------------------------------------------------------------------------ gears
def involute_outline(module, z, pa=PR.GEAR_PA, backlash=0.05, n_flank=7, n_tip=3, n_root=3, profile_shift=0.0):
    """2D outline points of an external involute spur gear (closed, CCW)."""
    rp = module * z / 2
    rb = rp * math.cos(pa)
    ra = rp + module * (1 + profile_shift)
    rf = max(rp - 1.25 * module + module * profile_shift, 0.5)
    inv = lambda a: math.tan(a) - a
    # half tooth angle at the pitch circle (thinned by backlash/2 per flank)
    s = math.pi * module / 2 + 2 * profile_shift * module * math.tan(pa) - backlash
    half = s / (2 * rp) + inv(pa)
    pts = []
    pitch_ang = 2 * math.pi / z
    for k in range(z):
        c = k * pitch_ang
        # rising flank (right side, angle c - half + inv(phi))
        r0 = max(rb, rf)
        flank = []
        for i in range(n_flank + 1):
            r = r0 + (ra - r0) * (i / n_flank) ** 1.3
            phi = math.acos(min(1.0, rb / r))
            flank.append((r, inv(phi)))
        left = [(r, c - half + t) for r, t in flank]           # from root up
        right = [(r, c + half - t) for r, t in reversed(flank)]  # from tip down
        # root arc from previous tooth to this tooth's left flank start
        a_start = c - pitch_ang + half - flank[0][1]
        a_end = c - half + flank[0][1]
        for i in range(1, n_root):
            a = a_start + (a_end - a_start) * i / n_root
            pts.append((rf * math.cos(a), rf * math.sin(a)))
        if r0 > rf:
            pts.append((rf * math.cos(left[0][1]), rf * math.sin(left[0][1])))
        for r, a in left:
            pts.append((r * math.cos(a), r * math.sin(a)))
        a0, a1 = left[-1][1], right[0][1]
        for i in range(1, n_tip):
            a = a0 + (a1 - a0) * i / n_tip
            pts.append((ra * math.cos(a), ra * math.sin(a)))
        for r, a in right:
            pts.append((r * math.cos(a), r * math.sin(a)))
        if r0 > rf:
            pts.append((rf * math.cos(right[-1][1]), rf * math.sin(right[-1][1])))
    return pts


def spur_gear(module, z, width, bore=0.0, hub=None) -> Solid:
    """Spur gear along +z (0..width). hub = (dia, length) extra boss on +z side."""
    s = prism(involute_outline(module, z), width)
    if hub:
        s = s + cyl(hub[0] / 2, hub[1], (0, 0, width))
    if bore:
        s = s - cyl(bore / 2, width + (hub[1] if hub else 0) + 2, (0, 0, -1))
    return s


def bevel_gear(module, z, z_mate, face_w, bore=0.0, back_t=2.0) -> Solid:
    """Straight bevel gear (axis +z, teeth on the +z side, apex on +z). Back cone face at z=0 is the outer pitch
    circle plane. Ruled loft of the involute outline at the heel and at the toe (scaled toward the apex)."""
    gamma = math.atan2(z, z_mate)                  # pitch cone angle
    rp = module * z / 2
    A = rp / math.sin(gamma)                        # cone distance
    k = (A - face_w) / A
    h_apex = rp / math.tan(gamma)
    outline = involute_outline(module, z, n_flank=5, n_tip=2, n_root=2)
    heel = Wire(Polyline(*[(x, y, 0.0) for x, y in outline], close=True).edges())
    dz = (1 - k) * h_apex
    toe = Wire(Polyline(*[(x * k, y * k, dz) for x, y in outline], close=True).edges())
    teeth = loft([make_face(heel), make_face(toe)], ruled=True)
    body_r = rp - 1.25 * module
    back = cyl(body_r + 0.2, back_t, (0, 0, -back_t))
    s = teeth + back
    if bore:
        s = s - cyl(bore / 2, back_t + dz + 2, (0, 0, -back_t - 1))
    return s


# ------------------------------------------------------------------------------------------------ hardware
def safe_cut(a, b, tol=1e-3):
    """a - b, checked: OCCT occasionally returns an inverted or empty result when cutting a large spline shell
    (seen on a body joint spot face). Retry with a fuzzy boolean, then with the tool nudged 0.01 mm; raise if all
    fail rather than pass on a broken solid."""
    from OCP.BRepAlgoAPI import BRepAlgoAPI_Cut

    def ok(r):
        v = r.volume if r is not None and r.wrapped is not None else -1.0
        # (volume of a large trimmed spline shell is only good to ~0.5 %: allow 2 % growth, catch inversions)
        return r is not None and r.is_valid and 0.0 < v <= abs(a.volume) * 1.02 + tol

    r = a - b
    if ok(r):
        return r
    if r is not None and r.wrapped is not None:
        rf = r.fix()                   # ShapeFix: repairs tolerance / orientation faults the boolean left
        if ok(rf):
            return rf
    print(f"safe_cut: plain cut failed (valid {r.is_valid if r is not None else None}), retrying fuzzy", flush=True)
    for fuzzy, nudge in ((1e-4, None), (1e-3, None), (1e-4, (0.01, 0.01, 0.01))):
        tool = b.moved(Pos(*nudge)) if nudge else b
        op = BRepAlgoAPI_Cut()
        op.SetFuzzyValue(fuzzy)
        try:
            r = a._bool_op((a,), (tool,), op)
        except Exception:       # noqa: BLE001  (OCCT raises on some failures; try the next variant)
            continue
        if ok(r):
            return r
    raise RuntimeError("boolean cut failed (inverted / empty result)")


def socket_screw(length, d=3.0, head_d=PR.M3_HEAD_D, head_h=PR.M3_HEAD_H) -> Solid:
    """ISO 4762 socket head screw; head on +z side of z=0 (under-head plane), shank along -z."""
    head = revolve_profile([(0, 0), (head_d / 2, 0), (head_d / 2, head_h - 0.3), (head_d / 2 - 0.3, head_h),
                            (0, head_h)])
    sock = prism([(1.25 * math.cos(a), 1.25 * math.sin(a)) for a in np.linspace(0, 2 * math.pi, 7)[:-1]],
                 1.6, z0=head_h - 1.6)
    shank = revolve_profile([(0, 0.01), (d / 2 - 0.0, 0.01), (d / 2, -length + 0.3), (d / 2 - 0.3, -length),
                             (0, -length)])
    return (head - sock) + shank


def csk_screw(length, d=3.0) -> Solid:
    """ISO 10642 countersunk screw; top face at z=0, shank along -z (length incl. head)."""
    hh = (PR.M3_CSK_D - d) / 2
    s = revolve_profile([(0, 0), (PR.M3_CSK_D / 2, 0), (d / 2, -hh), (d / 2, -length + 0.3), (d / 2 - 0.3, -length),
                         (0, -length)])
    sock = prism([(1.0 * math.cos(a), 1.0 * math.sin(a)) for a in np.linspace(0, 2 * math.pi, 7)[:-1]], 1.4, z0=-1.4)
    return s - sock


def hex_nut(af=PR.M3_NUT_AF, h=PR.M3_NUT_H, d=3.0) -> Solid:
    r = af / math.sqrt(3)
    n = prism([(r * math.cos(a), r * math.sin(a)) for a in np.linspace(0, 2 * math.pi, 7)[:-1]], h)
    n = n & revolve_profile([(0, 0), (af / 2 + 0.1, 0), (r, 0.4), (r, h - 0.4), (af / 2 + 0.1, h), (0, h)])
    return n - cyl(d / 2, h + 2, (0, 0, -1))


def ball_stud(shank_l=5.0, neck=1.5, ball_d=PR.BALL_D) -> Solid:
    """M3 ball stud: thread along -z from the collar underside (z=0), hex collar, neck, ball centre at
    z = BALL_FLANGE_H + neck + ball_d/2. Returns solid; use ball_stud_height() for the centre height."""
    r = PR.BALL_FLANGE_D / math.sqrt(3)
    collar = prism([(r * math.cos(a), r * math.sin(a)) for a in np.linspace(0, 2 * math.pi, 7)[:-1]], PR.BALL_FLANGE_H)
    zc = PR.BALL_FLANGE_H + neck + ball_d / 2
    neck_s = cyl(1.4, neck + 0.6, (0, 0, PR.BALL_FLANGE_H - 0.1))
    ball = sphere(ball_d / 2, (0, 0, zc))
    shank = revolve_profile([(0, 0.01), (1.5, 0.01), (1.5, -shank_l + 0.3), (1.2, -shank_l), (0, -shank_l)])
    return collar + neck_s + ball + shank


def ball_stud_height(neck=1.5, ball_d=PR.BALL_D):
    return PR.BALL_FLANGE_H + neck + ball_d / 2


def bearing(d, D, B) -> Solid:
    """Shielded ball bearing along +z (0..B): outer ring, shield recess, inner ring."""
    rim = (D - d) / 2
    prof = [(d / 2, 0.15), (d / 2 + 0.15, 0), (d / 2 + rim * 0.28, 0), (d / 2 + rim * 0.28, 0.25),
            (D / 2 - rim * 0.28, 0.25), (D / 2 - rim * 0.28, 0), (D / 2 - 0.15, 0), (D / 2, 0.15),
            (D / 2, B - 0.15), (D / 2 - 0.15, B), (D / 2 - rim * 0.28, B), (D / 2 - rim * 0.28, B - 0.25),
            (d / 2 + rim * 0.28, B - 0.25), (d / 2 + rim * 0.28, B), (d / 2 + 0.15, B), (d / 2, B - 0.15)]
    return revolve_profile(prof)


def hinge_pin(length, d=PR.HINGE_PIN_D) -> Solid:
    """3 mm steel hinge pin along +z (0..length), chamfered ends with e-clip grooves."""
    c = 0.3
    g = 0.25
    prof = [(0, 0), (d / 2 - c, 0), (d / 2, c), (d / 2, 1.0), (d / 2 - g, 1.0), (d / 2 - g, 1.6), (d / 2, 1.6),
            (d / 2, length - 1.6), (d / 2 - g, length - 1.6), (d / 2 - g, length - 1.0), (d / 2, length - 1.0),
            (d / 2, length - c), (d / 2 - c, length), (0, length)]
    return revolve_profile(prof)


def ball_cup(length_to_end=PR.BALL_CUP_LEN, od=PR.BALL_CUP_OD) -> Solid:
    """Moulded ball cup (rod end): ball centre at the origin, threaded boss along +z (rod side)."""
    head = sphere(od / 2) & Pos(0, 0, 0) * Box(od + 1, 5.6, od + 1)
    boss = cone(3.2, 2.5, length_to_end - 1.0, (0, 0, 1.0))
    s = head + boss
    s = s - sphere(PR.BALL_D / 2 + 0.05)
    s = s - cyl(PR.BALL_D / 2 * 0.8, 3.5, (0, -3.5, 0), (0, 1, 0))
    s = s - cyl(PR.TURNBUCKLE_D / 2, 5.01, (0, 0, length_to_end - 5.0))     # M3 thread for the turnbuckle
    return s
