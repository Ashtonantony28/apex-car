"""RC body shell: the full car's body at 1:10, lofted from the car's own body lines (car.cad.body_lines, the same
sections car.cad.body.body_solid lofts) with fewer stations and points so the 1:10 shell stays light enough for the
pairwise audit (the audit checks it against car.cad.body.body_solid(scale=0.1) within 1 %). When the car body
lines are not available it falls back to a PROVISIONAL coupe loft at the spec's 1:10 dimensions (reported).

The shell is BODY_WALL thick, open underneath (the car's floor opening, scaled), its wheel arches are cut with the
car's arch cutters (scaled) and with the RC tyres' swept envelope (full lock x full bump) grown by
BODY_ARCH_CLEAR, and it is split into BODY_SECTIONS printable sections. Each joint has an internal lip (the key,
2.4 mm behind the skin, fused to the rear section, reaching JOINT_LIP into the front one) and four M3 screws with
nuts. Four 6 mm nylon body posts on the shock-tower bridges carry it, each held by an R-clip."""
from __future__ import annotations

import math
from functools import lru_cache

import numpy as np
from build123d import Axis, Box, Compound, Kind, Pos, Wire, Spline, loft, make_face, Solid, Polygon

from . import chassis as C
from . import kin
from . import lib
from . import params as PR

POST_D = 6.0               # standard 1:10 body post (nylon, 6 mm, typ.)
POST_ABOVE = 6.0           # post length above the body skin (R-clip hole 2.5 mm below its top)
RCLIP_WIRE = 1.0           # R-clip spring wire (typ. 1.0 mm)
SILL_Z = 14.0              # body bottom edge (side skirt) above the ground (car sill x 0.1 is 13.1)
JOINT_LIP = 7.0            # lip overlap on each side of a joint plane
SEAT_DEPTH = 0.3           # spot-face depth of the joint screw head / nut seats
LOFT_MID = 20              # mid-body loft stations (car loft: 46; volume stays within 0.2 % of the car body x 0.1)
LOFT_HALF_PTS = 17         # samples per half section (car: 49)
SCALE = 0.1


def _bl():
    try:
        from car.cad import body_lines as BL   # noqa
        BL.station_list, BL.x_of_s, BL.section   # the API this module relies on
        return BL
    except Exception:
        return None


def _car_params():
    try:
        from car.cad import params as CP   # noqa
        return CP
    except Exception:
        return None


def source() -> str:
    if _bl() is not None:
        return "car.cad.body_lines (car body sections) re-lofted at 1:10"
    return "PROVISIONAL rc.cad.body loft (car body lines not available)"


# ------------------------------------------------------------------------------------------------ car body loft
def _car_loft(inset_mm: float):
    """Loft of the car's body sections at 1:10, inset by inset_mm (of the 1:10 part)."""
    from OCP.BRepOffsetAPI import BRepOffsetAPI_ThruSections
    BL = _bl()
    k = SCALE * PR.MM                       # body lines are in metres (car scale)
    st = BL.station_list(LOFT_MID)
    if inset_mm > 0:                        # the inner skins stop short of the run-out tips (as the car does)
        cp = _car_params()
        e = cp.INNER_SKIN_END if cp is not None else 0.35
        st = [s for s in st if BL.NOSE_CLOSE * e <= s <= 1.0 - BL.TAIL_CLOSE * e]
    b = BRepOffsetAPI_ThruSections(True, False, 1e-3)
    for s in st:
        x = BL.x_of_s(s)
        sec = BL.section(x, n_half=LOFT_HALF_PTS, inset=inset_mm / k) * k
        b.AddWire(Wire([Spline(*[(x * k, q[0], q[1]) for q in sec], periodic=True)]).wrapped)
    b.CheckCompatibility(False)
    b.Build()
    return Solid(b.Shape())


def _car_cutters():
    """Car floor opening and car wheel arches, scaled to 1:10 (same construction as car.cad.body)."""
    cp, BL = _car_params(), _bl()
    out = []
    try:
        from apex import spec as S
        from car.cad import body as CB
        x0, x1 = (v * SCALE for v in cp.UNDERSIDE_X)
        xs = np.linspace(x0, x1, 40)
        w = [BL.half_section(x / SCALE / PR.MM, 49)[:, 0].max() * PR.MM * SCALE - cp.UNDERSIDE_INSET * SCALE for x in xs]
        pts = [(x, y) for x, y in zip(xs, w)] + [(x, -y) for x, y in zip(xs[::-1], w[::-1])]
        out.append(Solid.extrude(Pos(0, 0, -10.0) * Polygon(*pts, align=None).face(), (0, 0, cp.UNDERSIDE_TOP_Z * SCALE + 10.0)))
        for axle in ("front", "rear"):
            wc = S.hardpoints("car", axle)["wheel_centre"] * PR.MM * SCALE
            r = CB.arch_radius(axle) * SCALE
            for sg in (1.0, -1.0):
                y0 = sg * cp.ARCH_INNER_Y * SCALE
                out.append(lib.cyl(r, 50.0, (wc[0], y0, wc[2]), (0, sg, 0)))
                out.append(_box(wc[0] - r, wc[0] + r, min(y0, y0 + sg * 50), max(y0, y0 + sg * 50), -5.0, wc[2]))
    except Exception:
        pass
    return out


def _box(x0, x1, y0, y1, z0, z1):
    return Pos((x0 + x1) / 2, (y0 + y1) / 2, (z0 + z1) / 2) * Box(x1 - x0, y1 - y0, z1 - z0)


# ------------------------------------------------------------------------------------------------ provisional
def _stations():
    """(x, z_top, half_width, n) stations of the provisional coupe, scaled to the spec dimensions."""
    p = PR.params()
    from apex import spec as S
    x_nose = S.car()["dimensions"]["front_overhang"] * PR.MM * SCALE
    x_tail = x_nose - p.body_l
    H, Wh = p.body_h, p.body_w / 2
    f = lambda u: x_nose + (x_tail - x_nose) * u       # u: 0 nose .. 1 tail
    tab = [(0.000, 0.36, 0.55, 3.0), (0.025, 0.42, 0.80, 3.2), (0.10, 0.52, 0.96, 3.6), (0.20, 0.63, 1.00, 3.6),
           (0.31, 0.68, 0.99, 3.4), (0.41, 0.84, 0.96, 2.6), (0.50, 0.985, 0.94, 2.3), (0.60, 1.00, 0.95, 2.3),
           (0.70, 0.91, 0.98, 2.5), (0.80, 0.79, 1.00, 2.9), (0.90, 0.71, 0.97, 3.2), (0.97, 0.64, 0.88, 3.2),
           (1.00, 0.56, 0.66, 3.0)]
    return [(f(u), hf * H, wf * Wh, n) for u, hf, wf, n in tab]


def _section(x, zt, a, n, off=0.0, npts=16):
    zc = SILL_Z + 16.0
    b_top = zt - zc - off
    b_bot = zc - (SILL_Z - 8.0) - off
    a = a - off
    pts = []
    for k in range(npts):
        t = 2 * math.pi * k / npts
        c, s = math.cos(t), math.sin(t)
        y = a * math.copysign(abs(c) ** (2.0 / n), c)
        z = zc + (b_top if s > 0 else b_bot) * math.copysign(abs(s) ** (2.0 / n), s)
        pts.append((x, y, z))
    return Wire([Spline(*pts, periodic=True)])


def _prov_loft(off=0.0):
    st = _stations()
    secs = []
    for i, (x, zt, a, n) in enumerate(st):
        xx = x - off if i == 0 else (x + off if i == len(st) - 1 else x)
        secs.append(make_face(_section(xx, zt, a, n, off)))
    return loft(secs, ruled=False)


@lru_cache(maxsize=None)
def outer_inner():
    """(outer skin solid, inner skin solid, lip inner solid)."""
    if _bl() is not None:
        try:
            return _car_loft(0.0), _car_loft(PR.BODY_WALL), _car_loft(PR.BODY_WALL + PR.BODY_FLANGE_T)
        except Exception:
            pass
    return _prov_loft(0.0), _prov_loft(PR.BODY_WALL), _prov_loft(PR.BODY_WALL + PR.BODY_FLANGE_T)


def reference_solid():
    """car.cad.body.body_solid(scale=0.1, arches=False) for the 1 % check (None if unavailable)."""
    try:
        from car.cad import body as CB
        return CB.body_solid(scale=SCALE, arches=False)
    except Exception:
        return None


# ------------------------------------------------------------------------------------------------ arches
def tyre_sweep(clear=PR.BODY_ARCH_CLEAR):
    """Tyre envelope grown by `clear` at every steer x full-bump pose (all four wheels), one solid per pose."""
    p = PR.params()
    R, w = p.wheel_r + clear, p.wheel_w + 2 * clear
    env = lib.revolve_spline([("l", [(0.0, -w / 2), (R - 4.0, -w / 2)]),
                              ("s", [(R - 4.0, -w / 2), (R - 0.6, -w / 2 + 0.8), (R, -w / 2 + 4.0)]),
                              ("l", [(R, -w / 2 + 4.0), (R, w / 2 - 4.0)]),
                              ("s", [(R, w / 2 - 4.0), (R - 0.6, w / 2 - 0.8), (R - 4.0, w / 2)]),
                              ("l", [(R - 4.0, w / 2), (0.0, w / 2)])])
    lock = kin.rack_lock()
    out = []
    for cn, (axle, side) in {"FL": ("front", "left"), "FR": ("front", "right"), "RL": ("rear", "left"), "RR": ("rear", "right")}.items():
        h = p.hp[axle]
        W = h["wheel_centre"] * np.array([1, 1 if side == "left" else -1, 1])
        racks = np.linspace(-lock, lock, PR.SWEEP_STEER_N) if axle == "front" else [0.0]   # the audit's sweep poses
        base = lib.loc_from_matrix(lib.frame_matrix(W, (0, 1, 0))) * env
        for r in racks:
            T = kin.upright_T(axle, side, h["travel_bump"], r)   # full bump: the fender side of the sweep
            out.append(base.moved(lib.loc_from_matrix(T)))
    return out


# ------------------------------------------------------------------------------------------------ body
def post_positions():
    """(x, y, z_base) of the four body posts (on the tower bridges)."""
    out = []
    for axle in ("front", "rear"):
        tw, info = C.tower(axle)
        for sg in (1, -1):
            out.append((info["xc"], sg * 30.0, info["z_br1"]))
    return out


def _hits(solid, p, d):
    """Points where the line p + t d crosses the solid's faces."""
    from OCP.IntCurvesFace import IntCurvesFace_ShapeIntersector
    from OCP.gp import gp_Dir, gp_Lin, gp_Pnt
    it = IntCurvesFace_ShapeIntersector()
    it.Load(solid.wrapped, 1e-6)
    it.Perform(gp_Lin(gp_Pnt(*map(float, p)), gp_Dir(*map(float, d))), -1e6, 1e6)
    return [np.array([it.Pnt(i).X(), it.Pnt(i).Y(), it.Pnt(i).Z()]) for i in range(1, it.NbPnt() + 1)]


def _skin_z(solid, x, y):
    """Top of the body skin above (x, y): highest crossing of a vertical line."""
    return max(q[2] for q in _hits(solid, (x, y, 0.0), (0, 0, 1)))


def _skin_y(solid, x, z, sg):
    """Outer skin side at (x, z) on side sg: furthest crossing of a lateral line."""
    return max(sg * q[1] for q in _hits(solid, (x, 0.0, z), (0, 1, 0))) * sg


VENT_SLOTS = 5             # fan intake louvre in the roof above the 30 mm board fan (rc/ecad parts.yaml `fan`)
VENT_SLOT_W = 3.2
VENT_PITCH = 5.6           # 5 x 3.2 slots on 5.6: 16 mm^2 x 5 x ~8 = ~400 mm^2, > the fan's 28 mm bore annulus


def fan_vent():
    """Vertical slot cutters through the roof over the board fan: the fan draws from above through these and
    blows down onto the power stage; the exhaust leaves sideways over the board edges and out of the open
    underside / wheel arches."""
    from . import chassis as C
    f0 = C.fan_mount_dims()["f0"]
    L = 26.0
    out = []
    for k in range(VENT_SLOTS):
        y = f0[1] + (k - (VENT_SLOTS - 1) / 2) * VENT_PITCH
        out.append(lib.prism(lib.slot2d((f0[0] - L / 2, y), (f0[0] + L / 2, y), VENT_SLOT_W / 2), 300.0,
                             z0=C.fan_mount_dims()["z_top"] + 20.0))
    return out


# ------------------------------------------------------------------------------------------------ scale details
# Lamp lenses, grille and mirrors come from the car's own detail parameters (car.cad.params, full-size mm) x SCALE,
# so the RC body carries the same lamp shapes and positions as the Apex GT. The lenses and the grille insert are cut
# out of the shell and printed as separate parts (clear / red translucent PETG, black PETG mesh) that drop into the
# openings and are glued along the cut edges.
GRILLE_HOLE = 2.2          # grille mesh: diamond hole across flats (mm, 1:10 part)
# diamond pitch (row-to-row stagger P/2, P/2): bar between diagonal neighbours = P / sqrt 2 - hole = min_wall + 0.2
# (3.6 left 0.35 mm bars)
GRILLE_PITCH = math.sqrt(2) * (GRILLE_HOLE + PR.params().min_wall + 0.2)
GRILLE_DEPTH = 30.0        # cutter length along x from the nose tip (reaches through the fascia)
LAMP_CUT_H = 60.0          # vertical extent of the headlamp cutter above the nose (car extrudes 500 mm full size)
GLASS_MARGIN = 2.0         # glazing cutters stop 2 mm inside the car's glass seams (1:10 pillars stay printable)
MIRROR_STALK_R = 1.6       # 1:10 mirror stalk radius (car stalk 44 x 17 mm ellipse is too thin to print at 1:10)
MIRROR_GLASS_T = 0.5       # self-adhesive acrylic mirror disc in the head pocket (bought)


def _details_cutters():
    """[(name, cutter, material)] of the lamp lenses and the grille opening (1:10, vehicle frame, mm)."""
    cp = _car_params()
    if cp is None:
        return []
    from build123d import Face
    k = SCALE
    out = []
    from apex import spec as S
    x_nose = S.car()["dimensions"]["front_overhang"] * PR.MM * k
    cx, cy = (v * k for v in cp.HEADLAMP_C)
    a, b = (v * k for v in cp.HEADLAMP_AB)
    z0 = 380.0 * k                              # car headlamp cutter base (car.cad.body._nose_pieces)
    for sd, sg in (("L", 1.0), ("R", -1.0)):
        ang = np.linspace(0, 2 * np.pi, 40, endpoint=False)
        w = Wire([Spline(*[(cx + a * np.cos(t), sg * (cy + b * np.sin(t)), z0) for t in ang], periodic=True)])
        out.append((f"body_headlamp_{sd}", Solid.extrude(Face(w), (0, 0, LAMP_CUT_H)), "lens_clear"))
    (y0, y1), (za, zb) = ((v * k for v in cp.TAIL_LAMP_Y), (v * k for v in cp.TAIL_LAMP_Z))
    x_tail = x_nose - S.car()["dimensions"]["overall_length"] * PR.MM * k
    for sd, sg in (("L", 1.0), ("R", -1.0)):
        out.append((f"body_taillamp_{sd}", lib.rbox(40.0, y1 - y0, zb - za, r=min(2.0, (zb - za) / 2 - 0.2),
                                                   c=(x_tail + 10.0, sg * (y0 + y1) / 2, (za + zb) / 2)), "lens_red"))
    # glazing: windscreen and backlight cut in plan view inside the side/top seam (A/C pillars and cant rails stay),
    # side glass cut in side view from the car's SIDE_GLASS outline. Printed in clear PETG, tinted in the render.
    from car.cad import body as CB
    gm = GLASS_MARGIN / k
    for nm, (xa_, xb_) in (("body_windscreen", (cp.SCUTTLE_X, cp.ROOF_X[0])), ("body_backlight", (cp.ROOF_X[1], cp.BACKLIGHT_X))):
        x0g, x1g = xa_ * k - GLASS_MARGIN, xb_ * k + GLASS_MARGIN
        seam = [(x * k, y * k) for x, y in CB.seam_xy(-gm, 20.0) if xb_ + gm + 1.0 < x < xa_ - gm - 1.0]
        seam = [(x0g, seam[0][1])] + seam + [(x1g, seam[-1][1])]
        pts = seam + [(x, -y) for x, y in seam[::-1]]
        out.append((nm, lib.prism(pts, 100.0, z0=CB.belt_z(xa_) * k), "glass_tint"))
    from build123d import Plane, offset
    xz = Plane(origin=(0, 0, 0), x_dir=(1, 0, 0), z_dir=(0, -1, 0))      # local (x, y) = vehicle (x, z)
    sg_pts = [(x * k, (z if z else CB.belt_z(x)) * k) for x, z in cp.SIDE_GLASS]
    face = offset(Polygon(*lib.round_poly(sg_pts, 3.0, 4), align=None), amount=-GLASS_MARGIN, kind=Kind.INTERSECTION)
    face = face.faces()[0]
    for sd, sg in (("L", 1.0), ("R", -1.0)):
        ext = Solid.extrude(xz * face, (0, sg * 80.0, 0)).moved(Pos(0, sg * 30.0, 0))
        out.append((f"body_sideglass_{sd}", ext, "glass_tint"))
    gz0, gz1 = (v * k for v in cp.GRILLE_Z)
    gw = cp.GRILLE_HALF_W * k
    out.append(("body_grille", lib.rbox(GRILLE_DEPTH, 2 * gw, gz1 - gz0, r=0.0, c=(x_nose - GRILLE_DEPTH / 2 + 1.0, 0.0,
                                                                                  (gz0 + gz1) / 2)), "grille_black"))
    return out


def _grille_holes(cutter):
    """Diamond-mesh hole cutters (along x) over the grille opening."""
    bb = cutter.bounding_box()
    holes = []
    r = GRILLE_HOLE / math.sqrt(2)
    ny = int((bb.max.Y - bb.min.Y) / GRILLE_PITCH)
    nz = int((bb.max.Z - bb.min.Z) / (GRILLE_PITCH / 2))
    yc, zc = (bb.min.Y + bb.max.Y) / 2, (bb.min.Z + bb.max.Z) / 2
    for j in range(-nz // 2, nz // 2 + 1):
        z = zc + j * GRILLE_PITCH / 2
        off = (GRILLE_PITCH / 2) if j % 2 else 0.0
        for i in range(-ny // 2 - 1, ny // 2 + 2):
            y = yc + i * GRILLE_PITCH + off
            if abs(y - yc) > (bb.max.Y - bb.min.Y) / 2 - 1.6 or abs(z - zc) > (bb.max.Z - bb.min.Z) / 2 - 1.6:
                continue
            pl = lib.plane_z((bb.min.X - 5.0, y, z), (1, 0, 0), (0, 1, 0))
            d = pl * Polygon((r, 0), (0, r), (-r, 0), (0, -r), align=None)
            holes.append(Solid.extrude(d.face() if hasattr(d, "face") else d, (bb.max.X - bb.min.X + 10.0, 0, 0)))
    return holes


def mirrors(outer):
    """[(name, solid, material)] door mirrors (car.cad.params MIRROR_* x SCALE): stalk + ellipsoid head, trimmed to
    the outer skin so the foot sits on it (glued), with the mirror-glass pocket and a bought acrylic disc in it."""
    cp = _car_params()
    if cp is None:
        return []
    from car.cad.body import _ellipsoid as _ell
    out = []
    k = SCALE
    for sd, sg in (("L", 1.0), ("R", -1.0)):
        f = np.array(cp.MIRROR_FOOT) * k * np.array([1.0, sg, 1.0])
        h = np.array(cp.MIRROR_HEAD) * k * np.array([1.0, sg, 1.0])
        f_in = f - (h - f) / np.linalg.norm(h - f) * 6.0         # start inside the skin, trimmed below
        kk = cp.MIRROR_HEAD_SCALE
        R = cp.MIRROR_HEAD_R * k
        head = Pos(*h) * _ell(R, kk)
        small = Pos(*h) * _ell(R * cp.MIRROR_POCKET_INSET, kk)
        xr = h[0] - R * kk[0]
        pd = cp.MIRROR_POCKET * k
        pocket = _box(xr - 1.0, xr + pd, h[1] - 20.0, h[1] + 20.0, h[2] - 20.0, h[2] + 20.0) & small
        m = (lib.rod(f_in, h, MIRROR_STALK_R) + head) - pocket - outer
        m = max(m.solids(), key=lambda q: q.volume)
        glass = _box(xr + pd - MIRROR_GLASS_T, xr + pd, h[1] - 20.0, h[1] + 20.0, h[2] - 20.0, h[2] + 20.0) & small
        out.append((f"body_mirror_{sd}", m, "paint"))
        out.append((f"mirror_glass_{sd}", glass, "chrome"))
    return out


def joint_bolts(outer, lip_in, cuts):
    """[(p_outer, n_out, p_inner)] of the M3 joint screws, two per side per joint, in the key ahead of each cut:
    the skin point, the outward skin normal there (the screw axis) and the lip's inner face on that axis."""
    out = []
    for xj in cuts:
        x = xj + JOINT_LIP / 2
        zt = _skin_z(outer, x, 0.0)
        for sg in (1, -1):
            for zf in (0.3, 0.6):
                z = SILL_Z + 6.0 + zf * (zt - SILL_Z - 6.0)
                y = _skin_y(outer, x, z, sg)
                gx = (_skin_y(outer, x + 1.0, z, sg) - _skin_y(outer, x - 1.0, z, sg)) / 2.0
                gz = (_skin_y(outer, x, z + 1.0, sg) - _skin_y(outer, x, z - 1.0, sg)) / 2.0
                n = sg * np.array([-gx, 1.0, -gz])
                n /= np.linalg.norm(n)
                p = np.array([x, y, z])
                ins = [q for q in _hits(lip_in, p, -n) if (p - q) @ n > 0.5]
                pin = min(ins, key=lambda q: np.linalg.norm(q - p))
                # seats cut SEAT_DEPTH into the skin / lip so the flats are definite (no tangent booleans)
                out.append((p - SEAT_DEPTH * n, n, pin + SEAT_DEPTH * n))
    return out


def _spot_faces(bolts):
    """Flat seats for the screw head (outside the skin) and the nut (inside the lip), plus the clearance hole."""
    out = []
    for p, n, pin in bolts:
        out.append(lib.cyl(PR.M3_CLEAR / 2, 30.0, tuple(p + 15.0 * n), tuple(-n)))
        out.append(lib.cyl(PR.M3_HEAD_D / 2 + 0.4, 6.0, tuple(p), tuple(n)))
        out.append(lib.cyl(PR.M3_NUT_AF / math.sqrt(3) + 0.4, 6.0, tuple(pin), tuple(-n)))
    return out


@lru_cache(maxsize=None)
def shell_parts():
    """(sections list, cuts, info). Shell = outer - inner, floor open, arches cut, lips fused, holes drilled."""
    outer, inner, lip_in = outer_inner()
    big = 1000.0
    below = Pos(0, 0, SILL_Z - big / 2) * Box(big, big, big)
    cutters = _car_cutters() + tyre_sweep()
    shell = (outer - inner) - below
    for ct in cutters:
        shell = shell - ct
    details = []
    for nm, ct, mat in _details_cutters():
        piece = shell & ct
        if piece is not None and not piece.is_valid:
            piece = piece.fix()               # thin skin pieces come out of the common with tolerance faults
        if nm == "body_grille":
            piece = lib.safe_cut(piece, Compound(children=_grille_holes(ct)))   # one boolean, checked
        sols = sorted(piece.solids(), key=lambda q: -q.volume)
        if not sols:
            continue
        details.append((nm, sols[0], mat))
        shell = lib.safe_cut(shell, ct)
    bb = outer.bounding_box()
    x0, x1 = bb.min.X, bb.max.X
    n = PR.BODY_SECTIONS
    cuts = [x1 - (x1 - x0) * k / n for k in range(1, n)]
    bolts = joint_bolts(outer, lip_in, cuts)
    holes = [lib.cyl(POST_D / 2 + 0.05, 200, (x, y, zb)) for (x, y, zb) in post_positions()]
    holes += _spot_faces(bolts)
    holes += fan_vent()
    for h in holes:
        shell = lib.safe_cut(shell, h)        # checked: one spot face once inverted the whole shell
    # lips: band 2.4 mm behind the skin around each joint, above the sill, clear of the arches
    band_all = (inner - lip_in) - below
    for ct in cutters:
        band_all = band_all - ct
    lips = []
    for xj in cuts:
        lip = band_all & (Pos(xj, 0, 100) * Box(2 * JOINT_LIP, big, 400))
        lip = lip & (Pos(0, 0, SILL_Z + 2.0 + big / 2) * Box(big, big, big))
        for h in holes:
            lip = lip - h
        lips.append(lip)
    edges = [x1 + 1] + cuts + [x0 - 1]
    secs = []
    for k in range(n):
        xa, xb = edges[k + 1], edges[k]
        sec = shell & (Pos((xa + xb) / 2, 0, 100) * Box(xb - xa, big, 400))
        if k > 0:                             # lip fused to the section behind the joint, keys into the one ahead
            sec = sec + lib.safe_cut(lips[k - 1], secs[k - 1])     # (trimmed by it: they overlapped 7 mm^3)
        secs.append(sec)
    return secs, cuts, {"x0": x0, "x1": x1, "bolts": bolts, "details": details}


def body_insts():
    from .assembly import Inst
    secs, cuts, info = shell_parts()
    outer, _, _ = outer_inner()
    out = []
    names = ["body_front", "body_mid", "body_rear"] if len(secs) == 3 else [f"body_{k}" for k in range(len(secs))]
    for nm, s in zip(names, secs):
        out.append(Inst(nm, s, "paint", printed=True, print_rot=(0, 0, 0), multi=len(s.solids()) > 1))
    from . import interior as IN
    for nm, sh, mat, printed in IN.parts(outer_inner()[1]):
        if nm == "interior_tub":              # the floor ran through the joint lips (89 mm^3): trim it by the shell
            for s in secs:
                sh = lib.safe_cut(sh, s)
        out.append(Inst(nm, sh, mat, printed=printed, mass_kg=None if printed else IN.MASS_VISOR,
                        bom=None if printed else "visor"))
    for nm, sh, mat in info["details"] + mirrors(outer):
        if nm.startswith("mirror_glass"):
            out.append(Inst(nm, sh, mat, mass_kg=0.0002, bom="mirror_glass"))
        else:
            out.append(Inst(nm, sh, mat, printed=True, print_rot=(0, 0, 0)))
    # joint screws (button head outside) + nuts on the lip
    for k, (p, n, pin) in enumerate(info["bolts"]):
        t = float((p - pin) @ n)
        M = lib.frame_matrix(tuple(p), tuple(n), (1, 0, 0))
        scr = lib.loc_from_matrix(M) * lib.socket_screw(round(t + PR.M3_NUT_H + 1.0, 1))
        out.append(Inst(f"screw_body_joint_{k}", scr, "bolt", density=PR.masses()["steel"], bom="m3_screw"))
        Mn = lib.frame_matrix(tuple(pin - PR.M3_NUT_H * n), tuple(n), (1, 0, 0))
        out.append(Inst(f"nut_body_joint_{k}", lib.loc_from_matrix(Mn) * lib.hex_nut(), "bolt",
                        density=PR.masses()["steel"], bom="m3_nut"))
    # posts: on the bridge (M3 from below into the post), through the skin, R-clip above
    for k, (x, y, zb) in enumerate(post_positions()):
        z_skin = _skin_z(outer, x, y)
        L = z_skin + POST_ABOVE - zb
        zc = zb + L - 2.5
        post = lib.cyl(POST_D / 2, L, (x, y, zb)) - lib.cyl(PR.M3_TAP / 2, 8.0, (x, y, zb - 0.01))
        post = post - lib.cyl(0.8, POST_D + 2, (x - POST_D / 2 - 1, y, zc), (1, 0, 0))
        out.append(Inst(f"body_post_{k}", post, "nylon", density=1.14e-6, bom="body_post"))
        r = RCLIP_WIRE / 2
        zw = zc - (0.8 - r)                  # straight leg resting on the bottom of the clip hole
        R = POST_D / 2 + 2.25                # spring loop round the post (outboard side)
        xm = x - 0.5
        clip = lib.rod((xm - R, y, zw), (xm + R, y, zw), r)
        clip = clip + Solid.make_torus(R, r, lib.plane_z((xm, y, zw), (0, 0, 1), (1, 0, 0)), 0, 360, 180)
        clip = clip + lib.sphere(r, (xm - R, y, zw)) + lib.sphere(r, (xm + R, y, zw))
        out.append(Inst(f"rclip_{k}", clip, "steel", density=PR.masses()["steel"], bom="body_clip"))
        scr = lib.socket_screw(8.0).rotate(Axis.X, 180).moved(Pos(x, y, zb - 3.6))   # head under the bridge
        out.append(Inst(f"screw_body_post_{k}", scr, "bolt", density=PR.masses()["steel"], bom="m3_screw"))
    return out
