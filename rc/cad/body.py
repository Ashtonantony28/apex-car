"""RC body shell: the full car's body at 1:10, lofted from the car's own body lines (car.cad.body_lines, the same
section curves car.cad.body lofts; the audit checks it against car.cad.body.body_solid(scale=0.1) within 1 %).

Wall. The inner skin is the outer skin offset inwards along its TRUE (3D) normal by BODY_WALL
(body_lines.offset_section), so the wall is BODY_WALL everywhere. (An inset in the section plane, as before, thins
the wall by the cosine of the surface slope along x: bonnet, screens and tail came out under print.min_wall.)

Openings. Every opening in the skin (floor, wheel arches, glazing, lamp lenses, intake meshes) is cut with
car.cad.body.skin_cutter: a cutter whose walls are the skin normals along the outline, so cut edges are square to the
skin and no edge feathers out below the minimum wall. The outlines are the car's own feature loops (car.cad.body
headlamp_loop, intake_loops, side_intake_loop, side_glass_loop, top_loop) in the skin's (x, t) parameters, so the RC
body carries the same lamps, intakes and glass as the Apex GT. The cut-out pieces are the separate parts: clear
lenses and glazing, white DRL blades, a red full-width tail lamp in a black band, black intake meshes with holes
drilled square to the skin. Behind each headlamp lens sits a printed bucket with two projector domes.

Booleans. The outer skin is lofted once per printable section (BODY_SECTIONS, joints at JOINT_X), every cutter and
hole is taken out of that plain solid, and the inner skin is subtracted last; each cut-out piece is (outer & cutter)
- inner. (Cutting the hollow one-piece shell, as before, gave OCCT inverted or invalid results on this skin.)

Each joint has two splice tabs a side: printed pads on the inner skin across the joint (their top face is the inner
skin itself), glued to the section behind and held to the one ahead by an M3 screw and nut each. Four 6 mm nylon body
posts on the shock-tower bridges carry the body, each held by an R-clip. All MODELLED."""
from __future__ import annotations

import math
from functools import lru_cache

import numpy as np
from build123d import Axis, Box, Face, Plane, Pos, Solid, Wire

from . import chassis as C
from . import kin
from . import lib
from . import params as PR

POST_D = 6.0               # standard 1:10 body post (nylon, 6 mm, typ.)
POST_ABOVE = 6.0           # post length above the body skin (R-clip hole 2.5 mm below its top)
RCLIP_WIRE = 1.0           # R-clip spring wire (typ. 1.0 mm)
BBOX_MESH = (0.1, 0.3)     # deflection (mm, rad) of the triangulation the skin parts carry for their bounding boxes
HEAD_GAP = 0.02            # joint screw heads sit on the convex skin itself (a head seat would thin the wall)
SCALE = 0.1
# Bump when car/cad/body_lines.py or the car params this file reads change: rc.cad.assembly's body cache key hashes
# rc/cad/*.py and car/cad/body.py only (tests/test_rc_cad_board.py checks this against lines_hash()).
LINES_REV = "00f4d471c7"

RC_STATIONS = 120          # loft stations between the nose and tail run-outs, outer and inner skin alike (the car's 60 left
#                            the two lofts up to 0.15 mm apart from their sections where the skin turns quickly along x:
#                            nose, cowl; that came straight off the wall)
N_HALF = 121               # samples per half section of the inner skin (uniform in the section parameter)
T_FLOOR = 2.15             # floor opening edge: section parameter just outboard of the floor edge (t = 2), where the
#                            car's own floor opening (widest line - UNDERSIDE_INSET) runs
CUT_OUT, CUT_IN = 2.5, 0.9 # normal cutters reach this far outside the skin / inside the inner skin (mm)
ARCH_MARGIN = 0.3          # arch radius beyond the swept tyre envelope (itself BODY_ARCH_CLEAR off the tyre)
ARCH_T = (2.5, 7.4)        # section-parameter range the arch outline lives in (sill to wing crest)
# Joints (car x, mm): behind the front arch, ahead of the scuttle; on the door's rear shut line, between the side
# glass and the side intake. Sections 142 / 126 / 137 mm long (bed 220).
JOINT_X = (-600.0, -1856.0)
JOINT_LIP = (5.0, 10.0)    # splice tab reach behind / ahead of a joint plane (the screw sits mid-way along the front reach)
JOINT_T = ((3.3, 9.3), (3.3, 11.0))   # section parameters of the two tabs / screws a side at each joint: low on the body
#                            side, and on the bonnet / roof (gently curved skin clear of the shoulder crease and scallop)
TAB_FIT = 0.06             # fit clearance of a splice tab's lip under the section behind the joint (< TOUCH_TOL)
TAB_SPLIT = 1.0            # the lip starts this far ahead of the joint plane (the joint face leans with the skin normal)
TAB_W = 11.0               # tab width along the section
GLASS_MARGIN = 2.0         # glazing stops 2 mm inside the car's glass seams (1:10 pillars stay printable)
GLASS_FILLET = 30.0        # glazing corner radius (car mm)
MESH_HOLE = 2.2            # intake mesh: round hole diameter (mm, 1:10 part)
MESH_BAR = 1.5             # bar between holes (mid-wall) and frame round the field: min_wall + 0.3
LAMP_BUCKET = (0.9, 3.0, 1.4)   # headlamp bucket: flange outside the lens outline, depth, projector dish depth
LAMP_AIR = (0.12, 0.25)     # air gap between the bucket face and the lens / DRL (> TOUCH_TOL: the lens is held by
#                            its opening, the bucket by its rim), run of the sloped pocket wall inside the lens outline
BEVEL = 0.3                # 45 deg bevel on both skin edges of every small inserted piece and mesh hole
DRL_W = 2.4                # DRL blade width along the outboard edge of the headlamp (mm)
DRL_FILLET = 1.2           # corner radius of the blade
LENS_FILLET = 2.0          # corner radius of the 1:10 lens outline (true mm)
LENS_X_MAX = 770.0         # car station the 1:10 lens tip is held back to (the car's runs 22 mm further into the nose
#                            run-out, where the skin turns too tightly for a 1.27 mm printed lens edge)
LENS_T_MIN = 7.32          # section parameter the 1:10 lens's outboard edge is held inboard of: the car's lies on the wing
#                            crest (t = 7.0 .. 7.2), whose radius at 1:10 is about the wall itself, so the inner skin
#                            under it is nearly a crease and an edge there cannot keep min_wall
DRL_OVER = 2.0             # the blade cutter overhangs the lens outline by this much (past its own corner radius)
DRL_SPAN = (0.26, 0.86)    # the blade runs between these fractions of the lamp's outboard edge
TAIL_FLAT = (55.0, 79.8)   # half width and top (mm) of the flat part of the 1:10 tail face the band is kept on
TAIL_RIM = 1.5             # black band left round the red lamp (>= min_wall + 0.3)
MIRROR_STALK_R = 1.6       # 1:10 mirror stalk radius (car stalk 44 x 17 mm ellipse is too thin to print at 1:10)
MIRROR_BOSS = 1.5          # boss on the door skin the stalk is glued to: its flat end stands this far off the skin
MIRROR_GLASS_INSET = 0.9   # mirror disc outline / head outline at the flat back of the head
MIRROR_GLASS_T = 0.5       # self-adhesive acrylic mirror disc in the head pocket (bought)


def _car():
    from car.cad import body as CB, body_lines as BL, params as CP
    return CB, BL, CP


def source() -> str:
    return "car.cad.body_lines (car body sections) re-lofted at 1:10, true-normal offset wall"


def lines_hash() -> str:
    """Hash of the car inputs the body depends on besides car/cad/body.py (see LINES_REV)."""
    import hashlib
    from pathlib import Path
    CB, BL, CP = _car()
    h = hashlib.sha1()
    for m in (BL, CP):
        h.update(Path(m.__file__).read_bytes())
    return h.hexdigest()[:10]


def _log(msg: str) -> None:
    """Progress line on stderr when APEX_RC_BODY_LOG is set (the shell takes minutes to build)."""
    import os
    import sys
    import time
    if os.environ.get("APEX_RC_BODY_LOG"):
        print(f"[rc body {time.strftime('%H:%M:%S')}] {msg}", file=sys.stderr, flush=True)


def _box(x0, x1, y0, y1, z0, z1):
    return Pos((x0 + x1) / 2, (y0 + y1) / 2, (z0 + z1) / 2) * Box(x1 - x0, y1 - y0, z1 - z0)


def _largest(s):
    sols = s.solids() if s is not None and s.wrapped is not None else []
    if not sols:
        raise RuntimeError("empty boolean result")
    return max(sols, key=lambda q: q.volume)


def _mirror(s):
    return s.mirror(Plane.XZ)


# ------------------------------------------------------------------------------------------------ skins
N_OUTER = 121              # samples per half section of the outer skin (144 round the section)


TOWER_CLEAR = 1.0          # inner skin over the front tower bridge: at least this far above it (mm)
BLISTER_SOFT = 0.8         # blend length (mm) where the lifted skin meets the car's own (a soft maximum, no crease)
BLISTER_X = (20.5, 39.5)   # the lift is full up to the front edge of the bridge and gone by here: the headlamp bucket
#                            starts at x = 40.6 and the lamp cutters follow the car's own skin
BLISTER_Y = (55.0, 70.0)   # full inside the bridge's half width (52 mm) + margin, gone before the wing flank
BLISTER_Z_MIN = 50.0       # only the bonnet side of a section is lifted (the floor and arch points lie below this)


def _blister(x: float, yz_in: np.ndarray, pts: np.ndarray) -> np.ndarray:
    """Section points `pts` (y, z in 1:10 mm) at car station x (m) with the bonnet lifted clear of the front shock
    tower bridge. The styled car's bonnet falls to the nose sooner than the 1:10 chassis allows: the bridge the
    front body posts stand on is 5.7 mm above the car's inner skin at its front edge. The lift is a function of
    (x, y) only, the same for the outer and the inner skin: soft maximum of the car's inner skin `yz_in` and the
    bridge top + TOWER_CLEAR, windowed by BLISTER_X / BLISTER_Y. It is an RC-only departure from the car's lines."""
    xm = x * SCALE * PR.MM
    if xm >= BLISTER_X[1] or xm < -40.0:
        return pts
    sm = lambda f: np.clip(f, 0.0, 1.0) ** 2 * (3 - 2 * np.clip(f, 0.0, 1.0))
    top = yz_in[yz_in[:, 1] > BLISTER_Z_MIN]
    o = np.argsort(top[:, 0])
    z_in = np.interp(pts[:, 0], top[o, 0], top[o, 1])
    u = (C.tower("front")[1]["z_br1"] + TOWER_CLEAR - z_in) / BLISTER_SOFT
    lift = BLISTER_SOFT * np.logaddexp(0.0, u)
    w = sm((BLISTER_X[1] - xm) / (BLISTER_X[1] - BLISTER_X[0])) * sm((BLISTER_Y[1] - np.abs(pts[:, 0])) / (BLISTER_Y[1] - BLISTER_Y[0]))
    out = pts.copy()
    out[:, 1] += np.where(pts[:, 1] > BLISTER_Z_MIN, lift * w, 0.0)
    return out


@lru_cache(maxsize=None)
def _car_inner(x: float) -> np.ndarray:
    """The car's own inner skin section (y, z in 1:10 mm) at station x (m), BODY_WALL inside the outer skin."""
    BL = _car()[1]
    k = SCALE * PR.MM
    return BL.offset_section(float(x), PR.BODY_WALL / k, N_HALF) * k


def _outer_wire(x: float) -> Wire:
    """Outer section at station x (m) as a spline through N_OUTER samples a half. (The exact 24-pole section B-spline
    the car lofts gives a skin with so few knots that BRepMesh under-samples it: the audit's 0.03 mm mesh of a shell
    section was 0.6 mm off the surface and the wall check read that as a thin wall.)"""
    CB, BL, CP = _car()
    k = SCALE * PR.MM
    x_hi, x_lo = BL.offset_span(PR.BODY_WALL / k)
    sec = BL.section(float(x), N_OUTER) * k
    if x_lo <= x <= x_hi:
        sec = _blister(x, _car_inner(float(x)), sec)
    return Wire([CB.spl([(x * k, q[0], q[1]) for q in sec], periodic=True)])


WALL_EXTRA = ((-800.0, -100.0, 0.15, 60.0),    # (car x from, to, extra wall mm, ramp car mm): the bonnet's rise into the cowl
              (170.0, 380.0, 0.55, 40.0))      # ahead of the tower blister both skins are lifted by the same amount, so
#                             the wall across the slope down to the nose is thinner by the cosine of that slope (it
#                             ends before the lamp bucket at x = 40.6 mm, which is built on a BODY_WALL skin)
#                             and the scuttle crease turn so fast along x that the two lofts, each a spline through
#                             stations 3.4 mm apart, come out 0.1 - 0.2 mm closer than the offset they are lofted from
NOSE_EXTRA = (0.5, 9.0)     # extra wall at the nose tip, fading out over the last 9 mm: the run-out turns through 90 deg
#                             in 5 mm and the wall over the top of the nose face came out 0.5 - 1.0 mm
TAIL_EXTRA = (0.22, 8.0)    # extra wall in the tail run-out (the last 8 mm): the offset of the crisp cut-off edge, resliced
#                             at constant x, came out 0.1 - 0.2 mm thin round the tail face


def wall_at(x: float) -> float:
    """Wall (mm of the 1:10 part) the inner skin is offset by at car station x (m): BODY_WALL + the local extras."""
    BL = _car()[1]
    k = SCALE * PR.MM
    d = PR.BODY_WALL
    x_hi, x_lo = BL.offset_span(0.0)
    if (x - x_lo) * k < TAIL_EXTRA[1]:
        d += TAIL_EXTRA[0]
    f = min(1.0, max(0.0, 1.0 - (x_hi - x) * k / NOSE_EXTRA[1]))
    d += NOSE_EXTRA[0] * (3 * f * f - 2 * f ** 3)
    xm = x * PR.MM
    for x0, x1, extra, ramp in WALL_EXTRA:
        f = min(1.0, max(0.0, (xm - x0) / ramp + 0.5), max(0.0, (x1 - xm) / ramp + 0.5))
        d += extra * (3 * f * f - 2 * f ** 3)
    return d


def _inner_wire(x: float, d: float) -> Wire:
    """Section at station x (m) of the skin offset inwards along its true normal by d (mm of the 1:10 part) + the
    local extras of wall_at."""
    CB, BL, CP = _car()
    k = SCALE * PR.MM
    de = (d + wall_at(x) - PR.BODY_WALL) / k
    sec = _blister(x, _car_inner(float(x)), BL.offset_section(float(x), de, N_HALF) * k)
    return Wire([CB.spl([(x * k, q[0], q[1]) for q in sec], periodic=True)])


def _offset_loft(d: float, x_hi: float | None = None, x_lo: float | None = None) -> Solid:
    """Solid bounded by the skin offset inwards by d (mm of the 1:10 part) along its true normal, optionally only
    between car stations x_lo < x_hi (m)."""
    CB, BL, CP = _car()
    # stations of the thickest wall at the tips (NOSE_EXTRA / TAIL_EXTRA): a station nearer a tip than its own wall
    # has no offset section (it folds)
    d_tip = d + max(NOSE_EXTRA[0], TAIL_EXTRA[0])
    xs = [x for x in BL.offset_stations(d_tip / (SCALE * PR.MM), RC_STATIONS)
          if (x_hi is None or x <= x_hi) and (x_lo is None or x >= x_lo)]
    return CB.loft_wires([_inner_wire(x, d) for x in xs])


INNER_OVERRUN = 0.11        # the inner skin of a section runs this far (car m) past its joint planes


@lru_cache(maxsize=None)
def section_inners() -> list:
    """Inner-skin solids of the sections [front, mid, rear], each lofted only over its own length + INNER_OVERRUN.
    (Subtracting the one-piece inner skin left each section with a trimmed face of a 4 m surface that BRepMesh
    under-sampled: the audit's 0.03 mm mesh was 0.6 mm off it and booleans on it were fragile.)"""
    j1, j2 = (x / PR.MM for x in JOINT_X)
    o = INNER_OVERRUN
    return [_offset_loft(PR.BODY_WALL, None, j1 - o), _offset_loft(PR.BODY_WALL, j1 + o, j2 - o), _offset_loft(PR.BODY_WALL, j2 + o, None)]


def _section_of(shape) -> int:
    """Index of the section a shape belongs to (by its mid x)."""
    bb = shape.bounding_box()
    xm = (bb.min.X + bb.max.X) / 2
    return sum(xm < c for c in joint_cuts())


@lru_cache(maxsize=None)
def outer_inner():
    """(outer skin solid, inner skin solid, inner skin solid): the third item was the lip skin (kept for callers)."""
    CB, BL, CP = _car()
    outer = CB.loft_wires([_outer_wire(BL.x_of_s(s)) for s in BL.station_list(RC_STATIONS)])
    inner = _offset_loft(PR.BODY_WALL)
    return outer, inner, inner


def reference_solid():
    """car.cad.body.body_solid(scale=0.1, arches=False) for the 1 % check (None if unavailable)."""
    try:
        from car.cad import body as CB
        return CB.body_solid(scale=SCALE, arches=False)
    except Exception:
        return None


def ncut(loop, inn: float | None = None, out: float = CUT_OUT) -> Solid:
    """Cutter through the 1:10 skin along a car (x, t) loop, walls along the skin normals."""
    CB = _car()[0]
    return CB.skin_cutter(loop, out=out, inn=PR.BODY_WALL + CUT_IN if inn is None else inn, scale=SCALE)


def pad(loop, depth: float) -> Solid:
    """Solid glued on the inside of the inner skin under a car (x, t) loop: its top is the inner skin itself (edge
    broken by the bevel BEVEL), its walls run along the skin normals for `depth` mm and then square to its flat
    bottom."""
    CB = _car()[0]
    p, n = CB.skin_loop(loop)
    ct = bevel_cutter(p * SCALE, n, top_only=True, wall=PR.BODY_WALL, depth=depth)
    return _largest(ct & section_inners()[_section_of(ct)])


def bevel_cutter(p, n, sign: float = 1.0, wall: float | None = None, c: float | None = None, ext: float = 0.15,
                 pad: float = 1.5, top_only: bool = False, depth: float = 0.0, zo=0.0, zi=None,
                 run: float | None = None, shift: float = 0.0) -> Solid:
    """Cutter through the 1:10 skin along a closed loop of skin points p (m, 3) with inward unit normals n, like the
    car's normal_cutter but with both skin edges of the cut broken by a 45 deg bevel c: sign +1 for a piece kept
    inside the loop (the piece is narrower by c at both skins), -1 for a hole (wider by c at both skins). Either way
    the part's edges are 135 deg, not 90: a small plate or a mesh bar with square edges fails the wall check on any
    lean of its cut walls (a ray from the skin beside a wall leaning 1 deg leaves through the wall), a bevelled one
    does not. zo, zi (scalars or one per point): depth along n at which the lofted outer and inner skins really lie
    (skin_depths): the loop comes from the analytic skin and the lofts are up to 0.05 mm off it, which would shift
    the two bevels sideways against each other by as much and leave a strip of the piece under min_wall.
    top_only: the cutter of a pad under the inner skin instead (bevel where it meets the skin at depth `wall`, walls
    along the normals down to wall + depth, then square to a flat bottom); run: horizontal run of that bevel when
    it is not 45 deg (a shallow pocket); shift: the whole outline moved in the skin (true 3D offset, + towards
    the cutter's wide side)."""
    CB = _car()[0]
    wall = PR.BODY_WALL if wall is None else wall
    c = BEVEL if c is None else c
    p, n = np.asarray(p, float), np.asarray(n, float)
    tau = np.roll(p, -1, axis=0) - np.roll(p, 1, axis=0)
    b = np.cross(n, tau)
    b /= np.linalg.norm(b, axis=1)[:, None]
    if float(((p.mean(axis=0) - p) * b).sum()) < 0:       # b: in the skin, towards the inside of the loop
        b = -b
    b = sign * b

    zo = np.broadcast_to(np.asarray(zo, float), (len(p),))
    zi = np.broadcast_to(np.asarray(wall if zi is None else zi, float), (len(p),))

    def ring(z, s):
        return p + np.asarray(z)[:, None] * n + s * b
    if top_only:
        k = 1.0 if run is None else run / c
        loops = [ring(zi - ext, (c + ext) * k + shift), ring(zi + c, shift), ring(zi + depth, shift)]
        pad = 0.0
    else:
        loops = [ring(zo - ext, c + ext), ring(zo + c, 0.0), ring(zi - c, 0.0), ring(zi + ext, c + ext)]
    m = -n.mean(axis=0)
    m /= np.linalg.norm(m)
    da, dd = float((loops[0] @ m).max()) + max(pad, 1.0), float((loops[-1] @ m).min()) - pad
    loops = [loops[0] + (da - loops[0] @ m)[:, None] * m] + loops + [loops[-1] + (dd - loops[-1] @ m)[:, None] * m]
    if top_only and float(np.ptp(loops[-2] @ m)) < 1e-6:
        loops.pop()                                        # flat skin: the last ring is the bottom already
    sol = CB.loft_wires([Wire([CB.spl(q, periodic=True)]) for q in loops], ruled=True)
    if not sol.is_valid or sol.volume <= 0:
        raise RuntimeError("bevel_cutter: invalid cutter (loop too tight for its bevel?)")
    return sol


def skin_depths(p, n):
    """(zo, zi): depths along the inward normals n from the points p (analytic skin, 1:10 mm) to the lofted outer
    and inner skins of the printable section that holds them."""
    from OCP.IntCurvesFace import IntCurvesFace_ShapeIntersector
    from OCP.gp import gp_Dir, gp_Lin, gp_Pnt
    p, n = np.asarray(p, float), np.asarray(n, float)
    k = sum(float(p[:, 0].mean()) < c for c in joint_cuts())
    out = []
    for solid, expect in ((section_outers()[k], 0.0), (section_inners()[k], PR.BODY_WALL)):
        it = IntCurvesFace_ShapeIntersector()
        it.Load(solid.wrapped, 1e-6)
        z = []
        for q, d in zip(p, n):
            it.Perform(gp_Lin(gp_Pnt(*map(float, q)), gp_Dir(*map(float, d))), expect - 1.0, expect + 1.0)
            ts = [it.WParameter(i) for i in range(1, it.NbPnt() + 1)]
            z.append(min(ts, key=lambda t: abs(t - expect)) if ts else expect)
        out.append(np.array(z))
    return out


def bcut(loop, sign: float = 1.0) -> Solid:
    """bevel_cutter of a piece (sign -1: of a hole) along a car (x, t) loop."""
    CB = _car()[0]
    p, n = CB.skin_loop(loop)
    zo, zi = skin_depths(p * SCALE, n)
    return bevel_cutter(p * SCALE, n, sign, zo=zo, zi=zi)


ARC_T0 = 7.0               # section parameter the arc length of the (x, s) outlines is measured from (the wing crest)


def _arc(x: float):
    """(t grid, arc length s from t = ARC_T0, car mm) along the left half section at station x (car mm)."""
    CB = _car()[0]
    h = CB._dense(round(float(x), 3), 1.0)[0][:CB.N_DENSE]
    s = np.concatenate([[0.0], np.cumsum(np.linalg.norm(np.diff(h, axis=0), axis=1))])
    t = np.linspace(0.0, CB.T_MAX, CB.N_DENSE)
    return t, s - np.interp(ARC_T0, t, s)


def xs_loop(poly_xt, fillet: float, grow: float = 0.0, step: float = 4.0, extra=None) -> np.ndarray:
    """(x, t) loop of a polygon given in (x, t), rounded (`fillet`), moved out (`grow`) and resampled (`step`) in
    (x, arc length) space, all in car mm of true skin length. The car draws its lamp outline in (x, nominal mm per
    unit t); across the wing crest the section parameter runs several times faster than that, so a 2 mm nominal
    corner is 0.25 mm true at 1:10: too tight to bevel or to print. `extra(q)` edits the (x, s) polygon first."""
    CB = _car()[0]
    from car.cad.ancillaries import inset_polygon
    q = np.array([(x, np.interp(t, *_arc(x))) for x, t in poly_xt])
    if extra is not None:
        q = extra(q)
    if grow:
        q = np.asarray(inset_polygon(q, -grow))
    q = CB.densify(CB.round_poly(q, fillet), step)
    return np.array([(x, np.interp(sv, *_arc(x)[::-1])) for x, sv in q])


def _lamp_poly() -> list:
    """The car's HEADLAMP_LOOP with its front tip held back to LENS_X_MAX and its outboard edge to LENS_T_MIN."""
    CP = _car()[2]
    return [(min(x, LENS_X_MAX), max(t, LENS_T_MIN)) for x, t in CP.HEADLAMP_LOOP]


def lens_loop(grow: float = 0.0) -> np.ndarray:
    """(x, t) loop of the 1:10 headlamp lens: the car's outline, corners LENS_FILLET, moved out by `grow` (car mm)."""
    return xs_loop(_lamp_poly(), LENS_FILLET / SCALE, grow)


# ------------------------------------------------------------------------------------------------ arches + floor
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
            out.append((cn, base.moved(lib.loc_from_matrix(T))))
    return out


ARCH_N = 61                # polar samples of the arch outline over the wheel (0 .. 180 deg)


@lru_cache(maxsize=None)
def arch_geometry() -> dict:
    """{axle: (xc, zc, r[ARCH_N])} of the 1:10 wheel arches (mm): polar outline about the wheel centre, front (0 deg)
    over the top to rear (180 deg): the smallest half ellipse that holds the car's arch (x 0.1) and the side view of
    the swept tyre envelope (full bump, every steer pose, grown by BODY_ARCH_CLEAR) where that passes through the
    skin, + ARCH_MARGIN."""
    from apex import spec as S
    CB = _car()[0]
    out = {}
    sweeps = tyre_sweep()
    outer, inner, _ = outer_inner()
    closed = outer - inner
    th = np.linspace(0.0, np.pi, ARCH_N)
    for axle, cn in (("front", "FL"), ("rear", "RL")):
        wc = S.hardpoints("car", axle)["wheel_centre"] * PR.MM * SCALE
        r = np.full(ARCH_N, CB.arch_radius(axle) * SCALE)
        z_lo = CB.skin_point(wc[0] / SCALE, T_FLOOR)[0][2] * SCALE + 3.0       # above the floor edge
        for c, s in sweeps:
            if c != cn:
                continue
            cut = closed & s                      # where this pose of the envelope passes through the skin
            if cut is None or cut.wrapped is None or not cut.solids():
                continue
            v = np.array([tuple(q) for q in cut.tessellate(0.03)[0]])
            v = v[v[:, 2] > z_lo]
            dx, dz = v[:, 0] - wc[0], np.maximum(v[:, 2] - wc[2], 0.0)
            idx = np.clip(np.round(np.arctan2(dz, dx) / np.pi * (ARCH_N - 1)).astype(int), 0, ARCH_N - 1)
            np.maximum.at(r, idx, np.hypot(dx, dz) + ARCH_MARGIN)
        # smallest ellipse of the samples' aspect (half width a at the wheel-centre height, height b) that holds them all
        a, b = float((r * np.abs(np.cos(th))).max()), float((r * np.sin(th)).max())
        ell = a * b / np.hypot(b * np.cos(th), a * np.sin(th))
        r = ell * float((r / ell).max())
        out[axle] = (float(wc[0]), float(wc[2]), r)
    return out


def arch_loop(axle: str) -> np.ndarray:
    """(x, t) loop (car mm) of the left wheel arch: the polar outline over the wheel centre, straight down below it,
    closed inside the floor opening."""
    CB = _car()[0]
    xc, zc, r = arch_geometry()[axle]
    xc, zc, r = xc / SCALE, zc / SCALE, r / SCALE
    t_in = T_FLOOR - 0.2
    pts = [(xc + r[0], t_in)]
    for th, rr in zip(np.linspace(0.0, np.pi, ARCH_N), r):
        x = xc + rr * math.cos(th)
        pts.append((x, CB.param_at_z(x, zc + rr * math.sin(th), *ARCH_T)))
    pts.append((xc - r[-1], t_in))
    q = CB.densify(np.array(pts) * np.array([1.0, 90.0]), 14.0)
    return q / np.array([1.0, 90.0])


def floor_plugs() -> list:
    """Cutters of the floor opening over the car's UNDERSIDE_X span: a wedge whose side walls are the skin normals at
    the floor edges at every station (t = T_FLOOR on both sides; the sill edge comes out square to the skin), and a
    plain plug under it for the floor between the edges."""
    CB, BL, CP = _car()
    x_r, x_f = CP.UNDERSIDE_X
    m = np.array([1.0, -1.0, 1.0])
    wedge, under = [], []
    for x in np.linspace(x_f, x_r, 60):
        p, n = CB.skin_point(float(x), T_FLOOR)
        p = p * SCALE
        a, b = p - 3.0 * n, p + (PR.BODY_WALL + 1.5) * n
        wedge.append(Wire.make_polygon([tuple(a), tuple(b), tuple(b * m), tuple(a * m)], close=True))
        y, z, xx = float(a[1]) - 0.2, float(a[2]) + 0.2, float(a[0])
        under.append(Wire.make_polygon([(xx, y, -5.0), (xx, y, z), (xx, -y, z), (xx, -y, -5.0)], close=True))
    return [CB.loft_wires(wedge, ruled=True), CB.loft_wires(under, ruled=True)]


BUMPER_NOTCH = (73.5, 33.5, 19.0)   # front (x), half width and top (z) of the notch in the chin for the bumper: the
#                                     car's undertray ahead of UNDERSIDE_X runs through the foam bumper, its screws
#                                     and the servo; the nose skin is above the foam (z 16) ahead of x = 73


def bumper_notch() -> Solid:
    """Cutter that carries the floor opening forward round the bumper. Its front wall is square to the chin skin
    where it meets it on the centre line (a vertical wall left a feather edge on the skin rising to the nose)."""
    x_f = _car()[2].UNDERSIDE_X[1] * SCALE
    xn, yn, zn = BUMPER_NOTCH
    outer = outer_inner()[0]
    low = lambda x: min(q[2] for q in _hits(outer, (x, 0.0, 0.0), (0, 0, 1)))
    z0 = low(xn)
    tan = (low(xn + 0.5) - low(xn - 0.5)) / 1.0          # rise of the chin skin per mm forwards
    zb = -5.0
    poly = [(x_f - 1.0, zb), (xn + (z0 - zb) * tan, zb), (xn - (zn - z0) * tan, zn), (x_f - 1.0, zn)]
    w = Wire.make_polygon([(x, -yn, z) for x, z in poly], close=True)
    return Solid.extrude(Face(w), (0.0, 2 * yn, 0.0))


def opening_cutters() -> list:
    out = floor_plugs() + [bumper_notch()]
    for axle in ("front", "rear"):
        a = ncut(arch_loop(axle), inn=PR.BODY_WALL + 1.2, out=3.0)
        out += [a, _mirror(a)]
    return out


JOINT_OVER = 0.06           # the outer loft of a section runs this far (car m) past its joints before it is trimmed
JOINT_N = 240               # points round a joint section
JOINT_REACH = (0.6, 0.4)    # joint face: from this far outside the outer skin to this far inside the inner skin, along
#                             the skin normals (short: an offset loop folds where the section turns tighter than its reach)


def joint_keeper(j: int, side: float) -> Solid:
    """Solid that keeps what lies ahead (side +1) or behind (side -1) of joint j. Through the wall its face is not
    the plane x = JOINT_X[j] but the ruled surface along the skin normals of that section: a plane cuts a raked skin
    (cowl, roof, tail deck) obliquely, and the end face of a 1.3 mm wall cut obliquely has one feather edge all round
    (it put 1 - 2 % of each section under min_wall). Outside the skin the face runs out flat; inside the inner skin
    it closes across the cabin as a shallow cone, which the inner skin removes with the rest of the core."""
    CB = _car()[0]
    x = JOINT_X[j]
    ts = np.linspace(0.0, 2 * CB.T_MAX, JOINT_N, endpoint=False)
    p, n = CB.skin_loop([(x, t) for t in ts])
    p = p * SCALE
    out, inn = JOINT_REACH
    w1, w2 = p - out * n, p + (PR.BODY_WALL + inn) * n
    c = p.mean(axis=0)
    u = (p - c) * np.array([0.0, 1.0, 1.0])
    u /= np.linalg.norm(u, axis=1)[:, None]
    big = np.array([x * SCALE, c[1], c[2]]) + 250.0 * u                 # flat run-out, same angular order as the section
    far = big + np.array([side * 400.0, 0.0, 0.0])
    c2 = w2.mean(axis=0)
    end = c2 + 0.01 * (w2 - c2) * np.array([0.0, 1.0, 1.0]) - np.array([side * 1.0, 0.0, 0.0])
    sol = CB.loft_wires([Wire([CB.spl(q, periodic=True)]) for q in (far, big, w1, w2, end)], ruled=True)
    if not sol.is_valid or sol.volume <= 0:
        raise RuntimeError(f"joint_keeper({j}, {side}): invalid solid")
    return sol


@lru_cache(maxsize=None)
def section_outers() -> list:
    """Outer-skin solids of the printable sections [front, mid, rear]: one loft each through the body's own stations
    between the joints (run JOINT_OVER past them), trimmed by joint_keeper at each joint."""
    CB, BL, CP = _car()
    xs = [BL.x_of_s(v) for v in BL.station_list(RC_STATIONS)]
    cuts = [None] + [x / PR.MM for x in JOINT_X] + [None]
    out = []
    for k, (xa, xb) in enumerate(zip(cuts[:-1], cuts[1:])):
        hi = xs[0] if xa is None else xa + JOINT_OVER
        lo = xs[-1] if xb is None else xb - JOINT_OVER
        # every body station inside the span (none closer than 12 mm to an added joint-side end station)
        st = [x for x in xs if (lo + 0.012 < x or xb is None) and (x < hi - 0.012 or xa is None)]
        st = sorted(set(st + [hi, lo]), reverse=True)
        o = CB.loft_wires([_outer_wire(x) for x in st])
        if xa is not None:
            o = _largest(o & joint_keeper(k - 1, -1.0))
        if xb is not None:
            o = _largest(o & joint_keeper(k, 1.0))
        if not o.is_valid:
            raise RuntimeError(f"body section {k}: trimmed outer solid invalid")
        out.append(o)
    return out


def _sub(a, b):
    """a - b, checked (valid, not empty, not inverted). The volume of a small part with a trimmed spline face is only
    good to a few percent, so the check on it is loose (lib.safe_cut's 2 % rejected good cuts of the tabs)."""
    r = a - b
    if r is None or r.wrapped is None or not r.solids():
        raise RuntimeError("boolean cut gave nothing")
    if not r.is_valid:
        r = r.fix()
    if r is None or r.wrapped is None or not r.solids() or not r.is_valid or not 0.0 < r.volume <= abs(a.volume) * 1.10 + 1.0:
        raise RuntimeError("boolean cut failed (invalid / inverted result)")
    return r


def _overlaps(a, b) -> bool:
    ab, bb = a.bounding_box(), b.bounding_box()
    return not (bb.min.X > ab.max.X or bb.max.X < ab.min.X or bb.min.Y > ab.max.Y or bb.max.Y < ab.min.Y
                or bb.min.Z > ab.max.Z or bb.max.Z < ab.min.Z)


# ------------------------------------------------------------------------------------------------ body mounts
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


VENT_SLOTS = 5             # fan intake louvre in the roof above the 30 mm board fan (rc/ecad parts.yaml `fan`)
VENT_SLOT_W = 3.2
VENT_PITCH = 5.6           # 5 x 3.2 slots on 5.6: 16 mm^2 x 5 x ~8 = ~400 mm^2, > the fan's 28 mm bore annulus


def fan_vent():
    """Vertical slot cutters through the roof over the board fan: the fan draws from above through these and
    blows down onto the power stage; the exhaust leaves sideways over the board edges and out of the open
    underside / wheel arches."""
    f0 = C.fan_mount_dims()["f0"]
    L = 26.0
    out = []
    for k in range(VENT_SLOTS):
        y = f0[1] + (k - (VENT_SLOTS - 1) / 2) * VENT_PITCH
        out.append(lib.prism(lib.slot2d((f0[0] - L / 2, y), (f0[0] + L / 2, y), VENT_SLOT_W / 2), 300.0,
                             z0=C.fan_mount_dims()["z_top"] + 20.0))
    return out


# ------------------------------------------------------------------------------------------------ scale details
def _drl_loop() -> np.ndarray:
    """(x, t) loop of the DRL blade: a rectangle DRL_W wide (corners DRL_FILLET) on the straight part of the outboard
    edge of the headlamp outline, between the fractions DRL_SPAN of that edge (ends clear of the outline's corner
    radii: a blade run into the corners ends in feather edges). It overhangs the outline outboard; the lamp opening
    trims it."""
    CP = _car()[2]

    CB = _car()[0]

    def p3(q):
        return CB.skin_point(float(q[0]), float(np.interp(q[1], *_arc(q[0])[::-1])))[0]

    def blade(lp):
        a, b = lp[0], lp[-1]                   # the outboard edge: rear outer corner -> front outer corner
        u = (b - a) / np.linalg.norm(b - a)
        nin = np.array([-u[1], u[0]])
        nin = nin if (lp.mean(axis=0) - a) @ nin > 0 else -nin
        # (x, s) is not isometric (the wing crest sweeps inboard towards the nose): take the blade's end direction v
        # square to the edge on the skin itself, or one end corner of the blade comes out acute
        mid, h = (a + b) / 2 + DRL_W / 2 / SCALE * nin, 4.0
        u3, n3 = p3(mid + h * u) - p3(mid - h * u), p3(mid + h * nin) - p3(mid - h * nin)
        v = nin - (u3 @ n3) / (u3 @ u3) * u
        v = v * 2 * h / np.linalg.norm(p3(mid + h * v) - p3(mid - h * v))      # unit true length
        w, e = DRL_W / SCALE, DRL_OVER / SCALE
        p0, p1 = a + DRL_SPAN[0] * (b - a), a + DRL_SPAN[1] * (b - a)
        return np.array([p0 - e * v, p1 - e * v, p1 + w * v, p0 + w * v])
    return xs_loop(_lamp_poly(), DRL_FILLET / SCALE, extra=blade)


def _clamp(poly, y_max: float, z_lo: float, z_hi: float) -> list:
    return [(float(np.clip(y, -y_max, y_max)), float(np.clip(z, z_lo, z_hi))) for y, z in poly]


def tail_outlines() -> dict:
    """{name: closed (y, z) outline, 1:10 mm} of the tail band and the red light bar in it: the car's TAIL_BAND
    clamped to the flat part of the 1:10 tail face (TAIL_FLAT) so that both pieces are plain plates with square
    edges, and a full-width bar TAIL_RIM inside it all round (the car's lamp outline steps by 12 mm: 1.2 mm at 1:10
    is not printable in a 2.6 mm bar)."""
    CB, BL, CP = _car()
    ym, zt = TAIL_FLAT
    zb = min(z for _, z in CP.TAIL_BAND) * SCALE
    band = _clamp([np.array(q) * SCALE for q in CB._sym(CP.TAIL_BAND)], ym, zb, zt)
    y1, z0, z1 = ym - TAIL_RIM, zb + TAIL_RIM, zt - TAIL_RIM
    lamp = [(y1, z0), (y1, z1), (-y1, z1), (-y1, z0)]
    return {"band": lib.round_poly(band, 1.6, 5), "lamp": lib.round_poly(lamp, 1.0, 5)}


def face_cutter(outline_yz, end: str = "tail", bevel: float = 0.0) -> Solid:
    """Cutter through the tail (or nose) face along a front-view outline (y, z) (1:10 mm), projected along x onto the
    outer skin, walls along the skin normals found on the skin itself (the flat cut-off face and the run-out round
    it are not one (x, t) surface)."""
    CB = _car()[0]
    outer = outer_inner()[0]
    sg = -1.0 if end == "tail" else 1.0

    def hit(y, z):
        return max(_hits(outer, (0.0, y, z), (1, 0, 0)), key=lambda q: sg * q[0])
    q = CB.densify(np.asarray(outline_yz, float), 1.0)
    e = 0.25
    P, N = [], []
    for y, z in q:
        p0 = hit(y, z)
        n = np.cross(hit(y + e, z) - hit(y - e, z), hit(y, z + e) - hit(y, z - e))
        n = n / np.linalg.norm(n)
        P.append(p0)
        N.append(n if n[0] * sg < 0 else -n)          # into the car
    if bevel:
        zo, zi = skin_depths(np.array(P), np.array(N))
        return bevel_cutter(np.array(P), np.array(N), bevel, zo=zo, zi=zi)
    return CB.normal_cutter(np.array(P), np.array(N), out=CUT_OUT, inn=PR.BODY_WALL + CUT_IN, pad=6.0)


def detail_cutters() -> list:
    """[(name, opening cutter, piece cutter, material)] of every piece cut out of the shell as a separate part (1:10,
    vehicle frame, mm), in cutting order. The opening in the body has walls along the skin normals; the glazing uses
    the same cutter, the small pieces a bevelled one (bevel_cutter)."""
    CB, BL, CP = _car()
    out = []
    gm = GLASS_MARGIN / SCALE

    def both(nm, loop, mat, glass=False):
        ct = ncut(loop)
        return (nm, ct, ct if glass else bcut(loop), mat)

    def pair(nm, loop, mat, glass=False):
        n, ct, pc, mat = both(nm, loop, mat, glass)
        return [(n + "_L", ct, pc, mat), (n + "_R", _mirror(ct), _mirror(pc), mat)]
    out.append(both("body_windscreen", CB.top_loop(CP.SCUTTLE_X, CP.ROOF_X[0], gm, GLASS_FILLET), "glass_tint", True))
    out.append(both("body_backlight", CB.top_loop(CP.ROOF_X[1], CP.BACKLIGHT_X, gm, GLASS_FILLET), "glass_tint", True))
    out += pair("body_sideglass", CB.side_glass_loop(gm), "glass_tint", True)
    out += pair("body_headlamp", lens_loop(), "lens_clear")
    ik = CB.intake_loops()
    out.append(both("body_grille", ik["main"], "grille_black"))
    out += pair("body_grille_side", ik["side_L"], "grille_black")
    out += pair("body_grille_scoop", CB.side_intake_loop(), "grille_black")
    tl = tail_outlines()
    out.append(("body_tailband", face_cutter(tl["band"]), face_cutter(tl["band"], bevel=1.0), "grille_black"))
    return out


def _details_cutters() -> list:
    """Old 3-tuple form (name, opening cutter, material)."""
    return [(nm, ct, mat) for nm, ct, _pc, mat in detail_cutters()]


def _mesh_holes(piece: Solid, outer: Solid) -> list:
    """Round hole cutters over a skin patch: a hexagonal field MESH_HOLE on MESH_HOLE + MESH_BAR, MESH_BAR inside
    the patch edge, laid out in the patch's mean plane and projected onto the skin. Every hole's wall follows the
    skin normals round its own rim (normal_cutter), so the bars keep their full section through the wall."""
    CB = _car()[0]
    v = np.array([tuple(q) for q in piece.tessellate(0.05)[0]])
    c = v.mean(axis=0)
    _, _, vt = np.linalg.svd(v - c, full_matrices=False)
    eu, ev, m = vt[0], vt[1], vt[2]
    if m @ c < m @ np.array([-150.0, 0.0, 50.0]):          # m points out of the car (away from a point inside it)
        m = -m
    uv = np.column_stack([(v - c) @ eu, (v - c) @ ev])
    r = MESH_HOLE / 2
    pitch = MESH_HOLE + MESH_BAR

    def on_patch(q2):
        return len(_hits(piece, c + q2[0] * eu + q2[1] * ev + 30.0 * m, -m)) >= 2

    def skin(q2):
        hs = _hits(outer, c + q2[0] * eu + q2[1] * ev + 30.0 * m, -m)
        return max(hs, key=lambda h: h @ m)

    def normal(q2, e=0.2):
        n = np.cross(skin(q2 + (e, 0.0)) - skin(q2 - (e, 0.0)), skin(q2 + (0.0, e)) - skin(q2 - (0.0, e)))
        n = n / np.linalg.norm(n)
        return n if n @ m < 0 else -n                      # into the car

    holes = []
    (u0, v0), (u1, v1) = uv.min(axis=0), uv.max(axis=0)
    nj = int((v1 - v0) / (pitch * math.sqrt(3) / 2)) + 2
    ni = int((u1 - u0) / pitch) + 2
    ang = np.linspace(0, 2 * math.pi, 12, endpoint=False)
    frame = [(r + MESH_BAR + BEVEL) * np.array([math.cos(a), math.sin(a)]) for a in ang[::2]]
    rim = [r * np.array([math.cos(a), math.sin(a)]) for a in ang]
    uc, vc = (u0 + u1) / 2, (v0 + v1) / 2
    for j in range(-nj // 2, nj // 2 + 1):
        for i in range(-ni // 2, ni // 2 + 1):
            q = np.array([uc + (i + 0.5 * (j % 2)) * pitch, vc + j * pitch * math.sqrt(3) / 2])
            if not (u0 < q[0] < u1 and v0 < q[1] < v1) or not all(on_patch(q + d) for d in frame):
                continue
            try:
                P = np.array([skin(q + d) for d in rim])
                N = np.array([normal(q + d) for d in rim])
                zo, zi = skin_depths(P, N)
                holes.append(bevel_cutter(P, N, sign=-1.0, pad=1.0, zo=zo, zi=zi))
            except (RuntimeError, ValueError):
                continue                                   # a rim that leaves the skin: no hole there
    return holes


def _lamp_units() -> list:
    """[(name, solid, material)] headlamp buckets behind the lenses: a block glued on the inner skin (LAMP_BUCKET[0]
    wider than the lens outline, LAMP_BUCKET[1] deep, flat back) with two round projector dishes LAMP_BUCKET[2] deep
    in its face behind the lens at the car's HEADLAMP_PROJ positions (silver paint in the dishes)."""
    CB, BL, CP = _car()
    flange, depth, dish = LAMP_BUCKET
    air, run = LAMP_AIR
    outer = pad(lens_loop(grow=flange / SCALE), depth)
    # pocket behind the lens and the DRL: the lens' inner face (its outline less BEVEL, a true offset in the skin)
    # lies wholly over the pocket floor (outline less `run`, also a true offset: an inset polygon retreats much
    # further at the acute tips), the wall slopes up to the skin at the lens outline; the rim beyond is the glue land
    p, n = CB.skin_loop(lens_loop())
    zi = skin_depths(p * SCALE, n)[1]                      # the real inner skin: thicker than BODY_WALL at the nose
    pocket = bevel_cutter(p * SCALE, n, sign=-1.0, top_only=True, zi=zi, c=air, run=run, shift=-run, depth=depth / 2)
    nm = n.mean(axis=0)
    nm /= np.linalg.norm(nm)
    # the pocket is the part of the block inside that outline and above the block's own face moved `air` down, so its
    # floor follows the real inner skin (thicker at the nose) and nothing is left hollow underneath
    bucket = _largest(_sub(outer, _sub(outer & pocket, Pos(*(nm * air)) * outer)))
    lp = np.asarray(CP.HEADLAMP_LOOP, float)
    xr, xf = lp[:, 0].min(), lp[:, 0].max()
    for f, t, r in CP.HEADLAMP_PROJ:
        p, n = CB.skin_point(xr + f * (xf - xr), t)
        cen = p * SCALE + n * (PR.BODY_WALL + dish - r * SCALE)
        bucket = _largest(_sub(bucket, lib.sphere(r * SCALE, tuple(cen))))
    return [("body_lampbucket_L", bucket, "lamp_housing"), ("body_lampbucket_R", _mirror(bucket), "lamp_housing")]


def mirrors(outer):
    """([(name, solid, material)], [boss solids]) door mirrors (car.cad.params MIRROR_* x SCALE): a stalk and an
    ellipsoid head, flat at the back, with a bought acrylic mirror disc stuck on the flat. The stalk is glued flat on a boss
    that is part of the door skin (the boss end is square to the stalk, so neither part has a feather edge)."""
    CB, BL, CP = _car()
    from car.cad.body import _ellipsoid as _ell
    parts, bosses = [], []
    k = SCALE
    for sd, sg in (("L", 1.0), ("R", -1.0)):
        f = np.array(CP.MIRROR_FOOT) * k * np.array([1.0, sg, 1.0])
        h = np.array(CP.MIRROR_HEAD) * k * np.array([1.0, sg, 1.0])
        ax = (h - f) / np.linalg.norm(h - f)
        hit = max(_hits(outer, f, ax), key=lambda q: (q - f) @ ax)          # where the stalk axis leaves the skin
        e = hit + ax * (MIRROR_BOSS + MIRROR_STALK_R * 0.8)               # boss end: clear of the skin all round
        bosses.append(lib.rod(hit - ax * 1.0, e, MIRROR_STALK_R))
        kk = CP.MIRROR_HEAD_SCALE
        R = CP.MIRROR_HEAD_R * k
        head = Pos(*h) * _ell(R, kk)
        # the back of the head is cut flat at the car's pocket depth and the mirror disc sticks on the flat (a glass
        # pocket leaves a rim that runs out to nothing at 1:10)
        xf = h[0] - R * kk[0] + CP.MIRROR_POCKET * k
        m = _largest((lib.rod(e, h, MIRROR_STALK_R) + head) - _box(xf - 20.0, xf, h[1] - 20.0, h[1] + 20.0, h[2] - 20.0, h[2] + 20.0))
        disc = Pos(*h) * _ell(R, (kk[0], kk[1] * MIRROR_GLASS_INSET, kk[2] * MIRROR_GLASS_INSET))
        glass = _largest(_box(xf - MIRROR_GLASS_T, xf, h[1] - 20.0, h[1] + 20.0, h[2] - 20.0, h[2] + 20.0) & disc)
        parts.append((f"body_mirror_{sd}", m, "paint"))
        parts.append((f"mirror_glass_{sd}", glass, "chrome"))
    return parts, bosses


# ------------------------------------------------------------------------------------------------ joints
def joint_cuts() -> list:
    return [x * SCALE for x in JOINT_X]


def _tab_loop(xj: float, t0: float) -> np.ndarray:
    CB = _car()[0]
    sp = CB._speed(CB._dense(round(float(xj), 3), 1.0)[0], t0)          # mm of arc per unit t at the tab
    xr, xf = xj - JOINT_LIP[0] / SCALE, xj + JOINT_LIP[1] / SCALE
    ht = TAB_W / 2 / SCALE / sp
    return CB.loop_xt([(xf, t0 - ht), (xf, t0 + ht), (xr, t0 + ht), (xr, t0 - ht)], 20.0, sp, 10.0)


def joint_tabs() -> list:
    """[(joint index, solid, outward unit normal of its flat inner face)] splice tabs on the inner skin across each
    joint, both sides."""
    CB = _car()[0]
    out = []
    for j, xj in enumerate(JOINT_X):
        for t0 in JOINT_T[j]:
            lp = _tab_loop(xj, t0)
            tab = pad(lp, PR.BODY_FLANGE_T)
            m = -CB.skin_loop(lp)[1].mean(axis=0)
            m = m / np.linalg.norm(m)
            # the tab is built on the front section's inner skin (glued there, with the screw); the lip under the
            # section behind sits TAB_FIT lower: the two sections' inner skins are separate lofts up to 0.05 mm
            # apart, and a flush lip ran 0.2 mm^3 into the rear section's wall
            xs = xj * SCALE + TAB_SPLIT
            big = 500.0
            down = -m * np.array([0.0, 1.0, 1.0])                 # in the split plane: a shift with an x part opens a slit
            down *= TAB_FIT / np.linalg.norm(down)
            lip = Pos(*down) * _largest(tab & _box(xs - big, xs, -big, big, -big, big))
            tab = _largest(_largest(tab & _box(xs, xs + big, -big, big, -big, big)) + lip)
            out += [(j, tab, m), (j, _mirror(tab), m * np.array([1.0, -1.0, 1.0]))]
    return out


def joint_bolts(tabs) -> list:
    """[(p_outer, n_out, p_inner)] of the M3 joint screws, one per tab, mid-way along the tab's reach ahead of the
    joint. The screw axis is the normal of the tab's flat inner face, so the nut sits flat on it with no seat (a
    spot face would leave less than min_wall of tab under it); the button head sits HEAD_GAP off the convex skin."""
    CB = _car()[0]
    outer = outer_inner()[0]
    out = []
    k = 0
    for j, xj in enumerate(JOINT_X):
        for t0 in JOINT_T[j]:
            p = CB.skin_point(xj + JOINT_LIP[1] / 2 / SCALE, t0)[0] * SCALE
            for sg in (1.0, -1.0):
                ps = p * np.array([1.0, sg, 1.0])
                _, tab, ns = tabs[k]
                k += 1
                pin = max(_hits(tab, ps, -ns), key=lambda q: (ps - q) @ ns)
                # under-head plane: HEAD_GAP above the highest point of the skin under the head rim (the skin is not
                # convex everywhere: on the scuttle the rim of a head set on the axis point dug 0.5 mm^3 into it)
                u = np.cross(ns, (1.0, 0.0, 0.0))
                u /= np.linalg.norm(u)
                v = np.cross(ns, u)
                rise = 0.0
                for a in np.linspace(0.0, 2 * np.pi, 16, endpoint=False):
                    q = ps + PR.M3_HEAD_D / 2 * (np.cos(a) * u + np.sin(a) * v)
                    hit = [float((h - ps) @ ns) for h in _hits(outer, q + 10.0 * ns, -ns) if abs((h - ps) @ ns) < 5.0]
                    rise = max([rise] + hit)
                out.append((ps + (rise + HEAD_GAP) * ns, ns, pin))
    return out


def _spot_faces(bolts):
    """Clearance hole of each joint screw (through the skin and its tab)."""
    return [lib.cyl(PR.M3_CLEAR / 2, 30.0, tuple(p + 15.0 * n), tuple(-n)) for p, n, pin in bolts]


# ------------------------------------------------------------------------------------------------ shell
def _piece(ct, holes=()) -> Solid:
    """The piece of skin inside a detail cutter: ((outer & cutter) - holes) - inner, from whichever section holds
    it (holes are taken out of the plain chunk, the inner skin last: cuts into the thin finished piece go wrong)."""
    best = None
    for o, inn in zip(section_outers(), section_inners()):
        if not _overlaps(o, ct):
            continue
        try:
            c = o & ct
        except ValueError:                    # build123d raises on an empty common
            continue
        if c is None or c.wrapped is None or not c.solids():
            continue
        c = _largest(c)
        for h in holes:
            if _overlaps(c, h):
                c = _largest(_sub(c, h))
        p = _largest(_sub(c, inn))
        best = p if best is None or p.volume > best.volume else best
    if best is None:
        raise RuntimeError("detail cutter misses the shell")
    return best


@lru_cache(maxsize=None)
def shell_parts():
    """(sections list, cuts, info): every cutter and hole taken out of the section outers, bosses added, the inner
    skin subtracted last; the cut-out pieces, lamp units, splice tabs and mirrors as separate parts."""
    outer, inner, _ = outer_inner()
    cutters = [(f"opening {k}", ct) for k, ct in enumerate(opening_cutters())]
    details = []
    for nm, ct, pc, mat in detail_cutters():
        _log(f"detail {nm}")
        cutters.append((nm, ct))
        if nm.startswith("body_grille"):
            piece = _piece(pc, _mesh_holes(_piece(pc), outer))
        elif nm == "body_headlamp_L" or nm == "body_headlamp_R":
            lp = _drl_loop()
            blade, gap = bcut(lp), bcut(lp, -1.0)
            if nm.endswith("_R"):
                blade, gap = _mirror(blade), _mirror(gap)
            details.append((nm.replace("headlamp", "headlamp_drl"), _largest(_piece(blade) & pc), "drl"))
            piece = _piece(pc, [gap])
        elif nm == "body_tailband":
            tl = tail_outlines()["lamp"]
            details.append(("body_taillamp", _piece(face_cutter(tl, bevel=1.0)), "lens_red"))
            piece = _piece(pc, [face_cutter(tl, bevel=-1.0)])
        else:
            piece = _piece(pc)
        details.append((nm, piece, mat))
    mir, bosses = mirrors(outer)
    cuts = joint_cuts()
    tabs = joint_tabs()
    bolts = joint_bolts(tabs)
    holes = [lib.cyl(POST_D / 2 + 0.05, 200, (x, y, zb)) for (x, y, zb) in post_positions()]
    holes += _spot_faces(bolts)
    holes += fan_vent()
    secs = []
    for o, inn in zip(section_outers(), section_inners()):
        _log(f"section {len(secs)}")
        for b in bosses:
            if _overlaps(o, b):
                o = _largest(o + b)
        for nm, ct in cutters + [(f"hole {k}", h) for k, h in enumerate(holes)]:
            if _overlaps(o, ct):
                try:
                    o = _largest(_sub(o, ct))
                except Exception as e:
                    raise RuntimeError(f"cutting {nm} out of a body section failed: {e}") from e
        s = _largest(_sub(o, inn))
        if not s.is_valid:
            raise RuntimeError("body section invalid")
        secs.append(s)
    for cn, sw in tyre_sweep():               # the arches must already clear the swept tyres
        for s in secs:
            if not _overlaps(s, sw):
                continue
            try:
                hit = s & sw
                v = hit.volume if hit is not None and hit.wrapped is not None else 0.0
            except ValueError:
                v = 0.0
            if v > 1e-3:
                bb = hit.bounding_box()
                raise RuntimeError(f"swept tyre {cn} reaches the body skin ({v:.2f} mm^3 at {bb.min} .. {bb.max}): arch_geometry() is too small")
    for k, (j, t, _m) in enumerate(tabs):
        t = _largest(_cut_all(t, holes))
        details.append((f"body_tab_{k}", t, "paint"))
    details += _lamp_units()
    bb = outer.bounding_box()
    return secs, cuts, {"x0": bb.min.X, "x1": bb.max.X, "bolts": bolts, "details": details, "mirrors": mir}


def _cut_all(s, tools):
    for t in tools:
        if _overlaps(s, t):
            s = _sub(s, t)
    return s


def body_insts():
    from .assembly import Inst
    secs, cuts, info = shell_parts()
    outer, inner, _ = outer_inner()
    out = []
    names = ["body_front", "body_mid", "body_rear"] if len(secs) == 3 else [f"body_{k}" for k in range(len(secs))]
    for nm, s in zip(names, secs):
        out.append(Inst(nm, s, "paint", printed=True, print_rot=(0, 0, 0), multi=len(s.solids()) > 1))
    from . import interior as IN
    for nm, sh, mat, printed in IN.parts(inner):
        if nm == "interior_tub":              # the floor may run through a splice tab or a mirror boss root: trim it
            for nm2, s, _ in info["details"]:
                if nm2.startswith("body_tab") and _overlaps(sh, s):
                    sh = lib.safe_cut(sh, s)
        out.append(Inst(nm, sh, mat, printed=printed, mass_kg=None if printed else IN.MASS_VISOR,
                        bom=None if printed else "visor"))
    for nm, sh, mat in info["details"] + info["mirrors"]:
        if nm.startswith("mirror_glass"):
            out.append(Inst(nm, sh, mat, mass_kg=0.0002, bom="mirror_glass"))
        else:
            out.append(Inst(nm, sh, mat, printed=True, print_rot=(0, 0, 0)))
    # joint screws (button head outside) + nuts under the splice tabs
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
        # clip leg along x at the rear; across the car at the front, loop forwards: the bonnet rises 6 mm in the 7 mm
        # behind the front posts and a clip lying along x ran into it
        across = x > joint_cuts()[0]
        ax = (0.0, 1.0, 0.0) if across else (1.0, 0.0, 0.0)
        post = post - lib.cyl(0.8, POST_D + 2, (x - (0 if across else POST_D / 2 + 1), y - (POST_D / 2 + 1 if across else 0), zc), ax)
        out.append(Inst(f"body_post_{k}", post, "nylon", density=1.14e-6, bom="body_post"))
        r = RCLIP_WIRE / 2
        zw = zc - (0.8 - r)                  # straight leg resting on the bottom of the clip hole
        R = POST_D / 2 + 2.25                # spring loop round the post (outboard side)
        if across:
            e0, e1, xd = (x, y - R, zw), (x, y + R, zw), (0, -1, 0)
            cen = (x, y, zw)
        else:
            xm = x - 0.5
            e0, e1, xd = (xm - R, y, zw), (xm + R, y, zw), (1, 0, 0)
            cen = (xm, y, zw)
        clip = lib.rod(e0, e1, r)
        clip = clip + Solid.make_torus(R, r, lib.plane_z(cen, (0, 0, 1), xd), 0, 360, 180)
        clip = clip + lib.sphere(r, e0) + lib.sphere(r, e1)
        out.append(Inst(f"rclip_{k}", clip, "steel", density=PR.masses()["steel"], bom="body_clip"))
        scr = lib.socket_screw(8.0).rotate(Axis.X, 180).moved(Pos(x, y, zb - 3.6))   # head under the bridge
        out.append(Inst(f"screw_body_post_{k}", scr, "bolt", density=PR.masses()["steel"], bom="m3_screw"))
    # The skin parts carry a coarse triangulation (kept in the BREP cache): OCCT then takes their bounding boxes from
    # it. Without one it boxes the poles of each trimmed B-spline face, which for the three sections is up to 3 mm
    # outside the solid (the audit's 1 % dimension check read 182.8 mm for a body that is 176.8 mm wide).
    from OCP.BRepMesh import BRepMesh_IncrementalMesh
    for it in out:
        if it.name.startswith("body_") and it.printed:
            BRepMesh_IncrementalMesh(it.shape.wrapped, BBOX_MESH[0], False, BBOX_MESH[1], True)
    return out
