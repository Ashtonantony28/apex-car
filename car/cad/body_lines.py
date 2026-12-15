"""Lines plan of the Apex GT body: pure numpy (no CAD kernel), metres, ISO 8855.

The outer skin is one closed surface defined by cross-sections x = const. Each half-section is a uniform cubic
B-spline whose 13 control points come from guide curves along x (shape-preserving PCHIP through the knots in
`GUIDES`), mirrored to a closed periodic curve, so every section is C2 and symmetric. Character lines are not
corners: they are places where two control points sit close together (the shoulder, the wing crest), i.e. a small
but finite radius on a C2 curve. Nose and tail close with a (super)elliptical run-out. `section(x)` returns the
sampled closed curve and `section_poles(x)` its exact B-spline poles; the whole body is finally scaled by a few
tenths of a percent so its bounding box equals the spec length / width / height exactly (`fit()`).

Style (rev B, 2026-12-10 styling pass; spec body.style): low fastback coupe with a front-mid engine. A low nose
with a defined leading edge over an upright intake face, wing crests that stand above a dished bonnet, a power
bulge over the Redline's intake plenum (the plenum top at z 0.877 m sets its height, see docs/CAR-CAD.md), a
shoulder line from the front wing crest through the door to the rear haunch, a waisted door with a scallop that
deepens into the side intake ahead of the rear wheel, a cabin that tapers behind the main hoop, haunches over the
rear wheels and a cut-off tail with a ducktail lip. Original design, not a copy of any production car.
"""
from __future__ import annotations

from functools import lru_cache

import numpy as np
from scipy.interpolate import PchipInterpolator

from apex import spec as apex_spec

N_HALF = 49                 # samples per half section (closed curve has 2 * N_HALF - 2 points): 4 per control span
N_CTRL = 13                 # control points of a half section; the section parameter t is the control index:
T_FLOOR, T_WIDE, T_SCALLOP, T_SHOULDER, T_GLASS, T_CANT, T_TOP = 2.0, 4.0, 5.0, 7.0, 8.0, 10.0, 12.0

# Guide curves: value against s, the station measured from the nose tip rearwards as a FRACTION of overall length
# (0 = nose, 1 = tail), so the plan scales with the spec length. s -> x: 0.2025 front axle, 0.8075 rear axle.
#   zt  top centre-line height / overall height      zb  underside height (m, absolute: ground clearance driven)
#   w   maximum half-width / (overall width / 2)      zw  height of the widest point (m)
#   zs  shoulder (wing crest / belt line / haunch) height (m)     ws  shoulder half-width / (overall width / 2)
#   g   greenhouse blend: 0 = bonnet or deck (no glasshouse), 1 = full glasshouse
#   wr  cant-rail (roof edge) half-width / (overall width / 2)     sh  shelf: glass base inboard of the shoulder (m)
#   dn  door scallop: the body side between the widest line and the shoulder pulled inboard by this much (m)
#   vd  valley: the bonnet / deck just inboard of the wing crest sits this far below the crest (m)
#   bg  power bulge: height of the centre of the bonnet above the bonnet surface beside it (m)
GUIDES = {
    #       nose tip                                              front axle  engine      cowl
    "zt": [(0.000, 0.355), (0.012, 0.372), (0.035, 0.410), (0.065, 0.458), (0.105, 0.526), (0.155, 0.612), (0.2025, 0.684),
           (0.240, 0.734), (0.300, 0.745), (0.345, 0.752), (0.372, 0.760), (0.420, 0.875), (0.485, 0.980), (0.570, 1.000),
           (0.685, 0.990), (0.770, 0.930), (0.8075, 0.893), (0.870, 0.806), (0.930, 0.728), (0.962, 0.700), (0.988, 0.706),
           (1.000, 0.713)],
    "zb": [(0.000, 0.360), (0.012, 0.200), (0.024, 0.160), (0.035, 0.146), (0.065, 0.137), (0.105, 0.135), (0.770, 0.135),
           (0.8075, 0.150), (0.870, 0.200), (0.930, 0.214), (0.965, 0.226), (1.000, 0.236)],
    "w":  [(0.000, 0.600), (0.012, 0.680), (0.035, 0.750), (0.065, 0.835), (0.105, 0.918), (0.155, 0.978), (0.2025, 1.000),
           (0.240, 0.990), (0.300, 0.962), (0.345, 0.946), (0.372, 0.938), (0.420, 0.932), (0.485, 0.930), (0.570, 0.934),
           (0.685, 0.962), (0.770, 0.992), (0.8075, 1.000), (0.870, 0.982), (0.930, 0.930), (0.965, 0.880), (0.990, 0.838),
           (1.000, 0.818)],
    "zw": [(0.000, 0.400), (0.035, 0.410), (0.065, 0.420), (0.105, 0.440), (0.155, 0.460), (0.2025, 0.480), (0.300, 0.500),
           (0.870, 0.500), (0.930, 0.520), (0.965, 0.540), (1.000, 0.560)],
    "zs": [(0.000, 0.425), (0.012, 0.448), (0.035, 0.495), (0.065, 0.556), (0.105, 0.652), (0.155, 0.770), (0.2025, 0.798),
           (0.240, 0.812), (0.300, 0.840), (0.345, 0.872), (0.372, 0.890), (0.420, 0.896), (0.485, 0.890), (0.570, 0.882),
           (0.685, 0.898), (0.770, 0.940), (0.8075, 0.952), (0.870, 0.930), (0.930, 0.880), (0.965, 0.852), (0.990, 0.842),
           (1.000, 0.838)],
    "ws": [(0.000, 0.540), (0.012, 0.610), (0.035, 0.672), (0.065, 0.756), (0.105, 0.842), (0.155, 0.905), (0.2025, 0.930),
           (0.240, 0.920), (0.300, 0.892), (0.345, 0.878), (0.372, 0.872), (0.420, 0.868), (0.485, 0.866), (0.570, 0.870),
           (0.685, 0.902), (0.770, 0.946), (0.8075, 0.960), (0.870, 0.942), (0.930, 0.888), (0.965, 0.836), (0.990, 0.794),
           (1.000, 0.774)],
    "g":  [(0.000, 0.0), (0.372, 0.0), (0.388, 0.62), (0.405, 0.90), (0.430, 0.98), (0.485, 1.0), (0.685, 1.0), (0.770, 0.85), (0.8075, 0.6), (0.870, 0.2),
           (0.930, 0.0), (1.000, 0.0)],
    "wr": [(0.000, 0.600), (0.420, 0.610), (0.485, 0.622), (0.570, 0.626), (0.685, 0.620), (0.770, 0.560), (0.8075, 0.530),
           (0.870, 0.490), (1.000, 0.490)],
    "sh": [(0.000, 0.045), (0.570, 0.045), (0.685, 0.070), (0.770, 0.120), (0.8075, 0.150), (0.870, 0.160), (1.000, 0.160)],
    "dn": [(0.000, 0.0), (0.300, 0.0), (0.360, 0.008), (0.420, 0.014), (0.480, 0.020), (0.560, 0.032), (0.620, 0.046), (0.655, 0.056), (0.676, 0.040),
           (0.696, 0.010), (0.712, 0.0), (1.000, 0.0)],
    "vd": [(0.000, 0.0), (0.035, 0.0), (0.065, 0.006), (0.105, 0.014), (0.155, 0.014), (0.2025, 0.012), (0.240, 0.010),
           (0.300, 0.008), (0.345, 0.004), (0.372, 0.0), (0.870, 0.0), (0.930, 0.012), (0.965, 0.014), (1.000, 0.010)],
    "bg": [(0.000, 0.0), (0.065, 0.0), (0.105, 0.010), (0.155, 0.030), (0.2025, 0.055), (0.240, 0.075), (0.300, 0.072), (0.345, 0.050),
           (0.372, 0.0), (1.000, 0.0)],
}
STATIONS = np.array(sorted({s for g in GUIDES.values() for s, _ in g}))   # every guide knot (kept for reference)
NOSE_CLOSE = 0.012          # fraction of length over which the nose section runs out
TAIL_CLOSE = 0.012
NOSE_CLOSE_Z, TAIL_CLOSE_Z = 0.30, 0.80   # fraction of the section height kept at the very tip (leading edge / cut-off tail)
NOSE_CLOSE_Y, TAIL_CLOSE_Y = 0.55, 0.84   # fraction of the width kept at the tip (rounded in plan)
CLOSE_POWER = (2.0, 2.6)                  # run-out superellipse exponent nose / tail (2 = ellipse; higher = squarer edge)
CLOSE_CENTRE_Z = (0.395, 0.65)            # height the nose / tail sections close around (m)
ROCKER_TUCK = 0.075         # tumble-under of the sill below the widest point (m)
SILL_LEAN = 0.012           # the sill sits this far inboard of the widest point (m)
SILL_FRAC = 0.42            # sill control point height between the floor and the widest line
UNDER_SHOULDER = (0.010, 0.036, 0.45)   # control point under the shoulder: outboard of it (m), below it (m, at most this
#                                         fraction of the side height): its closeness to the shoulder sets the crease radius
SIDE_CROWN = 0.006          # outward crown of the body side between the widest line and the shoulder where no scallop (m)
BULGE_Y = (0.48, 0.35)      # bonnet control points flanking the centre line, as fractions of the shoulder half-width


def _dims():
    d = apex_spec.car()["dimensions"]
    return d["overall_length"], d["overall_width"], d["overall_height"], d["front_overhang"]


@lru_cache(maxsize=1)
def _guides():
    out = {}
    for k, pts in GUIDES.items():
        a = np.array(pts, float)
        out[k] = PchipInterpolator(a[:, 0], a[:, 1])
    return out


def guide(name: str, s: float) -> float:
    return float(_guides()[name](float(np.clip(s, 0.0, 1.0))))


def _basis(n_half: int, m: int):
    t = np.linspace(0.0, m - 1, n_half)       # parameter: control index (curve point nearest ctrl[i] at t = i)
    i = np.minimum(np.floor(t).astype(int), m - 1)
    u = t - i
    return i, ((1 - u) ** 3 / 6, (3 * u ** 3 - 6 * u ** 2 + 4) / 6, (-3 * u ** 3 + 3 * u ** 2 + 3 * u + 1) / 6, u ** 3 / 6)


def _closed_poles(ctrl: np.ndarray) -> np.ndarray:
    """Closed control polygon (2m - 2 points) of the full section: ctrl + its mirror in y."""
    return np.vstack([ctrl, (ctrl[-2:0:-1]) * np.array([-1.0, 1.0])])


def _bspline_closed(ctrl: np.ndarray, n_half: int) -> np.ndarray:
    """Half of a closed uniform cubic B-spline whose control polygon is ctrl + its mirror in y. ctrl[0] and
    ctrl[-1] lie on y = 0. Returns n_half points from the bottom centre to the top centre."""
    full = _closed_poles(ctrl)
    k = len(full)
    i, (b0, b1, b2, b3) = _basis(n_half, len(ctrl))
    P = lambda j: full[(i + j) % k]
    return b0[:, None] * P(-1) + b1[:, None] * P(0) + b2[:, None] * P(1) + b3[:, None] * P(2)


def half_control(s: float) -> np.ndarray:
    """13 control points (y, z) of the half section at station fraction s (before run-out and fit)."""
    L, W, H, _ = _dims()
    v = {k: guide(k, s) for k in GUIDES}
    zt, zb, zw, zs, g = v["zt"] * H, v["zb"], v["zw"], v["zs"], v["g"]
    w, ws, wr = v["w"] * W / 2, v["ws"] * W / 2, v["wr"] * W / 2
    # body side: floor, sill, widest line, scallop, under-shoulder, shoulder
    c4 = np.array([w, zw])
    c6 = np.array([ws + UNDER_SHOULDER[0], zs - min(UNDER_SHOULDER[1], UNDER_SHOULDER[2] * (zs - zw))])
    c5 = c4 + 0.55 * (c6 - c4) + np.array([SIDE_CROWN - v["dn"], 0.0])
    side = [np.array([0.0, zb]), np.array([0.55 * w, zb]), np.array([w - ROCKER_TUCK, zb + 0.005]),
            np.array([w - SILL_LEAN, zb + SILL_FRAC * (zw - zb)]), c4, c5, c6, np.array([ws, zs])]
    # deck / bonnet (g = 0): valley inboard of the crest, then the bonnet rising to the bulge on the centre line
    base, zv = zt - v["bg"], zs - v["vd"]
    d8 = np.array([0.89 * ws, zv + 0.25 * max(base - zv, 0.0)])
    d9 = np.array([0.62 * ws, zv + 0.55 * (base - zv)])
    d10 = np.array([BULGE_Y[0] * ws, base + 0.15 * v["bg"]])
    d11 = np.array([BULGE_Y[1] * ws, zt])
    # glasshouse (g = 1): shelf, side glass with tumble-home, cant rail, crowned roof
    h8 = np.array([ws - v["sh"], zs + 0.012])
    h10 = np.array([wr, zt - 0.050])
    h9 = h8 + 0.55 * (h10 - h8) + np.array([0.020, 0.0])
    h11 = np.array([0.55 * wr, zt - 0.004])
    top = [d8 + g * (h8 - d8), d9 + g * (h9 - d9), d10 + g * (h10 - d10), d11 + g * (h11 - d11), np.array([0.0, zt])]
    return np.array(side + top)


def _runout(s: float):
    """(y factor, z factor, z centre) of the nose / tail closure at station fraction s."""
    if s < NOSE_CLOSE:
        p = CLOSE_POWER[0]
        e = max(0.0, 1.0 - (1.0 - s / NOSE_CLOSE) ** p) ** (1.0 / p)
        return NOSE_CLOSE_Y + (1 - NOSE_CLOSE_Y) * e, NOSE_CLOSE_Z + (1 - NOSE_CLOSE_Z) * e, CLOSE_CENTRE_Z[0], e
    if s > 1.0 - TAIL_CLOSE:
        p = CLOSE_POWER[1]
        e = max(0.0, 1.0 - (1.0 - (1.0 - s) / TAIL_CLOSE) ** p) ** (1.0 / p)
        return TAIL_CLOSE_Y + (1 - TAIL_CLOSE_Y) * e, TAIL_CLOSE_Z + (1 - TAIL_CLOSE_Z) * e, CLOSE_CENTRE_Z[1], e
    return 1.0, 1.0, 0.0, 1.0


def raw_control(s: float) -> np.ndarray:
    """Control points of the half section at s with the nose / tail run-out applied (an affine map of each section,
    so the section stays an exact uniform cubic B-spline of these points)."""
    c = half_control(s)
    fy, fz, zc, _ = _runout(s)
    out = c.copy()
    out[:, 0] *= fy
    out[:, 1] = zc + (c[:, 1] - zc) * fz
    out[0, 0] = out[-1, 0] = 0.0
    return out


def raw_half_section(s: float, n_half: int = N_HALF) -> np.ndarray:
    out = _bspline_closed(raw_control(s), n_half)
    out[0, 0] = out[-1, 0] = 0.0
    return out


@lru_cache(maxsize=1)
def fit():
    """Affine fit of the raw lines to the spec box: (y scale, z scale about the underside datum, z datum)."""
    L, W, H, _ = _dims()
    ss = np.linspace(0.0, 1.0, 401)
    ymax = max(raw_half_section(s, 97)[:, 0].max() for s in ss)
    zmax = max(raw_half_section(s, 97)[:, 1].max() for s in ss)
    z0 = float(min(v for _, v in GUIDES["zb"]))
    return (W / 2) / ymax, (H - z0) / (zmax - z0), z0


def s_of_x(x: float) -> float:
    L, _, _, oh = _dims()
    return (oh - x) / L


def x_of_s(s: float) -> float:
    L, _, _, oh = _dims()
    return oh - s * L


def section_poles(x: float) -> np.ndarray:
    """(24, 2) poles (y, z) in metres of the closed section at car station x: the outer skin there is exactly the
    periodic uniform cubic B-spline of these poles (pole 0 = bottom centre, anticlockwise seen from the front)."""
    fy, fz, z0 = fit()
    c = raw_control(float(np.clip(s_of_x(x), 0.0, 1.0)))
    c[:, 0] *= fy
    c[:, 1] = z0 + (c[:, 1] - z0) * fz
    return _closed_poles(c)


def half_section(x: float, n_half: int = N_HALF) -> np.ndarray:
    """(n_half, 2) points (y, z) in metres of the outer skin at car station x, bottom centre -> top centre."""
    fy, fz, z0 = fit()
    p = raw_half_section(float(np.clip(s_of_x(x), 0.0, 1.0)), n_half)
    p[:, 0] *= fy
    p[:, 1] = z0 + (p[:, 1] - z0) * fz
    return p


def section(x: float, n_half: int = N_HALF, inset: float = 0.0) -> np.ndarray:
    """Closed section (y, z) at x, counter-clockwise seen from the front, starting at the bottom centre; the
    last point is NOT repeated. inset > 0 offsets the curve inwards by that distance (inner skin)."""
    h = half_section(x, n_half)
    full = np.vstack([h, h[-2:0:-1] * np.array([-1.0, 1.0])])
    if inset:
        full = _inset(full, inset)
    return full


def _inset(poly: np.ndarray, d: float) -> np.ndarray:
    """Offset a closed smooth polygon inwards by d along its normals (curvature radii are >> d except at the
    run-out tips, where the caller limits d)."""
    t = np.roll(poly, -1, axis=0) - np.roll(poly, 1, axis=0)
    n = np.column_stack([-t[:, 1], t[:, 0]])
    n /= np.linalg.norm(n, axis=1)[:, None]
    area = 0.5 * np.sum(poly[:, 0] * np.roll(poly[:, 1], -1) - np.roll(poly[:, 0], -1) * poly[:, 1])
    if area < 0:
        n = -n
    out = poly + d * n
    out[0, 0] = 0.0
    out[len(poly) // 2, 0] = 0.0
    return out


def min_radius(x: float, n_half: int = 385) -> float:
    """Smallest convex radius of curvature (m) of the section at x: an inward offset must stay below it."""
    p = section(x, n_half)
    d1 = (np.roll(p, -1, axis=0) - np.roll(p, 1, axis=0)) / 2
    d2 = np.roll(p, -1, axis=0) - 2 * p + np.roll(p, 1, axis=0)
    k = (d1[:, 0] * d2[:, 1] - d1[:, 1] * d2[:, 0]) / np.maximum(np.hypot(d1[:, 0], d1[:, 1]) ** 3, 1e-18)
    k = k[k > 1e-9]                           # anticlockwise curve: positive curvature = convex
    return float(1.0 / k.max()) if len(k) else float("inf")


# Extra loft stations where the surface changes quickly along x (fractions of length): the scallop's return wall
# into the side intake, the front of the power bulge and the ducktail.
FEATURE_STATIONS = (0.2025, 0.222, 0.240, 0.655, 0.666, 0.676, 0.686, 0.696, 0.705, 0.962, 0.976)


def station_list(n_mid: int = 46, features: bool = True) -> np.ndarray:
    """Station fractions for lofting: uniform in the middle (plus FEATURE_STATIONS), cosine-clustered inside the
    nose / tail run-outs."""
    nose = NOSE_CLOSE * (1 - np.cos(np.linspace(0.0, np.pi / 2, 9)))
    tail = 1.0 - TAIL_CLOSE * (1 - np.cos(np.linspace(0.0, np.pi / 2, 7)))[::-1]
    mid = np.linspace(NOSE_CLOSE, 1.0 - TAIL_CLOSE, n_mid)[1:-1]
    if features:
        gap = 0.35 * (mid[1] - mid[0])
        mid = np.array(sorted(list(mid) + [f for f in FEATURE_STATIONS if np.abs(mid - f).min() > gap]))
    return np.concatenate([nose, mid, tail])


def contains(pt, margin: float = 0.0) -> bool:
    """True if the car-frame point (m) lies inside the outer skin by at least `margin` (2D test in its section)."""
    from matplotlib.path import Path as MPath
    x, y, z = pt
    s = s_of_x(x)
    if not 0.0 < s < 1.0:
        return False
    return bool(MPath(section(x, 97, inset=margin)).contains_point((y, z)))


def top_z(x: float) -> float:
    return float(half_section(x)[-1, 1])


def bbox():
    """Bounding box (m) of the outer skin: (xmin, xmax, ymax, zmin, zmax)."""
    L, _, _, oh = _dims()
    ss = np.linspace(0.0, 1.0, 401)
    secs = [half_section(x_of_s(s), 97) for s in ss]
    return oh - L, oh, max(p[:, 0].max() for p in secs), min(p[:, 1].min() for p in secs), max(p[:, 1].max() for p in secs)


# ----------------------------------------------------------------------------------------- true offset skin
def _surface_grid(n_half: int, n_mid: int = 700, n_tip: int = 60):
    """(s, P): station fractions (clustered in the run-outs) and outer-skin points P[i, j] = (x, y, z) in metres,
    j over the half section (bottom centre -> top centre), sampled finely enough to difference."""
    nose = NOSE_CLOSE * (1 - np.cos(np.linspace(0.0, np.pi / 2, n_tip)))
    tail = 1.0 - TAIL_CLOSE * (1 - np.cos(np.linspace(0.0, np.pi / 2, n_tip)))[::-1]
    s = np.concatenate([nose, np.linspace(NOSE_CLOSE, 1.0 - TAIL_CLOSE, n_mid)[1:-1], tail])
    P = np.empty((len(s), n_half, 3))
    for i, sv in enumerate(s):
        x = x_of_s(sv)
        P[i, :, 0] = x
        P[i, :, 1:] = half_section(x, n_half)
    return s, P


@lru_cache(maxsize=4)
def _offset_grid(d: float, n_half: int):
    """Points of the surface offset inwards by d along the TRUE (3D) skin normal: Q[i, j] (metres) over the same
    grid as _surface_grid, differenced on a 4x finer section sampling."""
    fine = 4 * (n_half - 1) + 1
    s, P = _surface_grid(fine)
    dt = np.gradient(P, axis=1)
    ds = np.gradient(P, s, axis=0)
    n = np.cross(dt, ds)                       # t runs anticlockwise seen from the front, s rearwards: inward normal
    ln = np.linalg.norm(n, axis=2, keepdims=True)
    n = n / np.maximum(ln, 1e-12)
    n[0], n[-1] = (-1.0, 0.0, 0.0), (1.0, 0.0, 0.0)     # the tips: the run-out ends square to the car axis
    n[:, 0, 1] = 0.0                                    # centre line: the normal lies in the plane of symmetry
    n[:, -1, 1] = 0.0
    n /= np.maximum(np.linalg.norm(n, axis=2, keepdims=True), 1e-12)
    Q = P + d * n
    return s, Q[:, ::4, :], n[:, ::4, :]


def offset_span(d: float) -> tuple:
    """(x front, x rear) in metres between which the skin offset inwards by d exists (d inside each tip)."""
    L, _, _, oh = _dims()
    return oh - d, oh - L + d


def offset_section(x: float, d: float, n_half: int = N_HALF) -> np.ndarray:
    """Closed section (y, z) at station x (m) of the surface offset inwards by d (m) along the true 3D normal of
    the skin (unlike section(inset=), which offsets in the section plane and so thins the wall by the cosine of
    the surface slope along x). Same point order as section(). Valid for offset_span(d)[1] <= x <= [0]."""
    s, Q, _ = _offset_grid(float(d), int(n_half))
    x_hi, x_lo = offset_span(d)
    x = float(np.clip(x, x_lo, x_hi))
    half = np.empty((n_half, 2))
    for j in range(n_half):
        xq = Q[:, j, 0]
        # x of the offset surface falls monotonically from nose to tail along an iso-parameter line wherever the
        # radius of the skin exceeds d; reversed to interpolate on an increasing abscissa
        xr = np.maximum.accumulate(xq[::-1])
        half[j, 0] = np.interp(x, xr, Q[::-1, j, 1])
        half[j, 1] = np.interp(x, xr, Q[::-1, j, 2])
    half[0, 0] = half[-1, 0] = 0.0
    return np.vstack([half, half[-2:0:-1] * np.array([-1.0, 1.0])])


def offset_stations(d: float, n_mid: int = 46) -> np.ndarray:
    """Stations x (m), front to rear, to loft the offset surface through: the outer skin's stations that lie inside
    the offset span plus a cluster just inside each offset tip."""
    x_hi, x_lo = offset_span(d)
    L = _dims()[0]
    xs = [x_of_s(s) for s in station_list(n_mid)]
    run_n, run_t = NOSE_CLOSE * L, TAIL_CLOSE * L
    tip = lambda run: run * (1 - np.cos(np.linspace(0.0, np.pi / 2, 8)))
    xs = [x for x in xs if x_lo + run_t * 0.9 < x < x_hi - run_n * 0.9]
    xs += list(x_hi - tip(run_n)) + list(x_lo + tip(run_t))
    return np.array(sorted(set(np.round(xs, 9)), reverse=True))
