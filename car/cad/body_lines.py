"""Lines plan of the Apex GT body: pure numpy (no CAD kernel), metres, ISO 8855.

The outer skin is one closed surface defined by cross-sections x = const. Each half-section is a uniform cubic
B-spline whose 12 control points come from guide curves along x (shape-preserving PCHIP through the stations in
`STATIONS`), mirrored to a closed periodic curve, so every section is C2 and symmetric. Nose and tail close with
an elliptical run-out. `section(x)` returns the sampled closed curve; the whole body is finally scaled by a few
tenths of a percent so its bounding box equals the spec length / width / height exactly (`fit()`).

Style (spec body.style): low fastback coupe, short front-mid nose, cab-forward glasshouse, rounded tail with
ducktail. Not a copy of any production car.
"""
from __future__ import annotations

from functools import lru_cache

import numpy as np
from scipy.interpolate import PchipInterpolator

from apex import spec as apex_spec

N_HALF = 49                 # samples per half section (closed curve has 2 * N_HALF - 2 points)

# Guide stations: x measured from the nose tip rearwards as a FRACTION of overall length (0 = nose, 1 = tail),
# so the plan scales with the spec length. Columns:
#   zt  top centre-line height / overall height      zb  underside height (m, absolute: ground clearance driven)
#   w   maximum half-width / (overall width / 2)      zw  height of the widest point (m)
#   zs  shoulder (belt-line / wing-top) height (m)     ws  shoulder half-width / (overall width / 2)
#   g   greenhouse blend: 0 = bonnet or deck (no glasshouse), 1 = full glasshouse
#   wr  cant-rail (roof edge) half-width / (overall width / 2)
STATIONS = np.array([
    # s       zt     zb     w      zw    zs     ws     g     wr
    [0.000, 0.410, 0.230, 0.700, 0.40, 0.455, 0.640, 0.0, 0.60],
    [0.020, 0.438, 0.205, 0.775, 0.41, 0.500, 0.705, 0.0, 0.60],
    [0.060, 0.488, 0.180, 0.870, 0.43, 0.575, 0.800, 0.0, 0.60],
    [0.110, 0.553, 0.160, 0.945, 0.46, 0.665, 0.875, 0.0, 0.60],
    [0.160, 0.625, 0.145, 0.985, 0.48, 0.745, 0.915, 0.0, 0.60],
    [0.2025, 0.690, 0.135, 1.000, 0.49, 0.790, 0.930, 0.0, 0.60],   # front axle
    [0.240, 0.735, 0.135, 0.992, 0.50, 0.800, 0.925, 0.0, 0.60],    # engine front: plenum under the crown
    [0.320, 0.768, 0.135, 0.965, 0.50, 0.835, 0.905, 0.0, 0.60],
    [0.365, 0.778, 0.135, 0.955, 0.50, 0.862, 0.897, 0.0, 0.60],    # cowl / windscreen base
    [0.420, 0.875, 0.135, 0.950, 0.50, 0.872, 0.893, 0.75, 0.60],
    [0.485, 0.975, 0.135, 0.945, 0.50, 0.875, 0.890, 1.0, 0.615],   # windscreen header
    [0.570, 1.000, 0.135, 0.950, 0.50, 0.875, 0.893, 1.0, 0.625],   # roof peak
    [0.685, 0.985, 0.135, 0.975, 0.50, 0.885, 0.915, 1.0, 0.615],   # main hoop
    [0.770, 0.930, 0.140, 0.995, 0.50, 0.900, 0.935, 0.85, 0.57],
    [0.8075, 0.895, 0.150, 1.000, 0.50, 0.905, 0.940, 0.6, 0.54],   # rear axle
    [0.870, 0.815, 0.185, 0.985, 0.50, 0.885, 0.925, 0.2, 0.50],
    [0.930, 0.745, 0.250, 0.940, 0.51, 0.845, 0.880, 0.0, 0.50],
    [0.970, 0.718, 0.300, 0.885, 0.52, 0.810, 0.825, 0.0, 0.50],
    [0.990, 0.722, 0.325, 0.840, 0.53, 0.795, 0.780, 0.0, 0.50],    # ducktail lip
    [1.000, 0.700, 0.340, 0.800, 0.53, 0.775, 0.740, 0.0, 0.50],
])
NOSE_CLOSE = 0.040          # fraction of length over which the nose section runs out (elliptical)
TAIL_CLOSE = 0.016
NOSE_CLOSE_Z, TAIL_CLOSE_Z = 0.30, 0.55   # fraction of the section height kept at the very tip (blunt fascia)
NOSE_CLOSE_Y, TAIL_CLOSE_Y = 0.50, 0.80   # fraction of the width kept at the tip (rounded in plan)
CLOSE_CENTRE_Z = (0.36, 0.56)             # height the nose / tail sections close around (m)
SHELF = 0.045               # glass base inboard of the shoulder (m): the shoulder shelf of the glasshouse
ROCKER_TUCK = 0.075         # tumble-under of the sill below the widest point (m)


def _dims():
    d = apex_spec.car()["dimensions"]
    return d["overall_length"], d["overall_width"], d["overall_height"], d["front_overhang"]


@lru_cache(maxsize=1)
def _guides():
    s = STATIONS[:, 0]
    return [PchipInterpolator(s, STATIONS[:, k]) for k in range(1, STATIONS.shape[1])]


def _bspline_closed(ctrl: np.ndarray, n_half: int) -> np.ndarray:
    """Half of a closed uniform cubic B-spline whose control polygon is ctrl + its mirror in y. ctrl[0] and
    ctrl[-1] lie on y = 0. Returns n_half points from the bottom centre to the top centre."""
    m = len(ctrl)
    full = np.vstack([ctrl, (ctrl[-2:0:-1]) * np.array([-1.0, 1.0])])   # closed polygon, 2m - 2 points
    k = len(full)
    t = np.linspace(0.0, m - 1, n_half)       # parameter: control index (curve point nearest ctrl[i] at t = i)
    i = np.floor(t).astype(int)
    u = t - i
    b0 = (1 - u) ** 3 / 6
    b1 = (3 * u ** 3 - 6 * u ** 2 + 4) / 6
    b2 = (-3 * u ** 3 + 3 * u ** 2 + 3 * u + 1) / 6
    b3 = u ** 3 / 6
    P = lambda j: full[(i + j) % k]
    return b0[:, None] * P(-1) + b1[:, None] * P(0) + b2[:, None] * P(1) + b3[:, None] * P(2)


def half_control(s: float) -> np.ndarray:
    """12 control points (y, z) of the half section at station fraction s (before run-out and fit)."""
    L, W, H, _ = _dims()
    zt, zb, w, zw, zs, ws, g, wr = (float(f(s)) for f in _guides())
    zt *= H
    w *= W / 2
    ws *= W / 2
    wr *= W / 2
    wg = ws - SHELF
    # deck / bonnet (g = 0): crowned surface from the shoulder to the centre line
    d7 = np.array([0.86 * ws, zs + 0.42 * (zt - zs)])
    d8 = np.array([0.66 * ws, zs + 0.74 * (zt - zs)])
    d9 = np.array([0.42 * ws, zs + 0.93 * (zt - zs)])
    d10 = np.array([0.20 * ws, zt])
    # glasshouse (g = 1): shelf, side glass with tumble-home, cant rail, crowned roof
    h7 = np.array([wg, zs + 0.012])
    h9 = np.array([wr, zt - 0.050])
    h8 = h7 + 0.55 * (h9 - h7) + np.array([0.020, 0.0])
    h10 = np.array([0.55 * wr, zt - 0.004])
    c = [np.array([0.0, zb]), np.array([0.55 * w, zb]), np.array([w - ROCKER_TUCK, zb + 0.005]),
         np.array([w - 0.012, zb + 0.14]), np.array([w, zw]), np.array([ws + 0.018, zs - 0.075]),
         np.array([ws, zs]),
         d7 + g * (h7 - d7), d8 + g * (h8 - d8), d9 + g * (h9 - d9), d10 + g * (h10 - d10), np.array([0.0, zt])]
    return np.array(c)


def _runout(s: float):
    """(y factor, z factor, z centre) of the nose / tail closure at station fraction s."""
    if s < NOSE_CLOSE:
        e = np.sqrt(max(0.0, 1.0 - (1.0 - s / NOSE_CLOSE) ** 2))
        return NOSE_CLOSE_Y + (1 - NOSE_CLOSE_Y) * e, NOSE_CLOSE_Z + (1 - NOSE_CLOSE_Z) * e, CLOSE_CENTRE_Z[0], e
    if s > 1.0 - TAIL_CLOSE:
        e = np.sqrt(max(0.0, 1.0 - (1.0 - (1.0 - s) / TAIL_CLOSE) ** 2))
        return TAIL_CLOSE_Y + (1 - TAIL_CLOSE_Y) * e, TAIL_CLOSE_Z + (1 - TAIL_CLOSE_Z) * e, CLOSE_CENTRE_Z[1], e
    return 1.0, 1.0, 0.0, 1.0


def raw_half_section(s: float, n_half: int = N_HALF) -> np.ndarray:
    pts = _bspline_closed(half_control(s), n_half)
    fy, fz, zc, _ = _runout(s)
    out = pts.copy()
    out[:, 0] *= fy
    out[:, 1] = zc + (pts[:, 1] - zc) * fz
    out[0, 0] = out[-1, 0] = 0.0
    return out


@lru_cache(maxsize=1)
def fit():
    """Affine fit of the raw lines to the spec box: (y scale, z scale about the underside datum, z datum)."""
    L, W, H, _ = _dims()
    ss = np.linspace(0.0, 1.0, 401)
    ymax = max(raw_half_section(s, 97)[:, 0].max() for s in ss)
    zmax = max(raw_half_section(s, 97)[:, 1].max() for s in ss)
    z0 = float(STATIONS[:, 2].min())
    return (W / 2) / ymax, (H - z0) / (zmax - z0), z0


def s_of_x(x: float) -> float:
    L, _, _, oh = _dims()
    return (oh - x) / L


def x_of_s(s: float) -> float:
    L, _, _, oh = _dims()
    return oh - s * L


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


def station_list(n_mid: int = 46) -> np.ndarray:
    """Station fractions for lofting: uniform in the middle, cosine-clustered inside the nose / tail run-outs."""
    nose = NOSE_CLOSE * (1 - np.cos(np.linspace(0.0, np.pi / 2, 9)))
    tail = 1.0 - TAIL_CLOSE * (1 - np.cos(np.linspace(0.0, np.pi / 2, 7)))[::-1]
    mid = np.linspace(NOSE_CLOSE, 1.0 - TAIL_CLOSE, n_mid)[1:-1]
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
