"""Generate the lap-time tracks (curvature vs distance) from a seeded corner list.  python -m sim.tracks.gen

Neither track is a copy of a real circuit. Each is a list of straights and constant-radius corners with
clothoid (linear-curvature) entries and exits. A seeded jitter (numpy default_rng) varies the design radii and
straight lengths by a few per cent. A small least-squares solve then closes the loop: three straight lengths
and one corner angle are adjusted so that

    end position = start position,   end heading = start heading + 2 pi,   total length = target.

Tracks written (committed; regenerating one is a reviewed change, CLAUDE.md rule 8):
  gt_circuit.csv   Apex GT, about 3.5 km, 12 m wide: hairpins, fast sweepers, a chicane, three long straights
  rc_lot.csv       Apex RC, a 1:10 parking-lot track of about 60 m, 1.5 m wide (cones on a car park)

CSV columns: s_m, kappa_1pm (+ = left turn, ADR 0001), x_m, y_m, psi_rad, w_left_m, w_right_m.
`--check` regenerates in memory and exits 1 if a committed file differs.
"""
from __future__ import annotations

import argparse
import io
import math
import sys
from pathlib import Path

import numpy as np
from scipy.optimize import least_squares

HERE = Path(__file__).resolve().parent
MIN_EDGE_GAP_M = 1.0     # m, smallest allowed gap between the edges of two different parts of a track (overlap check)

# Corner list: ("S", length m) or ("C", angle deg (+ left), radius m). "free_straights" / "free_corner" are the
# closure variables (chosen so that the straights point in independent directions).
TRACKS = {
    "gt_circuit": {
        "seed": 20261209, "length": 3500.0, "width": 12.0, "ds": 1.0, "clothoid": 0.35, "jitter": 0.06,
        "segments": [
            ("S", 720.0),            # 0  main straight (east)
            ("C", 90.0, 30.0),       # 1  T1 heavy-braking left
            ("S", 260.0),            # 2
            ("C", -45.0, 130.0),     # 3  T2 fast right
            ("C", 135.0, 65.0),      # 4  T3 long left sweeper
            ("S", 420.0),            # 5  back straight (west)
            ("C", -35.0, 180.0),     # 6  T4/T5 fast esses
            ("C", 35.0, 180.0),      # 7
            ("S", 200.0),            # 8
            ("C", 120.0, 20.0),      # 9  T6 hairpin (left)
            ("S", 160.0),            # 10
            ("C", -40.0, 35.0),      # 11 chicane right
            ("C", 40.0, 35.0),       # 12 chicane left
            ("S", 250.0),            # 13
            ("C", -60.0, 55.0),      # 14 T9 medium right
            ("C", 120.0, 40.0),      # 15 T10 medium-slow left
            ("S", 150.0),            # 16
            ("C", 0.0, 250.0),       # 17 closing kink: its angle is a closure variable (comes out ~0 here)
        ],
        "free_straights": [0, 2, 5], "free_corner": 17,
    },
    "rc_lot": {
        "seed": 20261210, "length": 60.0, "width": 1.5, "ds": 0.05, "clothoid": 0.30, "jitter": 0.05,
        "segments": [
            ("S", 13.0),             # 0  start straight along the car-park row
            ("C", 180.0, 1.6),       # 1  hairpin around the end cone
            ("S", 4.0),              # 2
            ("C", -60.0, 3.0),       # 3  right
            ("C", 90.0, 2.4),        # 4  left sweeper
            ("S", 5.0),              # 5
            ("C", -45.0, 1.8),       # 6  slalom right
            ("C", 45.0, 1.8),        # 7  slalom left
            ("S", 3.0),              # 8
            ("C", 150.0, 1.3),       # 9  tight hairpin
            ("S", 3.0),              # 10
            ("C", 0.0, 6.0),         # 11 closing kink: its angle is a closure variable (comes out ~0 here)
        ],
        "free_straights": [0, 2, 5], "free_corner": 11,
    },
}


def pieces_of(segments, clothoid: float):
    """(length, k0, k1) pieces with linear curvature: straights, clothoid ramps and arcs."""
    pieces = []
    for seg in segments:
        if seg[0] == "S":
            pieces.append((seg[1], 0.0, 0.0))
            continue
        _, ang, R = seg
        th = math.radians(ang)
        k = math.copysign(1.0 / R, th) if th != 0.0 else 0.0
        lt = min(clothoid * R, 0.45 * abs(th) * R) if th != 0.0 else 0.0   # clothoid length
        la = abs(th) * R - lt                     # heading = k (la + lt): two half-ramps add k lt
        pieces += [(lt, 0.0, k), (max(la, 0.0), k, k), (lt, k, 0.0)]
    return pieces


def endpoint(pieces, sub: int = 64):
    """End position and heading of a piece list, smooth in the piece parameters (Simpson per piece)."""
    x = y = psi = 0.0
    for ln, k0, k1 in pieces:
        if ln <= 0:
            continue
        t = np.linspace(0.0, ln, 2 * sub + 1)
        ph = psi + k0 * t + (k1 - k0) * t * t / (2 * ln)
        w = np.ones_like(t)
        w[1:-1:2], w[2:-1:2] = 4.0, 2.0
        h = ln / (2 * sub) / 3.0
        x += h * float(np.dot(w, np.cos(ph)))
        y += h * float(np.dot(w, np.sin(ph)))
        psi = float(ph[-1])
    return x, y, psi, sum(p[0] for p in pieces)


def curvature_profile(segments, ds: float, clothoid: float):
    """Curvature at the nodes s = 0, ds, 2 ds, ... (the closing node s = L is not repeated)."""
    pieces = pieces_of(segments, clothoid)
    edges = np.cumsum([0.0] + [p[0] for p in pieces])
    L = edges[-1]
    n = max(int(round(L / ds)), 8)
    s = np.arange(n) * (L / n)
    kap = np.zeros(n)
    for (ln, k0, k1), a in zip(pieces, edges[:-1]):
        if ln <= 0:
            continue
        m = (s >= a) & (s < a + ln)
        kap[m] = k0 + (k1 - k0) * (s[m] - a) / ln
    return s, kap, L


def integrate(s: np.ndarray, kap: np.ndarray, L: float):
    """Heading and position by trapezoidal integration of the closed curvature profile (returns n + 1 points)."""
    ds = np.diff(np.append(s, L))
    k_next = np.append(kap[1:], kap[0])
    psi = np.concatenate([[0.0], np.cumsum(0.5 * (kap + k_next) * ds)])
    psi_mid = 0.5 * (psi[:-1] + psi[1:])
    x = np.concatenate([[0.0], np.cumsum(np.cos(psi_mid) * ds)])
    y = np.concatenate([[0.0], np.cumsum(np.sin(psi_mid) * ds)])
    return psi, x, y


def build(name: str):
    cfg = TRACKS[name]
    rng = np.random.default_rng(cfg["seed"])
    base = []
    for seg in cfg["segments"]:
        j = 1.0 + cfg["jitter"] * rng.uniform(-1.0, 1.0)
        base.append(("S", seg[1] * j) if seg[0] == "S" else ("C", seg[1], seg[2] * j))
    fs, fc = cfg["free_straights"], cfg["free_corner"]

    def segs(x):
        out = list(base)
        for i, v in zip(fs, x[:3]):
            out[i] = ("S", v)
        out[fc] = ("C", x[3], base[fc][2])
        return out

    def resid(x):
        xx, yy, psi, L = endpoint(pieces_of(segs(x), cfg["clothoid"]))
        sc = cfg["length"]
        return [xx / sc, yy / sc, psi - 2 * math.pi, (L - cfg["length"]) / sc]

    x0 = [base[i][1] for i in fs] + [base[fc][1] if base[fc][1] != 0 else 30.0]
    lo = [0.5 * cfg["width"]] * 3 + [-170.0]
    sol = least_squares(resid, x0, bounds=(lo, [np.inf] * 3 + [170.0]), xtol=1e-14, ftol=1e-14, gtol=1e-14)
    if max(abs(r) for r in sol.fun) > 1e-7:
        raise RuntimeError(f"{name}: loop closure failed {sol.fun}")
    final = segs(sol.x)
    s, k, L = curvature_profile(final, cfg["ds"], cfg["clothoid"])
    # remove the tiny residual heading error so the profile closes exactly (distributed over the lap)
    k = k - (np.trapezoid(np.append(k, k[0]), np.append(s, L)) - 2 * math.pi) / L
    psi, x, y = integrate(s, k, L)
    # residual position gap after rounding to the output grid: spread linearly (sub-mm on these grids)
    f = np.append(s, L) / L
    x, y = x - f * x[-1], y - f * y[-1]
    w = cfg["width"] / 2
    return {"s": s, "kappa": k, "x": x[:-1], "y": y[:-1], "psi": psi[:-1], "L": L, "w": w, "segments": final}


def min_clearance(t) -> float:
    """Smallest distance between centreline points more than 3 track widths apart along the lap (overlap check)."""
    p = np.c_[t["x"], t["y"]]
    s = t["s"]
    L = t["L"]
    step = max(1, len(p) // 1500)
    q, sq = p[::step], s[::step]
    d = np.hypot(q[:, None, 0] - q[None, :, 0], q[:, None, 1] - q[None, :, 1])
    ds = np.abs(sq[:, None] - sq[None, :])
    ds = np.minimum(ds, L - ds)
    d[ds < 6 * t["w"] + 1e-9] = np.inf
    return float(d.min())


def to_csv(name: str, t) -> str:
    cfg = TRACKS[name]
    out = io.StringIO()
    out.write(f"# {name}: generated by sim/tracks/gen.py (seed {cfg['seed']}), length {t['L']:.3f} m, "
              f"width {2 * t['w']:.2f} m. MODELLED track, not a copy of a real circuit.\n")
    out.write("s_m,kappa_1pm,x_m,y_m,psi_rad,w_left_m,w_right_m\n")
    for i in range(len(t["s"])):
        out.write(f"{t['s'][i]:.6f},{t['kappa'][i]:.10f},{t['x'][i]:.6f},{t['y'][i]:.6f},{t['psi'][i]:.9f},"
                  f"{t['w']:.3f},{t['w']:.3f}\n")
    return out.getvalue()


def main(argv=None) -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--check", action="store_true", help="exit 1 if a committed CSV differs")
    a = ap.parse_args(argv)
    bad = 0
    for name in TRACKS:
        t = build(name)
        txt = to_csv(name, t)
        path = HERE / f"{name}.csv"
        clr = min_clearance(t)
        print(f"{name}: L = {t['L']:.2f} m, {len(t['s'])} nodes, closest approach of two track parts "
              f"{clr:.2f} m centre to centre (width {2 * t['w']:.1f} m)")
        if clr < 2 * t["w"] + MIN_EDGE_GAP_M:
            print(f"  FAIL: {name} overlaps itself")
            bad += 1
        if a.check:
            if not path.exists() or path.read_text() != txt:
                print(f"  {path.name} differs from the generator")
                bad += 1
        else:
            path.write_text(txt)
    return 1 if bad else 0


if __name__ == "__main__":
    sys.exit(main())
