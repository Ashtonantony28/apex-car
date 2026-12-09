"""Quasi-steady-state (QSS) lap-time simulation for the Apex GT and the Apex RC.  MODELLED.

    python -m sim.laptime            # both vehicles: lap times, racing lines, sensitivities, plots, summary.json
    python -m sim.laptime --quick    # no sensitivity study

Everything here is modelled: there is no full-size car, and the RC car has not been built (CLAUDE.md rule 5).

Method
------
1. **g-g-v envelope** (`QSSVehicle`, `GGV`). The steady-state force balance of the 7-DOF model in
   sim/dynamics.py, at speed v, longitudinal acceleration ax and lateral acceleration ay:
   * wheel loads: static axle loads, longitudinal transfer m h ax / L, lateral transfer per axle through the roll
     centres and the roll-stiffness split, aero lift. The coefficients are read from a `Vehicle7` built on the
     same `VehicleParams`, so the envelope and the time-domain model use one load-transfer model.
   * tyres: sim/tyre.py peak forces Fx_max = Dx mu Fz lf(Fz), Fy_max = Dy mu Fz lf(Fz) (load sensitivity), and
     combined slip on the friction ellipse (Fx/Fx_max)^2 + (Fy/Fy_max)^2 <= 1 (the similarity method in
     sim/tyre.py puts the combined peak on this ellipse).
   * the axle lateral forces m ay b/L (front) and m ay a/L (rear) come from yaw-moment balance. Each axle
     shares its force between its wheels at equal utilisation; whatever ellipse is left is longitudinal grip.
   * drive: rear wheels, open differential 2 min(cap_L, cap_R), or torque-biasing (TBR) min(sum, (1 + TBR) min).
     Car: Redline WOT curve x best gear x final drive x efficiency (clutch-slip torque at `sim.launch_rpm` in 1st
     below it, nothing above the rev limit), engine and wheel inertia as equivalent mass. RC: brushed motor at
     full duty with battery sag and the continuous current limit (the sim.rc_plant equations), armature inertia
     reflected through the gearing.
   * brakes: car = brakes.max_decel_g split by brakes.front_bias (torque limit per axle), per-wheel ABS at the front
     and select-low at the rear. RC = rear only (motor short brake through the open diff: 2 min(cap_L, cap_R)),
     limited also by the short-brake current e / R_loop, which fades at low speed.
   * aero drag and rolling resistance on every wheel load.
   The resulting envelope ax_max(v, ay), ax_min(v, ay), ay_max(v) is tabulated on a (v, ay / ay_max) grid.
2. **Speed profile** (`speed_profile`). Track = curvature vs distance. The corner-speed cap
   v_cap = max v with v^2 |kappa| <= ay_max(v), then the forward pass v_{i+1}^2 = v_i^2 + 2 ax_max ds and the
   backward pass v_{i-1}^2 = v_i^2 - 2 ax_min ds, taking the lower one. The lap is a flying lap: it starts at the
   slowest corner, where v = v_cap. Car upshifts cost `powertrain.shift_time` with no drive torque.
   Segment time = 2 ds / (v_i + v_{i+1}), which is exact for constant acceleration.
3. **Racing line** (`racing_line`). Minimum curvature: lateral offsets alpha (+ = left) within the track width
   less the vehicle half-width. The curvature of the offset path, linearised in the Frenet frame, is
   kappa_p ~ kappa + kappa^2 alpha + alpha''. The objective sum(kappa_p^2) is a bounded linear least-squares problem, i.e. a
   convex box QP, solved by a primal-dual interior-point method (`box_qp`; scipy lsq_linear and ADMM were too slow
   at 3500 nodes). It is re-linearised about the new line a few times; the bounds are always measured to the
   original edges.
   On a plain circle the analytic minimum-curvature line is the concentric circle at the OUTER edge, because the
   curvature 1/(R + |alpha|) falls as the line moves out. tests/test_laptime.py checks this.
4. Outputs: lap time, speed trace, g-g diagram, gear use, sector times, RC energy per lap and laps per pack, and
   the lap-time sensitivity to mass, power, Cd A, tyre mu and CG height.

Not modelled: transients (yaw, roll and pitch dynamics, tyre relaxation); kerbs, banking and elevation; driver
error; yaw moment from the longitudinal forces in the axle force split; tyre and brake temperature; fuel burn.
These make the lap time optimistic, as every QSS lap time is.
"""
from __future__ import annotations

import argparse
import csv
import json
import math
from dataclasses import dataclass, replace
from pathlib import Path

import numpy as np

from apex import spec as _spec
from sim.dynamics import G, Vehicle7, VehicleParams, params_from_spec

ROOT = Path(__file__).resolve().parent.parent
TRACKS = Path(__file__).resolve().parent / "tracks"
OUT = ROOT / "out" / "laptime"
DEFAULT_TRACK = {"car": "gt_circuit", "rc": "rc_lot"}

# numerical settings (not physics)
N_V = 121              # speed grid points of the g-g-v table
N_AY = 41              # lateral grid points (ay / ay_max = sin(pi/2 u), u uniform: dense near the limit)
FP_ITER = 60           # fixed-point iterations for the load-transfer / acceleration coupling
FP_TOL = 1e-9          # m/s^2
BISECT_ITER = 48
RL_ITER = 3            # racing-line re-linearisations
RL_REG = 1e-9          # Tikhonov weight on the offsets (picks the centreline where the objective is flat)
N_SECTORS = 3
SENS_STEP = 0.05       # +-5 % central differences for the sensitivities


# ================================================================================================= tracks
@dataclass
class Track:
    name: str
    s: np.ndarray          # m, node distance from the start line (s[0] = 0), length n
    kappa: np.ndarray      # 1/m, + = left
    x: np.ndarray
    y: np.ndarray
    psi: np.ndarray
    w_left: np.ndarray     # m, centreline to the left edge
    w_right: np.ndarray
    length: float          # m, closed-lap length (node n would be s = length = node 0)
    closed: bool = True

    @property
    def n(self) -> int:
        return len(self.s)

    @property
    def ds(self) -> np.ndarray:
        """Segment lengths i -> i+1 (the last one closes the lap on a closed track)."""
        return np.diff(np.append(self.s, self.length)) if self.closed else np.diff(self.s)


def load_track(name: str) -> Track:
    path = TRACKS / f"{name}.csv"
    with open(path) as f:
        rows = list(csv.DictReader(line for line in f if not line.startswith("#")))
    col = {k: np.array([float(r[k]) for r in rows]) for k in rows[0]}
    s = col["s_m"]
    length = float(s[-1] + (s[-1] - s[-2]))
    return Track(name, s, col["kappa_1pm"], col["x_m"], col["y_m"], col["psi_rad"], col["w_left_m"],
                 col["w_right_m"], length)


def circle_track(radius: float, width: float, ds: float) -> Track:
    """Plain circle, counter-clockwise (left turn), for the analytic tests."""
    n = int(round(2 * math.pi * radius / ds))
    L = 2 * math.pi * radius
    s = np.arange(n) * L / n
    th = s / radius
    return Track(f"circle_R{radius:g}", s, np.full(n, 1.0 / radius), radius * np.sin(th), radius * (1 - np.cos(th)),
                 th, np.full(n, width / 2), np.full(n, width / 2), L)


def track_from_xy(name: str, x: np.ndarray, y: np.ndarray, ds: float, w_left=None, w_right=None) -> Track:
    """Closed track through the points (x, y) by a periodic cubic spline, resampled at a uniform ds."""
    from scipy.interpolate import CubicSpline
    p = np.c_[np.append(x, x[0]), np.append(y, y[0])]
    u = np.concatenate([[0.0], np.cumsum(np.hypot(*np.diff(p, axis=0).T))])
    sp = CubicSpline(u, p, bc_type="periodic")
    # arc length of the spline itself (fine quadrature), then uniform resampling in arc length
    uf = np.linspace(0.0, u[-1], 20 * len(p) + 1)
    d1 = sp(uf, 1)
    sf = np.concatenate([[0.0], np.cumsum(0.5 * (np.hypot(*d1[1:].T) + np.hypot(*d1[:-1].T)) * np.diff(uf))])
    L = float(sf[-1])
    n = max(int(round(L / ds)), 8)
    s = np.arange(n) * L / n
    uu = np.interp(s, sf, uf)
    q, q1, q2 = sp(uu), sp(uu, 1), sp(uu, 2)
    kap = (q1[:, 0] * q2[:, 1] - q1[:, 1] * q2[:, 0]) / np.hypot(q1[:, 0], q1[:, 1]) ** 3
    psi = np.unwrap(np.arctan2(q1[:, 1], q1[:, 0]))
    wl = np.zeros(n) if w_left is None else np.interp(s, np.linspace(0, L, len(w_left), endpoint=False), w_left)
    wr = np.zeros(n) if w_right is None else np.interp(s, np.linspace(0, L, len(w_right), endpoint=False), w_right)
    return Track(name, s, kap, q[:, 0], q[:, 1], psi, wl, wr, L)


# ================================================================================================= vehicle
class QSSVehicle:
    """Steady-state force balance of the 7-DOF model (see module docstring)."""

    def __init__(self, name: str, p: VehicleParams | None = None, mu: float = 1.0, power_scale: float = 1.0,
                 unlimited_power: bool = False, soc: float | None = None):
        self.name = name
        self.sp = _spec.load(name)
        self.p = p or params_from_spec(name)
        self.mu = mu
        self.power_scale = power_scale
        self.unlimited = unlimited_power
        p = self.p
        v7 = Vehicle7(p, mu)                       # the time-domain model's load-transfer coefficients
        self.fz_f0, self.fz_r0 = v7._fz_f0, v7._fz_r0
        self.lt_x, self.lt_f, self.lt_r = v7._lt_x, v7._lt_f, v7._lt_r
        self.m_wheels_front = 2 * p.jw_f / p.rw_f ** 2
        self.m_wheels = self.m_wheels_front + 2 * p.jw_r / p.rw_r ** 2
        if name == "car":
            from sim.performance import Engine
            pt, sim = self.sp["powertrain"], self.sp["sim"]
            self.engine = Engine()
            self.gears = list(pt["gear_ratios"])
            self.fd, self.eta = pt["final_drive"], pt["driveline_efficiency"]
            self.j_engine = pt["engine_inertia"]
            self.shift_time = pt["shift_time"]
            self.w_launch = sim["launch_rpm"] * math.pi / 30
            self.redline_w = pt["redline_rpm"] * math.pi / 30
            br = self.sp["brakes"]
            f_tot = p.m * G * br["max_decel_g"]
            self.brake_dem = (f_tot * br["front_bias"], f_tot * (1 - br["front_bias"]))
            self.width = self.sp["dimensions"]["overall_width"]
        else:
            from sim.rc_plant import RCPlant
            pl = RCPlant(noise=False)
            pl.soc = self.sp["sim"]["topspeed_soc"] if soc is None else soc
            self.plant = pl
            self.ocv = pl.ocv()
            self.r_loop = pl.r_motor + 2 * pl.rds25 * (1 + pl.rds_tc * (pl.t_amb - 25.0)) + pl.r_shunt
            self.i_lim = self.sp["electronics"]["current_limit_a"]
            self.m_motor = pl.j_carrier / p.rw_r ** 2
            self.shift_time = 0.0
            self.brake_dem = (0.0, math.inf)
            self.width = self.sp["dimensions"]["body_width"]

    # ---------------------------------------------------------------------------------- powertrain
    def best_gear(self, v: float) -> int:
        """1-based gear giving the most wheel force at v (0 for the single-ratio RC)."""
        if self.name != "car":
            return 0
        best, gi = -1.0, 1
        for i, g in enumerate(self.gears):
            f = self._gear_force(v, g)
            if f > best:
                best, gi = f, i + 1
        return gi

    def _gear_force(self, v: float, g: float) -> float:
        n = g * self.fd
        w = v / self.p.rw_r * n
        if w >= self.redline_w:
            return 0.0
        if w < self.w_launch and g == self.gears[0]:
            w = self.w_launch            # clutch-slip launch in 1st: the engine is held at the launch rpm
        return self.engine.torque(w * 30 / math.pi) * n * self.eta / self.p.rw_r

    def drive(self, v: float):
        """(max drive force at the wheels N, equivalent rotating mass kg) at speed v."""
        if self.unlimited:
            return math.inf, 0.0
        if self.name == "car":
            g = self.gears[self.best_gear(v) - 1]
            n = g * self.fd
            slipping = g == self.gears[0] and v / self.p.rw_r * n < self.w_launch   # clutch slips: engine held at
            m_eng = 0.0 if slipping else self.j_engine * n * n / self.p.rw_r ** 2  # launch rpm, no inertia reflected
            return self.power_scale * self._gear_force(v, g), self.m_wheels + m_eng
        pl = self.plant
        w_m = v / self.p.rw_r * pl.ratio
        e = pl.kt * w_m
        vb = (self.ocv - pl.r_int * pl.i_elec + pl.r_int * e / self.r_loop) / (1 + pl.r_int / self.r_loop)
        i = min((vb - e) / self.r_loop, self.i_lim)
        f = (pl.kt * i - pl.t_loss * math.tanh(w_m / pl._w_eps)) * pl.ratio * pl.eta / self.p.rw_r
        return self.power_scale * f, self.m_wheels + self.m_motor

    def brake_limit_rear_rc(self, v: float) -> float:
        """RC: rear-axle force the motor short brake can give at full duty, i = e / R_loop (capped)."""
        pl = self.plant
        w_m = v / self.p.rw_r * pl.ratio
        i = min(pl.kt * w_m / self.r_loop, self.i_lim)
        return (pl.kt * i + pl.t_loss * math.tanh(w_m / pl._w_eps)) * pl.ratio / pl.eta / self.p.rw_r

    def resist(self, v: float, fz_sum: float | None = None) -> float:
        p = self.p
        if fz_sum is None:
            fz_sum = p.m * G - (p.lift_f + p.lift_r) * v * v      # Vehicle7: 0.5 lift per wheel, i.e. lift per axle
        return p.drag * v * v + p.f_rr * fz_sum

    # ---------------------------------------------------------------------------------- tyres
    def loads(self, v: float, ax: float, ay: float):
        p = self.p
        v2 = v * v
        dfx = self.lt_x * ax
        dff, dfr = self.lt_f * abs(ay), self.lt_r * abs(ay)
        ff = self.fz_f0 - dfx - 0.5 * p.lift_f * v2
        fr = self.fz_r0 + dfx - 0.5 * p.lift_r * v2
        return (max(ff - dff, 0.0), max(ff + dff, 0.0), max(fr - dfr, 0.0), max(fr + dfr, 0.0))

    def _long_caps(self, v: float, ax: float, ay: float):
        """(drive force cap, brake force cap, rolling resistance, feasible) at (v, ax, ay)."""
        p = self.p
        fz = self.loads(v, ax, ay)
        mu = self.mu
        fxm, fym = [], []
        for i, f in enumerate(fz):
            t = p.tyre_f if i < 2 else p.tyre_r
            lf = t.load_factor(f) if f > 0 else 0.0
            fxm.append(t.Dx * mu * f * lf)
            fym.append(t.Dy * mu * f * lf)
        fy_req = (p.m * abs(ay) * p.b / p.L, p.m * abs(ay) * p.a / p.L)
        rem = [0.0] * 4
        feasible = True
        for ax_i, (i0, i1) in enumerate(((0, 1), (2, 3))):
            cap = fym[i0] + fym[i1]
            u = fy_req[ax_i] / cap if cap > 0 else (0.0 if fy_req[ax_i] == 0 else math.inf)
            if u > 1.0:
                feasible = False
                u = 1.0
            k = math.sqrt(max(0.0, 1.0 - u * u))
            rem[i0], rem[i1] = fxm[i0] * k, fxm[i1] * k
        lo, hi = min(rem[2], rem[3]), max(rem[2], rem[3])
        f_drive = 2 * lo if p.tbr <= 1.0 else min(lo + hi, (1 + p.tbr) * lo)
        front = rem[0] + rem[1]                     # per-wheel ABS at the front
        rear = 2 * lo                               # select-low at the rear (RC: open diff, equal torque)
        f_brake = min(front, self.brake_dem[0]) + min(rear, self.brake_dem[1])
        if self.name == "rc":
            f_brake = min(rear, self.brake_limit_rear_rc(v))
        return f_drive, f_brake, p.f_rr * sum(fz), feasible

    def _accel(self, v: float, ax: float, ay: float, braking: bool):
        f_drive, f_brake, rr, ok = self._long_caps(v, ax, ay)
        res = self.p.drag * v * v + rr
        if braking:
            return -(f_brake + res) / self.p.m, ok
        a_tyre = (f_drive - res) / (self.p.m + self.m_wheels_front)
        f_pow, m_rot = self.drive(v)
        a_pow = (f_pow - res) / (self.p.m + m_rot) if math.isfinite(f_pow) else math.inf
        return min(a_tyre, a_pow), ok

    def ax_limit(self, v: float, ay: float, braking: bool) -> float:
        """Largest (accelerating) or most negative (braking) steady ax at (v, ay); nan if (v, ay) is infeasible."""
        a, ok = self._accel(v, 0.0, ay, braking)
        if not ok:
            return math.nan
        ax_ok = 0.0
        for _ in range(FP_ITER):
            a_new, ok = self._accel(v, a, ay, braking)
            if not ok:                              # load transfer at this ax overloads an axle laterally:
                lo, hi = ax_ok, a                   # find the feasibility boundary between the last good ax and a
                for _ in range(BISECT_ITER):
                    mid = 0.5 * (lo + hi)
                    am, okm = self._accel(v, mid, ay, braking)
                    if okm and (am >= mid if not braking else am <= mid):
                        lo = mid
                    else:
                        hi = mid
                return lo
            ax_ok = a
            if abs(a_new - a) < FP_TOL:
                return a_new
            a = a_new
        return a

    def ay_limit(self, v: float) -> float:
        """Largest |ay| at which the vehicle can hold speed v (ax_max >= 0)."""
        def ok(ay):
            a = self.ax_limit(v, ay, False)
            return not math.isnan(a) and a >= 0.0
        lo, hi = 0.0, 3.0 * G * self.mu * max(self.p.tyre_f.Dy, self.p.tyre_r.Dy)
        if not ok(0.0):
            return 0.0
        for _ in range(BISECT_ITER):
            mid = 0.5 * (lo + hi)
            lo, hi = (mid, hi) if ok(mid) else (lo, mid)
        return lo

    def top_speed(self) -> float:
        """Straight-line speed where the drive force equals the road load (QSS check of performance.py)."""
        from scipy.optimize import brentq
        f = lambda v: self.drive(v)[0] - self.resist(v)       # noqa: E731
        vs = np.linspace(1.0, 150.0 if self.name == "car" else 30.0, 600)
        fv = np.array([f(v) for v in vs])
        idx = np.where(fv >= 0)[0][-1]
        return float(brentq(f, vs[idx], vs[idx + 1])) if idx + 1 < len(vs) else float(vs[-1])

    def envelope(self, v_max: float | None = None) -> "GGV":
        if v_max is None:
            v_max = (self.top_speed() * 1.03) if not self.unlimited else 3 * math.sqrt(G * 1000.0)
        vg = np.linspace(0.0, v_max, N_V)
        u = np.linspace(0.0, 1.0, N_AY)
        frac = np.sin(0.5 * math.pi * u)
        ayl = np.array([self.ay_limit(v) for v in vg])
        axp = np.zeros((N_V, N_AY))
        axb = np.zeros((N_V, N_AY))
        for i, v in enumerate(vg):
            for j, f in enumerate(frac):
                ay = f * ayl[i]
                a1, a2 = self.ax_limit(v, ay, False), self.ax_limit(v, ay, True)
                axp[i, j] = 0.0 if math.isnan(a1) else a1
                axb[i, j] = 0.0 if math.isnan(a2) else a2
        # at the limit itself the forward pass may only hold speed: ax_max(ay_max) is >= 0 by construction
        return GGV(vg, ayl, u, axp, axb, self)


@dataclass
class GGV:
    """Tabulated g-g-v envelope. ax tables are indexed [speed, u] with ay = sin(pi/2 u) ay_max(v)."""
    v: np.ndarray
    ay_max_tab: np.ndarray
    u: np.ndarray
    ax_max_tab: np.ndarray
    ax_min_tab: np.ndarray
    veh: QSSVehicle

    def ay_max(self, v: float) -> float:
        return float(np.interp(v, self.v, self.ay_max_tab))

    def _interp(self, tab, v: float, ay: float) -> float:
        vg = self.v
        x = (min(max(v, vg[0]), vg[-1]) - vg[0]) / (vg[1] - vg[0])
        i = min(int(x), len(vg) - 2)
        fv = x - i
        aym = self.ay_max_tab[i] * (1 - fv) + self.ay_max_tab[i + 1] * fv
        r = min(abs(ay) / aym, 1.0) if aym > 0 else 1.0
        uu = math.asin(r) * 2 / math.pi * (len(self.u) - 1)
        j = min(int(uu), len(self.u) - 2)
        fu = uu - j
        return ((tab[i, j] * (1 - fu) + tab[i, j + 1] * fu) * (1 - fv)
                + (tab[i + 1, j] * (1 - fu) + tab[i + 1, j + 1] * fu) * fv)

    def ax_max(self, v: float, ay: float) -> float:
        return self._interp(self.ax_max_tab, v, ay)

    def ax_min(self, v: float, ay: float) -> float:
        return self._interp(self.ax_min_tab, v, ay)

    def v_cap(self, kappa: np.ndarray) -> np.ndarray:
        """Corner-speed cap per node: the largest v with v^2 |kappa| <= ay_max(v) (linear between grid speeds)."""
        k = np.abs(np.asarray(kappa, dtype=float))[:, None]
        h = self.ay_max_tab[None, :] - self.v[None, :] ** 2 * k
        out = np.full(k.shape[0], self.v[-1])
        bad = h < 0
        has = bad.any(axis=1)
        j = np.argmax(bad, axis=1)
        for r in np.where(has)[0]:
            jj = j[r]
            if jj == 0:
                out[r] = 0.0
                continue
            # inside the bracket ay_max is linear in v (the table interpolation), so v^2 k = ay_max(v) is a
            # quadratic: solve it exactly (k v^2 - c1 v - c0 = 0, the root in the bracket)
            v0, v1 = self.v[jj - 1], self.v[jj]
            a0, a1 = self.ay_max_tab[jj - 1], self.ay_max_tab[jj]
            kk = k[r, 0]
            c1 = (a1 - a0) / (v1 - v0)
            c0 = a0 - c1 * v0
            out[r] = (c1 + math.sqrt(c1 * c1 + 4 * kk * c0)) / (2 * kk)
        return out


# ================================================================================================= profile
def speed_profile(track: Track, ggv: GGV) -> dict:
    """Flying-lap QSS speed profile (forward/backward passes). Arrays are in the track's own node order and
    have n + 1 entries on a closed track (the last one is the start line again)."""
    veh = ggv.veh
    n = track.n
    kap = track.kappa
    ds = track.ds
    vcap = ggv.v_cap(kap)
    k0 = int(np.argmin(vcap)) if track.closed else 0
    order = np.r_[np.arange(k0, n), np.arange(0, k0), k0] if track.closed else np.arange(n)
    kk, cap = kap[order], vcap[order]
    dd = ds[order[:-1]] if track.closed else ds
    m = len(order)
    # forward pass (with upshift dead time on the car)
    vf = np.zeros(m)
    vf[0] = cap[0]
    gear_now = veh.best_gear(vf[0])
    shift_left = 0.0
    m_coast = veh.p.m + veh.m_wheels
    for i in range(m - 1):
        v = vf[i]
        if shift_left <= 0.0:
            g = veh.best_gear(v)
            if veh.name == "car" and g > gear_now:
                shift_left = veh.shift_time         # upshift: no drive torque for the shift time
                gear_now = g
            elif g < gear_now and v >= cap[i]:
                gear_now = g                        # downshifts happen in the corners (free: braking needs no torque)
        if shift_left > 0.0:
            a = -veh.resist(v) / m_coast
            shift_left -= dd[i] / max(v, 1e-3)
        else:
            a = ggv.ax_max(v, v * v * kk[i])
        vf[i + 1] = min(math.sqrt(max(v * v + 2 * a * dd[i], 0.0)), cap[i + 1])
    # backward pass
    vb = np.zeros(m)
    vb[-1] = cap[-1] if track.closed else vf[-1]
    for i in range(m - 1, 0, -1):
        v = vb[i]
        a = ggv.ax_min(v, v * v * kk[i])
        vb[i - 1] = min(math.sqrt(max(v * v - 2 * a * dd[i - 1], 0.0)), cap[i - 1])
    v = np.minimum(vf, vb)
    dt = 2 * dd / np.maximum(v[:-1] + v[1:], 1e-9)
    ax = (v[1:] ** 2 - v[:-1] ** 2) / (2 * dd)
    # back to the track's node order, starting at the start line
    inv = np.argsort(order[:-1]) if track.closed else np.argsort(order)
    if track.closed:
        dbg = {"v_fwd": np.append(vf[:-1][inv], vf[:-1][inv][0]), "v_bwd": np.append(vb[:-1][inv], vb[:-1][inv][0])}
        v_n = np.append(v[:-1][inv], v[:-1][inv][0])
        dt_n, ax_n = dt[inv], ax[inv]
    else:
        dbg = {"v_fwd": vf, "v_bwd": vb}
        v_n, dt_n, ax_n = v[inv], dt, ax
    t = np.concatenate([[0.0], np.cumsum(dt_n)])
    s = np.append(track.s, track.length) if track.closed else track.s
    ay_n = v_n[:-1] ** 2 * kap if track.closed else v_n ** 2 * kap
    gears = np.array([veh.best_gear(x) for x in v_n[:-1]]) if veh.name == "car" else np.zeros(len(dt_n), int)
    # full throttle: accelerating at (>= 99 % of) the envelope's ax_max
    axm = np.array([ggv.ax_max(v_n[i], ay_n[i]) for i in range(len(dt_n))])
    full = (ax_n > 0) & (ax_n >= 0.99 * axm)
    sect_edges = np.linspace(0.0, s[-1], N_SECTORS + 1)
    t_at = np.interp(sect_edges, s, t)
    out = {"track": track.name, "vehicle": veh.name, "lap_time_s": float(t[-1]), "s": s, "v": v_n, "t": t,
           "ax": ax_n, "ay": ay_n, "dt": dt_n, "gear": gears, "v_cap": np.append(vcap, vcap[0]) if track.closed else vcap,
           "sector_times_s": [float(x) for x in np.diff(t_at)], "full_throttle_frac": float(dt_n[full].sum() / t[-1]),
           "v_max": float(v_n.max()), "v_min": float(v_n.min()), "v_mean": float(s[-1] / t[-1]), **dbg}
    if veh.name == "car":
        out["gear_time_frac"] = {int(g): float(dt_n[gears == g].sum() / t[-1]) for g in range(1, len(veh.gears) + 1)}
        out["upshifts_per_lap"] = int(np.sum(np.diff(np.append(gears, gears[0])) > 0))
    return out


def straight_line(veh: QSSVehicle, ggv: GGV, v0: float, v1: float, ds: float = 0.01) -> dict:
    """Straight-line run from v0 to v1 (accelerating if v1 > v0, braking otherwise), QSS on the envelope."""
    v, x, t = v0, 0.0, 0.0
    accel = v1 > v0
    gear_now, shift_left = veh.best_gear(v0), 0.0
    m_coast = veh.p.m + veh.m_wheels
    while (v < v1) if accel else (v > v1):
        if accel:
            g = veh.best_gear(v)
            if veh.name == "car" and g > gear_now and shift_left <= 0.0:
                shift_left = veh.shift_time         # upshift only: no downshift while accelerating
                gear_now = g
            if shift_left > 0.0:
                a = -veh.resist(v) / m_coast
                shift_left -= ds / max(v, 1e-3)
            else:
                a = ggv.ax_max(v, 0.0)
        else:
            a = ggv.ax_min(v, 0.0)
        v2 = max(v * v + 2 * a * ds, 0.0)
        vn = math.sqrt(v2)
        target = v1
        if (accel and vn >= target) or (not accel and vn <= target):  # last partial step to the exact end speed
            dx = (target * target - v * v) / (2 * a)
            t += 2 * dx / (v + target) if v + target > 0 else 0.0
            x += dx
            v = target
            break
        t += 2 * ds / (v + vn)
        x += ds
        v = vn
    return {"t_s": t, "distance_m": x}


# ================================================================================================= racing line
def box_qp(H, g, lo, hi, tol: float = 1e-11, max_iter: int = 200) -> np.ndarray:
    """min 1/2 x'Hx + g'x  s.t. lo <= x <= hi, H sparse symmetric positive definite.

    Primal-dual interior point (path following, J. Nocedal and S. Wright, "Numerical Optimization", 2nd ed.,
    ch. 16.6) with slacks s1 = x - lo, s2 = hi - x and multipliers z1, z2. Each Newton step solves
    (H + Z1/S1 + Z2/S2) dx = r with one sparse LU, so it converges in a few tens of steps however badly H is
    conditioned (D2'D2 on thousands of nodes defeats first-order methods)."""
    from scipy import sparse
    from scipy.sparse.linalg import splu
    fixed = hi - lo <= 1e-12 * (1.0 + np.abs(hi))
    if fixed.any():                                           # eliminate variables with lo == hi
        x = np.where(fixed, lo, 0.0)
        Hc = H.tocsc()
        fr = ~fixed
        if fr.any():
            x[fr] = box_qp(Hc[fr][:, fr], g[fr] + Hc[fr][:, fixed] @ lo[fixed], lo[fr], hi[fr], tol, max_iter)
        return x
    n = len(g)
    c = 1.0 / max(float(H.diagonal().mean()), 1e-300)        # scale the objective to O(1)
    Hs, gs = (H * c).tocsc(), g * c
    w = hi - lo
    x = lo + 0.5 * w
    z1 = np.ones(n)
    z2 = np.ones(n)
    for it in range(max_iter):
        s1, s2 = x - lo, hi - x
        rd = Hs @ x + gs - z1 + z2
        gap = (s1 @ z1 + s2 @ z2) / (2 * n)
        if gap < tol and np.linalg.norm(rd, np.inf) < tol * (1 + np.abs(gs).max()):
            break
        mu = 0.1 * gap
        d = z1 / s1 + z2 / s2
        rhs = -rd + (mu - s1 * z1) / s1 - (mu - s2 * z2) / s2
        dx = splu((Hs + sparse.diags(d)).tocsc()).solve(rhs)
        dz1 = (mu - s1 * z1 - z1 * dx) / s1
        dz2 = (mu - s2 * z2 + z2 * dx) / s2
        a = 1.0
        for v, dv in ((s1, dx), (s2, -dx), (z1, dz1), (z2, dz2)):
            neg = dv < 0
            if neg.any():
                a = min(a, 0.99 * float(np.min(-v[neg] / dv[neg])))
        x, z1, z2 = x + a * dx, z1 + a * dz1, z2 + a * dz2
    box_qp.iterations = it + 1
    return np.clip(x, lo, hi)


def racing_line(track: Track, half_width: float, iterations: int = RL_ITER, reg: float = RL_REG) -> dict:
    """Minimum-curvature line (bounded least squares = convex QP over the lateral offsets).

    Returns {"track": Track along the line, "offset": offset (+ left) of each original node, ...}."""
    from scipy import sparse
    from scipy.spatial import cKDTree

    n = track.n
    nx0, ny0 = -np.sin(track.psi), np.cos(track.psi)                    # left normals of the centreline
    lo0, hi0 = -(track.w_right - half_width), track.w_left - half_width
    if np.any(hi0 < lo0):
        raise ValueError("track narrower than the vehicle")
    tree = cKDTree(np.c_[track.x, track.y])
    ref = track
    alpha_total = np.zeros(n)
    for _ in range(iterations):
        m = ref.n
        h = ref.length / m
        # offsets of the reference line from the original centreline (projection onto the nearest node's normal)
        _, idx = tree.query(np.c_[ref.x, ref.y])
        d0 = (ref.x - track.x[idx]) * nx0[idx] + (ref.y - track.y[idx]) * ny0[idx]
        lo, hi = lo0[idx] - d0, hi0[idx] - d0
        k = ref.kappa
        if ref.closed:
            D2 = sparse.diags([np.ones(m - 1), -2 * np.ones(m), np.ones(m - 1)], [-1, 0, 1], format="lil")
            D2[0, m - 1] = 1.0
            D2[m - 1, 0] = 1.0
        else:
            D2 = sparse.diags([np.ones(m - 1), -2 * np.ones(m), np.ones(m - 1)], [-1, 0, 1], format="lil")
            D2[0, :] = 0
            D2[m - 1, :] = 0
            lo[0] = hi[0] = lo[-1] = hi[-1] = 0.0
        # sum(kappa_p^2) = |A alpha + kappa|^2  ->  QP  1/2 a'H a + g'a,  H = A'A + reg I,  g = A'kappa
        A = (D2.tocsr() / h ** 2 + sparse.diags(k * k)).tocsc()
        scale = 1.0 / max(np.abs(k).max(), 1.0 / h ** 2 * 1e-3)
        H = (A.T @ A) * scale ** 2 + reg * sparse.identity(m) / h ** 4 * scale ** 2
        g = (A.T @ k) * scale ** 2
        a = box_qp(H.tocsc(), g, lo, hi)
        nx, ny = -np.sin(ref.psi), np.cos(ref.psi)
        px, py = ref.x + a * nx, ref.y + a * ny
        if not ref.closed:
            ref = Track(track.name + "_rl", ref.s, ref.kappa, px, py, ref.psi, ref.w_left, ref.w_right, ref.length,
                        closed=False)
            break
        ref = track_from_xy(track.name + "_rl", px, py, track.length / n)
    _, idx = tree.query(np.c_[ref.x, ref.y])
    off = (ref.x - track.x[idx]) * nx0[idx] + (ref.y - track.y[idx]) * ny0[idx]
    # offset as a function of the original node index (for plots and the bounds test)
    alpha_total = np.full(n, np.nan)
    for i, j in enumerate(idx):
        alpha_total[j] = off[i] if np.isnan(alpha_total[j]) else alpha_total[j]
    good = ~np.isnan(alpha_total)
    alpha_total = np.interp(np.arange(n), np.where(good)[0], alpha_total[good], period=n if track.closed else None)
    return {"track": ref, "offset_line": off, "offset": alpha_total, "lo": lo0, "hi": hi0,
            "length_m": ref.length, "sum_kappa2": float(np.sum(ref.kappa ** 2 * ref.length / ref.n))}


# ================================================================================================= RC energy
def rc_energy(res: dict, veh: QSSVehicle, capacity_mah: float) -> dict:
    """Battery charge and energy per lap along a QSS profile, laps and minutes per pack (RC only).

    Motoring segments: the wheel force m_eff ax + road load gives the motor current
    i_m = (F r / (ratio eta) + T_loss) / Kt, the duty d = (i_m R + e) / V_b and the pack current i_b = d i_m + i_elec,
    with V_b = OCV - R_int i_b solved by fixed point. Braking or coasting: short brake, i_b = i_elec (the firmware's
    regeneration floor stops slow-decay regen). Usable charge down to the cut-off under the mean lap current,
    as in sim.performance.rc_runtime."""
    pl, p = veh.plant, veh.p
    sp = veh.sp
    bat = sp["powertrain"]["battery"]
    v = res["v"]
    q = e_chem = e_term = 0.0
    m_eff = p.m + veh.m_wheels + veh.m_motor
    for i in range(len(res["dt"])):
        vm = 0.5 * (v[i] + v[i + 1])
        f = m_eff * res["ax"][i] + veh.resist(vm)
        ib, vb = pl.i_elec, veh.ocv - pl.r_int * pl.i_elec
        if f > 0:
            w_m = vm / p.rw_r * pl.ratio
            e = pl.kt * w_m
            i_m = (f * p.rw_r / (pl.ratio * pl.eta) + pl.t_loss * math.tanh(w_m / pl._w_eps)) / pl.kt
            for _ in range(8):
                d = min((i_m * veh.r_loop + e) / vb, 1.0)
                ib = d * i_m + pl.i_elec
                vb = veh.ocv - pl.r_int * ib
        dt = res["dt"][i]
        q += ib * dt
        e_chem += veh.ocv * ib * dt
        e_term += vb * ib * dt
    T = res["lap_time_s"]
    i_mean = q / T
    v_cut = bat["cutoff_v_per_cell"] * bat["cells"]
    socs = np.linspace(0.0, 1.0, 1001)
    ocv = bat["cells"] * np.interp(socs, sp["sim"]["battery_ocv_v_per_cell"]["soc"], sp["sim"]["battery_ocv_v_per_cell"]["v"])
    above = socs[ocv - i_mean * bat["internal_resistance_ohm"] >= v_cut]
    soc_cut = float(above[0]) if len(above) else 1.0
    usable_c = (1.0 - soc_cut) * capacity_mah * 3.6
    return {"charge_per_lap_mah": q / 3.6, "energy_per_lap_j": e_chem, "energy_per_lap_terminal_j": e_term,
            "mean_current_a": i_mean, "capacity_mah": capacity_mah, "soc_cutoff": soc_cut,
            "laps_per_pack": usable_c / q, "minutes_per_pack": usable_c / q * T / 60}


# ================================================================================================= runs
def lap(name: str, track: Track | str | None = None, *, use_racing_line: bool = True, p: VehicleParams | None = None,
        mu: float = 1.0, power_scale: float = 1.0, line: dict | None = None) -> dict:
    """One flying lap. Returns the speed-profile dict plus 'line' (racing-line result) and 'ggv'."""
    tr = load_track(track or DEFAULT_TRACK[name]) if not isinstance(track, Track) else track
    veh = QSSVehicle(name, p=p, mu=mu, power_scale=power_scale)
    ggv = veh.envelope()
    if use_racing_line and line is None:
        line = racing_line(tr, veh.width / 2)
    res = speed_profile(line["track"] if use_racing_line else tr, ggv)
    res["ggv"], res["line"], res["veh"] = ggv, line, veh
    return res


def sensitivity(name: str, line: dict, base_time: float) -> list:
    """d(lap time) for +-SENS_STEP changes (central differences) in mass, power, Cd A, tyre mu and CG height."""
    p0 = params_from_spec(name)
    sp = _spec.load(name)
    if name == "car":
        p_kw = float(max(t * r for r, t in zip(*_wot())) * math.pi / 30 / 1000)
        units = {"mass": (p0.m, "kg"), "power": (p_kw, "kW"), "cda": (p0.drag * 2 / sp["aero"]["air_density"], "m^2"),
                 "mu": (1.0, "x mu"), "cg_height": (p0.h, "m")}
    else:
        units = {"mass": (p0.m, "kg"), "power": (1.0, "x power"), "cda": (sp["sim"]["aero_cda"], "m^2"),
                 "mu": (1.0, "x mu"), "cg_height": (p0.h, "m")}
    rows = []
    for key, (base, unit) in units.items():
        times = []
        for sgn in (+1, -1):
            f = 1 + sgn * SENS_STEP
            kw = {}
            p = p0
            if key == "mass":
                p = replace(p0, m=p0.m * f)
            elif key == "cda":
                p = replace(p0, drag=p0.drag * f)
            elif key == "cg_height":
                p = replace(p0, h=p0.h * f)
            elif key == "power":
                kw["power_scale"] = f
            elif key == "mu":
                kw["mu"] = f
            r = lap(name, line["track"], use_racing_line=False, p=p, **kw)
            times.append(r["lap_time_s"])
        d_per_pct = (times[0] - times[1]) / (2 * SENS_STEP * 100)
        rows.append({"parameter": key, "base": base, "unit": unit, "lap_plus_5pct_s": times[0],
                     "lap_minus_5pct_s": times[1], "ds_per_1pct": d_per_pct,
                     "ds_per_unit": d_per_pct * 100 / base if base else None})
    return rows


def _wot():
    from sim.performance import wot_curve
    return wot_curve()


def analyse(name: str, sens: bool = True) -> dict:
    tr = load_track(DEFAULT_TRACK[name])
    centre = lap(name, tr, use_racing_line=False)
    best = lap(name, tr, use_racing_line=True)
    veh, ggv = best["veh"], best["ggv"]
    out = {"vehicle": name, "track": tr.name, "track_length_m": tr.length,
           "lap_time_centreline_s": centre["lap_time_s"], "lap_time_s": best["lap_time_s"],
           "racing_line_length_m": best["line"]["length_m"], "sector_times_s": best["sector_times_s"],
           "v_max_kmh": best["v_max"] * 3.6, "v_min_kmh": best["v_min"] * 3.6, "v_mean_kmh": best["v_mean"] * 3.6,
           "full_throttle_frac": best["full_throttle_frac"], "ay_max_g_at_low_speed": float(ggv.ay_max_tab[1] / G),
           "top_speed_qss_kmh": veh.top_speed() * 3.6}
    if name == "car":
        out["gear_time_frac"] = best["gear_time_frac"]
        out["upshifts_per_lap"] = best["upshifts_per_lap"]
        out["zero_100_s"] = straight_line(veh, ggv, 0.0, 100 / 3.6)["t_s"]
        out["brake_100_0_m"] = straight_line(veh, ggv, 100 / 3.6, 0.0)["distance_m"]
    else:
        bat = veh.sp["powertrain"]["battery"]
        out["energy"] = {k: rc_energy(best, veh, bat[k]) for k in ("capacity_mah", "capacity_mah_worst")}
        out["zero_20kmh_s"] = straight_line(veh, ggv, 0.0, 20 / 3.6)["t_s"]
    if sens:
        out["sensitivity"] = sensitivity(name, best["line"], best["lap_time_s"])
    return out, centre, best


# ================================================================================================= plots
def plots(name: str, centre: dict, best: dict, summary: dict):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    OUT.mkdir(parents=True, exist_ok=True)
    tag = "MODELLED"
    title = {"car": "Apex GT on gt_circuit", "rc": "Apex RC on rc_lot"}[name]
    tr = load_track(DEFAULT_TRACK[name])
    line = best["line"]
    # track map + racing line coloured by speed
    fig, ax = plt.subplots(figsize=(8, 6))
    nx, ny = -np.sin(tr.psi), np.cos(tr.psi)
    for sgn, w in ((1, tr.w_left), (-1, tr.w_right)):
        ax.plot(np.append(tr.x + sgn * w * nx, tr.x[0] + sgn * w[0] * nx[0]),
                np.append(tr.y + sgn * w * ny, tr.y[0] + sgn * w[0] * ny[0]), color="0.55", lw=0.8)
    ax.plot(tr.x, tr.y, color="0.75", lw=0.6, ls="--", label="centreline")
    lt = line["track"]
    sc = ax.scatter(lt.x, lt.y, c=best["v"][:-1] * 3.6, s=2, cmap="viridis")
    fig.colorbar(sc, ax=ax, label="speed (km/h)")
    ax.plot(tr.x[0], tr.y[0], "k|", ms=14, mew=2)
    ax.set_aspect("equal")
    ax.set_xlabel("x (m)")
    ax.set_ylabel("y (m)")
    ax.set_title(f"{title}: minimum-curvature line, lap {best['lap_time_s']:.2f} s ({tag})")
    ax.legend(loc="best", fontsize=8)
    fig.tight_layout()
    fig.savefig(OUT / f"{name}_track.png", dpi=130)
    plt.close(fig)
    # speed trace
    fig, ax = plt.subplots(2, 1, figsize=(10, 6), sharex=True, gridspec_kw={"height_ratios": [3, 1]})
    s_c = centre["s"] / centre["s"][-1] * tr.length
    s_b = best["s"] / best["s"][-1] * tr.length
    ax[0].plot(s_c, centre["v"] * 3.6, color="0.6", lw=1, label=f"centreline {centre['lap_time_s']:.2f} s")
    ax[0].plot(s_b, best["v"] * 3.6, color="C0", lw=1.4, label=f"racing line {best['lap_time_s']:.2f} s")
    for e in np.linspace(0, tr.length, N_SECTORS + 1)[1:-1]:
        ax[0].axvline(e, color="k", lw=0.5, ls=":")
    ax[0].set_ylabel("speed (km/h)")
    ax[0].legend(fontsize=8)
    ax[0].set_title(f"{title}: QSS speed trace ({tag}; distance scaled to the centreline)")
    if name == "car":
        ax[1].step(s_b[:-1], best["gear"], where="post", color="C3", lw=1)
        ax[1].set_ylabel("gear")
    else:
        ax[1].plot(s_b[:-1], best["ax"] / G, color="C3", lw=1)
        ax[1].set_ylabel("ax (g)")
    ax[1].set_xlabel("distance (m)")
    fig.tight_layout()
    fig.savefig(OUT / f"{name}_speed.png", dpi=130)
    plt.close(fig)
    # g-g diagram with the envelope at three speeds
    ggv = best["ggv"]
    fig, ax = plt.subplots(figsize=(6.5, 6))
    sc = ax.scatter(best["ay"] / G, best["ax"] / G, c=best["v"][:-1] * 3.6, s=3, cmap="viridis")
    fig.colorbar(sc, ax=ax, label="speed (km/h)")
    vmax = best["v_max"]
    for k, vv in enumerate((0.25 * vmax, 0.6 * vmax, vmax)):
        ay = ggv.ay_max(vv) * np.sin(0.5 * np.pi * np.linspace(0, 1, 60))
        up = [ggv.ax_max(vv, a) for a in ay]
        dn = [ggv.ax_min(vv, a) for a in ay]
        xs = np.concatenate([ay, ay[::-1], -ay, -ay[::-1]]) / G
        ys = np.concatenate([up, dn[::-1], dn, up[::-1]]) / G
        ax.plot(xs, ys, color=f"C{k + 1}", lw=1, label=f"envelope at {vv * 3.6:.0f} km/h")
    ax.axhline(0, color="0.8", lw=0.5)
    ax.axvline(0, color="0.8", lw=0.5)
    ax.set_xlabel("lateral acceleration ay (g, + left)")
    ax.set_ylabel("longitudinal acceleration ax (g)")
    ax.set_title(f"{title}: g-g diagram ({tag})")
    ax.legend(fontsize=7, loc="lower right")
    ax.set_aspect("equal")
    fig.tight_layout()
    fig.savefig(OUT / f"{name}_gg.png", dpi=130)
    plt.close(fig)
    # sensitivity tornado
    if "sensitivity" in summary:
        rows = summary["sensitivity"]
        fig, ax = plt.subplots(figsize=(7, 3.2))
        labels = [r["parameter"] for r in rows]
        vals = [r["ds_per_1pct"] for r in rows]
        ax.barh(labels, vals, color=["C3" if v > 0 else "C2" for v in vals])
        ax.axvline(0, color="k", lw=0.6)
        ax.set_xlabel("lap-time change per +1 % (s)")
        ax.set_title(f"{title}: sensitivity ({tag})")
        fig.tight_layout()
        fig.savefig(OUT / f"{name}_sensitivity.png", dpi=130)
        plt.close(fig)


def _jsonable(o):
    if isinstance(o, dict):
        return {str(k): _jsonable(v) for k, v in o.items()}
    if isinstance(o, (list, tuple)):
        return [_jsonable(v) for v in o]
    if isinstance(o, (np.floating, np.integer)):
        return o.item()
    return o


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--quick", action="store_true", help="skip the sensitivity study")
    ap.add_argument("--only", choices=["car", "rc"])
    a = ap.parse_args(argv)
    OUT.mkdir(parents=True, exist_ok=True)
    summary = {"modelled": True, "note": "QSS lap-time simulation, all numbers MODELLED (docs/LAPTIME.md)."}
    for name in (a.only,) if a.only else ("car", "rc"):
        s, centre, best = analyse(name, sens=not a.quick)
        summary[name] = s
        plots(name, centre, best, s)
        print(f"{name}: lap {s['lap_time_s']:.3f} s on the racing line ({s['lap_time_centreline_s']:.3f} s on the "
              f"centreline), sectors {', '.join(f'{x:.2f}' for x in s['sector_times_s'])} s, "
              f"v {s['v_min_kmh']:.1f}-{s['v_max_kmh']:.1f} km/h")
        if name == "rc":
            for k, e in s["energy"].items():
                print(f"   {e['capacity_mah']:.0f} mAh: {e['charge_per_lap_mah']:.2f} mAh/lap, "
                      f"{e['energy_per_lap_j']:.0f} J/lap, {e['laps_per_pack']:.0f} laps, {e['minutes_per_pack']:.1f} min")
        for r in s.get("sensitivity", []):
            print(f"   {r['parameter']:10s} {r['ds_per_1pct']:+.4f} s per +1 %")
    (OUT / "summary.json").write_text(json.dumps(_jsonable(summary), indent=1))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
