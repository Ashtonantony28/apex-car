"""Handling manoeuvres on the 7-DOF model (car and RC).  MODELLED.

constant_radius   ISO 4138-style constant-radius test: a driver holds the path radius R (integral control of yaw rate / speed)
                  while the speed rises slowly. Understeer gradient = slope of the road-wheel steer angle
                  against lateral acceleration over 0.1-0.4 g (deg/g); skidpad limit = the largest
                  quasi-steady lateral acceleration reached while the path radius is within 3 % of R.
step_steer        ISO 7401-style: at constant speed the road-wheel angle is ramped (in `ramp` s) to the
                  value that gives the target steady lateral acceleration. Reports yaw-rate overshoot,
                  90 % response time and the steady-state yaw-rate gain.
double_lane_change  ISO 3888-1 track built from the vehicle width, path-tracking driver (curvature feed-forward +
                  heading / lateral-error feedback on a cosine-blend reference line), constant
                  speed. PASS when the body rectangle stays inside all three lanes.

The speed is held by an ideal torque source at the rear differential (PI), not by the engine model,
so these runs are about the chassis. Steering inputs are road-wheel angles applied equally left/right
(the kinematic Ackermann split matters only at parking-lot angles).
"""
from __future__ import annotations

import math

import numpy as np

from apex import spec as _spec
from sim.dynamics import G, Vehicle7, VehicleParams, params_from_spec

DT = 1e-3
KMH = 1 / 3.6
_CURV_KI = 4.0       # 1/s, constant-radius driver: steer rate per unit Ackermann-angle error (driver model)
_STEER_MAX = 0.5     # rad, road-wheel angle limit used by the drivers (below both vehicles' full lock)
_SPEED_KP, _SPEED_KI = 2.0, 1.0     # speed-hold PI in units of (m/s^2 per m/s) and (m/s^2 per m): driver model


class _SpeedHold:
    def __init__(self, p: VehicleParams):
        self.p, self.i = p, 0.0

    def torque(self, veh: Vehicle7, v_ref: float) -> float:
        e = v_ref - veh.vx
        self.i += e * DT
        acc = _SPEED_KP * e + _SPEED_KI * self.i
        lim = 0.5 * G
        acc = max(-lim, min(lim, acc))
        resist = self.p.drag * veh.vx * veh.vx + self.p.f_rr * self.p.m * G      # feed-forward of the road load
        return (self.p.m * acc + resist) * self.p.rw_r


def constant_radius(name: str, radius: float | None = None, accel: float | None = None, mu: float = 1.0,
                    p: VehicleParams | None = None) -> dict:
    sp = _spec.load(name)
    p = p or params_from_spec(name)
    R = radius or sp["sim"]["skidpad_radius"]
    veh = Vehicle7(p, mu)
    v0 = math.sqrt(0.05 * G * R)
    a_ramp = accel if accel is not None else 0.012 * G        # slow enough to be quasi-steady
    veh.reset(vx=v0)
    hold = _SpeedHold(p)
    ay_f = 0.0
    delta = p.L / R
    rows = []
    v_ref = v0
    t_end = (math.sqrt(1.6 * G * R) - v0) / a_ramp
    best = 0.0
    off = 0.0
    while veh.t < t_end:
        v_ref += a_ramp * DT
        # driver: integral control of the path curvature (yaw rate / speed) to 1/R, i.e. constant radius
        curv = veh.r / veh.vx
        delta += DT * _CURV_KI * p.L * (1.0 / R - curv)
        delta = max(0.0, min(_STEER_MAX, delta))
        veh.step(DT, delta, delta, hold.torque(veh, v_ref))
        ay_f += (veh.vx * veh.r - ay_f) * DT / 0.3
        on_path = abs(curv * R - 1.0) < 0.03                  # within 3 % of the target radius
        if int(veh.t / DT) % 50 == 0:
            rows.append((veh.t, veh.vx, ay_f / G, delta, curv * R, math.atan2(veh.vy, veh.vx)))
        if on_path:
            best = max(best, ay_f)
            off = 0.0
        else:
            off += DT
            if off > 1.0 or abs(veh.vy) > 0.5 * abs(veh.vx):  # ploughing wide or spinning: past the limit
                break
    tr = np.array(rows)
    sel = (tr[:, 2] > 0.1) & (tr[:, 2] < 0.4)
    k = np.polyfit(tr[sel, 2], np.degrees(tr[sel, 3]), 1)[0] if sel.sum() > 5 else float("nan")
    return {"radius_m": R, "max_lat_g": best / G, "understeer_deg_per_g": float(k), "trace": tr,
            "linear_understeer_deg_per_g": math.degrees(p.understeer_gradient(mu)) * G}


def step_steer(name: str, speed_kmh: float | None = None, ay_g: float | None = None, ramp: float = 0.1,
               mu: float = 1.0, t_end: float | None = None, p: VehicleParams | None = None) -> dict:
    sp = _spec.load(name)
    p = p or params_from_spec(name)
    v = (speed_kmh or sp["sim"]["step_steer_speed_kmh"]) * KMH
    ay = (ay_g or sp["sim"]["step_steer_ay_g"]) * G
    delta_ss = ay / v / p.yaw_rate_gain(v, mu)                # linear estimate of the steer for the target ay
    veh = Vehicle7(p, mu)
    veh.reset(vx=v)
    hold = _SpeedHold(p)
    t_end = t_end or (4.0 if name == "car" else 1.5)
    t_settle = 0.3
    rows = []
    while veh.t < t_settle + t_end:
        t = veh.t - t_settle
        d = 0.0 if t < 0 else delta_ss * min(1.0, t / ramp)
        veh.step(DT, d, d, hold.torque(veh, v))
        if t >= 0:
            rows.append((t, veh.r, veh.ay / G, math.atan2(veh.vy, veh.vx), d))
    tr = np.array(rows)
    n = len(tr)
    r_ss = float(tr[int(0.8 * n):, 1].mean())
    r_pk = float(tr[:, 1].max())
    t90 = float(tr[np.argmax(tr[:, 1] >= 0.9 * r_ss), 0]) - ramp / 2     # from the 50 % point of the steer ramp
    return {"speed_kmh": v * 3.6, "delta_deg": math.degrees(delta_ss), "yaw_rate_ss": r_ss, "yaw_rate_peak": r_pk,
            "overshoot_pct": 100 * (r_pk / r_ss - 1), "t90_s": t90, "ay_ss_g": float(tr[int(0.8 * n):, 2].mean()),
            "yaw_gain": r_ss / delta_ss, "yaw_gain_linear": p.yaw_rate_gain(v, mu),
            "sideslip_ss_deg": math.degrees(float(tr[int(0.8 * n):, 3].mean())), "trace": tr}


# ---- ISO 3888-1 double lane change ---------------------------------------------------------------------
def lane_change_track(width: float, scale: float = 1.0) -> dict:
    """ISO 3888-1 track (lengths in m): lane 1 15 m long, 1.1 w + 0.25 wide; 30 m transition; lane 2 25 m
    long, 1.2 w + 0.25 wide, offset 3.5 m (right edge of lane 2 from the right edge of lane 1); 25 m
    transition; lane 3 30 m long (two 15 m sections), 1.3 w + 0.25 wide, right edge in line with lane 1.
    `scale` shrinks the fixed lengths for the RC (0.1)."""
    s = scale
    b1, b2, b3 = 1.1 * width + 0.25 * s, 1.2 * width + 0.25 * s, 1.3 * width + 0.25 * s
    right1 = -b1 / 2
    lanes = [(0.0, 15 * s, right1, right1 + b1),
             (45 * s, 70 * s, right1 + 3.5 * s, right1 + 3.5 * s + b2),
             (95 * s, 125 * s, right1, right1 + b3)]
    return {"lanes": lanes, "length": 125 * s}


def _ref_path(track: dict, early: float, inset: float):
    """Reference line for the CG (x, y arrays): cosine blends between the lanes. As a test driver does,
    each blend starts `early` (m) before the end of a lane and ends `early` after the start of the next
    (the nose is already out of / into the lane), and the car runs `inset` (m) off the lane centres
    towards the next lane, using the lane width."""
    (x0, x1, r1, l1), (x2, x3, r2, l2), (x4, x5, r3, l3) = track["lanes"]
    c1, c2, c3 = (r1 + l1) / 2 + inset, (r2 + l2) / 2 - inset, (r3 + l3) / 2 + inset
    xa, xb, xc, xd = x1 - early, x2 + early, x3 - early, x4 + early
    xs = np.linspace(-0.4 * track["length"], 1.6 * track["length"], 2001)
    ys = np.empty_like(xs)
    for i, x in enumerate(xs):
        if x <= xa:
            ys[i] = c1
        elif x < xb:
            ys[i] = c1 + (c2 - c1) * 0.5 * (1 - math.cos(math.pi * (x - xa) / (xb - xa)))
        elif x <= xc:
            ys[i] = c2
        elif x < xd:
            ys[i] = c2 + (c3 - c2) * 0.5 * (1 - math.cos(math.pi * (x - xc) / (xd - xc)))
        else:
            ys[i] = c3
    return xs, ys


def double_lane_change(name: str, speed_kmh: float | None = None, mu: float = 1.0,
                       p: VehicleParams | None = None, early: float | None = None, inset: float | None = None,
                       preview: float | None = None, k_psi: float | None = None,
                       k_e: float | None = None) -> dict:
    sp = _spec.load(name)
    p = p or params_from_spec(name)
    sim = sp["sim"]
    d = sp["dimensions"]
    if name == "car":
        width, length, front = d["overall_width"], d["overall_length"], d["front_overhang"]
        scale = 1.0
    else:
        width, length, scale = d["body_width"], d["body_length"], sp["meta"]["scale"]
        front = _spec.car()["dimensions"]["front_overhang"] * scale
    v = (speed_kmh if speed_kmh is not None else sim.get("lane_change_speed_kmh", 80.0 * math.sqrt(scale))) * KMH
    track = lane_change_track(width, scale)
    csim = _spec.car()["sim"]                                 # the driver model is defined once, on the car
    early = (csim["dlc_early_m"] if early is None else early) * scale
    inset = (csim["dlc_inset_m"] if inset is None else inset) * scale
    xs, ys = _ref_path(track, early, inset)
    dydx = np.gradient(ys, xs)
    curv = np.gradient(dydx, xs) / (1 + dydx ** 2) ** 1.5
    t_lead = csim["driver_preview_s"] if preview is None else preview
    k_psi = csim["driver_gain"] if k_psi is None else k_psi
    k_e = (csim["driver_lateral_gain"] if k_e is None else k_e) / scale       # rad per m, scaled with the vehicle
    veh = Vehicle7(p, mu)
    x_start = -0.15 * track["length"]
    veh.reset(x=x_start, y=float(np.interp(x_start, xs, ys)), vx=v)
    hold = _SpeedHold(p)
    kus = p.understeer_gradient(mu)
    delta = 0.0
    rows = []
    # body corners in the body frame, CG at x = a behind the front axle
    xf, xr, hw = p.a + front, p.a + front - length, width / 2
    corners = ((xf, hw), (xf, -hw), (xr, hw), (xr, -hw))
    worst = float("inf")
    while veh.x < track["length"] + 0.1 * track["length"] and veh.t < 60:
        # path-tracking driver: curvature feed-forward (looked up t_lead ahead to cover the steering and
        # yaw lag, with the steady-state understeer correction L + K v^2) + heading and lateral feedback
        c, s = math.cos(veh.psi), math.sin(veh.psi)
        xl = veh.x + veh.vx * t_lead
        ff = float(np.interp(xl, xs, curv)) * (p.L + kus * veh.vx * veh.vx)
        e_y = float(np.interp(veh.x, xs, ys)) - veh.y
        e_psi = math.atan(float(np.interp(veh.x, xs, dydx))) - veh.psi
        cmd = ff + k_psi * e_psi + k_e * e_y
        cmd = max(-_STEER_MAX, min(_STEER_MAX, cmd))
        delta += (cmd - delta) * min(1.0, DT / 0.05)                           # driver/steering lag 50 ms
        veh.step(DT, delta, delta, hold.torque(veh, v))
        margin = float("inf")
        for cx, cy in corners:
            gx, gy = veh.x + cx * c - cy * s, veh.y + cx * s + cy * c
            for x0, x1, right, left in track["lanes"]:
                if x0 <= gx <= x1:
                    margin = min(margin, gy - right, left - gy)
        worst = min(worst, margin)
        if int(veh.t / DT) % 10 == 0:
            rows.append((veh.t, veh.x, veh.y, veh.psi, delta, veh.ay / G, veh.r, veh.vx))
    tr = np.array(rows)
    return {"speed_kmh": v * 3.6, "passed": bool(worst >= 0.0 and veh.x >= track["length"]), "min_margin_m": worst,
            "max_lat_g": float(np.abs(tr[:, 5]).max()), "max_steer_deg": float(np.degrees(np.abs(tr[:, 4]).max())),
            "exit_speed_kmh": veh.vx * 3.6, "track": track, "trace": tr}


def max_lane_change_speed(name: str, lo: float, hi: float, tol: float = 1.0) -> float:
    """Highest entry speed (km/h, to `tol`) at which the double lane change is passed (bisection)."""
    if not double_lane_change(name, lo)["passed"]:
        return float("nan")
    while hi - lo > tol:
        mid = 0.5 * (lo + hi)
        if double_lane_change(name, mid)["passed"]:
            lo = mid
        else:
            hi = mid
    return lo


if __name__ == "__main__":
    for nm in ("car", "rc"):
        for f in (constant_radius, step_steer, double_lane_change):
            r = f(nm)
            print(nm, f.__name__, {k: (round(v, 4) if isinstance(v, float) else v) for k, v in r.items() if k not in ("trace", "track")})
    print("car max DLC speed", max_lane_change_speed("car", 60, 160))
