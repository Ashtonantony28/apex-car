"""Exact 3D double-wishbone kinematics for the Apex GT ('car') and Apex RC ('rc').  MODELLED.

API STATUS: **STABLE** (2026-12-02). CAD agents can rely on the public functions below; keys are only
ever added to the returned dicts, never renamed or removed.

Conventions (ADR 0001): SI units (m, rad unless the key ends in `_deg`), ISO 8855 vehicle frame (x fwd,
y left, z up, origin on the ground below the front-axle centre). Bump = wheel centre moves up (+z)
relative to the body. Positive steer = wheels turn left. Positive camber = top of the wheel out.
Toe-in positive. Hardpoints live in the spec for the LEFT side; the right side is the exact mirror.

Public API
----------
corner_pose(name, axle, side, bump, steer=0.0) -> dict
    name 'car'|'rc', axle 'front'|'rear', side 'left'|'right', bump in m (wheel-centre z travel from
    static, + up), steer = rack travel in m (front only; + = wheels turn left; for the RC it is the
    lateral travel of the drag link that carries the two inner tie-rod balls). Keys:
      R            3x3 rotation of the upright relative to static
      t            translation (m): a point p_static fixed to the upright maps to R @ p_static + t
      wheel_centre, lca_outer, uca_outer, tie_outer   (m, vehicle frame, at this pose)
      tie_inner    inner tie-rod / toe-link ball at this pose (moves with the rack)
      spin_axis    unit vector along the wheel axis, pointing OUTBOARD
      contact_patch  lowest point of the tyre centre-line circle at the LOADED radius (z = 0 at static)
      damper_lower, damper_upper, damper_length
      lca_angle    rotation of the lower arm about its inner axis from static (rad)
      camber_deg   + = top out
      toe_deg      + = toe-in (includes the steer angle when steer != 0)
      steer_angle_deg   road-wheel steer angle, + = left (= -toe on the left wheel, +toe on the right)
rack_travel_for_angle(name, mean_angle_rad) -> rack travel (m) that gives that mean road-wheel angle
rack_lock(name) -> rack travel (m) at full lock (mean road-wheel angle = steering.max_road_wheel_angle_deg)
road_wheel_angles(name, steer, bump=0.0) -> (left_rad, right_rad), + = left
servo_to_rack(servo_rad) / rack_to_servo(rack) -> RC only: servo output-arm angle <-> drag-link travel
    (rack = servo_arm_radius * sin(servo_rad); + servo angle = left turn)
servo_to_road_wheel(servo_rad) -> (left_rad, right_rad) for the RC
curves(name, axle, n=21) -> dict of arrays vs bump travel: bump, camber_deg, toe_deg, caster_deg,
    kpi_deg, scrub_radius, mech_trail, roll_centre_height, motion_ratio, wheel_rate, half_track,
    anti_dive_pct | anti_lift_pct + anti_squat_pct
steering_geometry(name) -> dict: rack_lock, inner/outer angles, ackermann_pct, turning_circle (kerb to kerb)
metrics(name) -> dict of the scalar numbers checked against the spec targets
sweep_envelope(name, n_steer=9, n_bump=7) -> writes out/kin/envelope_{name}.json and returns the dict

Method
------
The upright is one rigid body (6 DOF: rotation R, translation t). Five holonomic constraints (lower
ball joint at fixed distance from both lower inner pivots, the same for the upper ball joint, tie-rod
length) plus the driving constraint wheel_centre_z = static + bump give six equations, solved by
Newton with the analytic Jacobian (rotation updated on SO(3), continuation from static). No small-angle
or planar approximation. Derived quantities (roll centre, anti-dive, motion ratio) come from central
differences of the exact pose: the roll centre is the instant-centre construction, i.e. the line through
the contact patch normal to its front-view velocity, cut by the car centre plane.

Limitations: rigid links, no bush compliance, tyre loaded radius held constant for the contact patch.
The RC bellcrank linkage is reduced to a drag link translating in y (arc effects ignored).
"""
from __future__ import annotations

import json
import math
from functools import lru_cache
from pathlib import Path

import numpy as np

from apex import spec as _spec

ROOT = Path(__file__).resolve().parent.parent
_MIRROR = np.diag([1.0, -1.0, 1.0])
_NEWTON_TOL = 1e-13        # m, residual norm (numerical, not a design constant)
_NEWTON_ITERS = 30
_CONT_STEPS = 6            # continuation sub-steps from static to the requested pose


def _rodrigues(w: np.ndarray) -> np.ndarray:
    th = math.sqrt(w[0] * w[0] + w[1] * w[1] + w[2] * w[2])
    K = np.array([[0.0, -w[2], w[1]], [w[2], 0.0, -w[0]], [-w[1], w[0], 0.0]])
    if th < 1e-12:
        return np.eye(3) + K
    return np.eye(3) + math.sin(th) / th * K + (1.0 - math.cos(th)) / th ** 2 * (K @ K)


class Corner:
    """One LEFT double-wishbone corner built from a hardpoint dict (m). Used by the public functions
    and directly by the analytic tests (which pass hand-made hardpoints)."""

    def __init__(self, hp: dict, tyre_radius: float, static_camber_deg: float = 0.0,
                 static_toe_deg: float = 0.0, steered: bool | None = None):
        g = {k: np.asarray(v, dtype=float) for k, v in hp.items()}
        self.hp = g
        self.tie_in_key = "tie_rod_inner" if "tie_rod_inner" in g else "toe_link_inner"
        self.tie_out_key = "tie_rod_outer" if "tie_rod_outer" in g else "toe_link_outer"
        self.steered = (self.tie_in_key == "tie_rod_inner") if steered is None else steered
        self.r_tyre = float(tyre_radius)
        cam, toe = math.radians(static_camber_deg), math.radians(static_toe_deg)
        # outboard spin axis at static: toe-in rotates it towards +x, negative camber tilts it up
        self.spin0 = np.array([math.sin(toe) * math.cos(cam), math.cos(toe) * math.cos(cam), -math.sin(cam)])
        self.wc0 = g["wheel_centre"]
        self.lo0, self.uo0, self.to0 = g["lca_outer"], g["uca_outer"], g[self.tie_out_key]
        self.ti0 = g[self.tie_in_key]
        self._anchors = [g["lca_front_inner"], g["lca_rear_inner"], g["uca_front_inner"], g["uca_rear_inner"]]
        self._pts = [self.lo0, self.lo0, self.uo0, self.uo0]
        self._len = [np.linalg.norm(p - a) for p, a in zip(self._pts, self._anchors)]
        self.tie_len = float(np.linalg.norm(self.to0 - self.ti0))
        # rack sign: + steer must turn the wheel left. With the steering arm ahead of the kingpin the
        # outer ball has to move to +y for a left turn; behind the kingpin, to -y.
        kp = self.uo0 - self.lo0
        s = (self.to0[2] - self.lo0[2]) / kp[2] if abs(kp[2]) > 1e-12 else 0.0
        kp_at = self.lo0 + s * kp
        self.rack_sign = 1.0 if self.to0[0] >= kp_at[0] else -1.0
        ax = g["lca_rear_inner"] - g["lca_front_inner"]
        self._lca_axis = ax / np.linalg.norm(ax)
        self.contact0 = self._contact(self.wc0, self.spin0)
        self._cache: dict = {}

    # -- geometry helpers -------------------------------------------------------------------------
    def _contact(self, wc: np.ndarray, spin: np.ndarray) -> np.ndarray:
        d = np.array([0.0, 0.0, -1.0])
        d = d - (d @ spin) * spin
        return wc + self.r_tyre * d / np.linalg.norm(d)

    def _solve(self, bump: float, steer: float, R: np.ndarray, t: np.ndarray):
        ti = self.ti0 + np.array([0.0, self.rack_sign * steer if self.steered else 0.0, 0.0])
        anchors = self._anchors + [ti]
        pts = self._pts + [self.to0]
        lens = self._len + [self.tie_len]
        z_target = self.wc0[2] + bump
        J = np.zeros((6, 6))
        res = np.zeros(6)
        for _ in range(_NEWTON_ITERS):
            for i in range(5):
                a = R @ pts[i]
                d = a + t - anchors[i]
                L = lens[i]
                res[i] = (d @ d - L * L) / (2.0 * L)
                J[i, :3] = np.cross(a, d) / L
                J[i, 3:] = d / L
            a = R @ self.wc0
            res[5] = a[2] + t[2] - z_target
            J[5] = (a[1], -a[0], 0.0, 0.0, 0.0, 1.0)
            if np.abs(res).max() < _NEWTON_TOL:
                return R, t
            dq = np.linalg.solve(J, -res)
            R = _rodrigues(dq[:3]) @ R
            t = t + dq[3:]
        raise RuntimeError(f"kinematics did not converge at bump={bump}, steer={steer}")

    def solve(self, bump: float, steer: float = 0.0):
        """Return (R, t) of the upright at this bump (m) and rack travel (m)."""
        key = (round(float(bump), 9), round(float(steer), 9))
        hit = self._cache.get(key)
        if hit is not None:
            return hit
        R, t = np.eye(3), np.zeros(3)
        for k in range(1, _CONT_STEPS + 1):
            f = k / _CONT_STEPS
            R, t = self._solve(bump * f, steer * f, R, t)
        if len(self._cache) > 20000:
            self._cache.clear()
        self._cache[key] = (R, t)
        return R, t

    def pose(self, bump: float, steer: float = 0.0) -> dict:
        R, t = self.solve(bump, steer)
        g = self.hp
        spin = R @ self.spin0
        wc = R @ self.wc0 + t
        lo = R @ self.lo0 + t
        out = {
            "R": R.copy(), "t": t.copy(), "wheel_centre": wc, "spin_axis": spin,
            "lca_outer": lo, "uca_outer": R @ self.uo0 + t, "tie_outer": R @ self.to0 + t,
            "tie_inner": self.ti0 + np.array([0.0, self.rack_sign * steer if self.steered else 0.0, 0.0]),
            "contact_patch": self._contact(wc, spin),
        }
        # lower-arm rotation about its inner axis (for the damper foot and for CAD)
        a0, u = g["lca_front_inner"], self._lca_axis
        v0 = self.lo0 - a0
        v1 = lo - a0
        v0 = v0 - (v0 @ u) * u
        v1 = v1 - (v1 @ u) * u
        ang = math.atan2(np.cross(v0, v1) @ u, v0 @ v1)
        out["lca_angle"] = ang
        if "damper_lower" in g:
            dl = a0 + _rodrigues(u * ang) @ (g["damper_lower"] - a0)
            out["damper_lower"] = dl
            out["damper_upper"] = g["damper_upper"].copy()
            out["damper_length"] = float(np.linalg.norm(g["damper_upper"] - dl))
        out["camber_deg"] = math.degrees(-math.asin(max(-1.0, min(1.0, spin[2]))))
        toe = math.degrees(math.atan2(spin[0], spin[1]))
        out["toe_deg"] = toe
        out["steer_angle_deg"] = -toe
        return out

    # -- derived quantities -----------------------------------------------------------------------
    def derived(self, bump: float, steer: float = 0.0, h: float | None = None) -> dict:
        """Kingpin geometry and velocity-based quantities at one pose (left side)."""
        h = h if h is not None else 2e-3 * self.r_tyre
        p = self.pose(bump, steer)
        Rm, tm = self.solve(bump - h, steer)
        Rp, tp = self.solve(bump + h, steer)
        R, t = p["R"], p["t"]
        cp = p["contact_patch"]
        cp_b = R.T @ (cp - t)                       # contact point frozen on the upright
        v_cp = ((Rp @ cp_b + tp) - (Rm @ cp_b + tm)) / (2 * h)   # d/d(bump), brakes outboard
        v_wc = ((Rp @ self.wc0 + tp) - (Rm @ self.wc0 + tm)) / (2 * h)
        kp = p["uca_outer"] - p["lca_outer"]
        s = (cp[2] - p["lca_outer"][2]) / kp[2]
        kp_ground = p["lca_outer"] + s * kp
        heading = np.array([p["spin_axis"][1], -p["spin_axis"][0], 0.0])
        heading /= np.linalg.norm(heading)
        lateral = np.array([-heading[1], heading[0], 0.0])
        out = {
            "caster_deg": math.degrees(math.atan2(-kp[0], kp[2])),
            "kpi_deg": math.degrees(math.atan2(-kp[1], kp[2])),
            "scrub_radius": float((cp - kp_ground) @ lateral),
            "mech_trail": float((kp_ground - cp) @ heading),
            "roll_centre_height": float(cp[1] * v_cp[1] / v_cp[2]),
            "dx_dz_contact": float(v_cp[0] / v_cp[2]),
            "dx_dz_centre": float(v_wc[0] / v_wc[2]),
            "half_track": float(cp[1]),
        }
        if "damper_length" in p:
            lm = self.pose(bump - h, steer)["damper_length"]
            lp = self.pose(bump + h, steer)["damper_length"]
            out["motion_ratio"] = -(lp - lm) / (2 * h)
        return out


# ---- spec-backed corners ---------------------------------------------------------------------------
@lru_cache(maxsize=None)
def corner(name: str, axle: str) -> Corner:
    """The (left) Corner for a spec vehicle. Cached; call `reload()` after the spec file changes."""
    s = _spec.load(name)["suspension"][axle]
    hp = _spec.hardpoints(name, axle, "left")
    cam = s.get("static_camber_deg", 0.0)
    # LOADED radius: the spec puts the static wheel centre at the loaded height, so the contact patch
    # is on the ground plane (z = 0) at static. (The unloaded radius is apex.spec.tyre_radius.)
    r_loaded = hp["wheel_centre"][2] / math.cos(math.radians(cam))
    return Corner(hp, r_loaded, cam, s.get("static_toe_deg", 0.0))


def reload() -> None:
    """Drop cached specs and corners (used by the hardpoint tuner after it rewrites the YAML)."""
    _spec.load.cache_clear()
    corner.cache_clear()
    _lock_cached.cache_clear()
    _servo_table.cache_clear()


def _mirror_pose(p: dict) -> dict:
    out = {}
    for k, v in p.items():
        if k == "R":
            out[k] = _MIRROR @ v @ _MIRROR
        elif isinstance(v, np.ndarray):
            out[k] = _MIRROR @ v
        else:
            out[k] = v
    out["steer_angle_deg"] = -out["steer_angle_deg"]     # camber/toe are mirror-invariant by definition
    out["lca_angle"] = -out["lca_angle"]
    return out


def corner_pose(name: str, axle: str, side: str, bump: float, steer: float = 0.0) -> dict:
    """Pose of one corner; see the module docstring for the keys."""
    c = corner(name, axle)
    if axle != "front":
        steer = 0.0
    if side == "left":
        return c.pose(bump, steer)
    if side != "right":
        raise ValueError("side must be 'left' or 'right'")
    # the right corner at rack travel s is the mirror image of the left corner at -s
    return _mirror_pose(c.pose(bump, -steer))


def road_wheel_angles(name: str, steer: float, bump: float = 0.0) -> tuple[float, float]:
    """(left, right) road-wheel steer angles (rad, + = left) at rack travel `steer` (m)."""
    c = corner(name, "front")
    left = -math.atan2(*(c.solve(bump, steer)[0] @ c.spin0)[:2])
    right = math.atan2(*(c.solve(bump, -steer)[0] @ c.spin0)[:2])
    toe0 = math.atan2(c.spin0[0], c.spin0[1])
    return left + toe0, right - toe0     # measured from the static (toed) position


def rack_travel_for_angle(name: str, mean_angle_rad: float) -> float:
    """Rack travel (m, + = left) that gives this mean road-wheel angle (rad) at static ride height."""
    from scipy.optimize import brentq
    if mean_angle_rad == 0.0:
        return 0.0
    sgn = 1.0 if mean_angle_rad > 0 else -1.0
    target = abs(mean_angle_rad)
    c = corner(name, "front")
    arm = float(np.linalg.norm((c.to0 - c.lo0)[:2]))    # ~ steering-arm length: sets the search step

    def f(s):
        return sum(road_wheel_angles(name, s)) / 2 - target

    lo, step = 0.0, 0.1 * arm
    for _ in range(40):                                  # march out until the target is bracketed
        try:
            if f(lo + step) > 0:
                return sgn * brentq(f, lo, lo + step, xtol=1e-9)
            lo += step
        except RuntimeError:                             # linkage toggles before reaching the angle
            step *= 0.5
    raise ValueError(f"{name}: steering linkage cannot reach {math.degrees(target):.1f} deg")


@lru_cache(maxsize=None)
def _lock_cached(name: str) -> float:
    return rack_travel_for_angle(name, math.radians(_spec.load(name)["steering"]["max_road_wheel_angle_deg"]))


def rack_lock(name: str) -> float:
    """Rack travel (m) at full lock: mean road-wheel angle = steering.max_road_wheel_angle_deg."""
    return _lock_cached(name)


# ---- RC servo linkage --------------------------------------------------------------------------------
def _servo_arm() -> float:
    return _spec.load("rc")["suspension"]["front"]["servo_arm_radius"]


def servo_to_rack(servo_rad: float) -> float:
    """RC: drag-link travel (m) for a servo output-arm angle (rad, + = left). Arm perpendicular to the
    drag link at centre, so travel = r * sin(angle); clipped at the full-lock travel (end stops)."""
    lock = rack_lock("rc")
    return max(-lock, min(lock, _servo_arm() * math.sin(servo_rad)))


def rack_to_servo(rack: float) -> float:
    return math.asin(max(-1.0, min(1.0, rack / _servo_arm())))


def servo_lock_angle() -> float:
    """RC: servo arm angle (rad) at full steering lock."""
    return rack_to_servo(rack_lock("rc"))


def servo_to_road_wheel(servo_rad: float) -> tuple[float, float]:
    """RC: (left, right) road-wheel angles (rad, + = left) for a servo arm angle."""
    return road_wheel_angles("rc", servo_to_rack(servo_rad))


@lru_cache(maxsize=None)
def _servo_table(n: int = 41):
    lock = servo_lock_angle()
    a = np.linspace(-lock, lock, n)
    lr = np.array([servo_to_road_wheel(x) for x in a])
    return a, lr[:, 0], lr[:, 1]


def servo_table(n: int = 41):
    """RC: (servo_angles, left_angles, right_angles) lookup arrays for fast plant models."""
    return _servo_table(n)


# ---- curves and metrics ------------------------------------------------------------------------------
def curves(name: str, axle: str, n: int = 21) -> dict:
    """Kinematic curves vs bump travel (-droop..+bump) at zero steer, as numpy arrays."""
    sp = _spec.load(name)
    s = sp["suspension"][axle]
    c = corner(name, axle)
    bump = np.linspace(-s["travel_droop"], s["travel_bump"], n)
    keys = ["camber_deg", "toe_deg"]
    dkeys = ["caster_deg", "kpi_deg", "scrub_radius", "mech_trail", "roll_centre_height", "motion_ratio",
             "half_track", "dx_dz_contact", "dx_dz_centre"]
    out = {k: [] for k in keys + dkeys}
    for b in bump:
        p = c.pose(b)
        d = c.derived(b)
        for k in keys:
            out[k].append(p[k])
        for k in dkeys:
            out[k].append(d.get(k, float("nan")))
    out = {k: np.array(v) for k, v in out.items()}
    out["bump"] = bump
    out["wheel_rate"] = s["spring_rate"] * out["motion_ratio"] ** 2
    L = sp["dimensions"]["wheelbase"]
    hcg = sp["mass"]["cg_height"]
    bias = sp.get("brakes", {}).get("front_bias")
    if axle == "front":
        if bias is not None:      # outboard brakes: contact-patch path
            out["anti_dive_pct"] = 100 * out["dx_dz_contact"] * L / hcg * bias
    else:
        if bias is not None:
            out["anti_lift_pct"] = -100 * out["dx_dz_contact"] * L / hcg * (1 - bias)
        # drive torque reacted by the chassis-mounted diff: wheel-centre path
        out["anti_squat_pct"] = -100 * out["dx_dz_centre"] * L / hcg
    return out


def steering_geometry(name: str) -> dict:
    """Full-lock steering numbers: angles, Ackermann % and kerb-to-kerb turning circle (m)."""
    sp = _spec.load(name)
    L = sp["dimensions"]["wheelbase"]
    tf = sp["dimensions"]["track_front"]
    lock = rack_lock(name)
    inner, outer = road_wheel_angles(name, lock)          # left turn: left wheel is the inner one
    # perfect Ackermann for this outer angle: cot(outer) - cot(inner) = track / wheelbase
    ideal_inner = math.atan(1.0 / (1.0 / math.tan(outer) - tf / L))
    ack = 100 * (inner - outer) / (ideal_inner - outer)
    # turn centre on the rear-axle line; distance from the car centre-line from the mean cotangent
    rc_ = L * (1 / math.tan(inner) + 1 / math.tan(outer)) / 2
    width = sp["tyres"]["front"]["section"] if name == "car" else sp["wheels"]["width"]
    r_outer = math.hypot(L, rc_ + tf / 2) + width / 2
    return {"rack_lock": lock, "inner_deg": math.degrees(inner), "outer_deg": math.degrees(outer),
            "ackermann_pct": ack, "turning_circle": 2 * r_outer,
            "rack_per_deg_on_centre": rack_travel_for_angle(name, math.radians(1.0))}


def kin_targets(name: str) -> dict:
    """Kinematic targets: car from `targets`, RC from `suspension.kinematic_targets` (scaled set)."""
    sp = _spec.load(name)
    return sp["targets"] if name == "car" else sp["suspension"]["kinematic_targets"]


def metrics(name: str) -> dict:
    """Scalar kinematic results for the target table."""
    sp = _spec.load(name)
    out = {}
    for axle in ("front", "rear"):
        s = sp["suspension"][axle]
        c = corner(name, axle)
        cv = curves(name, axle)
        ref = kin_targets(name)["camber_gain_ref_travel"] if name == "rc" else 0.025
        d0 = c.derived(0.0)
        out[axle] = {
            "roll_centre_height": d0["roll_centre_height"],
            "bump_steer_deg": float(np.max(np.abs(cv["toe_deg"] - s.get("static_toe_deg", 0.0)))),
            "camber_gain_deg": c.pose(ref)["camber_deg"] - c.pose(0.0)["camber_deg"],
            "camber_gain_ref_travel": ref,
            "caster_deg": d0["caster_deg"], "kpi_deg": d0["kpi_deg"],
            "scrub_radius": d0["scrub_radius"], "mech_trail": d0["mech_trail"],
            "motion_ratio": d0["motion_ratio"], "wheel_rate": s["spring_rate"] * d0["motion_ratio"] ** 2,
        }
        for k in ("anti_dive_pct", "anti_lift_pct", "anti_squat_pct"):
            if k in cv:
                out[axle][k] = float(np.interp(0.0, cv["bump"], cv[k]))
    out["steering"] = steering_geometry(name)
    return out


def sweep_envelope(name: str, n_steer: int = 9, n_bump: int = 7) -> dict:
    """Write out/kin/envelope_{name}.json: upright/wheel pose samples over steer (front: -lock..+lock)
    x bump (-droop..+bump) for each corner (FL, FR, RL, RR), for swept-clearance audits in CAD."""
    sp = _spec.load(name)
    lock = rack_lock(name)
    out = {"vehicle": name, "units": "m, ADR 0001 vehicle frame; p -> R @ p_static + t", "modelled": True,
           "rack_lock": lock, "corners": {}}
    for label, axle, side in (("FL", "front", "left"), ("FR", "front", "right"),
                              ("RL", "rear", "left"), ("RR", "rear", "right")):
        s = sp["suspension"][axle]
        steers = np.linspace(-lock, lock, n_steer) if axle == "front" else np.array([0.0])
        bumps = np.linspace(-s["travel_droop"], s["travel_bump"], n_bump)
        width = sp["tyres"][axle]["section"] if name == "car" else sp["wheels"]["width"]
        samples = []
        for st in steers:
            for b in bumps:
                p = corner_pose(name, axle, side, float(b), float(st))
                samples.append({"steer": float(st), "bump": float(b),
                                **{k: (np.asarray(v).round(9).tolist() if isinstance(v, np.ndarray) else round(float(v), 9))
                                   for k, v in p.items()}})
        out["corners"][label] = {"axle": axle, "side": side, "tyre_radius": _spec.tyre_radius(name, axle),
                                 "tyre_loaded_radius": corner(name, axle).r_tyre,
                                 "tyre_width": width, "samples": samples}
    d = ROOT / "out" / "kin"
    d.mkdir(parents=True, exist_ok=True)
    with open(d / f"envelope_{name}.json", "w") as f:
        json.dump(out, f)
    return out


if __name__ == "__main__":
    for nm in ("car", "rc"):
        print(nm, json.dumps(metrics(nm), indent=1, default=float))
        sweep_envelope(nm)
