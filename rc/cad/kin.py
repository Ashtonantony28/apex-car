"""Corner kinematics for the RC CAD (mm, radians, ADR 0001 signs).

`pose(axle, side, bump, rack)` returns the upright transform (4x4, mm, static -> moved) and the moved points at
wheel-centre travel `bump` (mm, + up) and drag-link travel `rack` (mm, + = wheels turn left; front only).
Source: `sim.kinematics.corner_pose` (sim workstream, API stable 2026-12-02). If that import fails, a fallback
solver is used: rigid wishbones about their inner axes, constant ball-joint spacing, constant tie-rod length
(three-sphere intersection), Kabsch fit; the inner tie-rod ball translates along y with the rack, as in sim.
"""
from __future__ import annotations

import math
from functools import lru_cache

import numpy as np
from scipy.optimize import brentq

from . import params as PR

STEER_LINK = {"front": "tie_rod", "rear": "toe_link"}


def sim_module():
    try:
        from sim import kinematics as K
        return K if hasattr(K, "corner_pose") else None
    except Exception:
        return None


def source() -> str:
    return "sim.kinematics.corner_pose" if sim_module() else "rc.cad.kin fallback solver"


# ------------------------------------------------------------------------------------------------ math
def rot_axis(p, a0, a1, ang):
    """Rotate point p about the axis a0->a1 by ang (right hand, Rodrigues)."""
    k = (a1 - a0) / np.linalg.norm(a1 - a0)
    v = np.asarray(p, float) - a0
    c, s = math.cos(ang), math.sin(ang)
    return a0 + v * c + np.cross(k, v) * s + k * (k @ v) * (1 - c)


def rot_matrix_axis(a0, a1, ang):
    k = (a1 - a0) / np.linalg.norm(a1 - a0)
    K = np.array([[0, -k[2], k[1]], [k[2], 0, -k[0]], [-k[1], k[0], 0]])
    R = np.eye(3) + math.sin(ang) * K + (1 - math.cos(ang)) * K @ K
    M = np.eye(4)
    M[:3, :3] = R
    M[:3, 3] = a0 - R @ a0
    return M


def kabsch(P, Q):
    cp, cq = P.mean(0), Q.mean(0)
    H = (P - cp).T @ (Q - cq)
    U, _, Vt = np.linalg.svd(H)
    d = np.sign(np.linalg.det(Vt.T @ U.T))
    R = Vt.T @ np.diag([1, 1, d]) @ U.T
    M = np.eye(4)
    M[:3, :3] = R
    M[:3, 3] = cq - R @ cp
    return M


def three_spheres(c1, r1, c2, r2, c3, r3, near):
    ex = (c2 - c1) / np.linalg.norm(c2 - c1)
    i = ex @ (c3 - c1)
    ey = c3 - c1 - i * ex
    ey /= np.linalg.norm(ey)
    ez = np.cross(ex, ey)
    d = np.linalg.norm(c2 - c1)
    j = ey @ (c3 - c1)
    x = (r1 ** 2 - r2 ** 2 + d ** 2) / (2 * d)
    y = (r1 ** 2 - r3 ** 2 + i ** 2 + j ** 2) / (2 * j) - i * x / j
    z = math.sqrt(max(r1 ** 2 - x ** 2 - y ** 2, 0.0))
    s1, s2 = c1 + x * ex + y * ey + z * ez, c1 + x * ex + y * ey - z * ez
    return s1 if np.linalg.norm(s1 - near) < np.linalg.norm(s2 - near) else s2


def mirror_M(M):
    Mi = np.diag([1.0, -1.0, 1.0, 1.0])
    return Mi @ M @ Mi


def steer_of(T):
    """Road-wheel steer angle (rad, + left): heading change of the wheel axis."""
    a = T[:3, :3] @ np.array([0.0, 1.0, 0.0])
    return math.atan2(-a[0], a[1])


# ------------------------------------------------------------------------------------------------ fallback
class _Corner:
    def __init__(self, axle):
        h = PR.params().hp[axle]
        self.h = h
        lk = STEER_LINK[axle]
        self.L0, self.U0 = h["lca_outer"], h["uca_outer"]
        self.TI0, self.TO0, self.W0 = h[f"{lk}_inner"], h[f"{lk}_outer"], h["wheel_centre"]
        self.dLU = np.linalg.norm(self.U0 - self.L0)
        self.dLT = np.linalg.norm(self.TO0 - self.L0)
        self.dUT = np.linalg.norm(self.TO0 - self.U0)
        self.ltr = np.linalg.norm(self.TO0 - self.TI0)

    def solve(self, a, TI):
        h = self.h
        L = rot_axis(self.L0, h["lca_front_inner"], h["lca_rear_inner"], a)
        f = lambda b: np.linalg.norm(rot_axis(self.U0, h["uca_front_inner"], h["uca_rear_inner"], b) - L) - self.dLU
        b = brentq(f, -0.35, 0.35)
        U = rot_axis(self.U0, h["uca_front_inner"], h["uca_rear_inner"], b)
        TO = three_spheres(L, self.dLT, U, self.dUT, TI, self.ltr, self.TO0 + (L - self.L0))
        return kabsch(np.array([self.L0, self.U0, self.TO0]), np.array([L, U, TO])), TI, TO

    def pose(self, bump, rack):
        TI = self.TI0 + np.array([0.0, rack, 0.0])
        f = lambda a: (self.solve(a, TI)[0] @ np.r_[self.W0, 1])[2] - self.W0[2] - bump
        a = brentq(f, -0.3, 0.3)
        return self.solve(a, TI)


@lru_cache(maxsize=4096)
def _pose(axle, side, bump, rack):
    K = sim_module()
    if K is not None:
        r = K.corner_pose("rc", axle, side, bump / PR.MM, rack / PR.MM if axle == "front" else 0.0)
        T = np.eye(4)
        T[:3, :3] = np.asarray(r["R"], float)
        T[:3, 3] = np.asarray(r["t"], float) * PR.MM
        return T, np.asarray(r["tie_inner"], float) * PR.MM, np.asarray(r["tie_outer"], float) * PR.MM
    if side == "right":
        T, TI, TO = _pose(axle, "left", bump, -rack)
        m = np.array([1.0, -1.0, 1.0])
        return mirror_M(T), TI * m, TO * m
    return _Corner(axle).pose(bump, rack if axle == "front" else 0.0)


def pose(axle, side, bump=0.0, rack=0.0):
    """(T upright 4x4 mm, tie/toe-link inner ball mm, outer ball mm)."""
    return _pose(axle, side, round(float(bump), 6), round(float(rack), 6))


def upright_T(axle, side, bump=0.0, rack=0.0):
    return pose(axle, side, bump, rack)[0]


def rack_lock() -> float:
    """Drag-link travel (mm) at full lock (mean road-wheel angle = spec max)."""
    K = sim_module()
    if K is not None:
        return K.rack_lock("rc") * PR.MM
    target = math.radians(PR.params().max_steer_deg)
    f = lambda s: 0.5 * (steer_of(upright_T("front", "left", 0, s)) + steer_of(upright_T("front", "right", 0, s))) - target
    return brentq(f, 0.1, 15.0)


def arm_M(axle, side, arm, T):
    """Rotation (4x4) of wishbone `arm` ('lca'|'uca') about its inner axis bringing its outer ball to pose T."""
    h = PR.params().hp[axle]
    m = np.array([1.0, 1.0 if side == "left" else -1.0, 1.0])
    a0, a1, o = h[f"{arm}_front_inner"] * m, h[f"{arm}_rear_inner"] * m, h[f"{arm}_outer"] * m
    tgt = (T @ np.r_[o, 1])[:3]
    k = (a1 - a0) / np.linalg.norm(a1 - a0)
    v0 = o - a0 - k * ((o - a0) @ k)
    v1 = tgt - a0 - k * ((tgt - a0) @ k)
    ang = math.atan2(np.cross(v0, v1) @ k, v0 @ v1)
    return rot_matrix_axis(a0, a1, ang)
