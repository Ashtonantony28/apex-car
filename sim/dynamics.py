"""7-DOF vehicle model shared by the Apex GT and the Apex RC.  MODELLED.

Degrees of freedom: planar body (vx, vy, yaw rate -> x, y, psi) + four wheel spins. ADR 0001: ISO 8855
body frame (x fwd, y left, z up), corner order FL, FR, RL, RR, positive steer = left.

Model
-----
* Tyres: sim/tyre.py (Magic Formula, combined slip, load sensitivity), optional lateral relaxation length.
* Vertical loads: quasi-static. Longitudinal transfer m*ax*h/L; lateral transfer per axle split into the
  geometric part through the roll centres (heights from sim/kinematics.py) and the elastic part in
  proportion to the roll stiffness (springs x motion ratio^2 + anti-roll bars), [M&M] ch. 18:
      dFz_axle = m*ay/t * ( (static share) * h_rc + K_axle/(K_f+K_r) * h1 ),  h1 = h_cg - roll-axis height
  Accelerations are first-order lagged (`load_transfer_lag_s`) which stands in for the roll/pitch mode
  and removes the algebraic loop. Aero drag and lift (car). A wheel load cannot go below zero.
* Driveline: rear-wheel drive through an open or torque-biasing differential. The caller supplies the
  torque at the differential carrier and the inertia reflected to the carrier (engine/motor x ratio^2).
  Open diff: equal torque to both half-shafts, carrier speed = mean of the wheel speeds.
* Steering compliance (optional, car): the aligning moment Fy*(mechanical + pneumatic trail) twists
  the steering system (stiffness K_ss) -> compliance understeer, [Gil] ch. 6.
* Integration: fixed step; wheel spins by a linearly-implicit Euler step (tyre slip stiffness treated
  implicitly so that light RC wheels stay stable at dt = 1 ms; the body receives the same end-of-step
  tyre force, so momentum is consistent), body by semi-implicit Euler.

Not modelled: suspension travel/roll and pitch angles as states, camber thrust, roll/bump steer
(the tuned hardpoints have < 0.03 deg of toe change), unsprung-mass load transfer separately,
tyre vertical compliance, driveline compliance.

Pure Python scalars on purpose: one step is ~25 us, so the RC plant runs > 20x real time at 1 kHz.
"""
from __future__ import annotations

import math
from dataclasses import dataclass, field

from apex import spec as _spec
from sim.tyre import Tyre

G = 9.80665     # m/s^2, standard gravity (CODATA / ISO 80000-3)


@dataclass
class VehicleParams:
    name: str
    m: float            # kg, total running mass
    izz: float          # kg m^2
    a: float            # m, CG to front axle
    b: float            # m, CG to rear axle
    tf: float           # m, front track
    tr: float
    h: float            # m, CG height
    rw_f: float         # m, rolling radius front
    rw_r: float
    jw_f: float         # kg m^2 per wheel
    jw_r: float
    tyre_f: Tyre = field(repr=False)
    tyre_r: Tyre = field(repr=False)
    k_roll_f: float = 1.0     # N m/rad
    k_roll_r: float = 1.0
    hrc_f: float = 0.0        # m, roll-centre heights
    hrc_r: float = 0.0
    drag: float = 0.0         # 0.5*rho*Cd*A, N/(m/s)^2
    lift_f: float = 0.0       # 0.5*rho*Cl_f*A
    lift_r: float = 0.0
    f_rr: float = 0.0         # rolling-resistance coefficient
    lag: float = 0.05         # s, load-transfer lag
    v_low: float = 0.5        # m/s
    relax: float = 0.0        # m, lateral relaxation length (0 = off)
    tbr: float = 1.0          # differential torque bias ratio (1 = open)
    lsd_w0: float = 1.0       # rad/s
    k_steer: float = 0.0      # N m/rad steering stiffness (0 = rigid)
    steer_lag: float = 0.02
    trail_mech: float = 0.0   # m, mechanical trail (kinematics)

    @property
    def L(self) -> float:
        return self.a + self.b

    # ---- linear (bicycle-model) reference quantities, used by the analytic tests and reports ----
    def axle_loads(self):
        w = self.m * G
        return w * self.b / self.L, w * self.a / self.L

    def axle_cornering_stiffness(self, mu: float = 1.0):
        wf, wr = self.axle_loads()
        return 2 * self.tyre_f.cornering_stiffness(wf / 2, mu), 2 * self.tyre_r.cornering_stiffness(wr / 2, mu)

    def understeer_gradient(self, mu: float = 1.0, compliance: bool = True) -> float:
        """Linear understeer gradient K (rad per m/s^2): (Wf/Cf - Wr/Cr)/g [Gil] eq. 6-15, plus the
        steering-compliance term Wf*(trail)/K_ss/g [Gil] ch. 6 when a steering stiffness is set."""
        wf, wr = self.axle_loads()
        cf, cr = self.axle_cornering_stiffness(mu)
        k = (wf / cf - wr / cr) / G
        if compliance and self.k_steer > 0:
            k += wf * (self.trail_mech + self.tyre_f.trail0) / self.k_steer / G
        return k

    def yaw_rate_gain(self, v: float, mu: float = 1.0, compliance: bool = True) -> float:
        """Steady-state yaw rate per road-wheel steer angle (1/s): v / (L + K v^2)."""
        return v / (self.L + self.understeer_gradient(mu, compliance) * v * v)


def params_from_spec(name: str) -> VehicleParams:
    """Vehicle parameters for 'car' or 'rc' from the spec files and sim/kinematics.py."""
    from sim import kinematics as K
    sp = _spec.load(name)
    sim = sp["sim"]
    d, ms = sp["dimensions"], sp["mass"]
    L = d["wheelbase"]
    tyre = Tyre.from_spec(sp)
    kin = {ax: K.corner(name, ax).derived(0.0) for ax in ("front", "rear")}
    k_roll = {}
    for ax, t in (("front", d["track_front"]), ("rear", d["track_rear"])):
        s = sp["suspension"][ax]
        k_wheel = s["spring_rate"] * kin[ax]["motion_ratio"] ** 2
        k_roll[ax] = (k_wheel + s.get("antiroll_bar_rate", 0.0)) * t * t / 2
    if name == "car":
        m = ms["curb"] + ms["driver"]
        fr = sp["tyres"]["rolling_radius_factor"]
        rw_f, rw_r = _spec.tyre_radius("car", "front") * fr, _spec.tyre_radius("car", "rear") * fr
        jw_f, jw_r = sim["wheel_inertia_front"], sim["wheel_inertia_rear"]
        ae = sp["aero"]
        q = 0.5 * ae["air_density"] * ae["frontal_area"]
        drag, lf, lr = q * ae["drag_coefficient"], q * ae["lift_coefficient_front"], q * ae["lift_coefficient_rear"]
        f_rr, relax = sp["tyres"]["rolling_resistance"], sp["tyres"].get("relaxation_length", 0.0)
    else:
        m = ms["target_total"]
        rw_f = rw_r = _spec.tyre_radius("rc")
        jw_f = jw_r = sim["wheel_inertia"]
        drag, lf, lr = 0.5 * sim["air_density"] * sim["aero_cda"], 0.0, 0.0
        f_rr, relax = sp["wheels"]["rolling_resistance"], 0.0
    return VehicleParams(
        name=name, m=m, izz=ms["inertia_zz"], a=L * (1 - ms["front_share"]), b=L * ms["front_share"],
        tf=d["track_front"], tr=d["track_rear"], h=ms["cg_height"], rw_f=rw_f, rw_r=rw_r, jw_f=jw_f, jw_r=jw_r,
        tyre_f=tyre, tyre_r=tyre, k_roll_f=k_roll["front"], k_roll_r=k_roll["rear"],
        hrc_f=kin["front"]["roll_centre_height"], hrc_r=kin["rear"]["roll_centre_height"],
        drag=drag, lift_f=lf, lift_r=lr, f_rr=f_rr, lag=sim["load_transfer_lag_s"], v_low=sim["low_speed_blend"],
        relax=relax, tbr=sim.get("lsd_torque_bias_ratio", 1.0), lsd_w0=sim.get("lsd_lock_speed", 1.0),
        k_steer=sim.get("steering_stiffness", 0.0), steer_lag=sim.get("steering_compliance_lag_s", 0.02),
        trail_mech=kin["front"]["mech_trail"],
    )


class Vehicle7:
    """State and one-step integrator. Attributes after each step: x, y, psi, vx, vy, r (yaw rate),
    w[4] wheel speeds (rad/s), ax, ay (body-frame accelerations of the CG, what an accelerometer measures
    in the ground plane), fz[4], fx[4], fy[4] (wheel frame), kappa[4], alpha[4], t."""

    def __init__(self, p: VehicleParams, mu: float = 1.0):
        self.p = p
        self.mu = mu
        wf, wr = p.axle_loads()
        self._fz_f0, self._fz_r0 = wf / 2, wr / 2
        h_axis = p.hrc_f * p.b / p.L + p.hrc_r * p.a / p.L
        h1 = p.h - h_axis
        ksum = p.k_roll_f + p.k_roll_r
        self._lt_f = p.m * (p.b / p.L * p.hrc_f + p.k_roll_f / ksum * h1) / p.tf
        self._lt_r = p.m * (p.a / p.L * p.hrc_r + p.k_roll_r / ksum * h1) / p.tr
        self._lt_x = p.m * p.h / p.L / 2
        self._pos = ((p.a, p.tf / 2), (p.a, -p.tf / 2), (-p.b, p.tr / 2), (-p.b, -p.tr / 2))
        self._lsd = 0.5 * (p.tbr - 1.0) / (p.tbr + 1.0)
        self.reset()

    def reset(self, x: float = 0.0, y: float = 0.0, psi: float = 0.0, vx: float = 0.0):
        p = self.p
        self.t = 0.0
        self.x, self.y, self.psi = float(x), float(y), float(psi)
        self.vx, self.vy, self.r = float(vx), 0.0, 0.0
        self.w = [vx / p.rw_f, vx / p.rw_f, vx / p.rw_r, vx / p.rw_r]
        self.ax = self.ay = 0.0
        self._axf = self._ayf = 0.0
        self._al = [0.0, 0.0, 0.0, 0.0]
        self.dcomp = 0.0
        self._mz = 0.0
        self.fz = [self._fz_f0, self._fz_f0, self._fz_r0, self._fz_r0]
        self.fx = [0.0] * 4
        self.fy = [0.0] * 4
        self.kappa = [0.0] * 4
        self.alpha = [0.0] * 4

    def step(self, dt: float, steer_l: float, steer_r: float, t_carrier: float = 0.0, j_carrier: float = 0.0,
             brake_f: float = 0.0, brake_r: float = 0.0):
        """Advance by dt (s). steer_l/r: road-wheel angles (rad, + left). t_carrier: torque at the rear
        differential carrier (N m, + drives forward), j_carrier: inertia reflected to the carrier
        (kg m^2). brake_f / brake_r: brake torque magnitude per wheel (N m)."""
        p = self.p
        mu = self.mu
        vx, vy, r = self.vx, self.vy, self.r
        v_low = p.v_low
        # --- vertical loads (lagged accelerations) ---
        v2 = vx * vx
        dfx = self._lt_x * self._axf
        dff = self._lt_f * self._ayf
        dfr = self._lt_r * self._ayf
        ff = self._fz_f0 - dfx - 0.5 * p.lift_f * v2
        fr = self._fz_r0 + dfx - 0.5 * p.lift_r * v2
        fz = self.fz
        fz[0] = ff - dff if ff > dff else 0.0
        fz[1] = ff + dff if ff > -dff else 0.0
        fz[2] = fr - dfr if fr > dfr else 0.0
        fz[3] = fr + dfr if fr > -dfr else 0.0
        # --- steering compliance ---
        if p.k_steer > 0.0:
            k = dt / p.steer_lag
            self.dcomp += (-self._mz / p.k_steer - self.dcomp) * (k if k < 1.0 else 1.0)
            steer_l += self.dcomp
            steer_r += self.dcomp
        # --- tyre forces ---
        w = self.w
        w0, w1, w2, w3 = w
        mz_align = 0.0
        q = [0.0, 0.0, 0.0, 0.0]      # tyre reaction torque on each wheel
        je = [0.0, 0.0, 0.0, 0.0]     # effective (implicit) wheel inertia
        kw = [0.0, 0.0, 0.0, 0.0]     # dFx/d(omega) used by the implicit step
        cs = [1.0, 1.0, 1.0, 1.0]
        sn = [0.0, 0.0, 0.0, 0.0]
        fx, fy = self.fx, self.fy
        for i in range(4):
            xi, yi = self._pos[i]
            vxc = vx - r * yi
            vyc = vy + r * xi
            if i < 2:
                d = steer_l if i == 0 else steer_r
                cd, sd = math.cos(d), math.sin(d)
                cs[i], sn[i] = cd, sd
                vxw = vxc * cd + vyc * sd
                vyw = vyc * cd - vxc * sd
                rw, jw, tyre = p.rw_f, p.jw_f, p.tyre_f
            else:
                vxw, vyw = vxc, vyc
                rw, jw, tyre = p.rw_r, p.jw_r, p.tyre_r
            den = vxw if vxw > v_low else (-vxw if vxw < -v_low else v_low)
            kap = (w[i] * rw - vxw) / den
            alp = math.atan(vyw / den)
            if p.relax > 0.0:
                k = den * dt / p.relax
                al = self._al[i]
                al += (alp - al) * (k if k < 1.0 else 1.0)
                self._al[i] = al
                alp = al
            fxi, fyi, s = tyre.forces(kap, alp, fz[i], mu)
            fx[i], fy[i], self.kappa[i], self.alpha[i] = fxi, fyi, kap, alp
            if i < 2:
                mz_align += fyi * (p.trail_mech + tyre.trail(s))
            q[i] = fxi * rw
            ks = fxi / kap if (kap > 1e-6 or kap < -1e-6) else tyre.Bx * tyre.Cx * tyre.Dx * mu * fz[i]
            if ks < 0.0:
                ks = 0.0
            kw[i] = ks * rw / den
            je[i] = jw + dt * rw * kw[i]
        self._mz = mz_align
        # --- wheels: front free-rolling, rear through the differential ---
        w[0] -= dt * q[0] / je[0]
        w[1] -= dt * q[1] / je[1]
        ql, qr = q[2], q[3]
        if self._lsd > 0.0:
            dtq = self._lsd * abs(t_carrier) * math.tanh((w[2] - w[3]) / p.lsd_w0)
            ql += dtq
            qr -= dtq
        jl, jr = je[2], je[3]
        ts = (t_carrier + 0.5 * j_carrier * (ql / jl + qr / jr)) / (0.5 * j_carrier * (1.0 / jl + 1.0 / jr) + 2.0)
        w[2] += dt * (ts - ql) / jl
        w[3] += dt * (ts - qr) / jr
        if brake_f > 0.0:
            for i in (0, 1):
                dw = dt * brake_f / je[i]
                w[i] = 0.0 if -dw <= w[i] <= dw else (w[i] - dw if w[i] > 0.0 else w[i] + dw)
        if brake_r > 0.0:
            jc = 0.5 * j_carrier        # each rear wheel carries half of the carrier inertia when braked
            for i in (2, 3):
                dw = dt * brake_r / (je[i] + jc)
                w[i] = 0.0 if -dw <= w[i] <= dw else (w[i] - dw if w[i] > 0.0 else w[i] + dw)
        # --- body forces, with the longitudinal force the implicit wheel step actually used:
        #     Fx = Fx(old slip) + dFx/dw * (w_new - w_old), limited to the friction peak ---
        fxs = fys = mz = 0.0
        wold = (w0, w1, w2, w3)
        for i in range(4):
            tyre = p.tyre_f if i < 2 else p.tyre_r
            fxi = fx[i] + kw[i] * (w[i] - wold[i])
            lim = tyre.Dx * mu * fz[i] * tyre.load_factor(fz[i])
            if fxi > lim:
                fxi = lim
            elif fxi < -lim:
                fxi = -lim
            fx[i] = fxi
            fyi = fy[i]
            cd, sd = cs[i], sn[i]
            fxb = fxi * cd - fyi * sd
            fyb = fxi * sd + fyi * cd
            xi, yi = self._pos[i]
            fxs += fxb
            fys += fyb
            mz += xi * fyb - yi * fxb
        # --- body ---
        sv = math.tanh(vx / v_low)
        fxs -= p.drag * v2 * (1.0 if vx >= 0.0 else -1.0) + p.f_rr * (fz[0] + fz[1] + fz[2] + fz[3]) * sv
        ax = fxs / p.m
        ay = fys / p.m
        self.ax, self.ay = ax, ay
        k = dt / p.lag
        if k > 1.0:
            k = 1.0
        self._axf += (ax - self._axf) * k
        self._ayf += (ay - self._ayf) * k
        self.vx = vx + dt * (ax + vy * r)
        self.vy = vy + dt * (ay - vx * r)
        self.r = r + dt * mz / p.izz
        self.psi += dt * self.r
        c, s_ = math.cos(self.psi), math.sin(self.psi)
        self.x += dt * (self.vx * c - self.vy * s_)
        self.y += dt * (self.vx * s_ + self.vy * c)
        self.t += dt

    # convenience ----------------------------------------------------------------------------------
    @property
    def carrier_speed(self) -> float:
        return 0.5 * (self.w[2] + self.w[3])

    @property
    def speed(self) -> float:
        return math.hypot(self.vx, self.vy)
