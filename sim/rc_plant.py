"""Apex RC plant for software-in-the-loop (SIL) tests of the firmware.  MODELLED (nothing measured yet).

INTERFACE STATUS: **STABLE** (2026-12-02). Keys are only ever added to `obs`.

    from sim.rc_plant import RCPlant
    p = RCPlant(mu=1.0, seed=0)          # mu scales tyre friction; seeded sensor noise (noise=False: none)
    p.reset(x=0, y=0, psi=0, vx=0)       # also soc=1.0; temperatures back to ambient; noise sequence restarts
    obs = p.step(bridge_mode, duty, servo_rad, dt)
    p.set_mu(mu)                         # change surface mid-run

Inputs
    bridge_mode  0 coast (all FETs off), 1 forward, 2 reverse, 3 brake (both low sides on)
    duty         [0, 1] PWM duty of the mode (clipped)
    servo_rad    servo output-arm angle command (rad, + = steer left). Full lock is reached at
                 sim.kinematics.servo_lock_angle() (~0.58 rad); beyond that the linkage is on its stops.
    dt           step (s); 1e-3 is the design step (stable range ~1e-4 .. 2e-3)

obs (dict; ADR 0001 units and signs)
    t, x, y, psi, vx, vy, yaw_rate          truth, CG, world x/y, body vx/vy
    ax, ay          body-frame specific force in the ground plane (m/s^2), what the IMU reads, with noise
    gz              gyro z (rad/s), with noise
    spur_rad_s      spur-gear (= propshaft) speed, rad/s, signed (+ forward); the hall sensor sees |.|
    wheel_speed_rear        mean rear wheel speed as m/s (omega * r)
    wheel_speed_front_mean  truth only (no sensor on the car)
    slip_rear       truth: (v_wheel_rear - vx) / max(|v_wheel_rear|, |vx|, v_low); in [-1, 1] unless wheel and car move in opposite directions
    v_batt          pack terminal voltage under load (V);  i_batt  pack current (A, + discharge)
    i_motor         motor current (A, + = forward torque)
    mosfet_temp_c   hottest MOSFET junction;  motor_temp_c  winding
    road_wheel_angle   mean of the two front road-wheel angles (rad, + left)
    extra truth: servo_angle, soc, motor_rad_s, wheel_speeds (FL, FR, RL, RR rad/s), fz, ax_true, ay_true

Model
    * Brushed DC motor: Kt = Ke = 60 / (2 pi Kv); terminal resistance; no-load loss as a constant friction
      torque Kt * I0. L/R < 1 ms, so the armature current is quasi-static (averaged over the PWM period).
    * H-bridge, slow-decay PWM as the DRV8701 does it: mean motor voltage = +-duty * V_batt, i.e. the
      off-time shorts the motor through the low sides. So in modes 1/2 a duty below the back-EMF ratio
      brakes regeneratively (negative i_batt) - limiting that is the firmware's job. Mode 3 at duty d:
      winding shorted for the fraction d of the time, i = -d * e / R (discontinuous-conduction
      approximation, coast for the rest). Mode 0: no current (body-diode conduction ignored).
      Loop resistance = motor + 2 * Rds_on(T) + shunt.
    * Battery: OCV(soc) curve per cell x cells, internal resistance, coulomb counting; electronics draw.
    * Driveline: pinion/spur and bevel diff ratio, efficiency (applied against the power flow), armature
      inertia reflected to the diff carrier, OPEN differential (spec: gear diff).
    * Chassis/tyres: sim/dynamics.py Vehicle7 (planar 3 DOF + 4 wheel spins, load transfer, Magic Formula).
    * Servo: first-order lag + slew-rate limit from the spec speed; linkage from sim/kinematics.py
      (servo arm -> drag link -> exact road-wheel angles, tabulated).
    * Thermal: one lump each for the hottest MOSFET (conduction I^2 Rds(T) at 100 % conduction plus the
      switching loss of a PWM FET) and the motor winding (I^2 R). MOSFET Rds_on / Rth_ja come from
      rc/ecad/parts.yaml when it exists, else from spec/rc.yaml sim.mosfet_defaults.

Speed: ~15 us per step in pure Python (> 50x real time at dt = 1 ms on one core).
"""
from __future__ import annotations

import math
import random
from pathlib import Path

import yaml

from apex import spec as _spec
from sim import kinematics as _kin
from sim.dynamics import Vehicle7, params_from_spec

ROOT = Path(__file__).resolve().parent.parent
COAST, FORWARD, REVERSE, BRAKE = 0, 1, 2, 3
_T_REF_C = 25.0     # reference temperature of datasheet Rds_on values


def mosfet_params() -> dict:
    """Rds_on (ohm at 25 C), tempco (1/K), Rth_ja (K/W), ambient (C), shunt (ohm) and where they came from."""
    sim = _spec.rc()["sim"]
    d = sim["mosfet_defaults"]
    out = {"rds_on_ohm": d["rds_on_ohm"], "rth_ja_c_per_w": d["rth_ja_c_per_w"],
           "tempco_per_c": sim["mosfet_rds_tempco_per_c"], "ambient_c": sim["ambient_c"], "shunt_ohm": 0.0,
           "parallel": 1,
           "source": "spec/rc.yaml sim.mosfet_defaults (rc/ecad/parts.yaml not found)"}
    path = ROOT / "rc" / "ecad" / "parts.yaml"
    if path.exists():
        try:
            parts = yaml.safe_load(path.read_text()) or {}
            m = parts.get("mosfet", {})
            rds = m.get("rds_on_ohm")
            if isinstance(rds, dict):               # ECAD gives a table: use the 25 C design maximum
                rds = rds.get("max_25c") or rds.get("vgs_4v5_max_25c")
            if rds and m.get("rth_ja_c_per_w"):
                out.update(rds_on_ohm=float(rds), rth_ja_c_per_w=float(m["rth_ja_c_per_w"]),
                           source="rc/ecad/parts.yaml")
                out["parallel"] = int(m.get("parallel", 1))   # FETs per switch (electrical R = Rds / parallel)
                if m.get("rds_tempco_100c"):
                    out["tempco_per_c"] = (float(m["rds_tempco_100c"]) - 1.0) / (100.0 - _T_REF_C)
                if parts.get("thermal", {}).get("ambient_c") is not None:
                    out["ambient_c"] = float(parts["thermal"]["ambient_c"])
                if parts.get("shunt", {}).get("r_ohm"):
                    out["shunt_ohm"] = float(parts["shunt"]["r_ohm"])
        except (yaml.YAMLError, TypeError, ValueError):
            pass
    return out


class RCPlant:
    def __init__(self, mu: float = 1.0, seed: int = 0, noise: bool = True, capacity_mah: float | None = None):
        sp = _spec.rc()
        sim, pt = sp["sim"], sp["powertrain"]
        mot, bat = pt["motor"], pt["battery"]
        self.params = params_from_spec("rc")
        self._mu0 = sim["carpet_mu"]
        self.veh = Vehicle7(self.params, mu * self._mu0)
        self._seed = seed
        self._rng = random.Random(seed)
        self._noise = noise
        self._sa, self._sg = sim["imu_accel_noise_ms2"], sim["imu_gyro_noise_rad_s"]
        # motor / driveline
        self.kt = 60.0 / (2 * math.pi * mot["kv_rpm_per_v"])        # N m/A = V s/rad
        self.r_motor = mot["resistance_ohm"]
        self.t_loss = self.kt * mot["no_load_current"]
        self.ratio_spur = pt["spur_teeth"] / pt["pinion_teeth"]
        self.ratio_diff = pt["diff_ratio"]
        self.ratio = self.ratio_spur * self.ratio_diff
        self.eta = pt["driveline_efficiency"]
        self.j_carrier = mot["inertia"] * self.ratio ** 2
        self._w_eps = 5.0 * self.ratio / 10.0      # rad/s motor speed over which the friction torque reverses
        # battery
        self.cells = bat["cells"]
        self.r_int = bat["internal_resistance_ohm"]
        self.capacity_as = (capacity_mah if capacity_mah is not None else bat["capacity_mah"]) * 3.6
        self._ocv_soc = sim["battery_ocv_v_per_cell"]["soc"]
        self._ocv_v = sim["battery_ocv_v_per_cell"]["v"]
        self.i_elec = sim["electronics_current_a"]
        # bridge + thermal
        mp = mosfet_params()
        self.mosfet = mp
        self.rds25, self.rds_tc, self.rth_fet = mp["rds_on_ohm"], mp["tempco_per_c"], mp["rth_ja_c_per_w"]
        self.n_par = mp.get("parallel", 1)   # thermal Rth is the ECAD switch-equivalent value; only the loop R divides
        self.r_shunt = mp["shunt_ohm"]
        self.cth_fet = sim["mosfet_cth_j_per_c"]
        self.t_amb = mp["ambient_c"]
        self._sw = 0.5 * sim["mosfet_switch_time_s"] * sp["electronics"]["pwm_frequency_hz"]
        self.rth_mot, self.cth_mot = sim["motor_thermal"]["rth_c_per_w"], sim["motor_thermal"]["cth_j_per_c"]
        # servo + steering linkage
        st = sp["steering"]
        self.servo_rate = math.radians(60.0) / st["servo_speed_s_per_60deg"]
        self.servo_tau = sim["servo_time_constant_s"]
        self.servo_max = math.radians(sim["servo_max_angle_deg"])
        a, left, right = _kin.servo_table()
        self._tab_a0, self._tab_da, self._tab_n = float(a[0]), float(a[1] - a[0]), len(a)
        self._tab_l, self._tab_r = [float(v) for v in left], [float(v) for v in right]
        self.reset()

    # ------------------------------------------------------------------------------------------------
    def reset(self, x: float = 0.0, y: float = 0.0, psi: float = 0.0, vx: float = 0.0, soc: float = 1.0):
        self.veh.reset(x, y, psi, vx)
        self._rng = random.Random(self._seed)     # reset() restarts the noise sequence: runs are repeatable
        self.soc = float(soc)
        self.servo = 0.0
        self.t_fet = self.t_amb
        self.t_mot = self.t_amb
        self.i_motor = 0.0
        self.i_batt = self.i_elec
        self.v_batt = self.ocv() - self.r_int * self.i_elec
        return self._obs(0.0, 0.0)

    def set_mu(self, mu: float):
        self.veh.mu = mu * self._mu0

    def ocv(self) -> float:
        """Pack open-circuit voltage at the present state of charge."""
        s, xs, vs = self.soc, self._ocv_soc, self._ocv_v
        if s <= xs[0]:
            return self.cells * vs[0]
        for i in range(1, len(xs)):
            if s <= xs[i]:
                return self.cells * (vs[i - 1] + (vs[i] - vs[i - 1]) * (s - xs[i - 1]) / (xs[i] - xs[i - 1]))
        return self.cells * vs[-1]

    def road_wheel_angles(self, servo: float):
        u = (servo - self._tab_a0) / self._tab_da
        n = self._tab_n - 1
        if u <= 0.0:
            return self._tab_l[0], self._tab_r[0]
        if u >= n:
            return self._tab_l[n], self._tab_r[n]
        i = int(u)
        f = u - i
        return (self._tab_l[i] + f * (self._tab_l[i + 1] - self._tab_l[i]),
                self._tab_r[i] + f * (self._tab_r[i + 1] - self._tab_r[i]))

    # ------------------------------------------------------------------------------------------------
    def step(self, bridge_mode: int, duty: float, servo_rad: float, dt: float) -> dict:
        veh = self.veh
        d = 0.0 if duty < 0.0 else (1.0 if duty > 1.0 else float(duty))
        # servo: first-order lag into a slew-rate limit
        cmd = servo_rad if -self.servo_max < servo_rad < self.servo_max else math.copysign(self.servo_max, servo_rad)
        rate = (cmd - self.servo) / self.servo_tau
        if rate > self.servo_rate:
            rate = self.servo_rate
        elif rate < -self.servo_rate:
            rate = -self.servo_rate
        self.servo += rate * dt
        dl, dr = self.road_wheel_angles(self.servo)
        # electrical (quasi-static armature current)
        w_m = veh.carrier_speed * self.ratio
        e = self.kt * w_m
        rds = self.rds25 * (1.0 + self.rds_tc * (self.t_fet - _T_REF_C))
        r_loop = self.r_motor + 2.0 * rds / self.n_par + self.r_shunt
        ocv = self.ocv()
        if bridge_mode == FORWARD or bridge_mode == REVERSE:
            sd = d if bridge_mode == FORWARD else -d
            vb = (ocv - self.r_int * self.i_elec + self.r_int * sd * e / r_loop) / (1.0 + self.r_int * d * d / r_loop)
            i_m = (sd * vb - e) / r_loop
            i_b = sd * i_m + self.i_elec
            switching = 0.0 < d < 1.0
        elif bridge_mode == BRAKE:
            i_m = -d * e / r_loop
            i_b = self.i_elec
            vb = ocv - self.r_int * i_b
            switching = False
        else:
            i_m = 0.0
            i_b = self.i_elec
            vb = ocv - self.r_int * i_b
            switching = False
        self.i_motor, self.i_batt, self.v_batt = i_m, i_b, vb
        # motor torque -> carrier (efficiency acts against the power flow)
        t_m = self.kt * i_m - self.t_loss * math.tanh(w_m / self._w_eps)
        t_c = t_m * self.ratio
        t_c = t_c * self.eta if t_c * w_m >= 0.0 else t_c / self.eta
        veh.step(dt, dl, dr, t_c, self.j_carrier)
        # battery and thermal
        self.soc -= i_b * dt / self.capacity_as
        i2 = i_m * i_m
        p_fet = i2 * rds + (self._sw * vb * abs(i_m) if switching else 0.0)
        self.t_fet += dt * (p_fet - (self.t_fet - self.t_amb) / self.rth_fet) / self.cth_fet
        self.t_mot += dt * (i2 * self.r_motor - (self.t_mot - self.t_amb) / self.rth_mot) / self.cth_mot
        return self._obs(dl, dr)

    def _obs(self, dl: float, dr: float) -> dict:
        veh = self.veh
        w = veh.w
        rw = self.params.rw_r
        v_rear = 0.5 * (w[2] + w[3]) * rw
        vx = veh.vx
        den = max(abs(v_rear), abs(vx), self.params.v_low)
        if self._noise:
            g = self._rng.gauss
            ax, ay, gz = veh.ax + g(0.0, self._sa), veh.ay + g(0.0, self._sa), veh.r + g(0.0, self._sg)
        else:
            ax, ay, gz = veh.ax, veh.ay, veh.r
        return {
            "t": veh.t, "x": veh.x, "y": veh.y, "psi": veh.psi, "vx": vx, "vy": veh.vy, "yaw_rate": veh.r,
            "ax": ax, "ay": ay, "gz": gz,
            "spur_rad_s": 0.5 * (w[2] + w[3]) * self.ratio_diff,
            "wheel_speed_rear": v_rear,
            "wheel_speed_front_mean": 0.5 * (w[0] + w[1]) * self.params.rw_f,
            "slip_rear": (v_rear - vx) / den,
            "v_batt": self.v_batt, "i_batt": self.i_batt, "i_motor": self.i_motor,
            "mosfet_temp_c": self.t_fet, "motor_temp_c": self.t_mot,
            "road_wheel_angle": 0.5 * (dl + dr),
            "servo_angle": self.servo, "soc": self.soc, "motor_rad_s": 0.5 * (w[2] + w[3]) * self.ratio,
            "wheel_speeds": (w[0], w[1], w[2], w[3]), "fz": tuple(veh.fz),
            "ax_true": veh.ax, "ay_true": veh.ay,
        }
