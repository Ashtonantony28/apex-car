"""Straight-line performance of the Apex GT and the Apex RC, and RC powertrain checks.  MODELLED.

Car
  accel_0_100   time-domain run of the 7-DOF model: clutch-slip launch at `sim.launch_rpm` (engine held at
                launch rpm until the driveline catches up), throttle modulated to the rear-slip target
                (traction-limited), WOT torque from the Redline curve, upshifts at `sim.shift_rpm` with a
                torque gap of `powertrain.shift_time`, engine inertia reflected through the gear.
  top_speed     power balance: largest v in any gear with  T(rpm) i_g i_f eta / r  >=  1/2 rho Cd A v^2 + f_rr m g
  brake_100_0   7-DOF run from 100 km/h: demand = brakes.max_decel_g split by brakes.front_bias, building
                over `sim.brake_rise_time`, per-axle ideal ABS holding `sim.abs_slip_target`. Distance is
                counted from the moment the brakes are applied.
RC
  top speed (plant run and closed-form torque balance), acceleration, runtime on the mixed cycle,
  servo torque at full lock at standstill, MOSFET junction temperature at the continuous current limit.
"""
from __future__ import annotations

import csv
import math

import numpy as np
from scipy.optimize import brentq

from apex import spec as _spec
from sim import kinematics as K
from sim.dynamics import G, Vehicle7, params_from_spec

DT = 1e-3            # s, integration step used for all runs (numerical)
KMH = 1 / 3.6
_TC_KP, _TC_KI = 3.0, 30.0   # launch-control gains on slip error (driver model; throttle per unit slip, per s)


# ---- engine ------------------------------------------------------------------------------------------
def wot_curve():
    """(rpm, torque N m) arrays of the Redline WOT curve (modelled engine, spec/data)."""
    sp = _spec.car()
    with open(_spec.SPEC / sp["powertrain"]["wot_curve"]) as f:
        rows = list(csv.DictReader(f))
    return np.array([float(r["rpm"]) for r in rows]), np.array([float(r["torque_nm"]) for r in rows])


class Engine:
    def __init__(self):
        pt = _spec.car()["powertrain"]
        self.rpm, self.tq = wot_curve()
        self.redline = pt["redline_rpm"]
        self._r, self._t = self.rpm.tolist(), self.tq.tolist()

    def torque(self, rpm: float) -> float:
        """WOT torque (N m); flat below the first point, zero above the rev limit."""
        r, t = self._r, self._t
        if rpm >= self.redline:
            return 0.0
        if rpm <= r[0]:
            return t[0]
        for i in range(1, len(r)):
            if rpm <= r[i]:
                return t[i - 1] + (t[i] - t[i - 1]) * (rpm - r[i - 1]) / (r[i] - r[i - 1])
        return t[-1]


# ---- car ---------------------------------------------------------------------------------------------
def car_accel(v_target_kmh: float = 100.0, t_max: float = 30.0, trace: bool = False) -> dict:
    sp = _spec.car()
    pt, sim = sp["powertrain"], sp["sim"]
    p = params_from_spec("car")
    veh = Vehicle7(p)
    eng = Engine()
    gears, fd, eta = pt["gear_ratios"], pt["final_drive"], pt["driveline_efficiency"]
    w_launch = sim["launch_rpm"] * math.pi / 30
    slip_t = sim["traction_slip_target"]
    gear, shift_left, integ = 0, 0.0, 0.0
    grip_torque = p.tyre_r.Dx * p.axle_loads()[1] * p.rw_r      # carrier torque at the static rear grip limit
    v_t = v_target_kmh * KMH
    log = []
    t_60 = None
    while veh.vx < v_t and veh.t < t_max:
        n = gears[gear] * fd
        w_e = veh.carrier_speed * n
        if shift_left > 0.0:
            shift_left -= DT
            tq, j = 0.0, 0.0
        else:
            slipping = w_e < w_launch                      # clutch slipping: engine sits at launch rpm
            rpm = (w_launch if slipping else w_e) * 30 / math.pi
            if rpm >= sim["shift_rpm"] and gear < len(gears) - 1:
                gear += 1
                shift_left = pt["shift_time"]
                continue
            # launch / traction control: feed-forward to the static rear grip, PI on the rear slip
            kap = max(veh.kappa[2], veh.kappa[3])
            t_full = eng.torque(rpm) * n * eta
            integ += DT * _TC_KI * (slip_t - kap)
            integ = -1.0 if integ < -1.0 else (1.0 if integ > 1.0 else integ)
            thr = grip_torque / t_full + _TC_KP * (slip_t - kap) + integ
            thr = 0.0 if thr < 0.0 else (1.0 if thr > 1.0 else thr)
            tq = t_full * thr
            j = 0.0 if slipping else pt["engine_inertia"] * n * n
        veh.step(DT, 0.0, 0.0, tq, j)
        if trace and int(veh.t / DT) % 20 == 0:
            log.append((veh.t, veh.vx, gear + 1, veh.ax, max(veh.kappa[2], veh.kappa[3])))
    out = {"t_s": veh.t, "reached": veh.vx >= v_t, "gear_at_end": gear + 1, "distance_m": veh.x}
    if trace:
        out["trace"] = np.array(log)
    return out


def car_top_speed() -> dict:
    """Power-balance top speed (m/s) and the gear it occurs in."""
    sp = _spec.car()
    pt = sp["powertrain"]
    p = params_from_spec("car")
    eng = Engine()
    best = (0.0, 0)
    for gi, g in enumerate(pt["gear_ratios"]):
        n = g * pt["final_drive"]

        def net(v, n=n):
            rpm = v / p.rw_r * n * 30 / math.pi
            return eng.torque(rpm) * n * pt["driveline_efficiency"] / p.rw_r - p.drag * v * v - p.f_rr * p.m * G

        v_red = pt["redline_rpm"] * math.pi / 30 / n * p.rw_r * 0.9999
        vs = np.linspace(5.0, v_red, 400)
        f = np.array([net(v) for v in vs])
        ok = np.where(f >= 0)[0]
        if len(ok) == 0:
            continue
        i = ok[-1]
        v = vs[i] if i == len(vs) - 1 else brentq(net, vs[i], vs[i + 1])
        if v > best[0]:
            best = (float(v), gi + 1)
    return {"v_ms": best[0], "v_kmh": best[0] * 3.6, "gear": best[1]}


def car_brake(v0_kmh: float = 100.0, trace: bool = False) -> dict:
    sp = _spec.car()
    sim, br = sp["sim"], sp["brakes"]
    p = params_from_spec("car")
    veh = Vehicle7(p)
    veh.reset(vx=v0_kmh * KMH)
    for _ in range(300):                                    # settle the wheel speeds at constant speed
        veh.step(DT, 0.0, 0.0, (p.drag * veh.vx ** 2 + p.f_rr * p.m * G) * p.rw_r)
    x0, t0, v0 = veh.x, veh.t, veh.vx
    f_tot = p.m * G * br["max_decel_g"]
    dem_f = f_tot * br["front_bias"] * p.rw_f / 2          # per-wheel torque demand
    dem_r = f_tot * (1 - br["front_bias"]) * p.rw_r / 2
    abs_f, abs_r = dem_f, dem_r
    target = sim["abs_slip_target"]
    log = []
    while veh.vx > 0.05 and veh.t - t0 < 20:
        ramp = min(1.0, (veh.t - t0) / sim["brake_rise_time"])
        # ideal ABS: integral action on the worst slip of each axle, torque never above the demand
        abs_f = min(dem_f, max(0.0, abs_f + DT * 40.0 * dem_f * (target + min(veh.kappa[0], veh.kappa[1]))))
        abs_r = min(dem_r, max(0.0, abs_r + DT * 40.0 * dem_r * (target + min(veh.kappa[2], veh.kappa[3]))))
        veh.step(DT, 0.0, 0.0, 0.0, 0.0, ramp * abs_f, ramp * abs_r)
        if trace and int(veh.t / DT) % 10 == 0:
            log.append((veh.t - t0, veh.vx, veh.ax, veh.kappa[0], veh.kappa[2]))
    d = veh.x - x0
    out = {"distance_m": d, "time_s": veh.t - t0, "mean_decel_g": v0 * v0 / (2 * d) / G, "v0_ms": v0}
    if trace:
        out["trace"] = np.array(log)
    return out


# ---- RC ----------------------------------------------------------------------------------------------
def rc_top_speed_analytic(soc: float | None = None) -> dict:
    """Closed-form steady state at full duty: motor torque through the gearing = drag + rolling resistance.
    Wheel slip is neglected (the plant run includes it)."""
    from sim.rc_plant import RCPlant
    pl = RCPlant(noise=False)
    pl.soc = _spec.rc()["sim"]["topspeed_soc"] if soc is None else soc
    p = pl.params
    ocv = pl.ocv()
    r_loop = pl.r_motor + 2 * pl.rds25 * (1 + pl.rds_tc * (pl.t_amb - 25.0)) / pl.n_par + pl.r_shunt

    def net(v):
        w_m = v / p.rw_r * pl.ratio
        e = pl.kt * w_m
        vb = (ocv - pl.r_int * pl.i_elec + pl.r_int * e / r_loop) / (1 + pl.r_int / r_loop)
        i = (vb - e) / r_loop
        return (pl.kt * i - pl.t_loss) * pl.ratio * pl.eta / p.rw_r - p.drag * v * v - p.f_rr * p.m * G

    v = brentq(net, 0.1, ocv / pl.kt / pl.ratio * p.rw_r)
    return {"v_ms": v, "v_kmh": v * 3.6, "ocv": ocv}


def rc_top_speed(soc: float | None = None, t_run: float = 8.0) -> dict:
    from sim.rc_plant import FORWARD, RCPlant
    pl = RCPlant(noise=False)
    pl.reset(soc=_spec.rc()["sim"]["topspeed_soc"] if soc is None else soc)
    t_20 = None
    i_peak = 0.0
    for _ in range(int(t_run / DT)):
        o = pl.step(FORWARD, 1.0, 0.0, DT)
        i_peak = max(i_peak, o["i_motor"])
        if t_20 is None and o["vx"] >= 20 * KMH:
            t_20 = o["t"]
    return {"v_ms": o["vx"], "v_kmh": o["vx"] * 3.6, "t_0_20kmh_s": t_20, "i_peak_a": i_peak,
            "i_cruise_a": o["i_batt"], "v_batt": o["v_batt"]}


def rc_runtime(cycles: int = 4, trace: bool = False) -> dict:
    """Runtime on the mixed-driving cycle (spec sim.mixed_cycle) at battery.capacity_mah_worst.
    A proportional driver tracks the speed targets with forward duty / short-brake, the current is
    limited to electronics.current_limit_a and the rear slip to control.traction_slip_target, like the firmware does. The mean pack current over the
    simulated cycles gives runtime = usable capacity / mean current, usable down to the cut-off voltage
    under the mean load."""
    from sim.rc_plant import BRAKE, FORWARD, RCPlant
    sp = _spec.rc()
    sim, bat = sp["sim"], sp["powertrain"]["battery"]
    i_lim = sp["electronics"]["current_limit_a"]
    cap = bat["capacity_mah_worst"]
    pl = RCPlant(noise=False, capacity_mah=cap)
    pl.reset(soc=1.0)
    v_top = rc_top_speed_analytic()["v_ms"]
    lock = K.servo_lock_angle()
    kp = sim["cycle_speed_gain"]
    slip_lim = sp["control"]["traction_slip_target"]
    q = 0.0
    o = pl.step(0, 0.0, 0.0, DT)
    duty_cap = brake_cap = 1.0
    log = []
    dist = 0.0
    for _ in range(cycles):
        for dur, vfrac, sfrac in sim["mixed_cycle"]:
            for _ in range(int(dur / DT)):
                u = kp * (vfrac * v_top - o["vx"])
                # current limit as the firmware does it: back the duty off when over the limit
                # and traction control: back off above the firmware's slip target (control.traction_slip_target)
                over = abs(o["i_motor"]) > i_lim or o["slip_rear"] > slip_lim
                duty_cap = max(0.05, duty_cap - 5.0 * DT) if over else min(1.0, duty_cap + 2.0 * DT)
                if u >= 0.0:
                    o = pl.step(FORWARD, min(u, duty_cap), sfrac * lock, DT)
                else:
                    # the driver eases the (rear-only) brake when the rear wheels start to lock
                    brake_cap = max(0.0, brake_cap - 10.0 * DT) if o["slip_rear"] < -slip_lim else min(1.0, brake_cap + 2.0 * DT)
                    o = pl.step(BRAKE, min(-u, brake_cap), sfrac * lock, DT)
                q += o["i_batt"] * DT
                dist += abs(o["vx"]) * DT
                if trace and int(o["t"] / DT) % 20 == 0:
                    log.append((o["t"], o["vx"], o["i_batt"], o["i_motor"], o["mosfet_temp_c"], o["v_batt"]))
    t_sim = o["t"]
    i_mean = q / t_sim
    # usable charge: down to the state of charge where the loaded terminal voltage reaches the cut-off
    v_cut = bat["cutoff_v_per_cell"] * bat["cells"]
    socs = np.linspace(0.0, 1.0, 501)
    ocv = bat["cells"] * np.interp(socs, sim["battery_ocv_v_per_cell"]["soc"], sim["battery_ocv_v_per_cell"]["v"])
    above = socs[ocv - i_mean * bat["internal_resistance_ohm"] >= v_cut]
    soc_cut = float(above[0]) if len(above) else 1.0
    runtime_s = (1.0 - soc_cut) * cap * 3.6 / i_mean
    out = {"runtime_min": runtime_s / 60, "i_mean_a": i_mean, "soc_cutoff": soc_cut, "capacity_mah": cap,
           "mean_speed_ms": dist / t_sim, "distance_km": dist / t_sim * runtime_s / 1000,
           "mosfet_temp_end_c": o["mosfet_temp_c"], "motor_temp_end_c": o["motor_temp_c"], "t_sim_s": t_sim}
    if trace:
        out["trace"] = np.array(log)
    return out


def rc_servo_margin() -> dict:
    """Servo torque needed to hold full lock at standstill on carpet vs the servo's rated torque.

    Method (stated): parking (dry-scrub) moment of a loaded tyre turned about a point offset by the scrub
    radius e from the patch centre, M = mu * Fz * sqrt(k^2 + e^2), with k the polar radius of gyration of a
    uniformly loaded rectangular patch, k^2 = (l^2 + w^2) / 12  ([Gil] ch. 8 static steering torque; the
    same form as the classic  mu W sqrt(B^2/8 + E^2)  design rule). Plus the weight-jacking moment of
    the kingpin inclination, Fz * e * sin(KPI) * sin(steer). The two kingpin moments are referred to the
    servo by virtual work with the exact linkage ratio d(road-wheel angle)/d(servo angle) at full lock.
    """
    sp = _spec.rc()
    sim = sp["sim"]
    p = params_from_spec("rc")
    d0 = K.corner("rc", "front").derived(0.0)
    mu = sp["wheels"]["mf_lateral"]["D"] * sim["carpet_mu"]
    fz = p.axle_loads()[0] / 2
    l, w = sim["contact_patch"]
    e = abs(d0["scrub_radius"])
    m_scrub = mu * fz * math.sqrt((l * l + w * w) / 12 + e * e)
    lock = K.servo_lock_angle()
    h = 1e-3
    worst = 0.0
    for th in np.linspace(0.0, lock - h, 12):
        (l1, r1), (l0, r0) = K.servo_to_road_wheel(th + h), K.servo_to_road_wheel(th - h)
        g_l, g_r = (l1 - l0) / (2 * h), (r1 - r0) / (2 * h)
        dl, dr = K.servo_to_road_wheel(th)
        jack = fz * e * math.sin(math.radians(d0["kpi_deg"]))
        t = (m_scrub + jack * abs(math.sin(dl))) * abs(g_l) + (m_scrub + jack * abs(math.sin(dr))) * abs(g_r)
        worst = max(worst, t)
    rated = sp["steering"]["servo_torque_nm_6v"]
    return {"servo_torque_needed_nm": worst, "servo_torque_rated_nm": rated, "margin": rated / worst,
            "kingpin_moment_per_wheel_nm": m_scrub, "front_wheel_load_n": fz, "mu": mu}


def rc_mosfet_tj(current: float | None = None) -> dict:
    """Steady-state junction temperature of the hottest MOSFET at the continuous current limit.

    Conduction: I^2 * Rds_on(Tj) * conduction fraction, Rds_on rising with temperature (solved in closed
    form). Hard-switching loss in the PWM high-side FET: 1/2 V I (t_on + t_off) f_pwm with the edge times
    from the gate charge (Qgd + Qgs - Qg(th)) / I_gate when rc/ecad/parts.yaml gives them, else
    sim.mosfet_switch_time_s. Cases: (a) a low-side FET conducting 100 % (no switching loss), (b) the PWM
    FET at 99 % duty with the switching loss, which heats that FET through its self thermal resistance
    when parts.yaml gives one (rth_ja_self_c_per_w), else through rth_ja. The reported Tj is the worse.
    """
    from sim.rc_plant import ROOT, mosfet_params
    import yaml
    sp = _spec.rc()
    mp = mosfet_params()
    i = sp["electronics"]["current_limit_a"] if current is None else current
    f_pwm = sp["electronics"]["pwm_frequency_hz"]
    bat = sp["powertrain"]["battery"]
    v_max = bat["cells"] * sp["sim"]["battery_ocv_v_per_cell"]["v"][-1]
    t_sw = sp["sim"]["mosfet_switch_time_s"]
    rth_self = mp["rth_ja_c_per_w"]
    sw_src = "spec sim.mosfet_switch_time_s"
    path = ROOT / "rc" / "ecad" / "parts.yaml"
    if path.exists():
        parts = yaml.safe_load(path.read_text()) or {}
        m, drv = parts.get("mosfet", {}), parts.get("drv8701", {}).get("idrive", {})
        if all(k in m for k in ("qgd_nc", "qgs_nc", "qg_th_nc")) and "source_a" in drv and "sink_a" in drv:
            qsw = (m["qgd_nc"] + m["qgs_nc"] - m["qg_th_nc"]) * 1e-9
            t_sw = qsw / drv["source_a"] + qsw / drv["sink_a"]
            sw_src = "gate charge / DRV8701 IDRIVE (rc/ecad/parts.yaml)"
        rth_self = m.get("rth_ja_self_c_per_w", rth_self)
    p_sw = 0.5 * v_max * i * t_sw * f_pwm
    rds25, tc, rth, ta = mp["rds_on_ohm"], mp["tempco_per_c"], mp["rth_ja_c_per_w"], mp["ambient_c"]

    def tj(frac, p_extra):
        a = rth * i * i * rds25 * frac
        return (ta + a * (1 - 25.0 * tc) + rth_self * p_extra) / (1 - a * tc)

    t_low = tj(1.0, 0.0)
    t_pwm = tj(0.99, p_sw)
    worst = max(t_low, t_pwm)
    return {"tj_c": worst, "tj_low_side_100pct_c": t_low, "tj_pwm_fet_99pct_c": t_pwm, "current_a": i,
            "p_conduction_w": i * i * rds25 * (1 + tc * (worst - 25.0)), "p_switching_w": p_sw,
            "t_switch_s": t_sw, "switching_source": sw_src, "ambient_c": ta, "rds_on_25c_ohm": rds25,
            "rth_ja_c_per_w": rth, "rth_self_c_per_w": rth_self, "source": mp["source"]}


if __name__ == "__main__":
    import json
    for f in (car_accel, car_top_speed, car_brake, rc_top_speed, rc_top_speed_analytic, rc_runtime, rc_servo_margin, rc_mosfet_tj):
        print(f.__name__, json.dumps(f(), default=float))
