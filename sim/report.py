"""`python -m sim.report` (make sim): run every simulation, write out/sim/summary.json and the plots,
print a PASS/FAIL table against the spec `targets`, exit non-zero on any FAIL.  All results MODELLED."""
from __future__ import annotations

import json
import math
import sys
from pathlib import Path

import numpy as np

from apex import spec as _spec
from sim import handling, kinematics as K, performance as perf, structures

ROOT = Path(__file__).resolve().parent.parent
OUT = ROOT / "out" / "sim"
# categorical series colours in fixed order (blue, orange, aqua), text and grid inks
C1, C2, C3 = "#257de0", "#f47230", "#00b894"
INK, INK2, GRID = "#191919", "#666666", "#e6e6e6"


def _jsonable(o):
    if isinstance(o, dict):
        return {str(k): _jsonable(v) for k, v in o.items() if k not in ("trace", "track", "twist_profile")}
    if isinstance(o, (list, tuple)):
        return [_jsonable(v) for v in o]
    if isinstance(o, np.ndarray):
        return o.tolist()
    if isinstance(o, (np.floating, np.integer)):
        return o.item()
    if isinstance(o, float) and not math.isfinite(o):
        return None
    return o


class Table:
    def __init__(self):
        self.rows = []

    def add(self, vehicle, name, value, unit, lo=None, hi=None, note=""):
        if lo is None and hi is None:
            status, target = "info", ""
        else:
            ok = (lo is None or value >= lo) and (hi is None or value <= hi)
            status = "PASS" if ok else "FAIL"
            target = (f">= {lo:g}" if hi is None else f"<= {hi:g}" if lo is None else f"{lo:g} .. {hi:g}")
        self.rows.append({"vehicle": vehicle, "check": name, "value": float(value), "unit": unit,
                          "target": target, "status": status, "note": note})

    def text(self):
        out = [f"{'':3}{'vehicle':5} {'check':46} {'value':>10} {'unit':10} {'target':16} status",
               "-" * 100]
        for r in self.rows:
            out.append(f"{'':3}{r['vehicle']:5} {r['check']:46} {r['value']:10.3f} {r['unit']:10} {r['target']:16} "
                       f"{r['status']}{'  (' + r['note'] + ')' if r['note'] else ''}")
        return "\n".join(out)

    @property
    def failed(self):
        return [r for r in self.rows if r["status"] == "FAIL"]


def _axes(plt, n, title, w=4.2, h=3.3):
    fig, axs = plt.subplots(1, n, figsize=(w * n, h), constrained_layout=True)
    axs = np.atleast_1d(axs)
    for ax in axs:
        ax.grid(True, color=GRID, linewidth=0.8)
        ax.set_axisbelow(True)
        for s in ("top", "right"):
            ax.spines[s].set_visible(False)
        for s in ("left", "bottom"):
            ax.spines[s].set_color(GRID)
        ax.tick_params(colors=INK2, labelsize=8)
    fig.suptitle(title + "  (modelled)", fontsize=10, color=INK, x=0.01, ha="left")
    return fig, axs


def _lab(ax, xl, yl, legend=False):
    ax.set_xlabel(xl, fontsize=8.5, color=INK2)
    ax.set_ylabel(yl, fontsize=8.5, color=INK2)
    if legend:
        ax.legend(fontsize=8, frameon=False, labelcolor=INK)


def _band(ax, lo, hi, label="target"):
    ax.axhspan(lo, hi, color="#efefef", zorder=0)
    ax.text(0.99, (lo + hi) / 2, label, transform=ax.get_yaxis_transform(), ha="right", va="center",
            fontsize=7.5, color=INK2)


def plots(res: dict):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    OUT.mkdir(parents=True, exist_ok=True)
    for name in ("car", "rc"):
        mm = 1e3
        t = K.kin_targets(name)
        cv = {ax: K.curves(name, ax) for ax in ("front", "rear")}
        fig, axs = _axes(plt, 3, f"Apex {'GT' if name == 'car' else 'RC'} suspension kinematics vs wheel travel")
        for axle, col in (("front", C1), ("rear", C2)):
            c = cv[axle]
            s = _spec.load(name)["suspension"][axle]
            axs[0].plot(c["bump"] * mm, c["camber_deg"], color=col, lw=2, label=axle)
            axs[1].plot(c["bump"] * mm, c["toe_deg"] - s.get("static_toe_deg", 0.0), color=col, lw=2, label=axle)
            axs[2].plot(c["bump"] * mm, c["roll_centre_height"] * mm, color=col, lw=2, label=axle)
        _band(axs[1], -t["bump_steer_deg_max"], t["bump_steer_deg_max"], "target band")
        axs[1].set_ylim(-1.6 * t["bump_steer_deg_max"], 1.6 * t["bump_steer_deg_max"])
        _lab(axs[0], "bump travel (mm)", "camber (deg)", True)
        _lab(axs[1], "bump travel (mm)", "toe change from static (deg, + toe-in)", True)
        _lab(axs[2], "bump travel (mm)", "roll-centre height (mm)", True)
        fig.savefig(OUT / f"kinematics_{name}.png", dpi=130)
        plt.close(fig)
    # skidpad / understeer
    fig, axs = _axes(plt, 2, "Constant-radius test: steer angle vs lateral acceleration")
    for ax, name in zip(axs, ("car", "rc")):
        tr = res[name]["constant_radius"]["trace"]
        ax.plot(tr[:, 2], np.degrees(tr[:, 3]), color=C1, lw=2)
        r = res[name]["constant_radius"]
        ax.set_title(f"{'Apex GT' if name == 'car' else 'Apex RC'}: R = {r['radius_m']:g} m, max {r['max_lat_g']:.2f} g, "
                     f"K = {r['understeer_deg_per_g']:.2f} deg/g", fontsize=8.5, color=INK, loc="left")
        _lab(ax, "lateral acceleration (g)", "road-wheel steer angle (deg)")
    fig.savefig(OUT / "skidpad.png", dpi=130)
    plt.close(fig)
    # step steer
    fig, axs = _axes(plt, 2, "Step steer: yaw-rate response")
    for ax, name in zip(axs, ("car", "rc")):
        r = res[name]["step_steer"]
        tr = r["trace"]
        ax.plot(tr[:, 0], np.degrees(tr[:, 1]), color=C1, lw=2)
        ax.axhline(math.degrees(r["yaw_rate_ss"]), color=INK2, lw=0.8, ls="--")
        ax.set_title(f"{'Apex GT' if name == 'car' else 'Apex RC'}: {r['speed_kmh']:.0f} km/h, {r['ay_ss_g']:.2f} g, "
                     f"overshoot {r['overshoot_pct']:.1f} %, t90 {r['t90_s'] * 1e3:.0f} ms", fontsize=8.5, color=INK, loc="left")
        _lab(ax, "time after steer input (s)", "yaw rate (deg/s)")
    fig.savefig(OUT / "step_steer.png", dpi=130)
    plt.close(fig)
    # lane change
    r = res["car"]["double_lane_change"]
    fig, axs = _axes(plt, 2, f"ISO 3888-1 double lane change, Apex GT at {r['speed_kmh']:.0f} km/h", w=5.2)
    tr = r["trace"]
    for x0, x1, right, left in r["track"]["lanes"]:
        axs[0].plot([x0, x1], [right, right], color=INK2, lw=1)
        axs[0].plot([x0, x1], [left, left], color=INK2, lw=1)
    axs[0].plot(tr[:, 1], tr[:, 2], color=C1, lw=2)
    axs[0].set_title(f"CG path and lane boundaries; min body margin {r['min_margin_m'] * 100:.0f} cm", fontsize=8.5, color=INK, loc="left")
    _lab(axs[0], "x (m)", "y (m)")
    axs[1].plot(tr[:, 1], tr[:, 5], color=C1, lw=2)
    axs[1].set_title(f"lateral acceleration, peak {r['max_lat_g']:.2f} g", fontsize=8.5, color=INK, loc="left")
    _lab(axs[1], "x (m)", "lateral acceleration (g)")
    fig.savefig(OUT / "lane_change.png", dpi=130)
    plt.close(fig)
    # straight-line car
    fig, axs = _axes(plt, 2, "Apex GT straight line")
    tr = res["car"]["accel"]["trace"]
    axs[0].plot(tr[:, 0], tr[:, 1] * 3.6, color=C1, lw=2)
    axs[0].set_title(f"0-100 km/h in {res['car']['accel']['t_s']:.2f} s", fontsize=8.5, color=INK, loc="left")
    _lab(axs[0], "time (s)", "speed (km/h)")
    tr = res["car"]["brake"]["trace"]
    axs[1].plot(tr[:, 0], tr[:, 1] * 3.6, color=C1, lw=2)
    axs[1].set_title(f"100-0 km/h in {res['car']['brake']['distance_m']:.1f} m", fontsize=8.5, color=INK, loc="left")
    _lab(axs[1], "time from brake application (s)", "speed (km/h)")
    fig.savefig(OUT / "car_straight_line.png", dpi=130)
    plt.close(fig)
    # RC runtime cycle: speed, pack current (small multiples, one axis each)
    tr = res["rc"]["runtime"]["trace"]
    sel = tr[:, 0] <= 20.0
    fig, axs = _axes(plt, 2, f"Apex RC mixed-driving cycle: runtime {res['rc']['runtime']['runtime_min']:.0f} min on "
                             f"{res['rc']['runtime']['capacity_mah']:g} mAh")
    axs[0].plot(tr[sel, 0], tr[sel, 1] * 3.6, color=C1, lw=2)
    _lab(axs[0], "time (s)", "speed (km/h)")
    axs[1].plot(tr[sel, 0], tr[sel, 2], color=C1, lw=1.5)
    axs[1].axhline(res["rc"]["runtime"]["i_mean_a"], color=INK2, lw=0.8, ls="--")
    axs[1].set_title(f"pack current, mean {res['rc']['runtime']['i_mean_a']:.1f} A (dashed)", fontsize=8.5, color=INK, loc="left")
    _lab(axs[1], "time (s)", "pack current (A)")
    fig.savefig(OUT / "rc_runtime.png", dpi=130)
    plt.close(fig)
    # frame twist profile
    if "torsion" in res["car"]:
        prof = res["car"]["torsion"]["twist_profile"]
        fig, axs = _axes(plt, 1, "Apex GT spaceframe: roll angle of left/right node pairs under the torsion load", w=6.5)
        axs[0].scatter([p[0] for p in prof], [p[2] for p in prof], s=22, color=C1, edgecolors="white", linewidths=0.8)
        axs[0].set_title(f"{res['car']['torsion']['k_knm_per_deg']:.1f} kN m/deg hub to hub (target {res['car']['torsion']['target']:g})",
                         fontsize=8.5, color=INK, loc="left")
        _lab(axs[0], "x station (m, front axle = 0, rear axle = -2.45)", "section roll angle (deg) at 1.52 kN m")
        fig.savefig(OUT / "frame_twist.png", dpi=130)
        plt.close(fig)


def run() -> tuple[dict, Table]:
    car_t, rc_t = _spec.car()["targets"], _spec.rc()["targets"]
    res = {"car": {}, "rc": {}}
    tab = Table()
    for name in ("car", "rc"):
        K.sweep_envelope(name)
        m = K.metrics(name)
        res[name]["kinematics"] = m
        t = K.kin_targets(name)
        sc = 1e3
        for axle in ("front", "rear"):
            lo, hi = t[f"roll_centre_{axle}_m"]
            tab.add(name, f"roll centre height {axle}", m[axle]["roll_centre_height"] * sc, "mm", lo * sc, hi * sc)
            tab.add(name, f"bump steer {axle} (full travel)", m[axle]["bump_steer_deg"], "deg", None, t["bump_steer_deg_max"])
            lo, hi = t["camber_gain_deg_per_25mm"]
            tab.add(name, f"camber gain {axle} per {m[axle]['camber_gain_ref_travel'] * sc:g} mm", m[axle]["camber_gain_deg"], "deg", lo, hi)
        tab.add(name, "turning circle (kerb to kerb)", m["steering"]["turning_circle"], "m", None, t["turning_circle_m_max"])
        tab.add(name, "Ackermann at full lock", m["steering"]["ackermann_pct"], "%",
                note=f"steering.ackermann_percent {_spec.load(name)['steering']['ackermann_percent']}")
        tab.add(name, "caster / KPI front", m["front"]["caster_deg"], "deg", note=f"KPI {m['front']['kpi_deg']:.1f} deg, scrub "
                f"{m['front']['scrub_radius'] * sc:.1f} mm, trail {m['front']['mech_trail'] * sc:.1f} mm")
    # --- car ---
    c = res["car"]
    c["accel"] = perf.car_accel(trace=True)
    c["top_speed"] = perf.car_top_speed()
    c["brake"] = perf.car_brake(trace=True)
    c["constant_radius"] = handling.constant_radius("car")
    c["step_steer"] = handling.step_steer("car")
    c["double_lane_change"] = handling.double_lane_change("car")
    c["double_lane_change"]["max_pass_speed_kmh"] = handling.max_lane_change_speed("car", 60.0, 140.0)
    tab.add("car", "0-100 km/h", c["accel"]["t_s"], "s", None, car_t["accel_0_100_s_max"])
    tab.add("car", "top speed (power balance)", c["top_speed"]["v_kmh"], "km/h", car_t["top_speed_kmh_min"], None,
            note=f"gear {c['top_speed']['gear']}")
    tab.add("car", "100-0 km/h braking distance", c["brake"]["distance_m"], "m", None, car_t["brake_100_0_m_max"],
            note=f"incl. {_spec.car()['sim']['brake_rise_time']} s pressure build-up")
    tab.add("car", "skidpad max lateral acceleration", c["constant_radius"]["max_lat_g"], "g", car_t["skidpad_g_min"], None)
    lo, hi = car_t["understeer_gradient_deg_per_g"]
    tab.add("car", "understeer gradient (0.1-0.4 g)", c["constant_radius"]["understeer_deg_per_g"], "deg/g", lo, hi)
    tab.add("car", "step steer yaw overshoot", c["step_steer"]["overshoot_pct"], "%", note=f"t90 {c['step_steer']['t90_s']:.2f} s")
    tab.add("car", "ISO 3888-1 lane change min margin", c["double_lane_change"]["min_margin_m"], "m",
            note=f"at {c['double_lane_change']['speed_kmh']:.0f} km/h; driver model passes up to "
                 f"{c['double_lane_change']['max_pass_speed_kmh']:.0f} km/h")
    if structures.car_frame_available():
        c["torsion"] = structures.torsion_stiffness()
        c["load_cases"] = structures.load_cases()
        tab.add("car", "spaceframe torsional stiffness", c["torsion"]["k_knm_per_deg"], "kN m/deg", car_t["torsion_knm_per_deg_min"], None)
        if c["torsion"]["k_knm_per_deg"] < car_t["torsion_knm_per_deg_min"]:
            c["torsion_braces"] = structures.torsion_bay_study()
        tab.add("car", "frame min yield SF (spec load cases)", c["load_cases"]["min_yield_sf"], "-")
        tab.add("car", "frame min Euler buckling SF", c["load_cases"]["min_buckling_sf"], "-")
    else:
        c["torsion"] = None
        tab.rows.append({"vehicle": "car", "check": "spaceframe torsional stiffness", "value": float("nan"), "unit": "kN m/deg",
                         "target": f">= {car_t['torsion_knm_per_deg_min']:g}", "status": "FAIL", "note": "car/frame.py missing"})
    # --- RC ---
    r = res["rc"]
    r["top_speed"] = perf.rc_top_speed()
    r["top_speed_full_charge"] = perf.rc_top_speed(soc=1.0)
    r["top_speed_analytic"] = perf.rc_top_speed_analytic()
    r["runtime"] = perf.rc_runtime(trace=True)
    r["servo"] = perf.rc_servo_margin()
    r["mosfet"] = perf.rc_mosfet_tj()
    r["arm"] = structures.rc_arm_check()
    r["constant_radius"] = handling.constant_radius("rc")
    r["step_steer"] = handling.step_steer("rc")
    tab.add("rc", "top speed on 2S (50 % charge)", r["top_speed"]["v_kmh"], "km/h", rc_t["top_speed_kmh_min"], None,
            note=f"{r['top_speed_full_charge']['v_kmh']:.1f} km/h fully charged")
    tab.add("rc", "0-20 km/h, full throttle", r["top_speed"]["t_0_20kmh_s"], "s")
    tab.add("rc", "runtime, mixed cycle, 2200 mAh", r["runtime"]["runtime_min"], "min", rc_t["runtime_min_min"], None,
            note=f"mean {r['runtime']['i_mean_a']:.1f} A")
    tab.add("rc", "MOSFET junction at 30 A continuous", r["mosfet"]["tj_c"], "C", None, rc_t["mosfet_tj_max_c"],
            note=f"PWM FET incl. switching; {r['mosfet']['tj_low_side_100pct_c']:.1f} C conduction only")
    tab.add("rc", "servo torque margin at full lock", r["servo"]["margin"], "x", rc_t["servo_torque_margin_min"], None)
    tab.add("rc", "printed lower arm SF, 5 g drop", r["arm"]["sf_min"], "-", rc_t["arm_sf_min"], None)
    tab.add("rc", "max lateral acceleration (carpet)", r["constant_radius"]["max_lat_g"], "g")
    tab.add("rc", "step steer yaw overshoot (no yaw control)", r["step_steer"]["overshoot_pct"], "%")
    return res, tab


def main() -> int:
    res, tab = run()
    plots(res)
    OUT.mkdir(parents=True, exist_ok=True)
    summary = {"modelled": True, "note": "All numbers are modelled (no hardware exists); see docs/SIM.md.",
               "checks": tab.rows, "results": _jsonable(res)}
    with open(OUT / "summary.json", "w") as f:
        json.dump(_jsonable(summary), f, indent=1)
    print("Apex simulation report - ALL RESULTS MODELLED (nothing measured)\n")
    print(tab.text())
    if res["car"].get("torsion_braces"):
        print("\nTorsion below target. Stiffest single braces (each added with its mirror image; packaging not checked):")
        for a, b, L, k, gain in res["car"]["torsion_braces"][:8]:
            print(f"   {a:5s}- {b:5s} L = {L:.2f} m  ->  {k:5.2f} kN m/deg  (+{gain:.0f} %)")
    n = len(tab.failed)
    print(f"\n{sum(r['status'] == 'PASS' for r in tab.rows)} PASS, {n} FAIL, "
          f"{sum(r['status'] == 'info' for r in tab.rows)} info.  Plots and summary.json in out/sim/")
    return 1 if n else 0


if __name__ == "__main__":
    sys.exit(main())
