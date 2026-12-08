#!/usr/bin/env python3
"""Design calculations for the Apex RC main board (rc/ecad, milestone M4). All results MODELLED.

    python design_calcs.py            # prints every derived number with its inputs
    python -m pytest -q               # check_design.py fails if parts.yaml / io_map.yaml disagree

Inputs come only from spec/rc.yaml (requirements) and rc/ecad/parts.yaml (datasheet numbers, each
block cites its document). Nothing here is measured. Formulas and their sources:

  * chop limit    DRV8701 SLVSCX5B Eq. 9: ICHOP = (VREF - VOFF) / (AV x RSENSE), worst-case stack
                  over AV, VOFF, the 3V3 rail (LMR33630 VFB tolerance + 1 % FB divider), the 1 % VREF
                  divider and the 1 % shunt
  * gate drive    t = Qsw / Igate (Qsw = Qgs - Qg(th) + Qgd), P_sw = 1/2 V I (t_on + t_off) f per FET;
                  charge-pump load = n_hs x Qg x f against IVCP
  * conduction    I^2 R with R at 100 C (datasheet RDS(on) x normalized tempco)
  * bulk caps     input RMS ripple of a PWM bridge I sqrt(D (1 - D)) (worst D = 0.5); bus ripple
                  I D (1 - D) / (C f) + I x ESR (linear sum, conservative)
  * buck          VOUT = VFB (1 + RFBT / RFBB); inductor ripple (VIN - VOUT) D / (L f), D = VOUT / VIN
                  (SNVSAN3F sec. 9.2.2); dropout VIN - I (RDS_HS + DCR)
  * copper        IPC-2221 external-layer chart fit I = 0.048 dT^0.44 A^0.725 (A in mil^2): more
                  conservative than IPC-2152 for 2 oz copper on a board with planes
  * ADC           divider and amplifier full scale against parts.yaml mcu.adc_full_scale_v
"""
import math
import os

import sys

import yaml

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "layout"))
from board import NARROW_POWER  # noqa: E402  (supply track width the router uses)

HERE = os.path.dirname(os.path.abspath(__file__))
SPEC_PATH = os.path.join(HERE, "..", "..", "spec", "rc.yaml")
PARTS_PATH = os.path.join(HERE, "parts.yaml")
IO_PATH = os.path.join(HERE, "io_map.yaml")

# IPC-2221 sec. 6.2 chart fit, external layers (constants of the published fit, not design choices)
IPC_K_EXT, IPC_B, IPC_C = 0.048, 0.44, 0.725
MIL = 0.0254                 # mm per mil
OZ_UM = 34.79                # 1 oz/ft^2 copper thickness, um (IPC-4562)
COPPER_OZ = 2.0              # board stack-up (boards/apex_rc/apex_rc.zen, spec: 2 oz)
TRACE_DT_C = 20.0            # design temperature rise allowed on a supply track


def load():
    with open(SPEC_PATH, encoding="utf-8") as f:
        spec = yaml.safe_load(f)
    with open(PARTS_PATH, encoding="utf-8") as f:
        parts = yaml.safe_load(f)
    with open(IO_PATH, encoding="utf-8") as f:
        io = yaml.safe_load(f)
    return spec, parts, io


def battery_v(spec):
    b = spec["powertrain"]["battery"]
    full_cell = 4.2          # LiPo charge termination voltage per cell (chemistry constant)
    return {"max": b["cells"] * full_cell, "min": b["cells"] * b["cutoff_v_per_cell"]}


def rail_3v3(parts):
    """3V3 rail tolerance: LMR33630 VFB band and 1 % feedback resistors."""
    lg, sv = parts["buck_logic"], parts["buck_servo"]
    tol = parts["drv8701"]["vref_divider"]["tolerance"]
    rt, rb = lg["rfbt_ohm"], lg["rfbb_ohm"]
    nom = sv["vfb_typ_v"] * (1 + rt / rb)
    lo = sv["vfb_min_v"] * (1 + rt * (1 - tol) / (rb * (1 + tol)))
    hi = sv["vfb_max_v"] * (1 + rt * (1 + tol) / (rb * (1 - tol)))
    return {"min": lo, "nom": nom, "max": hi}


def chop(parts):
    d, sh = parts["drv8701"], parts["shunt"]
    div = d["vref_divider"]
    tol = div["tolerance"]
    rt, rb = div["r_top_ohm"], div["r_bottom_ohm"]
    v33 = rail_3v3(parts)
    vref = {
        "min": v33["min"] * rb * (1 - tol) / (rt * (1 + tol) + rb * (1 - tol)),
        "nom": v33["nom"] * rb / (rt + rb),
        "max": v33["max"] * rb * (1 + tol) / (rt * (1 - tol) + rb * (1 + tol)),
    }
    r = sh["r_ohm"]
    st = sh["tolerance"]
    i = {
        "min": (vref["min"] - d["voff_max_v"]) / (d["av_max"] * r * (1 + st)),
        "nom": (vref["nom"] - d["voff_typ_v"]) / (d["av_typ"] * r),
        "max": vref["max"] / (d["av_min"] * r * (1 - st)),
    }
    return {"vref": vref, "ichop": i, "v3v3": v33}


def switching(spec, parts):
    m, d = parts["mosfet"], parts["drv8701"]
    n = m["parallel"]
    qsw = (m["qgs_nc"] - m["qg_th_nc"] + m["qgd_nc"]) * 1e-9
    t_on = qsw / (d["idrive"]["source_a"] / n)
    t_off = qsw / (d["idrive"]["sink_a"] / n)
    v = battery_v(spec)["max"]
    i = spec["electronics"]["current_limit_a"]
    f = spec["electronics"]["pwm_frequency_hz"]
    p_sw = 0.5 * v * (i / n) * (t_on + t_off) * f
    r100 = m["rds_on_ohm"]["max_25c"] * m["rds_tempco_100c"]
    p_cond = (i / n) ** 2 * r100
    i_cp = n * m["qg_nc"] * 1e-9 * f          # one high-side switch (n gates) toggles per PWM period
    return {"q_sw_nc": qsw * 1e9, "t_on_s": t_on, "t_off_s": t_off, "p_sw_w": p_sw, "rds_100c_ohm": r100,
            "p_cond_per_fet_w": p_cond, "charge_pump_a": i_cp, "charge_pump_cap_a": d["ivcp_a_vm_below_8v"]}


def bulk(spec, parts):
    b = parts["bulk_caps"]
    i = spec["electronics"]["current_limit_a"]
    f = spec["electronics"]["pwm_frequency_hz"]
    duty = 0.5                                 # worst case of sqrt(D (1 - D)) and D (1 - D)
    irms = i * math.sqrt(duty * (1 - duty))
    poly, cer = b["polymer"], b["ceramic"]
    c = poly["count"] * poly["c_uf"] * 1e-6 + cer["count"] * cer["c_uf"] * 1e-6 * cer["dc_bias_derate"]
    esr = poly["esr_ohm"] / poly["count"]
    vpp = i * duty * (1 - duty) / (c * f) + i * esr
    return {"ripple_rms_a": irms, "ripple_rating_a": poly["count"] * poly["i_ripple_a"], "c_total_f": c, "bus_ripple_pp_v": vpp}


def buck(spec, parts, name, load_a):
    p = parts[name]
    sv = parts["buck_servo"]
    vb = battery_v(spec)
    vout = sv["vfb_typ_v"] * (1 + p["rfbt_ohm"] / p["rfbb_ohm"])
    ind = p["inductor"]
    l = ind["l_uh"] * 1e-6
    vin = vb["max"]
    dty = vout / vin
    ripple = (vin - vout) * dty / (l * sv["fsw_hz"])
    dcr = parts["buck_servo"]["inductor"]["dcr_ohm"]     # same SRP7028A-6R8M on both bucks
    v_dropout = vb["min"] - load_a * (sv["rds_on_hs_max_ohm"] + dcr)
    return {"vout_v": vout, "ripple_pp_a": ripple, "i_peak_a": load_a + ripple / 2, "vout_at_cutoff_v": min(vout, v_dropout),
            "load_a": load_a}


def ipc_width_mm(i_a, dt_c=TRACE_DT_C, oz=COPPER_OZ):
    """IPC-2221 external track width for current i_a at temperature rise dt_c."""
    area_mil2 = (i_a / (IPC_K_EXT * dt_c ** IPC_B)) ** (1 / IPC_C)
    t_mil = oz * OZ_UM / 1000 / MIL
    return area_mil2 / t_mil * MIL


def ipc_dt_c(i_a, width_mm, oz=COPPER_OZ):
    t_mil = oz * OZ_UM / 1000 / MIL
    area = width_mm / MIL * t_mil
    return (i_a / (IPC_K_EXT * area ** IPC_C)) ** (1 / IPC_B)


def adc(parts, io):
    fs = parts["mcu"]["adc_full_scale_v"]
    out = {}
    for name, s in io["signals"].items():
        sc = s.get("scale")
        if not sc:
            continue
        if sc["kind"] == "divider":
            out[name] = fs * (sc["r_top_ohm"] + sc["r_bottom_ohm"]) / sc["r_bottom_ohm"]
        elif sc["kind"] == "linear":
            out[name] = (fs - sc["offset_v"]) / sc["v_per_unit"]
    return out


def all_calcs():
    spec, parts, io = load()
    e = spec["electronics"]
    sv = parts["buck_servo"]
    servo_a = sv["servo_stall_a"] + parts["fan"]["current_max_a"]     # the required fan runs from V6 too
    return {
        "battery_v": battery_v(spec),
        "chop": chop(parts),
        "switching": switching(spec, parts),
        "bulk": bulk(spec, parts),
        "buck_servo": buck(spec, parts, "buck_servo", servo_a),
        "buck_logic": buck(spec, parts, "buck_logic", parts["buck_logic"]["load_a"]),
        "servo_margin": {"stall_a": servo_a, "servo_only_a": sv["servo_stall_a"], "fan_a": parts["fan"]["current_max_a"], "valley_limit_min_a": sv["ilimit_ls_min_a"], "peak_limit_min_a": sv["isc_hs_min_a"]},
        "shunt_w": e["current_limit_a"] ** 2 * parts["shunt"]["r_ohm"],
        "track_mm": {"V6 servo 3 A": ipc_width_mm(sv["iout_max_a"]), "3V3 0.6 A": ipc_width_mm(parts["buck_logic"]["load_a"])},
        "v6_track_dt_c": ipc_dt_c(servo_a, NARROW_POWER),
        "adc_full_scale": adc(parts, io),
        "inputs": {"current_limit_a": e["current_limit_a"], "peak_current_a": e["peak_current_a"]},
    }


def servo_a_of(c):
    return c["servo_margin"]["stall_a"]


def main():
    c = all_calcs()
    ch = c["chop"]
    print("All numbers MODELLED from datasheets (parts.yaml) and spec/rc.yaml; nothing measured.")
    print("battery: %.2f - %.2f V" % (c["battery_v"]["min"], c["battery_v"]["max"]))
    print("3V3 rail: %.3f / %.3f / %.3f V" % (ch["v3v3"]["min"], ch["v3v3"]["nom"], ch["v3v3"]["max"]))
    print("VREF: %.3f / %.3f / %.3f V" % (ch["vref"]["min"], ch["vref"]["nom"], ch["vref"]["max"]))
    print("ICHOP min/nom/max: %.1f / %.1f / %.1f A (peak requirement %.0f A)" % (
        ch["ichop"]["min"], ch["ichop"]["nom"], ch["ichop"]["max"], c["inputs"]["peak_current_a"]))
    s = c["switching"]
    print("switching: Qsw %.1f nC, t_on %.0f ns, t_off %.0f ns, P_sw %.3f W/FET, P_cond %.3f W/FET (Rds100 %.2f mohm)" % (
        s["q_sw_nc"], s["t_on_s"] * 1e9, s["t_off_s"] * 1e9, s["p_sw_w"], s["p_cond_per_fet_w"], s["rds_100c_ohm"] * 1e3))
    print("charge pump: %.2f mA of %.1f mA" % (s["charge_pump_a"] * 1e3, s["charge_pump_cap_a"] * 1e3))
    b = c["bulk"]
    print("bulk: ripple %.1f A rms (rating %.1f A), C %.0f uF, bus ripple %.2f V pp" % (
        b["ripple_rms_a"], b["ripple_rating_a"], b["c_total_f"] * 1e6, b["bus_ripple_pp_v"]))
    for k in ("buck_servo", "buck_logic"):
        q = c[k]
        print("%s: Vout %.3f V, ripple %.2f A pp, peak %.2f A at %.2f A load, Vout at cutoff %.2f V" % (
            k, q["vout_v"], q["ripple_pp_a"], q["i_peak_a"], q["load_a"], q["vout_at_cutoff_v"]))
    m = c["servo_margin"]
    print("servo stall + fan %.2f A (%.2f + %.2f) vs valley limit min %.2f A, peak limit min %.2f A" % (
        m["stall_a"], m["servo_only_a"], m["fan_a"], m["valley_limit_min_a"], m["peak_limit_min_a"]))
    print("shunt: %.2f W at the continuous limit" % c["shunt_w"])
    for k, v in c["track_mm"].items():
        print("IPC-2221 width %s at dT %.0f C: %.2f mm" % (k, TRACE_DT_C, v))
    print("V6 on a %.1f mm track at servo stall %.1f A: dT %.1f C" % (NARROW_POWER, servo_a_of(c), c["v6_track_dt_c"]))
    for k, v in c["adc_full_scale"].items():
        print("ADC full scale %s: %.2f" % (k, v))


if __name__ == "__main__":
    main()
