"""Design checks for the Apex RC main board (pytest; rc/ecad, milestone M4). All results MODELLED.

    cd rc/ecad && python -m pytest -q check_design.py

What is checked (tolerances stated next to each test):
  * parts.yaml derived numbers agree with design_calcs.py (so the sim reads numbers that are recomputed)
  * datasheet limits: chop window vs spec peak current and FET/sense limits, gate drive, charge pump,
    bulk-cap ripple, buck margins, TVS clamp, shunt power, ADC ranges
  * io_map.yaml rules (Espressif ESP32-S3-WROOM-1 datasheet v1.8): unique GPIOs, ADC1 only for
    analog, no strapping/PSRAM pins, every net exists on the board
  * thermal: worst-case Tj of rc/ecad/thermal.py (as recorded in parts.yaml) within the lead's target
"""
import os
import re

import pytest

import design_calcs as dc

SPEC, PARTS, IO = dc.load()
CALC = dc.all_calcs()
BOARD = os.path.join(dc.HERE, "boards", "apex_rc", "layout", "apex_rc", "apex_rc.kicad_pcb")

REL = 0.005          # parts.yaml stores rounded values: 0.5 % relative agreement
TJ_TARGET_C = 100.0  # lead's requirement (aim 90 C) at spec sim.ambient_c, including switching loss
CHOP_HEADROOM = 1.05  # chop minimum "just above" the peak: within 5 % of it
STRAPPING = {3, 45, 46}          # left unconnected (GPIO0 is BOOT only)
PSRAM_OCTAL = {35, 36, 37}
ADC1 = set(range(1, 11))         # GPIO1-10


def close(a, b, rel=REL):
    return abs(a - b) <= rel * max(abs(a), abs(b))


# ---------------------------------------------------------------- parts.yaml agrees with the calcs
def test_chop_numbers_match():
    d, c = PARTS["drv8701"], CALC["chop"]
    assert close(d["chop_limit_a_min"], c["ichop"]["min"])
    assert close(d["chop_limit_a_nominal"], c["ichop"]["nom"])
    assert close(d["chop_limit_a_max"], c["ichop"]["max"])
    for k in ("min", "nom", "max"):
        assert close(d["vref_v"][k], c["vref"][k])


def test_switching_numbers_match():
    s, m = CALC["switching"], PARTS["mosfet"]
    assert close(m["switching"]["q_sw_nc"], s["q_sw_nc"])
    assert close(m["switching"]["t_on_s"], s["t_on_s"])
    assert close(m["switching"]["t_off_s"], s["t_off_s"])
    assert close(m["switching"]["p_sw_w_at_30a_8v4"], s["p_sw_w"])
    assert close(m["rds_on_ohm"]["max_100c"], s["rds_100c_ohm"])


def test_bulk_numbers_match():
    b, c = PARTS["bulk_caps"], CALC["bulk"]
    assert close(b["ripple_rms_a_at_30a"], c["ripple_rms_a"])
    assert close(b["bus_ripple_pp_v"], c["bus_ripple_pp_v"], rel=0.02)   # stored to 2 decimals


def test_io_scales_match():
    fs = CALC["adc_full_scale"]
    for name, s in IO["signals"].items():
        if s.get("scale", {}).get("full_scale_unit") is not None:
            assert close(s["scale"]["full_scale_unit"], fs[name]), name
    sc = IO["signals"]["MOT_ISENSE"]["scale"]
    assert sc["shunt_ohm"] == PARTS["shunt"]["r_ohm"] and sc["amp_gain"] == PARTS["drv8701"]["av_typ"]
    assert close(sc["v_per_unit"], PARTS["shunt"]["r_ohm"] * PARTS["drv8701"]["av_typ"])
    assert sc["offset_v_max"] == PARTS["drv8701"]["voff_max_v"]


# ---------------------------------------------------------------- datasheet limits
def test_chop_window():
    i, peak = CALC["chop"]["ichop"], SPEC["electronics"]["peak_current_a"]
    assert peak <= i["min"] < CHOP_HEADROOM * peak
    m = PARTS["mosfet"]
    assert i["max"] / m["parallel"] < m["id_pulsed_a"]
    # SP pin and VSP over-current comparator: the sense voltage at the max chop stays below both
    v_sp = i["max"] * PARTS["shunt"]["r_ohm"] * (1 + PARTS["shunt"]["tolerance"])
    assert v_sp < PARTS["drv8701"]["vsp_ocp_min_v"] < PARTS["drv8701"]["sp_abs_max_v"]
    # VREF must stay below the amplifier's output range (AVDD min)
    assert CALC["chop"]["vref"]["max"] < PARTS["drv8701"]["avdd_min_v"]


def test_isense_covers_chop():
    assert CALC["adc_full_scale"]["MOT_ISENSE"] >= CALC["chop"]["ichop"]["max"]


def test_gate_drive():
    m, d = PARTS["mosfet"], PARTS["drv8701"]
    assert d["vghs_min_v_at_vm8"] >= 4.5        # RDS(on) is specified at VGS = 4.5 V (rds_on_ohm keys)
    assert d["vgs_clamp_max_v"] < m["vgs_max_v"]
    s = CALC["switching"]
    assert s["charge_pump_a"] < s["charge_pump_cap_a"]
    assert d["vm_op_min_v"] <= CALC["battery_v"]["min"] and CALC["battery_v"]["max"] < d["vm_op_max_v"]


def test_bulk_caps():
    b = CALC["bulk"]
    assert b["ripple_rms_a"] <= b["ripple_rating_a"]
    assert PARTS["bulk_caps"]["polymer"]["v_rated"] >= 1.5 * CALC["battery_v"]["max"]     # 1.5x voltage derating


def test_bucks():
    sv = PARTS["buck_servo"]
    for name in ("buck_servo", "buck_logic"):
        q = CALC[name]
        assert close(q["vout_v"], PARTS[name]["vout_v"], rel=0.01), name
        assert q["i_peak_a"] < sv["isc_hs_min_a"], name
        assert q["i_peak_a"] < sv["inductor"]["isat_a"], name
        assert q["vout_at_cutoff_v"] >= 0.97 * q["vout_v"], name          # regulation down to pack cutoff
    m = CALC["servo_margin"]
    assert m["stall_a"] < m["valley_limit_min_a"]
    assert CALC["v6_track_dt_c"] <= dc.TRACE_DT_C


def test_tvs_and_voltage_ratings():
    t, vb = PARTS["tvs"], CALC["battery_v"]
    assert t["vrwm_v"] >= vb["max"]
    assert t["vc_v"] < PARTS["mosfet"]["vds_max_v"]
    assert t["vc_v"] < PARTS["buck_servo"]["vin_abs_max_v"]
    assert t["vc_v"] < PARTS["drv8701"]["vm_abs_max_v"]


def test_shunt_power():
    assert CALC["shunt_w"] <= PARTS["shunt"]["power_rating_w"] / 2       # 50 % derating at elevated board temperature


def test_adc_pins_in_range():
    fs = PARTS["mcu"]["adc_full_scale_v"]
    vmax = CALC["battery_v"]["max"]
    assert CALC["adc_full_scale"]["VBAT_SENSE"] > vmax
    assert CALC["adc_full_scale"]["V6_SENSE"] > PARTS["buck_servo"]["vout_v"]
    for name in ("VBAT_SENSE", "V6_SENSE"):
        sc = IO["signals"][name]["scale"]
        assert vmax * sc["r_bottom_ohm"] / (sc["r_top_ohm"] + sc["r_bottom_ohm"]) < PARTS["mcu"]["gpio_abs_max_v"]
    assert fs < PARTS["mcu"]["gpio_abs_max_v"]


# ---------------------------------------------------------------- io_map rules
def board_nets():
    if not os.path.exists(BOARD):
        pytest.skip("board not generated (pcb build + layout/run.sh place)")
    return set(re.findall(r'\(net "([^"]+)"\)', open(BOARD, encoding="utf-8").read()))


def test_io_map_rules():
    sig = IO["signals"]
    gpios = [s["gpio"] for s in sig.values()]
    assert len(gpios) == len(set(gpios)), "duplicate GPIO"
    pads = [s["pad"] for s in sig.values()]
    assert len(pads) == len(set(pads)), "duplicate module pad"
    for name, s in sig.items():
        assert re.fullmatch(r"[A-Z][A-Z0-9_]*", name)
        assert s["gpio"] not in STRAPPING | PSRAM_OCTAL, name
        if s["dir"] == "analog":
            assert s["gpio"] in ADC1, name
    assert not set(IO.get("unused", {})) & set(gpios)


def test_io_map_nets_exist():
    nets = board_nets()
    missing = [s["net"] for s in IO["signals"].values() if s["net"] not in nets]
    assert not missing, missing


# ---------------------------------------------------------------- thermal (rc/ecad/thermal.py, recorded in parts.yaml)
def test_thermal_target():
    th = PARTS["thermal"]
    assert th["tj_hottest_c"] <= TJ_TARGET_C
    assert th["tj_hottest_c"] < PARTS["mosfet"]["tj_max_c"]
    assert th["current_a"] == SPEC["electronics"]["current_limit_a"]


def test_sim_formula_reproduces_board_tj():
    """sim/performance.py closed form (one FET at the full current, RDS(on) 25 C max x tempco, fraction
    thermal.worst_duty, plus rth_ja_self x P_sw) with parts.yaml rth must give thermal.py's worst Tj (+/- 1 C)."""
    m, s = PARTS["mosfet"], CALC["switching"]
    ta = SPEC["sim"]["ambient_c"]
    i = SPEC["electronics"]["current_limit_a"]
    duty = PARTS["thermal"]["worst_duty"]
    r25 = m["rds_on_ohm"]["max_25c"]
    tc = (m["rds_tempco_100c"] - 1.0) / 75.0
    tj = ta
    for _ in range(100):
        tj = ta + m["rth_ja_c_per_w"] * i * i * r25 * (1 + tc * (tj - 25.0)) * duty + m["rth_ja_self_c_per_w"] * s["p_sw_w"]
    assert abs(tj - PARTS["thermal"]["tj_hottest_c"]) < 1.0


def test_fan_matches_thermal_model():
    """The required fan (parts.yaml fan) covers the forced-air area thermal.py assumes, and its current is budgeted."""
    f, c = PARTS["fan"], PARTS["thermal"]["cooling"]["fan"]
    cx, cy = (c[0] + c[2]) / 2, (c[1] + c[3]) / 2
    assert abs(f["centre_mm"][0] - cx) < 0.5 and abs(f["centre_mm"][1] - cy) < 0.5
    assert abs((c[2] - c[0]) - f["size_mm"][0]) < 0.5 and abs((c[3] - c[1]) - f["size_mm"][1]) < 0.5
    assert CALC["servo_margin"]["fan_a"] == f["current_max_a"]
