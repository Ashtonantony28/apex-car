#!/usr/bin/env python3
"""Steady-state thermal model of the apex_rc board at the 30 A continuous design point (MODELLED).

    python thermal.py                 # all scenarios, both operating cases; writes layout/build/thermal.json
    python thermal.py --scenario S1   # one scenario

Model (2-D finite volumes, 0.5 mm grid over the 70 x 50 mm board, one node per cell on F.Cu and on B.Cu,
and on In1.Cu / In2.Cu in scenario S4):
  - In-plane conduction: 2 oz copper sheet (k 385 W/m K, 68.6 um) between neighbouring cells of the same
    net, scaled by the copper fill fraction of the region; FR4 (k 0.8 W/m K in plane, half the core per
    layer) between all neighbours.
  - Through the core: FR4 (k 0.3 W/m K, 1.5 mm) everywhere, plus plated vias (0.3 mm drill, 20 um wall)
    between same-net copper at the via density of each region.
  - Surface: natural convection h_top / h_bottom from parts.yaml thermal, plus radiation linearised at
    the local temperature (emissivity 0.9). Component bodies add no area (conservative).
  - Leads: the four 12 AWG battery / motor leads are semi-infinite pin fins on their pads, with their
    own I^2 R heating (so at 30 A in still air a lead can feed heat into the board).
  - Electrical: the same grid carries a DC current-flow solution on the high-current nets (VBAT, MOT_A,
    MOT_B, MOT_SP, GND on both layers through vias). FETs are resistors Rds_on(Tj) between their drain
    pad and source pins; the motor is a 30 A current source between J3 and J4. Two conduction states,
    weighted by duty: drive (battery / bulk capacitors -> high side -> motor -> low side -> shunt -> GND)
    and brake (motor current recirculating through both low sides). This gives the current sharing of
    paralleled FETs and the Joule heat of every copper cell.
  - Losses: FET conduction from the solved currents, Rds_on at the datasheet 4.5 V maximum rising with
    the solved Tj (TI SLPS472 Figure 8 ratio at 100 C); hard-switching loss in the PWM high side,
    1/2 V I (t_on + t_off) f, with t from (Qgs - Qg(th) + Qgd) and the DRV8701 IDRIVE currents shared
    by the paralleled gates; body-diode conduction during the two dead times in the synchronous FET;
    Qrr; shunt I^2 R; bulk-capacitor ESR; driver, MCU and regulator losses as fixed sources.
  - Tj = mean temperature of the drain-pad cells + RthJC x P (0.8 C/W, datasheet).

Operating cases at the spec current limit (forward = high side B + low side A, so the 30 A battery
current enters next to BAT+; reverse is the mirror image and runs the longer VBAT path):
  F99   duty 0.99: the PWM high side of leg B conducts and switches, low side A conducts 100 %
  STALL duty 0.05: motor held at the current limit (locked rotor), low side B recirculates 95 %

Scenarios (geometry from layout/placement.py; copper fills are planning values until the routed board
replaces them, see FILL):
  S0  one FET per switch (Q1, Q3, Q5, Q7 only), B.Cu ground
  S0R as S0 in reverse (high side A switches: longest VBAT path) -- for comparison only
  S1  two FETs per switch, B.Cu ground under the whole power stage
  S2  as S1 plus B.Cu motor-node islands under each leg with thermal vias
  S3  as S2 plus B.Cu VBAT islands under the high-side drains with thermal vias (2-layer board)
  S4  as S3 on the 4-layer board: In1 solid GND plane and In2 VBAT / 3V3 planes (1 oz, 0.21 mm prepreg
      to the outer layers), thermal only (the planes carry no current in the model: copper loss is
      slightly overstated)                                                     <- design
Option --fan X0 Y0 X1 Y1 H: forced convection H (W/m2K) on the top face inside that rectangle (mm),
e.g. a 25 mm fan over the FET bank.

Outputs per scenario: hottest Tj, every FET's loss and Tj, copper and shunt loss, the IMU site
temperature, and the board thermal resistances for rc/ecad/parts.yaml, defined so that the per-FET
form Tj = Ta + rth_ja x P_cond + rth_ja_self x P_sw (P per FET, current I / parallel) reproduces the
hottest FET of the worst case:
  rth_ja_self_c_per_w  rise of that FET heated alone with 1 W (all other sources off)
  rth_ja_per_fet_c_per_w  (Tj - Ta - rth_ja_self x P_sw) / P_cond: an EFFECTIVE value that carries the
                       heat of the other FETs, the copper, the shunt, the leads and the fixed sources
  rth_ja_switch_equiv_c_per_w  the same Tj in the single-FET closed form of sim/performance.py
                       (full current through one FET, Rds at 25 C max x tempco, fraction = duty)
DESIGN is the scenario the layout implements.
"""
import argparse
import json
import math
import os
import sys

import numpy as np
import scipy.sparse as sp
import scipy.sparse.linalg as spla
import yaml
from matplotlib.path import Path

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "layout"))
import placement  # noqa: E402
from board import H, W  # noqa: E402

SIGMA = 5.670e-8
K_CU, T_CU = 385.0, 68.6e-6          # 2 oz finished copper
RHO_CU20, ALPHA_CU = 1.72e-8, 0.00393
K_FR4_Z, K_FR4_XY, T_CORE = 0.3, 0.8, 1.5e-3
VIA_DRILL, VIA_WALL, BOARD_T = 0.3e-3, 20e-6, 1.6e-3
GRID = 0.5e-3
VIA_AREA = math.pi * (VIA_DRILL + VIA_WALL) * VIA_WALL
G_VIA_TH = K_CU * VIA_AREA / BOARD_T
G_VIA_EL = VIA_AREA / (RHO_CU20 * BOARD_T)
# copper fill fraction / stitching-via pitch outside the scripted pours (planning values; the routed
# board's own fill replaces them once check_layout dumps it)
FILL = {"zone": 0.95, "F_gnd": 0.40, "B_gnd": 0.85}
VIA_PITCH = {"gnd": 2.5e-3, "dense": 1.2e-3}
NET_ID = {None: 0, "GND": 1, "VBAT": 2, "MOT_A": 3, "MOT_B": 4, "BRG.MOT_SP": 5, "3V3": 6}
HC_NETS = ("GND", "VBAT", "MOT_A", "MOT_B", "BRG.MOT_SP")
# fixed small sources at the design point (W): DRV8701 (VM x IVM + gate charge), ESP32 module (BLE
# connected, 3.3 V x ~90 mA), both regulators (servo idle, logic ~0.35 A total from spec sim)
FIXED_W = {"BRG.U2.X": 0.15, "MCU.U1.X": 0.30, "PWR.U3.X": 0.15, "PWR.U4.X": 0.15}
AWG12_OHM_PER_M = 5.21e-3            # at 20 C
IMU_KEY = "PER.U5.X"
DESIGN = "S4"
# 4-layer stackup (boards/apex_rc/apex_rc.zen): F 2 oz / prepreg / In1 1 oz / core / In2 1 oz / prepreg / B 2 oz
T_PP, T_CORE4, T_IN = 0.2104e-3, 1.065e-3, 35e-6
FILL_INNER = 0.65                    # inner planes: copper fraction of the plane region after antipads, the In2
                                     # signal tracks and edge pull-back; routed board: VBAT 0.70, 3V3 0.70, GND 0.81
                                     # (check_layout::test_inner_planes asserts every plane >= FILL_INNER)
F_, B_, IN1, IN2 = 0, 1, 2, 3        # node layers (outer layers first, so the electrical solve keeps [:2])
TJ_TARGET_C = 90.0                   # lead's target incl. switching (spec targets.mosfet_tj_max_c = 100)


def load():
    with open(os.path.join(HERE, "parts.yaml")) as f:
        parts = yaml.safe_load(f)
    with open(os.path.join(HERE, "..", "..", "spec", "rc.yaml")) as f:
        spec = yaml.safe_load(f)
    return parts, spec


def placed_footprints():
    import preview
    with open(os.path.join(HERE, "layout", "build", "raw.json")) as f:
        raw = json.load(f)
    return {g["key"]: g for g in preview.placed(raw)}


class Grid:
    def __init__(self):
        self.nx, self.ny = int(round(W * 1e-3 / GRID)), int(round(H * 1e-3 / GRID))
        self.n = self.nx * self.ny
        xs = (np.arange(self.nx) + 0.5) * GRID * 1e3 - W / 2
        ys = (np.arange(self.ny) + 0.5) * GRID * 1e3 - H / 2
        self.X, self.Y = np.meshgrid(xs, ys)
        self.pts = np.column_stack([self.X.ravel(), self.Y.ravel()])

    def poly(self, outline):
        return Path(outline).contains_points(self.pts).reshape(self.ny, self.nx)

    def box(self, b, grow=0.0):
        return ((self.X >= b[0] - grow) & (self.X <= b[2] + grow) & (self.Y >= b[1] - grow) & (self.Y <= b[3] + grow))

    def disc(self, cx, cy, r):
        return (self.X - cx) ** 2 + (self.Y - cy) ** 2 <= r * r


def geometry(g, fps, scenario):
    """Per-layer net-id map, copper fill fraction, via conductance per cell, and part terminals."""
    nl = 4 if scenario == "S4" else 2
    net = np.zeros((nl, g.ny, g.nx), dtype=int)
    fill = np.zeros((nl, g.ny, g.nx))
    if nl == 4:
        for z in placement.INNER_PLANES:
            m = g.poly(z["outline"])
            layer = IN1 if z["layer"] == "In1" else IN2
            net[layer][m], fill[layer][m] = NET_ID[z["net"]], FILL_INNER
    net[0], fill[0] = NET_ID["GND"], FILL["F_gnd"]
    net[1], fill[1] = NET_ID["GND"], FILL["B_gnd"]
    for z in sorted(placement.ZONES, key=lambda z: z.get("priority", 10)):
        m = g.poly(z["outline"])
        layer = 0 if z["layer"] == "F" else 1
        net[layer][m], fill[layer][m] = NET_ID[z["net"]], FILL["zone"]
    cell_area = GRID * GRID
    vias = np.zeros((g.ny, g.nx))                    # number of same-net vias per cell
    gnd_both = (net[0] == NET_ID["GND"]) & (net[1] == NET_ID["GND"])
    vias[gnd_both] = cell_area / VIA_PITCH["gnd"] ** 2
    for z in placement.ZONES:
        if z.get("via_pitch"):
            m = g.poly(z["outline"])
            vias[m] = cell_area / (z["via_pitch"] * 1e-3) ** 2
    if scenario not in ("S3", "S4"):      # the layout's own bottom islands belong to S3 / S4 only
        for z in placement.ZONES:
            if z["layer"] == "B":
                m = g.poly(z["outline"])
                net[1][m], fill[1][m] = NET_ID["GND"], FILL["B_gnd"]
                vias[m] = cell_area / VIA_PITCH["gnd"] ** 2
    if scenario in ("S2", "S3", "S4"):
        for z in placement.ZONES:
            if z["net"] in ("MOT_A", "MOT_B"):
                m = g.poly(z["outline"])
                net[1][m], fill[1][m] = NET_ID[z["net"]], FILL["zone"]
                vias[m] = cell_area / VIA_PITCH["dense"] ** 2
    if scenario in ("S3", "S4"):
        for xs in (placement.LEG_A, placement.LEG_B):
            m = g.box((min(xs) - 2.6, placement.VBAT_BOTTOM - 1.0, max(xs) + 2.6, -7.0))
            net[1][m], fill[1][m] = NET_ID["VBAT"], FILL["zone"]
            vias[m] = cell_area / VIA_PITCH["dense"] ** 2
    term = {}
    fets = fet_list(scenario)
    for k, f in fps.items():
        for p in f["pads"]:
            nid = NET_ID.get(p["net"])
            if nid is None:
                continue
            m = g.box(p["box"])
            for layer, name in ((0, "F"), (1, "B")):
                if name in p["layers"]:
                    net[layer][m], fill[layer][m] = nid, 1.0
            if p["th"]:
                vias[m] = np.maximum(vias[m], 4.0)    # plated barrel of a through-hole pad
    # ground pads of the bulk capacitors (in the VBAT pour) and of the shunt get via arrays to B.Cu
    for k in ("PWR.C1.X", "PWR.C2.X", "PWR.C3.X"):
        for p in fps[k]["pads"]:
            if p["net"] == "GND":
                m = g.box(p["box"])
                vias[m] = np.maximum(vias[m], 6.0 / max(1, m.sum()))
    # FET terminals: drain = pad 3 (exposed pad + pins), source = pad 1 pins
    for ref in fets:
        f = fps["BRG.%s.X" % ref]
        term[ref] = {"D": np.zeros((g.ny, g.nx), bool), "S": np.zeros((g.ny, g.nx), bool)}
        for p, raw in zip(f["pads"], f["pads"]):
            if p["net"] in ("VBAT",) or (p["net"] in ("MOT_A", "MOT_B") and ref in ("Q3", "Q4", "Q7", "Q8")):
                term[ref]["D"] |= g.box(p["box"])
            elif p["net"] in ("MOT_A", "MOT_B", "BRG.MOT_SP"):
                term[ref]["S"] |= g.box(p["box"])
    for k in ("PWR.J1.X", "PWR.J2.X", "BRG.J3.X", "BRG.J4.X"):
        term[k] = g.box(fps[k]["pads"][0]["box"])
    for k in ("PWR.C1.X", "PWR.C2.X", "PWR.C3.X", "BRG.R_SHUNT.R"):
        for p in fps[k]["pads"]:
            term[(k, p["net"])] = g.box(p["box"])
    for k in FIXED_W:
        c = fps[k]["court"]
        cx, cy = (c[0] + c[2]) / 2, (c[1] + c[3]) / 2
        if k == "MCU.U1.X":                           # module ground pad, not the antenna end
            ep = [p for p in fps[k]["pads"] if p["net"] == "GND" and (p["box"][2] - p["box"][0]) > 3]
            cx, cy = (ep[0]["box"][0] + ep[0]["box"][2]) / 2, (ep[0]["box"][1] + ep[0]["box"][3]) / 2
        term[("fixed", k)] = g.disc(cx, cy, 1.5)
    c = fps[IMU_KEY]["court"]
    term["imu"] = g.box(c)
    return net, fill, vias, term


def fet_list(scenario):
    return ("Q1", "Q3", "Q5", "Q7") if scenario.startswith("S0") else tuple("Q%d" % i for i in range(1, 9))


def roles(scenario):
    """(on in drive, on in brake, synchronous FET, PWM high side, motor current enters at)."""
    if scenario == "S0R":
        return ("HSA", "LSB"), ("LSA", "LSB"), "LSA", "HSA", "BRG.J4.X"
    return ("HSB", "LSA"), ("LSA", "LSB"), "LSB", "HSB", "BRG.J3.X"


ROLE = {"Q1": "HSA", "Q2": "HSA", "Q3": "LSA", "Q4": "LSA", "Q5": "HSB", "Q6": "HSB", "Q7": "LSB", "Q8": "LSB"}


def neighbours(g):
    idx = np.arange(g.n).reshape(g.ny, g.nx)
    return [(idx[:, :-1].ravel(), idx[:, 1:].ravel()), (idx[:-1, :].ravel(), idx[1:, :].ravel())]


def electrical(g, net, fill, vias, term, temp, rds, case, I, scenario):
    """Joule heat per cell (W, shape 2 x ny x nx) and current per FET (A), duty-weighted over the states."""
    n = g.n
    heat = np.zeros(2 * n)
    fet_i2 = {r: 0.0 for r in fet_list(scenario)}     # duty-weighted I^2 (for conduction loss)
    fet_iavg = {r: 0.0 for r in fet_list(scenario)}
    shunt_i2 = 0.0
    duty = case["duty"]
    hc = np.isin(net, [NET_ID[x] for x in HC_NETS])
    for state, w in (("drive", duty), ("brake", 1.0 - duty)):
        if w <= 0:
            continue
        drive_on, brake_on, _, _, j_in = roles(scenario)
        on = {"drive": drive_on, "brake": brake_on}[state]
        rows, cols, vals = [], [], []

        def link(a, b, gval):
            rows.extend([a, b, a, b]); cols.extend([a, b, b, a]); vals.extend([gval, gval, -gval, -gval])
        for layer in (0, 1):
            tl = temp[layer].ravel()
            for a, b in neighbours(g):
                nl = net[layer].ravel()
                same = (nl[a] == nl[b]) & hc[layer].ravel()[a]
                if not same.any():
                    continue
                aa, bb = a[same], b[same]
                fl = np.minimum(fill[layer].ravel()[aa], fill[layer].ravel()[bb])
                rho = RHO_CU20 * (1 + ALPHA_CU * ((tl[aa] + tl[bb]) / 2 - 20.0))
                gval = fl * T_CU / rho                   # one square of sheet
                link(aa + layer * n, bb + layer * n, gval)
        same_v = (net[0] == net[1]).ravel() & hc[0].ravel() & (vias.ravel() > 0)
        cells = np.nonzero(same_v)[0]
        link(cells, cells + n, vias.ravel()[cells] * G_VIA_EL)
        nodes = 2 * n
        extra = {}

        def node(name):
            nonlocal nodes
            extra[name] = nodes
            nodes += 1
            return extra[name]

        def tie(name, mask, layers=(0,)):
            k = node(name)
            cs = np.nonzero(mask.ravel())[0]
            for layer in layers:
                link(np.full(cs.size, k), cs + layer * n, np.full(cs.size, 1e4 / max(1, cs.size)))
            return k
        for r in fet_list(scenario):
            if ROLE[r] in on:
                d, s = tie(r + "D", term[r]["D"]), tie(r + "S", term[r]["S"])
                link(np.array([d]), np.array([s]), np.array([1.0 / rds[r]]))
        if state == "drive":
            sp_, sg = tie("shP", term[("BRG.R_SHUNT.R", "BRG.MOT_SP")]), tie("shG", term[("BRG.R_SHUNT.R", "GND")])
            link(np.array([sp_]), np.array([sg]), np.array([1.0 / case["r_shunt"]]))
        inj = {}
        j3, j4 = tie("J3", term["BRG.J3.X"], (0, 1)), tie("J4", term["BRG.J4.X"], (0, 1))
        inj[j3], inj[j4] = (I, -I) if j_in == "BRG.J3.X" else (-I, I)
        if state == "drive":
            j1, j2 = tie("J1", term["PWR.J1.X"], (0, 1)), tie("J2", term["PWR.J2.X"], (0, 1))
            inj[j1], inj[j2] = duty * I, -duty * I
            for c in ("PWR.C1.X", "PWR.C2.X", "PWR.C3.X"):
                inj[tie(c + "+", term[(c, "VBAT")])] = (1 - duty) * I / 3
                inj[tie(c + "-", term[(c, "GND")])] = -(1 - duty) * I / 3
        A = sp.csr_matrix((np.concatenate([np.asarray(v, float).ravel() for v in vals]),
                           (np.concatenate([np.asarray(v).ravel() for v in rows]),
                            np.concatenate([np.asarray(v).ravel() for v in cols]))), shape=(nodes, nodes))
        b = np.zeros(nodes)
        for k, v in inj.items():
            b[k] += v
        # ground the potential at one node of every isolated piece: tiny leak to 0 V everywhere
        A = A + sp.identity(nodes, format="csr") * 1e-9
        v = spla.spsolve(A.tocsc(), b)
        # Joule heat: 1/2 sum over links of g dv^2, assigned half to each end
        coo = A.tocoo()
        off = coo.row != coo.col
        r_, c_, g_ = coo.row[off], coo.col[off], -coo.data[off]
        p = g_ * (v[r_] - v[c_]) ** 2 / 2.0          # each link appears twice (r,c) and (c,r)
        cellp = np.bincount(r_, weights=p / 2.0, minlength=nodes) + np.bincount(c_, weights=p / 2.0, minlength=nodes)
        heat += w * cellp[:2 * n]                     # copper only; FET / shunt losses handled below
        for r in fet_list(scenario):
            if ROLE[r] in on:
                i = (v[extra[r + "D"]] - v[extra[r + "S"]]) / rds[r]
                fet_i2[r] += w * i * i
                fet_iavg[r] += w * abs(i)
        if state == "drive":
            i = (v[extra["shP"]] - v[extra["shG"]]) * (1.0 / case["r_shunt"])
            shunt_i2 += w * i * i
        # remove the tie links' own (negligible) heat: ties are extra nodes, not in [:2n]
    return heat.reshape(2, g.ny, g.nx), fet_i2, fet_iavg, shunt_i2


def thermal_matrix(g, net, fill, vias, temp, th):
    n = g.n
    rows, cols, vals = [], [], []

    def link(a, b, gval):
        rows.extend([a, b, a, b]); cols.extend([a, b, b, a]); vals.extend([gval, gval, -gval, -gval])
    nlay = net.shape[0]
    t_cu = [T_CU, T_CU, T_IN, T_IN]
    for layer in range(nlay):
        nl, fl = net[layer].ravel(), fill[layer].ravel()
        for a, b in neighbours(g):
            same = nl[a] == nl[b]
            gcu = np.where(same, np.minimum(fl[a], fl[b]) * K_CU * t_cu[layer], 0.0)
            link(a + layer * n, b + layer * n, gcu + K_FR4_XY * BOARD_T / nlay)
    ar = np.arange(n)
    vv = vias.ravel()
    same_fb = (net[F_] == net[B_]).ravel()
    if nlay == 2:
        gz = np.full(n, K_FR4_Z * GRID * GRID / T_CORE) + np.where(same_fb, vv * G_VIA_TH, 0.0)
        link(ar, ar + n, gz)
    else:
        # dielectric chain F - In1 - In2 - B, the via barrels F - B, and each barrel's short segment into an
        # inner plane of its own net (an approximation: the segment runs in parallel with the full barrel)
        for (la, lb, t) in ((F_, IN1, T_PP), (IN1, IN2, T_CORE4), (IN2, B_, T_PP)):
            link(ar + la * n, ar + lb * n, np.full(n, K_FR4_Z * GRID * GRID / t))
        link(ar + F_ * n, ar + B_ * n, np.where(same_fb, vv * G_VIA_TH, 0.0))
        for inner, t_seg in ((IN1, T_PP), (IN2, T_PP)):
            joined = same_fb & (net[inner] == net[F_]).ravel()
            g_seg = np.where(joined, vv * K_CU * VIA_AREA / t_seg, 0.0)
            near = F_ if inner == IN1 else B_
            link(ar + near * n, ar + inner * n, g_seg)
    A = sp.csr_matrix((np.concatenate([np.asarray(v, float).ravel() for v in vals]),
                       (np.concatenate([np.asarray(v).ravel() for v in rows]),
                        np.concatenate([np.asarray(v).ravel() for v in cols]))), shape=(nlay * n, nlay * n))
    ta = th["ambient_c"] + 273.15
    t = temp.reshape(nlay, n)[:2] + 273.15
    hrad = th["emissivity"] * SIGMA * (t ** 2 + ta ** 2) * (t + ta)
    htop = np.full(n, float(th["h_top_w_per_m2k"]))
    if th.get("fan"):
        x0, y0, x1, y1, hf = th["fan"]
        m = g.box((x0, y0, x1, y1)).ravel()
        htop[m] = np.maximum(htop[m], hf)
    hsurf = np.vstack([htop + hrad[0], th["h_bottom_w_per_m2k"] + hrad[1]] + [np.zeros(n)] * (nlay - 2)) * GRID * GRID
    return A, hsurf.ravel()


def lead_params(th, I_lead, t_lead_c):
    """Pin-fin conductance (W/K) and far-field temperature (C) of one 12 AWG silicone lead."""
    d, od = th["lead_awg12_d_mm"] * 1e-3, th["lead_od_mm"] * 1e-3
    a = math.pi * d * d / 4
    r_ins = math.log(od / d) / (2 * math.pi * 0.2)            # silicone k ~0.2 W/m K
    hp = 1.0 / (1.0 / (th["lead_h_w_per_m2k"] * math.pi * od) + r_ins)
    rp = AWG12_OHM_PER_M * (1 + ALPHA_CU * (t_lead_c - 20.0))
    t_inf = th["ambient_c"] + I_lead ** 2 * rp / hp
    return math.sqrt(hp * K_CU * a), t_inf


def cooling(parts, case_name):
    """Surface conditions of one operating case: parts.yaml thermal.cooling (per case) over the defaults."""
    th = dict(parts["thermal"])
    c = th.get("cooling") or {}
    if c.get("fan") and "fan" not in th:
        th["fan"] = c["fan"]
    for k, v in (c.get(case_name) or {}).items():
        if k not in th.get("_forced_cli", set()):
            th[k] = v
    return th


def run(scenario, case_name, parts, spec, g, fps, self_only=None):
    th = cooling(parts, case_name)
    m = parts["mosfet"]
    drv = parts["drv8701"]["idrive"]
    I = float(th["current_a"])
    f_pwm = float(spec["electronics"]["pwm_frequency_hz"])
    bat = spec["powertrain"]["battery"]
    v_bus = bat["cells"] * spec["sim"]["battery_ocv_v_per_cell"]["v"][-1]
    case = {"F99": {"duty": float(th["worst_duty"])}, "STALL": {"duty": 0.05}}[case_name]
    case["r_shunt"] = float(parts["shunt"]["r_ohm"])
    net, fill, vias, term = geometry(g, fps, scenario)
    n = g.n
    fets = fet_list(scenario)
    npar = 1 if scenario.startswith("S0") else 2
    _, _, sync, hs, _ = roles(scenario)
    rds25 = float(m["rds_on_ohm"]["max_25c"])
    tc = (float(m["rds_tempco_100c"]) - 1.0) / 75.0
    qsw = (m["qgs_nc"] - m["qg_th_nc"] + m["qgd_nc"]) * 1e-9
    t_sw = npar * qsw * (1.0 / drv["source_a"] + 1.0 / drv["sink_a"])   # paralleled gates share IDRIVE
    t_dead = float(parts["drv8701"]["t_dead_s"])
    ta = th["ambient_c"]
    nlay = net.shape[0]
    temp = np.full((nlay, g.ny, g.nx), ta + 40.0)
    tj = {r: ta + 50.0 for r in fets}
    leads = {"PWR.J1.X": case["duty"] * I, "PWR.J2.X": case["duty"] * I, "BRG.J3.X": I, "BRG.J4.X": I}
    t_lead = {k: ta + 40 for k in leads}
    for it in range(30):
        rds = {r: rds25 * (1 + tc * (tj[r] - 25.0)) for r in fets}
        q = np.zeros(nlay * n)
        loss = {}
        if self_only is None:
            cu_heat, i2, iavg, sh_i2 = electrical(g, net, fill, vias, term, temp, rds, case, I, scenario)
            q[:2 * n] += cu_heat.ravel()
            p_cu = cu_heat.sum()
            for r in fets:
                p_cond = i2[r] * rds[r]
                p_sw = p_diode = 0.0
                if ROLE[r] == hs:
                    i_on = iavg[r] / max(case["duty"], 1e-9)          # current while on
                    p_sw = 0.5 * v_bus * i_on * t_sw * f_pwm + m["qrr_nc"] * 1e-9 * v_bus * f_pwm * 2 / npar
                if ROLE[r] == sync:                                    # synchronous rectifier: dead-time diode
                    p_diode = m["vsd_v"] * (I / npar) * 2 * t_dead * f_pwm
                loss[r] = {"cond": p_cond, "sw": p_sw, "diode": p_diode, "i_rms": math.sqrt(i2[r])}
            p_shunt = sh_i2 * case["r_shunt"]
            ripple = I * math.sqrt(case["duty"] * (1 - case["duty"]))
            esr = parts["bulk_caps"]["polymer"]["esr_ohm"] if "polymer" in parts.get("bulk_caps", {}) else 0.012
            p_caps = 3 * (ripple / 3) ** 2 * esr
            for k, p in ((("BRG.R_SHUNT.R", "BRG.MOT_SP"), p_shunt / 2), (("BRG.R_SHUNT.R", "GND"), p_shunt / 2)):
                c = np.nonzero(term[k].ravel())[0]
                q[c] += p / c.size
            for c_ in ("PWR.C1.X", "PWR.C2.X", "PWR.C3.X"):
                c = np.nonzero(term[(c_, "VBAT")].ravel())[0]
                q[c] += p_caps / 3 / c.size
            for k, p in FIXED_W.items():
                c = np.nonzero(term[("fixed", k)].ravel())[0]
                q[c] += p / c.size
        else:
            loss = {r: {"cond": 1.0 if r == self_only else 0.0, "sw": 0.0, "diode": 0.0, "i_rms": 0.0} for r in fets}
            p_cu = p_shunt = p_caps = 0.0
        for r in fets:
            p = sum(v for k, v in loss[r].items() if k != "i_rms")
            c = np.nonzero(term[r]["D"].ravel())[0]
            q[c] += p / c.size
        A, hs_ = thermal_matrix(g, net, fill, vias, temp, th)
        diag = hs_.copy()
        rhs = q + hs_ * ta
        for k, il in leads.items():
            gl, tinf = lead_params(th, il if self_only is None else 0.0, t_lead[k])
            c = np.nonzero(term[k].ravel())[0]
            for layer in (0, 1):
                diag[c + layer * n] += gl / (2 * c.size)
                rhs[c + layer * n] += gl / (2 * c.size) * tinf
        T = spla.spsolve((A + sp.diags(diag)).tocsc(), rhs)
        temp_new = T.reshape(nlay, g.ny, g.nx)
        for k in leads:
            c = np.nonzero(term[k].ravel())[0]
            t_lead[k] = 0.5 * (T[c].mean() + lead_params(th, leads[k], t_lead[k])[1])
        tj_new = {}
        for r in fets:
            p = sum(v for k, v in loss[r].items() if k != "i_rms")
            tj_new[r] = T[np.nonzero(term[r]["D"].ravel())[0]].mean() + m["rth_jc_c_per_w"] * p
        done = max(abs(tj_new[r] - tj[r]) for r in fets) < 0.01
        temp, tj = temp_new, tj_new
        if done or self_only is not None and it > 3:
            break
    hot = max(fets, key=lambda r: tj[r])
    p_hot = sum(v for k, v in loss[hot].items() if k != "i_rms")
    return {
        "scenario": scenario, "case": case_name, "duty": case["duty"], "ambient_c": ta, "current_a": I,
        "parallel": npar, "tj_c": {r: round(tj[r], 2) for r in fets}, "hottest": hot, "tj_max_c": round(tj[hot], 2),
        "loss_w": {r: {k: round(v, 4) for k, v in loss[r].items()} for r in fets},
        "p_fet_total_w": round(sum(sum(v for k, v in loss[r].items() if k != "i_rms") for r in fets), 3),
        "p_copper_w": round(float(p_cu), 3), "p_shunt_w": round(p_shunt, 3), "p_caps_w": round(p_caps, 3),
        "p_fixed_w": round(sum(FIXED_W.values()), 3) if self_only is None else 0.0,
        "t_board_max_c": round(float(temp.max()), 2), "t_board_mean_c": round(float(temp.mean()), 2),
        "t_imu_c": round(float(temp[1][term["imu"]].mean()), 2), "t_switch_s": t_sw,
        "rth_ja_eff_c_per_w": round((tj[hot] - ta) / p_hot, 2) if p_hot > 0 else None,
        "_temp": temp,
    }


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--scenario", choices=("S0", "S0R", "S1", "S2", "S3", "S4"))
    ap.add_argument("--ambient", type=float, help="override thermal.ambient_c (what-if)")
    ap.add_argument("--current", type=float, help="override thermal.current_a (what-if)")
    ap.add_argument("--fpwm", type=float, help="override spec electronics.pwm_frequency_hz (what-if)")
    ap.add_argument("--fan", nargs=5, type=float, metavar=("X0", "Y0", "X1", "Y1", "H"))
    ap.add_argument("--h", nargs=2, type=float, metavar=("TOP", "BOTTOM"),
                    help="override the surface convection coefficients (W/m2K), e.g. for airflow")
    ap.add_argument("--out", default=os.path.join(HERE, "layout", "build", "thermal.json"))
    a = ap.parse_args()
    parts, spec = load()
    parts["thermal"].setdefault("ambient_c", spec["sim"]["ambient_c"])   # spec/rc.yaml sim.ambient_c
    parts["thermal"]["_forced_cli"] = set()
    if a.h:
        parts["thermal"]["_forced_cli"] |= {"h_top_w_per_m2k", "h_bottom_w_per_m2k"}
        parts["thermal"]["h_top_w_per_m2k"], parts["thermal"]["h_bottom_w_per_m2k"] = a.h
    if a.fan:
        parts["thermal"]["fan"] = a.fan
        parts["thermal"]["_forced_cli"].add("fan")
    if a.current:
        parts["thermal"]["current_a"] = a.current
    if a.ambient is not None:
        parts["thermal"]["ambient_c"] = a.ambient
    if a.fpwm:
        spec["electronics"]["pwm_frequency_hz"] = a.fpwm
    g = Grid()
    fps = placed_footprints()
    out = {}
    for scen in ([a.scenario] if a.scenario else ["S0", "S1", "S2", "S3", "S4"]):
        res = {c: run(scen, c, parts, spec, g, fps) for c in ("F99", "STALL")}
        worst = max(res.values(), key=lambda r: r["tj_max_c"])
        hot = worst["hottest"]
        self_ = run(scen, worst["case"], parts, spec, g, fps, self_only=hot)
        rth_self = self_["tj_c"][hot] - self_["ambient_c"]
        lh = worst["loss_w"][hot]
        p_heat = lh["cond"] + lh["diode"]
        rth = (worst["tj_max_c"] - worst["ambient_c"] - rth_self * lh["sw"]) / p_heat
        # switch-equivalent for the existing sim closed form (one FET at the full current, Rds at the 25 C
        # maximum rising with tempco, conduction fraction = duty): the rth that reproduces this Tj
        m_ = parts["mosfet"]
        tc = (float(m_["rds_tempco_100c"]) - 1.0) / 75.0
        tj_, ta_ = worst["tj_max_c"], worst["ambient_c"]
        # the sim adds rth_ja_self x its own switching loss (one FET, full current, single-gate IDRIVE time)
        drv_ = parts["drv8701"]["idrive"]
        qsw_ = (m_["qgs_nc"] - m_["qg_th_nc"] + m_["qgd_nc"]) * 1e-9
        v_bus_ = spec["powertrain"]["battery"]["cells"] * spec["sim"]["battery_ocv_v_per_cell"]["v"][-1]
        p_sw_sim = 0.5 * v_bus_ * worst["current_a"] * qsw_ * (1 / drv_["source_a"] + 1 / drv_["sink_a"]) * \
            spec["electronics"]["pwm_frequency_hz"]
        a_ = (tj_ - ta_ - rth_self * p_sw_sim) / (1 - 25 * tc + tj_ * tc)
        # the sim's PWM case runs at thermal.worst_duty whichever operating case is worst here, so the
        # equivalent is referred to that duty: the sim then reproduces the worst Tj of all cases
        rth_eq = a_ / (worst["current_a"] ** 2 * float(m_["rds_on_ohm"]["max_25c"]) * float(parts["thermal"]["worst_duty"]))
        out[scen] = {"cases": {c: {k: v for k, v in r.items() if not k.startswith("_")} for c, r in res.items()},
                     "worst_case": worst["case"], "tj_max_c": worst["tj_max_c"], "hottest": hot,
                     "rth_ja_per_fet_c_per_w": round(rth, 1), "rth_ja_self_c_per_w": round(rth_self, 1),
                     "rth_ja_switch_equiv_c_per_w": round(rth_eq, 1),
                     "cooling": {c: {k: v for k, v in cooling(parts, c).items()
                                     if k in ("h_top_w_per_m2k", "h_bottom_w_per_m2k", "fan")} for c in res},
                     "current_a": parts["thermal"]["current_a"], "pwm_hz": spec["electronics"]["pwm_frequency_hz"]}
        for c, r in res.items():
            lh = r["loss_w"][r["hottest"]]
            print("%s %-5s Tj max %6.1f C (%s: cond %.2f sw %.2f diode %.2f W, Irms %.1f A)  FETs %.2f W  Cu %.2f W  "
                  "shunt %.2f W  board max %.1f mean %.1f  IMU %.1f C" % (
                      scen, c, r["tj_max_c"], r["hottest"], lh["cond"], lh["sw"], lh["diode"], lh["i_rms"],
                      r["p_fet_total_w"], r["p_copper_w"], r["p_shunt_w"], r["t_board_max_c"], r["t_board_mean_c"],
                      r["t_imu_c"]))
        print("%s  rth_ja per FET (effective, for P_cond) %.1f C/W, switch-equivalent %.1f C/W, rth_ja_self %.1f C/W" % (
            scen, rth, rth_eq, rth_self))
    os.makedirs(os.path.dirname(a.out), exist_ok=True)
    with open(a.out, "w") as f:
        json.dump(out, f, indent=1)


if __name__ == "__main__":
    main()
