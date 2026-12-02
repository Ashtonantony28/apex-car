"""3D beam (frame) finite elements in numpy, the Apex GT spaceframe checks and the RC printed-arm check.
MODELLED: no test rig exists; loads are the spec load cases.

Element: 2-node, 12-DOF Euler-Bernoulli space-frame element (axial EA/L, torsion GJ/L, bending 12EI/L^3
family in two planes), [Przemieniecki, "Theory of Matrix Structural Analysis", 1968, ch. 5]. No shear
deformation (slender tubes), small displacements, linear elastic. Analytic checks in tests/test_sim_structures.py.

Spaceframe model: nodes and members from car/frame.py (owned by the car CAD workstream). Tube joints are
rigid (welded). Each suspension pickup is tied to its frame node by a rigid link (pickup_offsets()). For the
chassis tests the suspension is replaced by dummy links, as on a torsion rig: wishbone legs, tie rods and
the (locked) dampers are solid steel rods, the upright is rigid; the wheel load enters at the contact patch.

torsion_stiffness()  rear contact patches held, front-right held vertically, vertical load on the front left:
                     a pure torque F * track about x. Twist = front axle roll angle minus rear axle roll angle
                     measured at the wheel centres. Result in kN m/deg, plus the stiffness of the bare frame
                     (twist measured between the damper tops) and the strain-energy share by member.
load_cases()         spec chassis.load_cases_g: inertial loads on lumped masses (frame self-weight by member,
                     engine + gearbox, two occupants, remaining sprung mass spread over the nodes, unsprung
                     mass at the hubs) balanced by tyre forces at the four contact patches (statics of the
                     lumped model, lateral transfer split by roll stiffness). Von Mises stress from axial +
                     biaxial bending + torsion at both ends of every tube; Euler buckling (pinned, K = 1) of
                     every tube in compression. Safety factors against yield and buckling.
rc_arm_check()       printed PETG lower arm under the drop load (targets.drop_g x car weight on one wheel).
"""
from __future__ import annotations

import math

import numpy as np

from apex import spec as _spec

_RIGID = 1.0e3      # stiffness multiplier of "rigid" links relative to the main tube (keeps K well conditioned)


def tube_section(od: float, wall: float) -> dict:
    """Section constants of a round tube (m): area, second moment, polar moment, outer radius."""
    di = od - 2 * wall
    return {"A": math.pi / 4 * (od ** 2 - di ** 2), "I": math.pi / 64 * (od ** 4 - di ** 4),
            "J": math.pi / 32 * (od ** 4 - di ** 4), "r": od / 2}


def rect_section(width: float, height: float) -> dict:
    """Solid rectangle bending about its width axis (load along the height): A, Iy (strong), Iz, J (Roark)."""
    a, b = max(width, height) / 2, min(width, height) / 2
    J = a * b ** 3 * (16 / 3 - 3.36 * b / a * (1 - b ** 4 / (12 * a ** 4)))
    return {"A": width * height, "I": width * height ** 3 / 12, "Iz": height * width ** 3 / 12, "J": J,
            "r": height / 2, "rz": width / 2}


def _k_local(E, G, A, Iy, Iz, J, L):
    k = np.zeros((12, 12))
    a = E * A / L
    t = G * J / L
    k[0, 0] = k[6, 6] = a
    k[0, 6] = k[6, 0] = -a
    k[3, 3] = k[9, 9] = t
    k[3, 9] = k[9, 3] = -t
    for I, (v, r, s) in ((Iz, (1, 5, 1.0)), (Iy, (2, 4, -1.0))):      # bending in x-y (about z) and x-z (about y)
        c1, c2, c3, c4 = 12 * E * I / L ** 3, 6 * E * I / L ** 2, 4 * E * I / L, 2 * E * I / L
        v2, r2 = v + 6, r + 6
        k[v, v] = k[v2, v2] = c1
        k[v, v2] = k[v2, v] = -c1
        k[v, r] = k[r, v] = k[v, r2] = k[r2, v] = s * c2
        k[v2, r] = k[r, v2] = k[v2, r2] = k[r2, v2] = -s * c2
        k[r, r] = k[r2, r2] = c3
        k[r, r2] = k[r2, r] = c4
    return k


def _rotation(p1, p2):
    x = p2 - p1
    L = float(np.linalg.norm(x))
    x = x / L
    ref = np.array([0.0, 0.0, 1.0]) if abs(x[2]) < 0.9 else np.array([1.0, 0.0, 0.0])
    y = np.cross(ref, x)
    y /= np.linalg.norm(y)
    z = np.cross(x, y)
    return np.vstack([x, y, z]), L


class Frame:
    """Linear 3D frame. nodes: {name: xyz}; add members with `add`, then `solve`."""

    def __init__(self, nodes: dict):
        self.names = list(nodes)
        self.idx = {n: i for i, n in enumerate(self.names)}
        self.xyz = np.array([np.asarray(nodes[n], float) for n in self.names])
        self.members = []

    def add(self, a: str, b: str, E: float, G: float, sec: dict, tag: str = "", check: bool = True):
        self.members.append({"a": a, "b": b, "E": E, "G": G, "sec": sec, "tag": tag, "check": check})

    def assemble(self):
        n = 6 * len(self.names)
        K = np.zeros((n, n))
        for m in self.members:
            i, j = self.idx[m["a"]], self.idx[m["b"]]
            R, L = _rotation(self.xyz[i], self.xyz[j])
            s = m["sec"]
            kl = _k_local(m["E"], m["G"], s["A"], s["I"], s.get("Iz", s["I"]), s["J"], L)
            T = np.zeros((12, 12))
            for b in range(4):
                T[3 * b:3 * b + 3, 3 * b:3 * b + 3] = R
            m["T"], m["kl"], m["L"] = T, kl, L
            dof = np.r_[6 * i:6 * i + 6, 6 * j:6 * j + 6]
            m["dof"] = dof
            K[np.ix_(dof, dof)] += T.T @ kl @ T
        return K

    def solve(self, loads: dict, fixed: dict) -> dict:
        """loads: {node: [Fx, Fy, Fz, (Mx, My, Mz)]}; fixed: {node: iterable of DOF indices 0..5}.
        Returns displacements {node: 6-vector}, reactions, and per-member results."""
        K = self.assemble()
        n = K.shape[0]
        f = np.zeros(n)
        for node, v in loads.items():
            v = np.asarray(v, float)
            f[6 * self.idx[node]:6 * self.idx[node] + len(v)] += v
        fix = sorted({6 * self.idx[nd] + d for nd, ds in fixed.items() for d in ds})
        free = np.setdiff1d(np.arange(n), fix)
        u = np.zeros(n)
        u[free] = np.linalg.solve(K[np.ix_(free, free)], f[free])
        react = K @ u - f
        res = []
        for m in self.members:
            fl = m["kl"] @ (m["T"] @ u[m["dof"]])           # local end forces [N, Vy, Vz, T, My, Mz] x 2
            s = m["sec"]
            axial = fl[6]                                    # + = tension
            sig_a = axial / s["A"]
            vm = 0.0
            for e in (0, 6):
                my, mz, tq = fl[e + 4], fl[e + 5], fl[e + 3]
                if "rz" in s:                                # rectangle: corner stress
                    sig_b = abs(my) * s["r"] / s["I"] + abs(mz) * s["rz"] / s["Iz"]
                    tau = abs(tq) * s["r"] / s["J"] if s["J"] > 0 else 0.0
                else:
                    sig_b = math.hypot(my, mz) * s["r"] / s["I"]
                    tau = abs(tq) * s["r"] / s["J"]
                vm = max(vm, math.sqrt((abs(sig_a) + sig_b) ** 2 + 3 * tau ** 2))
            p_cr = math.pi ** 2 * m["E"] * min(s["I"], s.get("Iz", s["I"])) / m["L"] ** 2
            res.append({"a": m["a"], "b": m["b"], "tag": m["tag"], "check": m["check"], "axial": axial,
                        "von_mises": vm, "buckling_sf": (p_cr / -axial) if axial < -1e-9 else float("inf"),
                        "energy": 0.5 * float(u[m["dof"]] @ (m["T"].T @ m["kl"] @ m["T"]) @ u[m["dof"]]),
                        "end_forces": fl, "L": m["L"]})
        return {"u": {nm: u[6 * i:6 * i + 6] for nm, i in self.idx.items()},
                "reactions": {nd: react[6 * self.idx[nd]:6 * self.idx[nd] + 6] for nd in fixed}, "members": res}


# ---- Apex GT spaceframe ---------------------------------------------------------------------------------
_CORNERS = (("FL", "front", "left"), ("FR", "front", "right"), ("RL", "rear", "left"), ("RR", "rear", "right"))


def car_frame_available() -> bool:
    try:
        from car.frame import frame_members  # noqa: F401
        return True
    except Exception:
        return False


def build_car_model(nodes: dict | None = None, members: list | None = None, payload: bool = False) -> Frame:
    """Spaceframe + rigid pickup links + dummy suspension links. Node names added per corner c in
    FL/FR/RL/RR: '<c>_wc' wheel centre, '<c>_cp' contact patch, '<c>_<hardpoint>'. payload=True adds the
    engine and occupant mass points on rigid outriggers (load cases only: in the torsion test they would
    act as stressed members and overstate the stiffness; the real engine's contribution is NOT counted)."""
    from car import frame as cf
    from sim import kinematics as K
    sp = _spec.car()
    ch = sp["chassis"]
    mat = ch["tube_material"]
    E, G = mat["E"], mat["G"]
    if nodes is None:
        nodes, members = cf.frame_members()
    allnodes = {k: np.asarray(v, float) for k, v in nodes.items()}
    main = tube_section(**{k: ch["main_tube"][k] for k in ("od", "wall")})
    rigid = {k: (v * _RIGID if k != "r" else v) for k, v in main.items()}
    rod_d = 0.025                                            # m, solid steel dummy links (rig hardware)
    rod = tube_section(rod_d, rod_d / 2 - 1e-9)
    pick_nodes = cf.pickup_nodes()
    extra = []          # (a, b, section, tag)
    for c, axle, side in _CORNERS:
        hp = _spec.hardpoints("car", axle, side)
        cp = K.corner_pose("car", axle, side, 0.0)["contact_patch"]
        tin, tout = ("tie_rod_inner", "tie_rod_outer") if axle == "front" else ("toe_link_inner", "toe_link_outer")
        pts = {f"{c}_wc": hp["wheel_centre"], f"{c}_cp": cp}
        for k, v in hp.items():
            if k != "wheel_centre":
                pts[f"{c}_{k}"] = v
        # damper foot rigidly on the lower arm: use the arm's outer ball joint leg (stiff bracket)
        allnodes.update(pts)
        for a in ("lca_outer", "uca_outer", tout):          # rigid upright
            extra.append((f"{c}_wc", f"{c}_{a}", rigid, "upright"))
        extra.append((f"{c}_wc", f"{c}_cp", rigid, "upright"))
        for inner, outer in (("lca_front_inner", "lca_outer"), ("lca_rear_inner", "lca_outer"),
                             ("uca_front_inner", "uca_outer"), ("uca_rear_inner", "uca_outer"), (tin, tout)):
            extra.append((f"{c}_{inner}", f"{c}_{outer}", rod, "link"))
        extra.append((f"{c}_damper_lower", f"{c}_lca_outer", rigid, "arm"))
        extra.append((f"{c}_damper_lower", f"{c}_damper_upper", rod, "link"))
        for k in ("lca_front_inner", "lca_rear_inner", "uca_front_inner", "uca_rear_inner", "damper_upper", tin):
            key = (axle, side, k)
            if key in pick_nodes:
                fn = pick_nodes[key]
            else:   # no dedicated pickup node (steering rack mount): nearest frame node on that side
                fn = min(nodes, key=lambda n: np.linalg.norm(np.asarray(nodes[n]) - hp[k]))
            extra.append((fn, f"{c}_{k}", rigid, "bracket"))
    # lumped payload masses on rigid outriggers to the four nearest low frame nodes (mounts / seat rails)
    pt = sp["powertrain"]
    hip = np.array(sp["interior"]["seat_hip_point"], float)
    pm = sp["sim"]["payload_cg"]
    points = {"M_engine": np.array([pt["engine_position_x"] - pm["engine_cg_behind_front_face"], 0.0,
                                    pt["engine_crank_z"] + pm["engine_cg_above_crank"]]),
              "M_occL": hip + np.array([0.0, 0.0, pm["occupant_cg_above_hip"]]),
              "M_occR": hip * np.array([1.0, -1.0, 1.0]) + np.array([0.0, 0.0, pm["occupant_cg_above_hip"]])}
    for name, pnt in (points.items() if payload else ()):
        allnodes[name] = pnt
        low = [n for n in nodes if nodes[n][2] <= pm["mount_max_z"]]
        for n in sorted(low, key=lambda n: np.linalg.norm(np.asarray(nodes[n]) - pnt))[:4]:
            extra.append((n, name, rigid, "outrigger"))
    fr = Frame(allnodes)
    for a, b, t in members:
        fr.add(a, b, E, G, tube_section(ch[t]["od"], ch[t]["wall"]), tag=t, check=True)
    for a, b, sec, tag in extra:
        if np.linalg.norm(allnodes[a] - allnodes[b]) > 1e-6:
            fr.add(a, b, E, G, sec, tag=tag, check=False)
    fr.frame_nodes = list(nodes)
    return fr


def torsion_stiffness(nodes: dict | None = None, members: list | None = None) -> dict:
    sp = _spec.car()
    fr = build_car_model(nodes, members)
    F = 1000.0
    sol = fr.solve({"FL_cp": [0, 0, F]},
                   {"RL_cp": (0, 1, 2), "RR_cp": (0, 2), "FR_cp": (2,)})
    u = sol["u"]
    tf = fr.xyz[fr.idx["FL_wc"]][1] - fr.xyz[fr.idx["FR_wc"]][1]
    tr = fr.xyz[fr.idx["RL_wc"]][1] - fr.xyz[fr.idx["RR_wc"]][1]
    tcp = fr.xyz[fr.idx["FL_cp"]][1] - fr.xyz[fr.idx["FR_cp"]][1]
    torque = F * tcp
    twist = (u["FL_wc"][2] - u["FR_wc"][2]) / tf - (u["RL_wc"][2] - u["RR_wc"][2]) / tr
    # bare frame: twist between the damper-top nodes (front vs rear)
    def roll(a, b):
        return (u[a][2] - u[b][2]) / (fr.xyz[fr.idx[a]][1] - fr.xyz[fr.idx[b]][1])
    twist_frame = roll("FL_damper_upper", "FR_damper_upper") - roll("RL_damper_upper", "RR_damper_upper")
    k = torque / math.degrees(twist) / 1e3
    e_tot = sum(m["energy"] for m in sol["members"])
    by_tag = {}
    for m in sol["members"]:
        by_tag[m["tag"]] = by_tag.get(m["tag"], 0.0) + m["energy"] / e_tot
    top = sorted((m for m in sol["members"] if m["check"]), key=lambda m: -m["energy"])[:10]
    # twist distribution along the car: roll angle of left/right frame node pairs vs x
    prof = []
    for n in fr.frame_nodes:
        if n.endswith("L") and n[:-1] + "R" in fr.idx:
            i = fr.idx[n]
            prof.append((float(fr.xyz[i][0]), float(fr.xyz[i][2]), math.degrees(roll(n, n[:-1] + "R")), n[:-1]))
    prof.sort()
    return {"k_knm_per_deg": k, "k_frame_only_knm_per_deg": torque / math.degrees(twist_frame) / 1e3,
            "torque_nm": torque, "twist_deg": math.degrees(twist), "energy_share_by_type": by_tag,
            "top_energy_members": [(m["a"], m["b"], m["tag"], m["energy"] / e_tot) for m in top],
            "twist_profile": prof, "target": sp["chassis"]["target_torsion_knm_per_deg"]}


def torsion_bay_study(n_exact: int = 16, max_len: float = 1.5, min_len: float = 0.25) -> list:
    """Which added brace would stiffen the frame most in torsion. Every pair of frame nodes not yet joined
    (length min_len..max_len) is a candidate secondary tube, added together with its mirror image. Ranked
    first by the strain energy the brace would pick up from the present deformation (EA/L * stretch^2),
    then the best `n_exact` are re-solved exactly. Returns [(node_a, node_b, length_m, new k, gain %)].
    Packaging is NOT checked here: car/frame.py lists the bays that must stay open."""
    from car import frame as cf
    sp = _spec.car()
    ch = sp["chassis"]
    nodes, members = cf.frame_members()
    base = torsion_stiffness(nodes, members)
    fr = build_car_model(nodes, members)
    u = fr.solve({"FL_cp": [0, 0, 1000.0]}, {"RL_cp": (0, 1, 2), "RR_cp": (0, 2), "FR_cp": (2,)})["u"]
    sec = tube_section(ch["secondary_tube"]["od"], ch["secondary_tube"]["wall"])
    E = ch["tube_material"]["E"]
    have = {frozenset((a, b)) for a, b, _ in members}

    def mirror(n):
        return n[:-1] + {"L": "R", "R": "L", "C": "C"}[n[-1]]

    cands = {}
    names = list(nodes)
    for i, a in enumerate(names):
        for b in names[i + 1:]:
            if frozenset((a, b)) in have:
                continue
            d = np.asarray(nodes[b]) - np.asarray(nodes[a])
            L = float(np.linalg.norm(d))
            if not (min_len <= L <= max_len):
                continue
            key = frozenset((frozenset((a, b)), frozenset((mirror(a), mirror(b)))))
            stretch = float((u[b][:3] - u[a][:3]) @ d / L)
            cands[key] = cands.get(key, 0.0) + E * sec["A"] / L * stretch ** 2
    ranked = sorted(cands.items(), key=lambda kv: -kv[1])[:n_exact]
    out = []
    for key, _ in ranked:
        add = [tuple(sorted(pair)) for pair in key]
        k = torsion_stiffness(nodes, members + [(a, b, "secondary_tube") for a, b in add])["k_knm_per_deg"]
        a, b = add[0]
        out.append((a, b, float(np.linalg.norm(np.asarray(nodes[a]) - np.asarray(nodes[b]))), k,
                    100 * (k / base["k_knm_per_deg"] - 1)))
    out.sort(key=lambda r: -r[3])
    return out


def _lumped_masses(fr: Frame, nodes: dict, members: list) -> dict:
    """Node masses (kg) of the lumped model; see the module docstring."""
    sp = _spec.car()
    ch, ms, pt = sp["chassis"], sp["mass"], sp["powertrain"]
    rho = ch["tube_material"]["density"]
    mass = {n: 0.0 for n in fr.names}
    trib = {n: 0.0 for n in nodes}
    for a, b, t in members:
        L = float(np.linalg.norm(np.asarray(nodes[a]) - np.asarray(nodes[b])))
        m = rho * tube_section(ch[t]["od"], ch[t]["wall"])["A"] * L
        mass[a] += m / 2
        mass[b] += m / 2
        trib[a] += L / 2
        trib[b] += L / 2
    frame_mass = sum(mass.values())

    def spread(m, point, k=4, low=None):
        cand = [n for n in nodes if low is None or nodes[n][2] <= low]
        near = sorted(cand, key=lambda n: np.linalg.norm(np.asarray(nodes[n]) - point))[:k]
        for n in near:
            mass[n] += m / k
        return near

    # point masses sit at their own CG height on rigid outriggers (nodes created in build_car_model)
    for name, m in (("M_engine", pt["engine_mass"] + pt["gearbox_mass"]), ("M_occL", ms["driver"]), ("M_occR", ms["driver"])):
        mass[name] += m
    unsprung = 2 * ms["unsprung_front_each"] + 2 * ms["unsprung_rear_each"]
    for c, axle, _ in _CORNERS:
        mass[f"{c}_wc"] += ms[f"unsprung_{axle}_each"]
    total = ms["curb"] + 2 * ms["driver"]                    # two occupants for the structural cases
    rest = total - unsprung - frame_mass - pt["engine_mass"] - pt["gearbox_mass"] - 2 * ms["driver"]
    tsum = sum(trib.values())
    for n in nodes:
        mass[n] += rest * trib[n] / tsum
    return mass


def load_cases(nodes: dict | None = None, members: list | None = None) -> dict:
    from car import frame as cf
    from sim.dynamics import G as g0
    sp = _spec.car()
    ch = sp["chassis"]
    if nodes is None:
        nodes, members = cf.frame_members()
    fr = build_car_model(nodes, members, payload=True)
    mass = _lumped_masses(fr, nodes, members)
    mtot = sum(mass.values())
    cg = sum(mass[n] * fr.xyz[fr.idx[n]] for n in fr.names) / mtot
    cp = {c: fr.xyz[fr.idx[f"{c}_cp"]] for c, _, _ in _CORNERS}
    L = cp["FL"][0] - cp["RL"][0]
    tf, tr = cp["FL"][1] - cp["FR"][1], cp["RL"][1] - cp["RR"][1]
    a = cp["FL"][0] - cg[0]
    b = L - a
    h = cg[2]
    lc = ch["load_cases_g"]
    cases = {"bump": (0.0, 0.0, lc["bump"]), "cornering": (0.0, lc["cornering"], 1.0),
             "braking": (-lc["braking"], 0.0, 1.0),
             "combined_corner_brake": (-lc["combined_corner_brake"][1], lc["combined_corner_brake"][0], 1.0)}
    bias = sp["brakes"]["front_bias"]
    from sim.dynamics import params_from_spec
    p = params_from_spec("car")
    split_f = p.k_roll_f / (p.k_roll_f + p.k_roll_r)
    yield_ = ch["tube_material"]["yield"]
    out = {"mass_model": {"total_kg": mtot, "cg": cg.tolist(), "frame_kg": float(cf.frame_mass())}, "cases": {}}
    for name, (ax, ay, nz) in cases.items():
        # tyre forces in equilibrium with the inertial loads -m*(ax, ay, -nz*g) of the lumped model
        W = mtot * g0 * nz
        fx_tot, fy_tot = mtot * ax * g0, mtot * ay * g0
        dlong = -fx_tot * h / L                              # braking (ax < 0): load to the front
        wf, wr = W * b / L + dlong, W * a / L - dlong
        mroll = fy_tot * h                                   # ay > 0 (left turn): load to the right wheels
        dzf, dzr = mroll * split_f / tf, mroll * (1 - split_f) / tr
        fz = {"FL": wf / 2 - dzf, "FR": wf / 2 + dzf, "RL": wr / 2 - dzr, "RR": wr / 2 + dzr}
        fxw = {"FL": fx_tot * bias / 2, "FR": fx_tot * bias / 2, "RL": fx_tot * (1 - bias) / 2, "RR": fx_tot * (1 - bias) / 2}
        # lateral force per axle by yaw balance, per wheel in proportion to the vertical load
        fyf, fyr = fy_tot * b / L, fy_tot * a / L
        fyw = {"FL": fyf * fz["FL"] / wf, "FR": fyf * fz["FR"] / wf, "RL": fyr * fz["RL"] / wr, "RR": fyr * fz["RR"] / wr}
        loads = {n: np.array([-mass[n] * ax * g0, -mass[n] * ay * g0, -mass[n] * nz * g0]) for n in fr.names if mass[n] > 0}
        for c in fz:
            loads[f"{c}_cp"] = loads.get(f"{c}_cp", np.zeros(3)) + np.array([fxw[c], fyw[c], fz[c]])
        # statically determinate restraint; the reactions are the (small) residual of the hand statics
        sol = fr.solve(loads, {"RL_cp": (0, 1, 2), "RR_cp": (0, 2), "FL_cp": (2,)})
        resid = max(float(np.abs(r[:3]).max()) for r in sol["reactions"].values())
        tubes = [m for m in sol["members"] if m["check"]]
        worst = max(tubes, key=lambda m: m["von_mises"])
        buck = min(tubes, key=lambda m: m["buckling_sf"])
        out["cases"][name] = {
            "accel_g": [ax, ay, nz], "max_von_mises_mpa": worst["von_mises"] / 1e6,
            "yield_sf": yield_ / worst["von_mises"], "worst_member": [worst["a"], worst["b"], worst["tag"]],
            "buckling_sf": buck["buckling_sf"], "buckling_member": [buck["a"], buck["b"], buck["tag"]],
            "residual_reaction_n": resid, "wheel_fz_n": fz,
            "max_deflection_mm": 1e3 * max(float(np.linalg.norm(sol["u"][n][:3])) for n in nodes)}
    out["min_yield_sf"] = min(c["yield_sf"] for c in out["cases"].values())
    out["min_buckling_sf"] = min(c["buckling_sf"] for c in out["cases"].values())
    return out


# ---- RC printed lower arm ---------------------------------------------------------------------------------
def rc_arm_check() -> dict:
    """Front and rear printed lower arms under the drop load.

    Load: targets.drop_g x the weight of the whole car on ONE wheel (conservative reading of "5 g at the
    wheel" for a 1 m drop landing on a corner), vertical at the outer ball joint (the upper link is a
    two-force member and nearly horizontal, so the lower arm takes the vertical load). The damper is
    bottomed, i.e. a rigid support at the damper mount along the damper axis; the hinge pin supports the
    inner end. Beam model: the arm as one beam from the hinge line to the ball joint with the spec
    sim.arm_section (solid rectangle, printed flat so bending stress runs along the layers), solved with
    the frame FEA; analytic check M = F * (overhang beyond the damper mount). Allowable = tensile strength
    x interlayer factor (conservative: applied although the bending stress is in-plane), SF = allowable /
    von Mises. Not covered: hinge-pin lugs, ball-stud boss pull-out, fatigue, print defects.
    """
    from sim.dynamics import G as g0
    sp = _spec.rc()
    pr, sec_s = sp["print"], sp["sim"]["arm_section"]
    F = sp["targets"]["drop_g"] * sp["mass"]["target_total"] * g0
    sec = rect_section(sec_s["width"], sec_s["height"])
    E = pr["E"]
    Gm = E / (2 * (1 + 0.38))                                # PETG Poisson ratio ~0.38 (typ. datasheet)
    allow = pr["tensile_strength"] * pr["interlayer_factor"]
    out = {"load_n": F, "allowable_mpa": allow / 1e6, "section_mm": [sec_s["width"] * 1e3, sec_s["height"] * 1e3]}
    for axle in ("front", "rear"):
        hp = _spec.hardpoints("rc", axle)
        inner = (hp["lca_front_inner"] + hp["lca_rear_inner"]) / 2
        outer, dl, du = hp["lca_outer"], hp["damper_lower"], hp["damper_upper"]
        # project the damper foot onto the beam axis (the foot sits on a lug beside the beam)
        ax = (outer - inner) / np.linalg.norm(outer - inner)
        foot = inner + ((dl - inner) @ ax) * ax
        top = foot + (du - dl)
        fr = Frame({"inner": inner, "foot": foot, "outer": outer, "top": top})
        fr.add("inner", "foot", E, Gm, sec, "arm")
        fr.add("foot", "outer", E, Gm, sec, "arm")
        strut = {"A": sec["A"] * 50, "I": sec["I"] * 1e-3, "J": sec["J"] * 1e-3, "r": 1e-3}   # bottomed damper: axial only
        fr.add("foot", "top", E, Gm, strut, "damper", check=False)
        sol = fr.solve({"outer": [0, 0, F]}, {"inner": (0, 1, 2, 3, 5), "top": (0, 1, 2)})
        vm = max(m["von_mises"] for m in sol["members"] if m["check"])
        overhang = float(np.linalg.norm(outer - foot))
        out[axle] = {"von_mises_mpa": vm / 1e6, "sf": allow / vm, "overhang_mm": overhang * 1e3,
                     "moment_nm_analytic": F * overhang * abs(ax[1]),
                     "tip_deflection_mm": 1e3 * float(np.linalg.norm(sol["u"]["outer"][:3]))}
    out["sf_min"] = min(out["front"]["sf"], out["rear"]["sf"])
    return out


if __name__ == "__main__":
    import json
    if car_frame_available():
        t = torsion_stiffness()
        print(json.dumps({k: v for k, v in t.items() if k != "twist_profile"}, indent=1, default=float))
        for row in t["twist_profile"]:
            print("  x=%6.2f z=%5.2f roll=%8.5f deg  %s" % row)
        for row in torsion_bay_study():
            print("  brace %-5s-%-5s L=%.2f m -> %.2f kN m/deg (+%.1f %%)" % row)
        lc = load_cases()
        print(json.dumps(lc["mass_model"]), lc["min_yield_sf"], lc["min_buckling_sf"])
        for k, v in lc["cases"].items():
            print(k, {a: (round(b, 2) if isinstance(b, float) else b) for a, b in v.items() if a != "wheel_fz_n"})
    print(json.dumps(rc_arm_check(), indent=1, default=float))
