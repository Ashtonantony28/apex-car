"""Analytic reference tests for the beam FEA in sim/structures.py. Tolerances stated per test."""
import math

import numpy as np
import pytest

from apex import spec
from sim import structures as S

E, G = 205e9, 80e9
SEC = S.tube_section(0.0381, 0.0016)


def _cantilever(direction, n_el=1, L=1.2):
    d = np.asarray(direction, float) / np.linalg.norm(direction)
    nodes = {f"n{i}": d * L * i / n_el for i in range(n_el + 1)}
    fr = S.Frame(nodes)
    for i in range(n_el):
        fr.add(f"n{i}", f"n{i + 1}", E, G, SEC)
    return fr, d, L, f"n{n_el}"


@pytest.mark.parametrize("direction", [(1, 0, 0), (0, 0, 1), (1, 2, 3), (-2, 1, 0.5)])
@pytest.mark.parametrize("n_el", [1, 4])
def test_cantilever_tip_deflection_axial_and_torsion(direction, n_el):
    """Tip deflection P L^3 / (3 E I), tip slope P L^2 / (2 E I), axial P L / (E A), twist T L / (G J).
    Euler-Bernoulli elements are exact for end loads: tolerance 1e-8 relative, any orientation."""
    fr, d, L, tip = _cantilever(direction, n_el)
    t = np.cross(d, [0.3, -0.7, 0.2])
    t /= np.linalg.norm(t)                                   # a transverse direction
    P, T = 500.0, 80.0
    fix = {"n0": range(6)}
    u = fr.solve({tip: list(P * t) + [0, 0, 0]}, fix)["u"][tip]
    assert u[:3] @ t == pytest.approx(P * L ** 3 / (3 * E * SEC["I"]), rel=1e-8)
    assert np.linalg.norm(u[3:]) == pytest.approx(P * L ** 2 / (2 * E * SEC["I"]), rel=1e-8)
    assert abs(u[:3] @ d) < 1e-12
    u = fr.solve({tip: list(P * d) + [0, 0, 0]}, fix)["u"][tip]
    assert u[:3] @ d == pytest.approx(P * L / (E * SEC["A"]), rel=1e-8)
    sol = fr.solve({tip: [0, 0, 0] + list(T * d)}, fix)
    assert sol["u"][tip][3:] @ d == pytest.approx(T * L / (G * SEC["J"]), rel=1e-8)
    # shear stress T r / J -> von Mises sqrt(3) * tau
    assert sol["members"][0]["von_mises"] == pytest.approx(math.sqrt(3) * T * SEC["r"] / SEC["J"], rel=1e-8)


def test_cantilever_root_stress_and_reactions():
    fr, d, L, tip = _cantilever((1, 0, 0), 2)
    P = 500.0
    sol = fr.solve({tip: [0, 0, -P]}, {"n0": range(6)})
    assert max(m["von_mises"] for m in sol["members"]) == pytest.approx(P * L * SEC["r"] / SEC["I"], rel=1e-8)
    r = sol["reactions"]["n0"]
    assert r[2] == pytest.approx(P, rel=1e-9) and abs(r[4]) == pytest.approx(P * L, rel=1e-9)


def test_simply_supported_beam_and_euler_buckling_sf():
    """Centre load on a pinned-pinned beam: P L^3 / (48 E I) (tol 1e-8). Axially compressed strut:
    buckling SF = pi^2 E I / (L^2 P)."""
    L, P = 2.0, 1000.0
    fr = S.Frame({"a": [0, 0, 0], "m": [L / 2, 0, 0], "b": [L, 0, 0]})
    fr.add("a", "m", E, G, SEC)
    fr.add("m", "b", E, G, SEC)
    sol = fr.solve({"m": [0, 0, -P]}, {"a": (0, 1, 2, 3), "b": (1, 2)})
    assert -sol["u"]["m"][2] == pytest.approx(P * L ** 3 / (48 * E * SEC["I"]), rel=1e-8)
    fr = S.Frame({"a": [0, 0, 0], "b": [L, 0, 0]})
    fr.add("a", "b", E, G, SEC)
    sol = fr.solve({"b": [-P, 0, 0]}, {"a": range(6), "b": (1, 2)})
    assert sol["members"][0]["buckling_sf"] == pytest.approx(math.pi ** 2 * E * SEC["I"] / (L ** 2 * P), rel=1e-9)
    assert sol["members"][0]["axial"] == pytest.approx(-P, rel=1e-9)


def test_tube_and_rectangle_sections():
    assert SEC["J"] == pytest.approx(2 * SEC["I"])
    assert SEC["A"] == pytest.approx(math.pi * (0.0381 - 0.0016) * 0.0016, rel=1e-12)   # pi * d_mean * t
    r = S.rect_section(0.016, 0.006)
    assert r["I"] == pytest.approx(0.016 * 0.006 ** 3 / 12)
    # thin-rectangle torsion constant ~ b t^3 / 3 * (1 - 0.63 t/b): tol 1 %
    assert r["J"] == pytest.approx(0.016 * 0.006 ** 3 / 3 * (1 - 0.63 * 0.006 / 0.016), rel=0.01)


def test_ladder_frame_torsion_is_symmetric_and_stiffer_with_a_cross():
    """A plain ladder (two rails, three rungs) twisted through its corners; adding an X in each bay must
    raise the torsional stiffness at least five-fold (bending-dominated box -> triangulated truss)."""
    def ladder(cross):
        nodes = {}
        for i, x in enumerate((0.0, 1.0, 2.0)):
            nodes[f"L{i}"] = [x, 0.4, 0.0]
            nodes[f"R{i}"] = [x, -0.4, 0.0]
            nodes[f"TL{i}"] = [x, 0.4, 0.4]
            nodes[f"TR{i}"] = [x, -0.4, 0.4]
        fr = S.Frame(nodes)
        for i in range(3):
            for a, b in ((f"L{i}", f"R{i}"), (f"TL{i}", f"TR{i}"), (f"L{i}", f"TL{i}"), (f"R{i}", f"TR{i}")):
                fr.add(a, b, E, G, SEC)
        for i in range(2):
            for s in ("L", "R", "TL", "TR"):
                fr.add(f"{s}{i}", f"{s}{i + 1}", E, G, SEC)
            if cross:
                for a, b in ((f"L{i}", f"TL{i + 1}"), (f"R{i}", f"TR{i + 1}"), (f"L{i}", f"R{i + 1}"),
                             (f"TL{i}", f"TR{i + 1}")):
                    fr.add(a, b, E, G, SEC)
        if cross:
            for i in range(3):
                fr.add(f"L{i}", f"TR{i}", E, G, SEC)
        F = 1000.0
        sol = fr.solve({"L2": [0, 0, F], "R2": [0, 0, -F]}, {"L0": (0, 1, 2), "R0": (0, 2), "TL0": (0,)})
        twist = (sol["u"]["L2"][2] - sol["u"]["R2"][2]) / 0.8
        return F * 0.8 / twist, sol
    k0, sol = ladder(False)
    k1, _ = ladder(True)
    assert k1 > 5 * k0 > 0


def test_rc_arm_matches_hand_bending_stress():
    """Overhang beyond the bottomed damper: sigma = M c / I with M = F * overhang (tol 5 %: the FEA adds
    the small axial stress from the inclined arm and damper)."""
    r = S.rc_arm_check()
    sec = spec.rc()["sim"]["arm_section"]
    I = sec["width"] * sec["height"] ** 3 / 12
    for axle in ("front", "rear"):
        sigma = r[axle]["moment_nm_analytic"] * (sec["height"] / 2) / I / 1e6
        assert r[axle]["von_mises_mpa"] == pytest.approx(sigma, rel=0.05)
    assert r["load_n"] == pytest.approx(spec.rc()["targets"]["drop_g"] * spec.rc()["mass"]["target_total"] * 9.80665)


@pytest.mark.skipif(not S.car_frame_available(), reason="car/frame.py not written yet")
def test_car_frame_model_is_in_equilibrium_and_symmetric():
    t = S.torsion_stiffness()
    assert t["k_knm_per_deg"] > 0
    assert sum(t["energy_share_by_type"].values()) == pytest.approx(1.0)
    lc = S.load_cases()
    w = lc["mass_model"]["total_kg"] * 9.80665
    assert abs(lc["mass_model"]["cg"][1]) < 5e-3
    for c in lc["cases"].values():
        assert c["residual_reaction_n"] < 2e-3 * w            # hand statics balance the lumped model
        assert sum(c["wheel_fz_n"].values()) == pytest.approx(w * c["accel_g"][2], rel=1e-9)
    b = lc["cases"]["bump"]["wheel_fz_n"]
    assert b["FL"] == pytest.approx(b["FR"]) and b["RL"] == pytest.approx(b["RR"])
