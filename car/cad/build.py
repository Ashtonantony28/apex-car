"""Build the Apex GT CAD deliverables: `python -m car.cad.build [--no-step] [--no-glb]`.

Writes (all MODELLED, nothing measured):
    out/car/step/apex_gt.step            the whole car at static ride height, one labelled solid per part
    out/car/step/<key part>.step         frame, body panels, front-left corner, rear-left corner, powertrain, interior
    out/car/apex_gt.glb                  one mesh per render material, metres (glTF root rotated z-up -> y-up)
    out/car/mass.json                    mass and CG by system from solid volume x material density, bought-in
                                         items at their stated mass, plus the lumped items of params.LUMPED,
                                         compared with spec mass.curb and mass.front_share (no tuning)
"""
from __future__ import annotations

import argparse
import json
import sys
import time

import numpy as np

from apex import spec as apex_spec
from car.cad import params as P
from car.cad import util as U

STEP_DIR = U.OUT / "step"


def part_mass(part) -> float:
    """kg: stated mass for bought-in / simplified items, else solid volume x material density."""
    if part.mass_override is not None:
        return float(part.mass_override)
    return part.shape.volume * 1e-9 * P.MATERIALS[part.material][0]


def mass_report(parts=None) -> dict:
    from car.cad import assembly as A
    c = apex_spec.car()
    parts = list(A.parts()) if parts is None else parts
    rows = []
    for p in parts:
        cg = p.shape.center()
        rows.append((p.name, p.system, part_mass(p), np.array([cg.X, cg.Y, cg.Z]), p.mass_override is not None))
    # engine: the spec dressed mass replaces the sum of its solids (which lack pistons, rods, valves, fluids,
    # alternator, harness: hidden or not modelled), placed at the CG of the solids
    eng = [r for r in rows if r[0].startswith("engine/")]
    eng_cad = sum(r[2] for r in eng)
    eng_cg = sum(r[2] * r[3] for r in eng) / eng_cad
    eng_spec = c["powertrain"]["engine_mass"]
    rows = [r for r in rows if not r[0].startswith("engine/")]
    rows.append(("engine (spec dressed mass at the CG of its CAD solids)", "powertrain", eng_spec, eng_cg, True))
    lumped = []
    tank = [p for p in parts if p.name.endswith("/fuel_tank")][0]
    tc = tank.shape.center()
    fuel_l = tank.shape.volume * 1e-6 * P.TANK_USABLE
    fuel = fuel_l * 1e-3 * P.FUEL_DENSITY * P.FUEL_FILL
    lumped.append({"item": f"fuel, {P.FUEL_FILL:.0%} of {fuel_l:.1f} l usable", "mass_kg": round(fuel, 2),
                   "at_mm": [round(tc.X), round(tc.Y), round(tc.Z)], "basis": "tank solid volume x usable share x petrol density"})
    rows.append(("lumped/fuel", "fluids+lumped", fuel, np.array([tc.X, tc.Y, tc.Z]), True))
    for name, m, at, why in P.LUMPED:
        lumped.append({"item": name, "mass_kg": m, "at_mm": list(at), "basis": why})
        rows.append((f"lumped/{name}", "fluids+lumped", m, np.array(at, float), True))
    total = sum(r[2] for r in rows)
    cg = sum(r[2] * r[3] for r in rows) / total
    wb = c["dimensions"]["wheelbase"] * U.MM
    front = 1.0 + cg[0] / wb                                    # origin under the front axle, x forward
    systems = {}
    for name, system, m, at, _ in rows:
        s = systems.setdefault(system, {"mass_kg": 0.0, "mx": np.zeros(3), "parts": 0})
        s["mass_kg"] += m
        s["mx"] += m * at
        s["parts"] += 1
    by_system = {k: {"mass_kg": round(v["mass_kg"], 2), "parts": v["parts"], "cg_mm": [round(x, 1) for x in v["mx"] / v["mass_kg"]]}
                 for k, v in sorted(systems.items(), key=lambda kv: -kv[1]["mass_kg"])}
    unsprung = {}
    for tag in ("FL", "FR", "RL", "RR"):
        whole = sum(r[2] for r in rows if r[0].startswith(tag + "/") and "/half_shaft" not in r[0])
        unsprung[tag] = round(whole, 2)
    heavy = sorted(rows, key=lambda r: -r[2])[:25]
    spec_curb, spec_front, spec_h = c["mass"]["curb"], c["mass"]["front_share"], c["mass"]["cg_height"] * U.MM
    return {
        "modelled": True,
        "basis": "solid volume x material density (params.MATERIALS); bought-in items at stated mass; engine at spec dressed "
                 "mass; items without solids lumped (params.LUMPED). Nothing is tuned to the target.",
        "total_kg": round(total, 1), "spec_curb_kg": spec_curb, "delta_kg": round(total - spec_curb, 1),
        "delta_pct": round(100 * (total / spec_curb - 1), 1),
        "cg_mm": [round(x, 1) for x in cg], "front_share": round(front, 4), "spec_front_share": spec_front,
        "cg_height_mm": round(cg[2], 1), "spec_cg_height_mm": spec_h,
        "by_system": by_system,
        "engine": {"spec_dressed_kg": eng_spec, "cad_solids_kg": round(eng_cad, 1), "cg_mm": [round(x, 1) for x in eng_cg]},
        "corner_assemblies_kg": {"note": "everything in the corner assembly incl. both arms, coil-over and links (the spec unsprung "
                                         "mass counts half the arms and links)", **unsprung,
                                 "spec_unsprung_front_each": c["mass"]["unsprung_front_each"],
                                 "spec_unsprung_rear_each": c["mass"]["unsprung_rear_each"]},
        "lumped": lumped,
        "stated_mass_parts": sorted([{"part": r[0], "mass_kg": round(r[2], 2)} for r in rows if r[4] and not r[0].startswith("lumped/")],
                                    key=lambda d: -d["mass_kg"]),
        "heaviest": [{"part": r[0], "mass_kg": round(r[2], 2)} for r in heavy],
        "materials": {k: v[0] for k, v in P.MATERIALS.items()},
    }


def _compound(parts, label: str):
    from build123d import Compound
    kids = []
    for p in parts:
        s = p.shape.solids()[0] if len(p.shape.solids()) == 1 else p.shape
        s = s.moved(__import__("build123d").Location())          # shallow copy so the label does not leak
        s.label = p.name.replace("/", "__")
        kids.append(s)
    return Compound(label=label, children=kids)


def export_step_files(parts) -> dict:
    from build123d import export_step
    STEP_DIR.mkdir(parents=True, exist_ok=True)
    groups = {
        "apex_gt": lambda p: True,
        "frame": lambda p: p.name.startswith("frame/"),
        "body_panels": lambda p: p.name.startswith("body/"),
        "corner_front_left": lambda p: p.name.startswith(("FL/", "arb_front/")),
        "corner_rear_left": lambda p: p.name.startswith(("RL/", "arb_rear/")),
        "powertrain": lambda p: p.system == "powertrain",
        "interior_steering": lambda p: p.system in ("interior", "steering"),
    }
    out = {}
    for name, pred in groups.items():
        sel = [p for p in parts if pred(p)]
        t = time.time()
        f = STEP_DIR / f"{name}.step"
        export_step(_compound(sel, name), f)
        out[name] = {"file": str(f.relative_to(U.ROOT)), "parts": len(sel), "MB": round(f.stat().st_size / 1e6, 1)}
        print(f"step {name}: {len(sel)} parts, {out[name]['MB']} MB, {time.time() - t:.0f} s", flush=True)
    return out


def export_glb(parts):
    """One glb of the whole car (metres, car frame), meshes merged per render material."""
    from car.cad import render as R
    U.redline_path()
    from cad.tess import merge, write_glb
    by = {}
    for p in parts:
        by.setdefault(R.render_material(p), []).append(R.part_mesh(p))
    f = U.OUT / "apex_gt.glb"
    meshes = {mat: merge(ms) for mat, ms in by.items()}
    write_glb(meshes, f, quantize=False)
    return {"file": str(f.relative_to(U.ROOT)), "meshes": len(meshes), "triangles": int(sum(m.n_tri for m in meshes.values())),
            "MB": round(f.stat().st_size / 1e6, 1)}


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("--no-step", action="store_true")
    ap.add_argument("--no-glb", action="store_true")
    a = ap.parse_args(argv)
    from car.cad import assembly as A
    t = time.time()
    parts = list(A.parts())
    print(f"{len(parts)} parts built in {time.time() - t:.0f} s", flush=True)
    U.OUT.mkdir(parents=True, exist_ok=True)
    rep = mass_report(parts)
    rep["part_count"] = len(parts)
    if not a.no_step:
        rep["step"] = export_step_files(parts)
    if not a.no_glb:
        rep["glb"] = export_glb(parts)
    (U.OUT / "mass.json").write_text(json.dumps(rep, indent=1))
    print(json.dumps({k: rep[k] for k in ("part_count", "total_kg", "spec_curb_kg", "delta_pct", "cg_mm", "front_share",
                                          "spec_front_share", "by_system", "engine")}, indent=1))
    return 0


if __name__ == "__main__":
    sys.exit(main())
