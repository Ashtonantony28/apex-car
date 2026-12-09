"""Writes docs/CAR-CAD.md from out/car/audit.json (+ out/car/mass.json and out/sim/summary.json when present).

Called by `python -m car.cad.audit` after a full audit; `python -m car.cad.report` rewrites the page from the
existing JSON. Every number in the page is MODELLED.
"""
from __future__ import annotations

import json
import sys

from car.cad import util as U

DOC = U.ROOT / "docs" / "CAR-CAD.md"

INTRO = """# Apex GT: full-size car CAD

Everything on this page is **modelled**: there is no physical car and nothing is measured (CLAUDE.md rule 5).
Geometry comes from `spec/car.yaml` through `apex.spec`; packaging constants live in `car/cad/params.py` and
`car/layout.py`, each with its reason. Frames, units and corner order follow ADR 0001 (CAD in mm, x forward,
y left, z up, origin on the ground under the front axle).

## Verify

```
python -m car.cad.audit            # interference, contact graph, swept wheels, solids; non-zero exit on failure
python -m car.cad.build            # STEP + GLB + out/car/mass.json
python -m car.cad.render           # out/car/renders/*.png (1920 x 1200)
pytest -q tests/test_car_frame.py tests/test_car_body.py tests/test_car_pose.py tests/test_car_corner.py
python -m sim.report               # spaceframe torsion (frame data are shared with the FEA)
```

## What is in the model

| Module | Content |
|---|---|
| `car/frame.py`, `car/cad/framecad.py` | Spaceframe: node/member data shared with the FEA; tubes mitred and coped at every node |
| `car/cad/suspension.py` | Four double-wishbone corners (upright, hub, bearing, vented disc, caliper, wishbones with bushes and ball joints, coil-over, tie rod / toe link), anti-roll bars with drop links, CV half-shafts; `build(steer, bumps)` poses everything with `sim.kinematics.corner_pose` |
| `car/cad/steering.py` | Rack, pinion, gaiters, three-joint column under the dash bar, wheel |
| `car/cad/engine.py` | Redline I4 imported from `redline-engine` (env `REDLINE_ENGINE_ROOT`), never copied |
| `car/cad/driveline.py` | Back-plate, bellhousing, 6-speed gearbox, mounts, propshaft with two UJs, LSD unit, inner CVs |
| `car/cad/ancillaries.py` | Radiator, fan, hoses, exhaust (cat, muffler, tailpipes), fuel tank, battery, floor, pedal box |
| `car/cad/interior.py` | Bucket seats at the H-point on rails, dash with binnacle, tunnel panels, gear lever |
| `car/cad/body.py` | One lofted B-spline skin split into panels along shut lines, glass, lamp lenses, mirrors, diffuser, panel posts to the frame |
| `car/cad/assembly.py` | `parts(steer, bumps, body)`: the flat part list used by audit, build and render |

Moving parts: every left-corner solid is built once at static ride height and carries a motion group (fixed,
upright, lower arm, upper arm, link). A pose moves the upright by the kinematics solution, rotates each arm
about its inner axis, and re-places the constant-length links between their solved end points; the right side
is the mirror image at the mirrored rack travel. Ball joints are balls in spherical sockets with a
{fit} mm fit so a posed assembly never overlaps itself.

Packaging decisions that came out of the audit (constants and reasons in `car/cad/params.py`):

- **Cranked front wishbones.** With the ball joints inside the 17 in rim, a straight leg is crossed by the inboard
  rim flange and tyre sidewall at full lock. The front lower rear leg and both front upper legs therefore leave
  the ball joint through the corridor the swept wheel leaves free (`ARM_VIA`); the upper wishbone is a Y: a
  stem that passes behind the damper body, then a fork inboard of it.
- **Plunging inner CV joints.** The half-shaft has a fixed length, so the inner joint centre slides -5.1 .. +2.6 mm
  along the diff output axis over the wheel travel. The inner housing is a tripod-style cup with a cylindrical
  bore (`CV_PLUNGE`), and the inner boot is rebuilt per pose between the housing rim and the shaft.
- **Caliper inside the spoke dish.** The outboard inner corner of each caliper body carries a 45 deg relief
  (`CALIPER_NOSE_CHAMFER`) so it clears the spokes where the dish falls to the wheel pad.
- **Rack ends.** The inner tie-rod sockets are short enough to stay 5 mm outside the rack housing at full lock.
- **Anti-roll bar drop links** stand on the lower wishbones, so the bar arms are solved for the wishbone angle at
  the actual rack travel, not only the wheel travel.
"""


def _table(head, rows) -> str:
    out = ["| " + " | ".join(head) + " |", "|" + "---|" * len(head)]
    out += ["| " + " | ".join(str(c) for c in r) + " |" for r in rows]
    return "\n".join(out)


def text(rep: dict) -> str:
    from car.cad import params as P
    t = rep["tolerances"]
    s = [INTRO.replace("{fit}", f"{P.CONTACT_FIT:g}")]
    s.append("## Audit result (`python -m car.cad.audit`)\n")
    s.append(f"**{'PASS' if rep['pass'] else 'FAIL'}**: {rep['parts']} parts, {rep['solids']} solids, {rep['seconds']} s."
             + ("" if rep["pass"] else " Failures: " + "; ".join(rep["failures"]) + ".") + "\n")
    st = rep["static"]
    rows = [
        ("Invalid solids (`is_valid`)", len(rep["invalid"]), "0"),
        ("Bare-box placeholders (six planar faces)", len(rep["placeholder_boxes"]), "0"),
        (f"Static clashes (common volume > {t['clash_mm3']:g} mm^3)", len(st["clashes"]), "0"),
        ("Allow-listed overlaps", len(st["allowed"]), "listed with reason"),
        ("Solids enclosed in another solid", len(st["enclosed"]), "0"),
        (f"Floating parts (no contact chain to the frame, gap tolerance {t['contact_gap_mm']:g} mm)", len(rep["floating"]), "0"),
        ("Pairs the kernel could not evaluate", len(st["errors"]), "0"),
    ]
    for k, v in rep.get("extreme", {}).items():
        rows.append((f"Clashes at pose `{k}`", len(v["clashes"]) + len(v["errors"]), "0"))
    s.append(_table(("Check", "Result", "Required"), rows))
    s.append(f"\nCandidate pairs examined exactly at static: {st['near_pairs']} (contacts found: {st['contacts']}). "
             f"Of these, {st.get('delegated_engine_pairs', 0)} pairs lie wholly inside the imported Redline engine: they count "
             "for the contact graph but their fits are audited in redline-engine, not here.\n")
    if rep.get("methods"):
        s.append(f"Method. Default: {rep['methods']['default']}. Skin against skin ({rep.get('static_skin_pairs', 0)} pairs): "
                 f"{rep['methods']['skin_x_skin']}; the exact boolean of two long spline panels takes minutes per pair.\n")
    if st["clashes"]:
        s.append("### Open clashes\n")
        s.append(_table(("A", "B", "mm^3"), [(c["a"], c["b"], c["volume_mm3"]) for c in st["clashes"][:60]]) + "\n")
    if st["allowed"]:
        s.append("### Allow-listed overlaps\n")
        s.append(_table(("A", "B", "mm^3", "Reason"), [(c["a"], c["b"], c["volume_mm3"], c["reason"]) for c in st["allowed"]]) + "\n")
    if rep["floating"]:
        s.append("### Floating parts\n\n" + ", ".join(f"`{n}`" for n in rep["floating"]) + "\n")
    s.append("### Parts by system\n")
    s.append(_table(("System", "Parts"), sorted(rep["parts_by_system"].items(), key=lambda kv: -kv[1])) + "\n")
    if "swept" in rep:
        s.append("### Swept wheel clearance\n")
        s.append("Tyre envelope (the tyre profile without tread grooves) and rim of each wheel over the full grid of rack "
                 "travel x wheel travel (front: 9 x 7 poses, rear: 7 poses), against everything that does not turn with that "
                 f"wheel. Required: {t['arch_min_mm']:g} mm to the body, {t['sweep_min_mm']:g} mm to anything else.\n")
        rows = []
        for k, v in sorted(rep["swept"]["worst"].items()):
            need = t["arch_min_mm"] if k == "tyre:body" else t["sweep_min_mm"]
            rows.append((k.replace(":", " to "), v["clearance_mm"], need, v["corner"], f"`{v['part']}`", v["steer_mm"], v["bump_mm"]))
        s.append(_table(("Pair", "Min clearance mm", "Required mm", "Corner", "Nearest part", "Rack mm", "Wheel travel mm"), rows) + "\n")
    f = rep["frame"]
    s.append("## Spaceframe\n")
    line = f"{f['nodes']} nodes, {f['members']} members, {f['tube_mass_kg']} kg of tube (line model), {f['crossing_members']} members crossing between nodes."
    sim = U.ROOT / "out" / "sim" / "summary.json"
    if sim.exists():
        try:
            tq = json.loads(sim.read_text())["car"]["torsion"]
            line += f" Torsional stiffness hub to hub (FEA, `python -m sim.report`): {tq['k_knm_per_deg']:.2f} kN m/deg against a target of {tq['target']:g}."
        except (KeyError, ValueError):
            pass
    s.append(line + "\n")
    mj = U.OUT / "mass.json"
    if mj.exists():
        m = json.loads(mj.read_text())
        s.append("## Mass and CG (`python -m car.cad.build`, out/car/mass.json)\n")
        s.append(m["basis"] + "\n")
        s.append(_table(("Quantity", "CAD roll-up", "Spec"), [
            ("Curb mass kg", m["total_kg"], f"{m['spec_curb_kg']:g} ({m['delta_pct']:+.1f} %)"),
            ("Front axle share", f"{100 * m['front_share']:.1f} %", f"{100 * m['spec_front_share']:.0f} %"),
            ("CG height mm", m["cg_height_mm"], f"{m['spec_cg_height_mm']:g}"),
            ("CG x, y mm", f"{m['cg_mm'][0]}, {m['cg_mm'][1]}", ""),
        ]) + "\n")
        s.append(_table(("System", "Mass kg", "Parts", "CG x mm", "CG z mm"),
                        [(k, v["mass_kg"], v["parts"], v["cg_mm"][0], v["cg_mm"][2]) for k, v in m["by_system"].items()]) + "\n")
        s.append("Lumped items without solids (estimates, not tuned):\n")
        s.append(_table(("Item", "kg", "Basis"), [(d["item"], d["mass_kg"], d["basis"]) for d in m["lumped"]]) + "\n")
        e = m["engine"]
        s.append(f"The engine counts at its spec dressed mass ({e['spec_dressed_kg']:g} kg); its visible CAD solids alone sum to "
                 f"{e['cad_solids_kg']} kg at material density.\n")
    rd = U.OUT / "renders"
    if rd.exists():
        s.append("## Renders\n\n`out/car/renders/` (not committed): " + ", ".join(f"`{p.name}`" for p in sorted(rd.glob("*.png"))) + "\n")
    s.append(GAPS)
    return "\n".join(s)


GAPS = """## Known gaps

- The body skin is a single 2.5 mm surface per panel: no inner panels, returns, hinges, latches or seals (their
  mass is a lumped estimate in the roll-up). Panels are carried on tubular posts from the frame.
- No wiring, brake lines, fuel lines, wipers or heater in the CAD.
- The Redline engine has no cam cover or alternator model; pistons, rods and valves are hidden, not removed.
- Lamp lenses are bonded sections of the skin; there are no lamp units behind them.
- Swept checks use a 9 x 7 grid of poses, not a continuous sweep.
- Rubber parts are rigid solids: the outer CV boots turn with the shaft, the rack gaiters and inner CV boots are
  rebuilt at each pose rather than deformed. Bushes carry no deflection.
- The cranked wishbone legs are sized by section stiffness only (24 mm solid bar ~ 28 x 2.5 tube); no arm FEA.
"""


def write_docs(rep: dict) -> None:
    DOC.write_text(text(rep))


if __name__ == "__main__":
    write_docs(json.loads((U.OUT / "audit.json").read_text()))
    print("wrote", DOC)
    sys.exit(0)
