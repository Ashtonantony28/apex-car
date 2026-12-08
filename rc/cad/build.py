"""Build and export the Apex RC mechanical CAD (MODELLED).   python -m rc.cad.build [--no-print] [--no-glb]

Writes
  out/rc/apex_rc.step              the whole assembly (one labelled solid per part instance)
  out/rc/print/<part>.step|.stl    every printed part on its own, in its print orientation, sitting on z = 0
  out/rc/apex_rc.glb               tessellated assembly (per-part meshes, metres)
  out/rc/mass.json                 mass / CG report (same as the audit's)
  rc/BOM-mech.csv                  mechanical bill of materials with estimated Canadian prices
"""
from __future__ import annotations

import argparse
import csv
import json
import time
from collections import Counter

from build123d import Compound, export_step

from apex.spec import ROOT

from . import assembly as A
from . import audit as AU

OUT = ROOT / "out" / "rc"
BOM_CSV = ROOT / "rc" / "BOM-mech.csv"
PETG_CAD_PER_KG = 28.0          # 1 kg PETG spool, CAD (estimate, Canadian retail 2026)
PETG_WASTE = 1.10               # +10 % supports / purge / failed prints

# key -> (description, supplier type, unit price CAD estimate, pack note). ESTIMATES, Canadian hobby retail.
PRICES = {
    "motor": ("540 brushed can motor, 27T class, 3.17 mm shaft", "hobby shop", 18.0, ""),
    "pinion": ("Pinion 30T module 0.6, 3.17 mm bore, set screw", "hobby shop", 8.0, ""),
    "spur": ("Spur 70T module 0.6 (5 mm bore adapter)", "hobby shop", 9.0, ""),
    "servo": ("Standard servo, MG996R class, 25T spline", "online", 15.0, ""),
    "servo_saver": ("Servo saver, 25T (Tamiya 51000 class)", "hobby shop", 8.0, ""),
    "servo_link": ("Short double ball-cup link 15 mm", "hobby shop", 3.0, "from a ball-cup set"),
    "battery": ("2S 7.4 V hardcase shorty LiPo, ~4000 mAh, XT60", "hobby shop", 40.0, ""),
    "gear_diff": ("1:10 bevel gear diff, 40T ring / 15T pinion, mod 0.8", "online", 25.0, "pinion included"),
    "dogbone": ("Dogbone 5 mm with cross pins (rear)", "online", 5.0, "pair ~$10"),
    "axle": ("5 mm wheel axles / CVD stubs", "online", 3.0, ""),
    "outdrive_cup": ("Outdrive cup 5 mm bore, 2 mm pin", "online", 3.0, ""),
    "propshaft": ("Centre propshaft 4 mm with pinned ends", "online", 6.0, ""),
    "spur_shaft": ("5 mm steel shaft (spur / centre)", "online", 2.0, ""),
    "wheel": ("Touring wheel 52 mm, 12 mm hex (set of 4 with tyres)", "hobby shop", 7.5, "set $30 incl. tyres"),
    "tyre": ("Touring tyre 65 x 26 mm, foam insert", "hobby shop", 0.0, "in the wheel set"),
    "hex": ("12 mm aluminium hex hubs with pins", "online", 2.0, "set of 4 $8"),
    "wheel_nut": ("M4 serrated flange nut", "online", 1.0, "pack of 4 $4"),
    "bearing_5x10x4": ("Ball bearing 5x10x4 (MR105ZZ)", "online", 1.0, "pack of 12 $12"),
    "bearing_10x15x4": ("Ball bearing 10x15x4 (6700ZZ)", "online", 2.5, "pair $5"),
    "damper": ("Mini oil coil-over damper, ~45 mm eye to eye", "hobby shop", 7.0, "set of 4 $28"),
    "ball_stud": ("M3 ball stud, 5 mm ball", "online", 0.45, "26 for ~$12"),
    "ball_cup": ("5 mm ball cup, M3 thread", "online", 0.4, "set ~$6"),
    "turnbuckle": ("M3 turnbuckle rod, L/R thread", "online", 2.0, "4 for $8"),
    "hinge_pin": ("3 mm hinge pin (cut from rod) + e-clips", "online", 0.9, "rod + clips ~$7"),
    "m3_screw": ("M3 socket / countersunk screw, assorted lengths", "online", 0.12, "kit ~$15"),
    "m3_nut": ("M3 hex nut", "online", 0.05, "in the screw kit"),
    "standoff": ("M3 x 12 nylon standoff", "online", 0.3, "pack ~$3"),
    "body_post": ("6 mm nylon body post", "hobby shop", 0.6, "set with clips ~$5"),
    "body_clip": ("Body R-clip", "hobby shop", 0.2, "in the post set"),
    "battery_strap": ("Hook-and-loop battery strap 19 mm", "online", 2.0, "pair $4"),
    "bumper_foam": ("Front bumper foam (EVA)", "hobby shop", 3.0, ""),
    "magnet": ("Neodymium magnet 3 x 2 mm", "online", 1.0, "pair $2"),
    "hall": ("Hall sensor (wired to the board)", "ECAD BOM", 0.0, "costed in the ECAD BOM"),
    "xt60": ("XT60 connector half (battery side male, board pigtail female)", "hobby shop", 1.5, "pair ~$3"),
    "fan30": ("30 x 30 x 10 mm 6 V cooling fan (ESC fan class), on J12", "hobby shop", 8.0, "rc/ecad parts.yaml fan"),
}


def bom_rows(insts, mass):
    n = Counter(it.bom for it in insts if it.bom)
    rows = []
    for key, qty in sorted(n.items()):
        desc, sup, unit, note = PRICES.get(key, (key, "?", 0.0, "not priced"))
        rows.append({"item": key, "description": desc, "qty": qty, "unit_cad_est": f"{unit:.2f}",
                     "total_cad_est": f"{unit * qty:.2f}", "source": sup, "note": note})
    printed = [it for it in insts if it.printed]
    kg = mass["printed_kg_as_printed"] * PETG_WASTE
    rows.append({"item": "petg", "description": f"PETG filament for {len(printed)} printed parts ({mass['infill_factor']:.2f} "
                 "infill factor, +10 % waste)", "qty": f"{kg:.3f} kg", "unit_cad_est": f"{PETG_CAD_PER_KG:.2f}/kg",
                 "total_cad_est": f"{kg * PETG_CAD_PER_KG:.2f}", "source": "online", "note": "from out/rc/mass.json"})
    return rows


def write_bom(rows):
    total = sum(float(r["total_cad_est"]) for r in rows)
    with open(BOM_CSV, "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=list(rows[0].keys()))
        w.writeheader()
        w.writerows(rows)
        w.writerow({"item": "TOTAL", "description": "ESTIMATED total, CAD, excl. tax/shipping and the electronics "
                    "(ECAD BOM)", "qty": "", "unit_cad_est": "", "total_cad_est": f"{total:.2f}", "source": "",
                    "note": "all prices are estimates"})
    return total


def export_print(insts):
    from .tess import triangulate, write_stl
    d = OUT / "print"
    d.mkdir(parents=True, exist_ok=True)
    names = []
    for it in insts:
        if not it.printed:
            continue
        s = AU.print_shape(it)
        export_step(s, str(d / f"{it.name}.step"))
        write_stl(triangulate(s, 0.02, 0.2, refine=False), d / f"{it.name}.stl")
        names.append(it.name)
    return names


def export_glb(insts):
    from .tess import triangulate, write_glb
    meshes = {it.name: triangulate(it.shape, 0.05, 0.3, refine=False) for it in insts}
    return write_glb(meshes, OUT / "apex_rc.glb", quantize=True)


def main(argv=None):
    ap = argparse.ArgumentParser()
    ap.add_argument("--no-print", action="store_true")
    ap.add_argument("--no-glb", action="store_true")
    a = ap.parse_args(argv)
    t0 = time.time()
    OUT.mkdir(parents=True, exist_ok=True)
    insts = A.build_all()
    print(f"{len(insts)} part instances ({sum(i.printed for i in insts)} printed) in {time.time() - t0:.0f} s")
    asm = Compound(children=[it.shape for it in insts], label="apex_rc")
    for it, ch in zip(insts, asm.children):
        ch.label = it.name
    export_step(asm, str(OUT / "apex_rc.step"))
    print("STEP:", OUT / "apex_rc.step")
    if not a.no_print:
        print("print parts:", len(export_print(insts)), "->", OUT / "print")
    if not a.no_glb:
        export_glb(insts)
        print("GLB:", OUT / "apex_rc.glb")
    mass = AU.massprops(insts)
    (OUT / "mass.json").write_text(json.dumps(mass, indent=1))
    total = write_bom(bom_rows(insts, mass))
    print(f"mass {mass['total_kg']} kg (target {mass['target_kg']}), BOM est. CAD {total:.2f} -> {BOM_CSV}")
    print(f"done in {time.time() - t0:.0f} s (MODELLED)")


if __name__ == "__main__":
    main()
