"""Redline 2.0 L I4 placed in the car. The solids come from the Redline repository's own `cad` package
(imported through util.redline_path(), never copied): every static, crank and cam instance of its assembly at
a fixed crank angle, without the reciprocating and per-valve hardware that cannot be seen or touched from
outside (pistons, rods, valves, springs, seats, guides, liners). Those are covered by Redline's own audit.

The located instances are cached as one BREP compound plus a JSON index (name, material) in the same order.
Engine frame -> car frame: half a turn about z (belt end forward, intake left, exhaust right), see
car.layout.engine_to_car.
"""
from __future__ import annotations

import json
import sys

from build123d import Compound, Location, Pos, Rot, export_brep, import_brep

from car import layout
from car.cad import util as U

CRANK_DEG = 0.0                      # cylinder 1 at firing TDC (Redline ADR 0001)
HIDDEN_GROUPS = ("piston_", "rod_", "valve_")
HIDDEN_KINDS = ("seat_insert_", "guide_", "spring_seat_", "spring_", "liner")
_ME = sys.modules[__name__]

# Redline material key -> (Apex material, render material)
MATERIAL = {
    "block": "cast_al", "head": "cast_al", "oil_pan": "cast_al", "main_cap": "cast_iron", "crankshaft": "steel",
    "flywheel": "steel", "ring_gear": "steel", "damper_hub": "steel", "damper_ring": "cast_iron",
    "damper_rubber": "rubber", "crank_sprocket": "steel", "cam_pulley": "steel", "idler": "steel",
    "belt": "rubber", "camshaft": "steel", "cam_cap": "cast_al", "intake_manifold": "cast_al",
    "throttle_body": "cast_al", "intake_bracket": "steel", "exhaust_header": "stainless", "exhaust_stay": "steel",
    "head_gasket": "steel", "bearing_shell": "steel", "spark_plug": "steel",
}


def location() -> Location:
    """Engine frame (mm) -> car frame (mm)."""
    o = U.mm(layout.engine_origin())
    return Pos(*o) * Rot(0, 0, 180)


def _build():
    U.redline_path()
    from cad import assembly as A
    from cad.params import params
    p = params()
    src = A.parts(p)
    shapes, index = [], []
    for it in A.instances(p):
        if it.group.startswith(HIDDEN_GROUPS) or it.kind.startswith(HIDDEN_KINDS):
            continue
        s = A.instance_shape(it, p, CRANK_DEG)
        if len(s.solids()) != 1:
            raise RuntimeError(f"Redline part {it.name} is not one solid")
        shapes.append(s.solids()[0])
        index.append([it.name, src[it.kind][1]])
    return Compound(children=shapes), index


def instances() -> list:
    """[(name, shape in the car frame, Apex material key)] of the visible Redline parts."""
    key = U.source_hash(_ME, extra=str(U.REDLINE_ROOT) + _redline_stamp())
    f, fi = U.CACHE / f"engine-{key}.brep", U.CACHE / f"engine-{key}.json"
    if f.exists() and fi.exists():
        comp, index = import_brep(f), json.loads(fi.read_text())
    else:
        comp, index = _build()
        U.CACHE.mkdir(parents=True, exist_ok=True)
        for old in list(U.CACHE.glob("engine-*.brep")) + list(U.CACHE.glob("engine-*.json")):
            old.unlink()
        export_brep(comp, f)
        fi.write_text(json.dumps(index))
    solids = list(comp.solids())
    if len(solids) != len(index):
        raise RuntimeError("engine cache index does not match its BREP")
    loc = location()
    out = []
    for s, (name, mat) in zip(solids, index):
        bolt = "bolt" in mat
        out.append((f"engine/{name}", s.moved(loc), "steel" if bolt else MATERIAL.get(mat, "steel")))
    return out


def _redline_stamp() -> str:
    """Modification stamp of the Redline CAD sources and spec (so a changed engine invalidates the cache)."""
    files = sorted((U.REDLINE_ROOT / "cad").glob("*.py")) + sorted((U.REDLINE_ROOT / "spec").glob("*.yaml"))
    import hashlib
    h = hashlib.sha256()
    for fpath in files:
        h.update(fpath.read_bytes())
    return h.hexdigest()[:12]


if __name__ == "__main__":
    import time
    t = time.time()
    inst = instances()
    print(len(inst), "engine instances", round(time.time() - t, 1), "s")
    import numpy as np
    for name in ("engine/block", "engine/exhaust_header", "engine/intake_manifold", "engine/flywheel", "engine/oil_pan",
                 "engine/throttle_body", "engine/damper_ring"):
        s = dict((n, sh) for n, sh, _ in inst)[name]
        bb = s.bounding_box()
        print(name, np.round([*bb.min], 1), np.round([*bb.max], 1))
