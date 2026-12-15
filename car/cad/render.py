"""Offscreen PBR renders of the Apex GT CAD: `python -m car.cad.render [--only iso,side] [--quick]`.

three.js r160 in headless Chromium (Playwright, node). Python tessellates every part afresh with an ABSOLUTE
chordal deflection and an angular deflection (Redline's cad.tess, refined on the exact surface, smooth
per-vertex normals from the B-rep), writes one glb per part and a scene description per view; render.mjs
serves them to render.html and screenshots each view. All geometry is MODELLED.
"""
from __future__ import annotations

import argparse
import json
import shutil
import subprocess
from pathlib import Path

import numpy as np

from car.cad import util as U

CAD_DIR = Path(__file__).resolve().parent
VENDOR = U.OUT / "vendor"
THREE_VERSION = "0.160.0"
WORK = U.OUT / "render_work"
RENDERS = U.OUT / "renders"
# Tessellation: absolute chordal deflection (mm) and angular deflection (rad). The body skin gets the tight
# pair so no faceting shows on reflections or silhouettes (0.05 mm on a 4 m car; 2.3 deg between facets).
DRAFT = False
BODY_TESS = (0.05, 0.04)
PART_TESS = (0.10, 0.14)
FRAME_TESS = (0.15, 0.18)
IDENTITY = [1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1]

MATERIALS = {
    "paint":        {"color": "#a3161b", "metalness": 0.55, "roughness": 0.32, "clearcoat": 1.0, "clearcoatRoughness": 0.06, "env": 1.0},
    "paint_black":  {"color": "#15171a", "metalness": 0.3, "roughness": 0.45, "clearcoat": 0.6},
    "carbon":       {"color": "#1d1f23", "metalness": 0.4, "roughness": 0.38, "clearcoat": 0.8},
    "glass":        {"color": "#27323a", "metalness": 0.0, "roughness": 0.05, "clearcoat": 1.0, "opacity": 0.42, "env": 1.2},
    "lens":         {"color": "#39424c", "metalness": 0.85, "roughness": 0.06, "clearcoat": 1.0, "clearcoatRoughness": 0.02, "env": 1.2},
    "lens_clear":   {"color": "#9aa6b0", "metalness": 0.0, "roughness": 0.03, "clearcoat": 1.0, "opacity": 0.10, "env": 0.8},
    "lens_red":     {"color": "#d0121c", "metalness": 0.2, "roughness": 0.10, "clearcoat": 1.0, "emissive": "#8a0a10"},
    "lamp":         {"color": "#f4f6f8", "metalness": 0.9, "roughness": 0.15},
    "lamp_housing": {"color": "#2a2d33", "metalness": 0.85, "roughness": 0.28, "clearcoat": 0.6},
    "drl":          {"color": "#f6f8ff", "metalness": 0.0, "roughness": 0.2, "emissive": "#dfe8ff"},
    "mesh":         {"color": "#6b7178", "metalness": 0.85, "roughness": 0.4},   # satin metal: reads against the black ducts
    "frame_paint":  {"color": "#2b3038", "metalness": 0.35, "roughness": 0.42, "clearcoat": 0.5},
    "steel":        {"color": "#9ca3ab", "metalness": 1.0, "roughness": 0.25},
    "steel_dark":   {"color": "#5f656c", "metalness": 0.95, "roughness": 0.34},
    "zinc":         {"color": "#b9bdc2", "metalness": 0.9, "roughness": 0.4},
    "cast_al":      {"color": "#979ba0", "metalness": 0.4, "roughness": 0.62},
    "cast_al_dark": {"color": "#74797f", "metalness": 0.4, "roughness": 0.6},
    "machined_al":  {"color": "#c9ccd0", "metalness": 0.9, "roughness": 0.24},
    "alloy_wheel":  {"color": "#b8bcc2", "metalness": 0.95, "roughness": 0.22, "clearcoat": 0.6},
    "sheet_al":     {"color": "#aeb3b9", "metalness": 0.85, "roughness": 0.38},
    "iron":         {"color": "#4a4d51", "metalness": 0.7, "roughness": 0.5},
    "disc":         {"color": "#7d8187", "metalness": 0.95, "roughness": 0.3},
    "caliper":      {"color": "#c8a019", "metalness": 0.3, "roughness": 0.35, "clearcoat": 0.8},
    "bolt":         {"color": "#26282c", "metalness": 0.7, "roughness": 0.4},
    "rubber":       {"color": "#161719", "metalness": 0.0, "roughness": 0.85},
    "tyre":         {"color": "#101113", "metalness": 0.0, "roughness": 0.9, "env": 0.5},
    "spring":       {"color": "#b01c20", "metalness": 0.4, "roughness": 0.35, "clearcoat": 0.6},
    "damper":       {"color": "#d2a416", "metalness": 0.6, "roughness": 0.3, "clearcoat": 0.5},
    "chrome":       {"color": "#d7dade", "metalness": 1.0, "roughness": 0.08},
    "header":       {"color": "#6a5a4c", "metalness": 0.8, "roughness": 0.45},
    "stainless":    {"color": "#aaa59c", "metalness": 0.95, "roughness": 0.3},
    "plastic":      {"color": "#1f2125", "metalness": 0.0, "roughness": 0.55},
    "seat":         {"color": "#24262b", "metalness": 0.0, "roughness": 0.75},
    "seat_accent":  {"color": "#8c1c1f", "metalness": 0.0, "roughness": 0.7},
    "leather":      {"color": "#2c2622", "metalness": 0.0, "roughness": 0.6},
    "dash":         {"color": "#26282d", "metalness": 0.0, "roughness": 0.65},
    "copper":       {"color": "#b8875a", "metalness": 1.0, "roughness": 0.3},
    "radiator":     {"color": "#3a3d42", "metalness": 0.8, "roughness": 0.55},
    "tank":         {"color": "#aab0b6", "metalness": 0.9, "roughness": 0.35},
    "battery":      {"color": "#1a1c20", "metalness": 0.0, "roughness": 0.5},
    "red_plastic":  {"color": "#b3201f", "metalness": 0.0, "roughness": 0.4},
    "belt":         {"color": "#1c1d20", "metalness": 0.0, "roughness": 0.8},
    "harness":      {"color": "#1d3f8a", "metalness": 0.0, "roughness": 0.7},
}


def tessellate_to_glb(shape, path: Path, lin: float, ang: float) -> int:
    """Write `shape` as a quantized glb with smooth normals; returns the triangle count."""
    U.redline_path()
    from cad.tess import triangulate, write_glb
    mesh = triangulate(shape, lin, ang)
    write_glb({path.stem: mesh}, path, quantize=False)
    return mesh.n_tri


def loc_matrix(loc) -> list:
    """build123d Location -> column-major 4x4 (metres) for three.js Matrix4.fromArray."""
    t = loc.wrapped.Transformation()
    m = np.eye(4)
    for r in range(3):
        for c in range(4):
            m[r, c] = t.Value(r + 1, c + 1)
    m[:3, 3] /= U.MM
    return m.T.ravel().tolist()


def look(direction, target, dist, fov=26.0, fit=0.9):
    """Camera `dist` mm from target along `direction` (car frame, z up); fit = fraction of the frame filled."""
    d = np.asarray(direction, float)
    d /= np.linalg.norm(d)
    return {"pos": (np.asarray(target, float) + dist * d).tolist(), "target": list(target), "fov": fov, "fit": fit}


def render(views: list, work: Path, out_dir: Path, width: int = 1600, height: int = 1000, scale: int = 1,
           timeout_s: int = 1800) -> dict:
    out_dir.mkdir(parents=True, exist_ok=True)
    work.mkdir(parents=True, exist_ok=True)
    shutil.copy(CAD_DIR / "render.html", work / "index.html")
    (work / "scene.json").write_text(json.dumps({"materials": MATERIALS, "views": views, "width": width,
                                                 "height": height}))
    node = shutil.which("node")
    if node is None:
        raise RuntimeError("node not found (renders need node + playwright)")
    res = subprocess.run([node, str(CAD_DIR / "render.mjs"), str(work), str(out_dir), str(width), str(height),
                          str(scale), str(VENDOR)], capture_output=True, text=True, timeout=timeout_s, cwd=U.ROOT)
    lines = [ln for ln in res.stdout.splitlines() if ln.startswith("{")]
    if res.returncode != 0 or not lines:
        raise RuntimeError(f"render failed:\n{res.stdout[-3000:]}\n{res.stderr[-3000:]}")
    rep = json.loads(lines[-1])
    if rep.get("errors"):
        raise RuntimeError(f"render page errors: {rep['errors']}")
    return {v["name"]: str(out_dir / f"{v['name']}.png") for v in views}


# ================================================================================================ scenes
import hashlib
import sys
import time

MESH = WORK / "mesh"


def _fingerprint(part) -> str:
    s = part.shape
    bb = s.bounding_box()
    txt = f"{part.name}|{s.volume:.2f}|{s.area:.2f}|" + "|".join(f"{v:.2f}" for v in (*bb.min, *bb.max))
    return hashlib.sha256(txt.encode()).hexdigest()[:20]


# Parts meshed by OCCT alone: the lamp housing's pocket wall comes out of the mesher with edges down to 1e-4 mm, on
# which the exact-surface refinement never converges (one face ran to a 350 MB mesh). Its faces are plane, cylinder,
# sphere and gently curved walls, which OCCT's own deflection control covers.
NO_REFINE = ("headlamp_unit",)
DRAFT_BODY_TESS = (0.25, 0.10)      # --draft: body panels at a fifth of the triangles (the full set takes > 30 min)


def tess_for(part):
    if part.system == "body" or part.system == "glass":
        return DRAFT_BODY_TESS if DRAFT else BODY_TESS
    if part.system == "chassis":
        return FRAME_TESS
    return PART_TESS


def part_mesh(part):
    """Tessellated mesh of a part, cached on a geometric fingerprint (name, volume, area, bounding box)."""
    U.redline_path()
    from cad.tess import Mesh, triangulate
    MESH.mkdir(parents=True, exist_ok=True)
    lin, ang = tess_for(part)
    f = MESH / f"{_fingerprint(part)}_{lin:g}_{ang:g}.npz"
    if f.exists():
        d = np.load(f)
        return Mesh(d["pos"], d["nrm"], d["tri"], d["fid"])
    m = triangulate(part.shape, lin, ang, refine=not part.name.split("/")[-1].startswith(NO_REFINE))
    np.savez(f, pos=m.pos.astype(np.float32), nrm=m.nrm.astype(np.float32), tri=m.tri.astype(np.int32), fid=m.face_id.astype(np.int32))
    return m


def render_material(part) -> str:
    from car.cad import params as P
    return getattr(part, "render", None) or P.MATERIALS[part.material][1]


def write_scene_glbs(parts, tag: str) -> list:
    """Merge the parts by render material into one glb each (work/<tag>_<material>.glb); returns the view objects."""
    U.redline_path()
    from cad.tess import merge, write_glb
    by = {}
    for p in parts:
        by.setdefault(render_material(p), []).append(part_mesh(p))
    objs, tris = [], 0
    for mat, meshes in by.items():
        m = merge(meshes)
        tris += m.n_tri
        f = WORK / f"{tag}_{mat}.glb"
        write_glb({mat: m}, f, quantize=False)
        objs.append({"glb": f.name, "material": mat, "matrix": IDENTITY})
    return objs, tris


VIEWS = {   # name: (scene, direction to the camera, fov, extra view keys)
    "iso":      ("static", (0.86, 0.62, 0.30), 24.0, {}),
    "front":    ("static", (1.0, 0.0, 0.06), 22.0, {}),
    "side":     ("static", (0.0, 1.0, 0.04), 22.0, {}),
    "rear":     ("static", (-0.90, -0.48, 0.24), 24.0, {}),
    "top":      ("static", (0.0, 0.0, 1.0), 22.0, {"up": (1.0, 0.0, 0.0)}),
    "under":    ("static", (0.10, 0.22, -1.0), 24.0, {"up": (1.0, 0.0, 0.0), "ground": False, "key": (0.3, 0.4, -1.0), "fill": (0.5, -0.6, -0.3)}),
    "chassis":  ("chassis", (0.80, 0.70, 0.42), 24.0, {}),
    "chassis_rear": ("chassis", (-0.85, 0.60, 0.45), 24.0, {}),
    "interior": ("cutaway", (-0.30, 1.0, 0.50), 24.0, {}),
    "lock_bump": ("lock", (0.95, 0.52, 0.16), 24.0, {}),
    "lock_bump_chassis": ("lock_chassis", (0.90, 0.75, 0.30), 24.0, {}),
    # close-ups (fixed camera, no auto-fit): lamps, intakes and splitter; tail band, plate recess and diffuser
    "nose_detail": ("static", (0.80, 0.52, 0.30), 20.0, {"target": (560.0, 330.0, 420.0), "dist": 3300.0}),
    "tail_detail": ("static", (-0.85, -0.40, 0.25), 20.0, {"target": (-3050.0, -250.0, 520.0), "dist": 3600.0}),
    "wheel_detail": ("static", (0.25, 1.0, 0.12), 18.0, {"target": (0.0, 800.0, 330.0), "dist": 2600.0}),
}


def scene_parts(scene: str) -> list:
    from car.cad import assembly as A
    from sim import kinematics as K
    if scene == "static":
        return A.parts()
    if scene == "chassis":
        return A.parts(body=False)
    if scene == "cutaway":       # left half of the skin removed (panels wholly on the left, roof and glass)
        ps = A.parts()
        keep = []
        for p in ps:
            if p.system in ("body", "glass"):
                bb = p.shape.bounding_box()
                if bb.max.Y > 150.0 and (bb.min.Y > -150.0 or bb.max.Z > 900.0):
                    continue
            keep.append(p)
        return keep
    lock = K.rack_lock("car")
    travel = __import__("apex.spec", fromlist=["car"]).car()["suspension"]["front"]["travel_bump"]
    bumps = (travel, -travel, travel, -travel)          # roll to the right: left side in bump, right in droop
    if scene == "lock":
        return A.parts(lock, bumps)
    if scene == "lock_chassis":
        return A.parts(lock, bumps, body=False)
    raise KeyError(scene)


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--only", default="", help="comma-separated view names")
    ap.add_argument("--quick", action="store_true", help="half resolution, for layout checks")
    ap.add_argument("--out", default=str(RENDERS))
    ap.add_argument("--draft", action="store_true", help="coarser body tessellation (DRAFT_BODY_TESS), for styling checks")
    a = ap.parse_args(argv)
    global DRAFT
    DRAFT = a.draft
    names = [n for n in a.only.split(",") if n] or list(VIEWS)
    WORK.mkdir(parents=True, exist_ok=True)
    scenes, views = {}, []
    for n in names:
        scene, direction, fov, extra = VIEWS[n]
        if scene not in scenes:
            t = time.time()
            scenes[scene], tris = write_scene_glbs(scene_parts(scene), scene)
            print(f"scene {scene}: {tris / 1e6:.2f} M triangles, {time.time() - t:.0f} s", flush=True)
        if "dist" in extra:
            cam = look(direction, extra["target"], extra["dist"], fov, 0.0)
        else:
            cam = look(direction, (-1200.0, 0.0, 550.0), 9000.0, fov, 0.92)
        if "up" in extra:
            cam["up"] = list(extra["up"])
        v = {"name": n, "objects": scenes[scene], "camera": cam}
        v.update({k: list(val) if isinstance(val, tuple) else val for k, val in extra.items() if k not in ("up", "target", "dist")})
        views.append(v)
    w, h = (1000, 625) if a.quick else (1920, 1200)
    out = render(views, WORK, Path(a.out), w, h)
    for k, v in out.items():
        print(k, v)
    return 0


if __name__ == "__main__":
    sys.exit(main())
