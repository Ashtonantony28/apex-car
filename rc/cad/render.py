"""Offscreen PBR renders of the Apex RC CAD (three.js r160 in headless Chromium via Playwright; renderer from
redline-engine cad/render.*). One quantized glTF per instance (smooth normals from the exact surface, chordal
deflection 0.03 mm), a scene description per view.   python -m rc.cad.render [view ...] -> out/rc/renders/*.png
Geometry is MODELLED."""
from __future__ import annotations

import json
import math
import shutil
import subprocess
from pathlib import Path

import numpy as np

from apex.spec import ROOT

from . import assembly as A
from . import kin
from . import lib

CAD_DIR = Path(__file__).resolve().parent
VENDOR = ROOT / "out" / "viz" / "vendor"
THREE_VERSION = "0.160.0"
LIN_MM = 0.03
ANG_RAD = 0.12

MATERIALS = {
    "petg_black": {"color": "#26282b", "metalness": 0.0, "roughness": 0.55},
    "petg_grey": {"color": "#5d636b", "metalness": 0.0, "roughness": 0.5},
    "paint": {"color": "#b3241f", "metalness": 0.25, "roughness": 0.32, "clearcoat": 0.8},
    "bolt": {"color": "#2b2d31", "metalness": 0.7, "roughness": 0.38},
    "steel": {"color": "#a7adb4", "metalness": 1.0, "roughness": 0.25},
    "steel_dark": {"color": "#55595f", "metalness": 0.9, "roughness": 0.35},
    "chrome": {"color": "#d6d9dc", "metalness": 1.0, "roughness": 0.08},
    "bearing": {"color": "#c4c8cc", "metalness": 1.0, "roughness": 0.2},
    "alu_blue": {"color": "#2f6fd1", "metalness": 0.85, "roughness": 0.3},
    "alu_red": {"color": "#c0322b", "metalness": 0.85, "roughness": 0.3},
    "spring": {"color": "#e0b020", "metalness": 0.6, "roughness": 0.3},
    "rubber": {"color": "#18191b", "metalness": 0.0, "roughness": 0.85},
    "rim": {"color": "#c8ccd1", "metalness": 0.7, "roughness": 0.3},
    "motor_can": {"color": "#8e959c", "metalness": 0.95, "roughness": 0.32},
    "endbell": {"color": "#1e1f22", "metalness": 0.0, "roughness": 0.6},
    "servo_black": {"color": "#202124", "metalness": 0.0, "roughness": 0.45},
    "saver_black": {"color": "#2a2b2e", "metalness": 0.0, "roughness": 0.5},
    "cup_black": {"color": "#1b1c1e", "metalness": 0.0, "roughness": 0.45},
    "brass": {"color": "#b8913a", "metalness": 1.0, "roughness": 0.3},
    "lipo": {"color": "#1d2a3a", "metalness": 0.1, "roughness": 0.35, "clearcoat": 0.5},
    "rubber_red": {"color": "#8a1d1a", "metalness": 0.0, "roughness": 0.7},
    "wire_red": {"color": "#c42020", "metalness": 0.0, "roughness": 0.5},
    "wire_black": {"color": "#141414", "metalness": 0.0, "roughness": 0.5},
    "wire_white": {"color": "#e8e8e8", "metalness": 0.0, "roughness": 0.5},
    "fan_black": {"color": "#1d1e20", "metalness": 0.0, "roughness": 0.6},
    "header": {"color": "#141414", "metalness": 0.1, "roughness": 0.5},
    "rubber_b": {"color": "#18191b", "metalness": 0.0, "roughness": 0.85},
    "xt60": {"color": "#e3b51e", "metalness": 0.0, "roughness": 0.45},
    "pcb": {"color": "#11522f", "metalness": 0.1, "roughness": 0.45},
    "chip": {"color": "#202020", "metalness": 0.3, "roughness": 0.4},
    "nylon": {"color": "#e9e5da", "metalness": 0.0, "roughness": 0.6},
    "spur_white": {"color": "#efece4", "metalness": 0.0, "roughness": 0.45},
    "magnet": {"color": "#8c9096", "metalness": 1.0, "roughness": 0.25},
    "foam": {"color": "#3a3c40", "metalness": 0.0, "roughness": 0.95},
    "strap": {"color": "#242629", "metalness": 0.0, "roughness": 0.9},
    "lens_clear": {"color": "#e8f0f6", "metalness": 0.0, "roughness": 0.05, "clearcoat": 1.0, "transmission": 0.6},
    "glass_tint": {"color": "#26323d", "metalness": 0.1, "roughness": 0.04, "clearcoat": 1.0, "transmission": 1.0},
    "lens_red": {"color": "#c0161a", "metalness": 0.0, "roughness": 0.08, "clearcoat": 1.0, "transmission": 0.35},
    "grille_black": {"color": "#0f1012", "metalness": 0.2, "roughness": 0.5},
    "lamp_housing": {"color": "#b9bec4", "metalness": 0.9, "roughness": 0.22},
    "drl": {"color": "#f6f8ff", "metalness": 0.0, "roughness": 0.2, "emissive": "#dfe8ff"},
    "skin": {"color": "#d7a684", "metalness": 0.0, "roughness": 0.6},
    "suit": {"color": "#1f3f8a", "metalness": 0.0, "roughness": 0.7},
    "helmet": {"color": "#f2f2f0", "metalness": 0.1, "roughness": 0.25, "clearcoat": 1.0},
    "visor": {"color": "#141a22", "metalness": 0.6, "roughness": 0.1},
    "interior": {"color": "#2b2c2f", "metalness": 0.0, "roughness": 0.8},
}


def loc_matrix(M=None) -> list:
    M = np.eye(4) if M is None else np.array(M, float)
    M = M.copy()
    M[:3, 3] /= 1000.0
    return M.T.ravel().tolist()


def write_glbs(insts, work: Path, tag: str):
    from .tess import triangulate, write_glb
    work.mkdir(parents=True, exist_ok=True)
    objs = []
    for it in insts:
        fn = f"{tag}_{it.name}.glb"
        if not (work / fn).exists():
            write_glb({it.name: triangulate(it.shape, LIN_MM, ANG_RAD, refine=False)}, work / fn, quantize=True)
        objs.append({"glb": fn, "material": it.material, "matrix": loc_matrix(), "name": it.name})
    return objs


def _vendor():
    files = ["build/three.module.js", "examples/jsm/environments/RoomEnvironment.js",
             "examples/jsm/loaders/GLTFLoader.js", "examples/jsm/utils/BufferGeometryUtils.js"]
    files += [f"examples/jsm/{f}" for f in (
        "postprocessing/EffectComposer.js", "postprocessing/RenderPass.js", "postprocessing/OutputPass.js",
        "postprocessing/GTAOPass.js", "postprocessing/Pass.js", "postprocessing/ShaderPass.js",
        "postprocessing/MaskPass.js", "shaders/GTAOShader.js", "shaders/PoissonDenoiseShader.js",
        "shaders/CopyShader.js", "shaders/OutputShader.js", "math/SimplexNoise.js")]
    for f in files:
        dst = VENDOR / f"three@{THREE_VERSION}" / f
        if dst.exists() and dst.stat().st_size:
            continue
        dst.parent.mkdir(parents=True, exist_ok=True)
        subprocess.run(["curl", "-sSfL", "-o", str(dst), f"https://cdn.jsdelivr.net/npm/three@{THREE_VERSION}/{f}"], check=True)


def render(views, work: Path, out_dir: Path, width=1600, height=1000, scale=2, timeout_s=3600):
    out_dir.mkdir(parents=True, exist_ok=True)
    _vendor()
    shutil.copy(CAD_DIR / "render.html", work / "index.html")
    (work / "scene.json").write_text(json.dumps({"materials": MATERIALS, "views": views, "width": width, "height": height}))
    res = subprocess.run(["node", str(CAD_DIR / "render.mjs"), str(work), str(out_dir), str(width), str(height), str(scale),
                          str(VENDOR)], capture_output=True, text=True, timeout=timeout_s, cwd=ROOT)
    lines = [ln for ln in res.stdout.splitlines() if ln.startswith("{")]
    if res.returncode != 0 or not lines:
        raise RuntimeError(f"render failed:\n{res.stdout[-3000:]}\n{res.stderr[-3000:]}")
    return {v["name"]: str(out_dir / f"{v['name']}.png") for v in views}


def look(direction, target, dist, fov=26.0, fit=0.9):
    d = np.asarray(direction, float)
    d /= np.linalg.norm(d)
    return {"pos": (np.asarray(target, float) + dist * d).tolist(), "target": list(map(float, target)), "fov": fov, "fit": fit}


EXPLODE = [  # (name regex, offset mm) first match wins
    (r"^(body_post|rclip_)", (0, 0, 150)), (r"^(interior_|driver_|steering_wheel)", (0, 0, 95)),
    (r"^body_lampbucket", (60, 0, 115)), (r"^body_tab_[0-3]$", (30, 0, 125)), (r"^body_tab_", (-30, 0, 125)),
    (r"^(body_headlamp|body_grille)", (75, 0, 150)), (r"^(body_taillamp|body_tailband)", (-80, 0, 140)),
    (r"^(body_windscreen|body_backlight|body_sideglass|body_mirror|mirror_glass|screw_body_joint|nut_body_joint)", (0, 0, 160)), (r"^body_front", (60, 0, 140)), (r"^body_mid", (0, 0, 160)), (r"^body_rear", (-60, 0, 140)),
    (r"^tower_front|stud_damper_top_F|pin_uca_F", (0, 0, 70)), (r"^tower_rear|stud_damper_top_R|stud_toe_inner|pin_uca_R", (0, 0, 70)),
    (r"^(battery_strap)", (0, -40, 90)), (r"^(battery_|xt60)", (0, -40, 60)), (r"^(board_|screw_board_top)", (0, 40, 70)),
    (r"^(standoff|electronics_tray|screw_board_)", (0, 40, 35)), (r"^(motor_|screw_motor|pinion)", (0, 45, 30)),
    (r"^(servo_|screw_servo|stud_servo|servo_link)", (40, 0, 40)), (r"^(bumper)", (45, 0, 0)),
    (r"^(diff_housing_rear)", (-40, 0, 20)), (r"^(diff_|brg_diff|brg_pinion)", (0, 0, 25)),
    (r"^(propshaft|cup_)", (0, 0, 15)), (r"^plate_front", (25, 0, -20)), (r"^plate_rear", (-25, 0, -20)),
]


def _corner_explode(name):
    for cn, sx, sy in (("FL", 1, 1), ("FR", 1, -1), ("RL", -1, 1), ("RR", -1, -1)):
        if name.endswith("_" + cn):
            if name.startswith(("rim", "tyre", "nut", "hex")):
                return (0, sy * 75, 0)
            if name.startswith(("upright", "axle", "brg_", "stud_low", "stud_up", "stud_link")):
                return (0, sy * 45, 0)
            if name.startswith(("uca",)):
                return (0, sy * 25, 35)
            if name.startswith("damper"):
                return (0, sy * 20, 55)
            return (0, sy * 20, 0)
    return None


def explode_offset(name):
    import re
    c = _corner_explode(name)
    if c is not None:
        return c
    for rx, off in EXPLODE:
        if re.search(rx, name):
            return off
    return (0, 0, 0)


def all_views(only=None):
    from build123d import Pos
    insts = A.build_all()
    work = ROOT / "out" / "rc" / "render_work"
    out_dir = ROOT / "out" / "rc" / "renders"
    key = A.source_hash()
    static = write_glbs(insts, work, key)
    BODYSET = ("body_", "interior_", "driver_", "steering_wheel", "mirror_glass", "screw_body_joint", "nut_body_joint", "rclip_")
    nobody = [o for o in static if not o["name"].startswith(BODYSET)]
    lock = kin.rack_lock()
    bumps = {"FL": 6.0, "FR": -6.0, "RL": 0.0, "RR": 0.0}
    pz = A.posed(insts, bumps, lock)
    moved = [it for it in pz if it.group or it.dyn or it.name.startswith(("bellcrank", "drag_link", "screw_bellcrank",
                                                                            "stud_tierod", "stud_servo"))]
    pose_objs = write_glbs(moved, work, key + "_lockbump")
    pose_names = {o["name"] for o in pose_objs}
    pose_scene = [o for o in static if o["name"] not in pose_names and not o["name"].startswith(BODYSET)] + pose_objs
    expl = []
    for o in static:
        off = explode_offset(o["name"])
        M = np.eye(4)
        M[:3, 3] = off
        expl.append({**o, "matrix": loc_matrix(M)})
    ctr = [-120.0, 0.0, 45.0]
    views = [
        {"name": "iso", "objects": static, "camera": look([1.0, -1.15, 0.62], ctr, 900), "key": [0.6, -0.9, 1.6]},
        {"name": "side", "objects": static, "camera": look([0.0, -1.0, 0.04], ctr, 1100, fov=22), "key": [0.4, -1.0, 1.4]},
        {"name": "top", "objects": static, "camera": look([0.0001, 0.0, 1.0], ctr, 1100, fov=22), "key": [0.3, -0.4, 1.6]},
        {"name": "under", "objects": static, "camera": look([0.35, -0.5, -1.0], ctr, 950), "key": [0.3, -0.5, -1.4], "ground": False},
        {"name": "chassis_iso", "objects": nobody, "camera": look([1.0, -1.1, 0.75], ctr, 850), "key": [0.6, -0.9, 1.6]},
        {"name": "chassis_top", "objects": nobody, "camera": look([0.0001, 0.0, 1.0], ctr, 1000, fov=22), "key": [0.3, -0.4, 1.6]},
        {"name": "chassis_rear34", "objects": nobody, "camera": look([-1.0, 1.0, 0.7], ctr, 850), "key": [-0.6, 0.9, 1.6]},
        {"name": "exploded", "objects": expl, "camera": look([1.0, -1.2, 0.8], [-120, 0, 90], 1300), "key": [0.6, -0.9, 1.6]},
        {"name": "lock_bump_front", "objects": pose_scene, "camera": look([1.0, -0.55, 0.55], [5.0, 0.0, 35.0], 420, fit=0.92),
         "key": [0.8, -0.6, 1.4]},
        {"name": "front_corner_detail", "objects": nobody, "camera": look([0.55, -1.0, 0.45], [5.0, -45.0, 35.0], 260, fit=0.92),
         "key": [0.6, -1.0, 1.2]},
        {"name": "rear_corner_detail", "objects": nobody, "camera": look([-0.6, -1.0, 0.5], [-245.0, -40.0, 35.0], 280, fit=0.92),
         "key": [-0.6, -1.0, 1.2]},
        {"name": "driveline_detail", "objects": [o for o in nobody if not o["name"].startswith(("battery", "xt60", "board", "standoff"))],
         "camera": look([0.35, 1.0, 0.75], [-60.0, 15.0, 35.0], 300, fit=0.92), "key": [0.4, 1.0, 1.4]},
        {"name": "electronics_fan_detail", "objects": nobody, "camera": look([0.6, 0.9, 0.9], [-140.0, 25.0, 35.0], 260, fit=0.92),
         "key": [0.5, 0.8, 1.5]},
        {"name": "rear34", "objects": static, "camera": look([-1.0, -1.05, 0.5], ctr, 900), "key": [-0.4, -0.9, 1.6]},
        {"name": "nose_detail", "objects": static, "camera": look([1.0, -0.75, 0.4], [55.0, 0.0, 45.0], 300, fit=0.92),
         "key": [0.8, -0.8, 1.4]},
        {"name": "tail_detail", "objects": static, "camera": look([-1.0, -0.7, 0.45], [-300.0, 0.0, 60.0], 300, fit=0.92),
         "key": [-0.8, -0.8, 1.4]},
        {"name": "cabin_detail", "objects": static, "camera": look([0.15, -1.0, 0.3], [-135.0, -20.0, 92.0], 240, fit=0.92),
         "key": [0.3, -1.0, 1.5]},
        {"name": "fan_vent_body", "objects": static, "camera": look([0.25, 0.5, 1.0], [-143.0, 32.0, 60.0], 300, fit=0.92),
         "key": [0.3, 0.5, 1.6]},
    ]
    if only:
        views = [v for v in views if v["name"] in only]
    return render(views, work, out_dir)


if __name__ == "__main__":
    import sys
    for k, v in all_views(set(sys.argv[1:]) or None).items():
        print(k, v)
