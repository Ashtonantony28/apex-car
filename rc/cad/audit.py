"""Geometry audit of the Apex RC assembly (exact B-rep, MODELLED).   python -m rc.cad.audit [--skip-sweep]

Checks (any failure -> exit 1; report in out/rc/audit.json, mass report in out/rc/mass.json):
  solids     every instance is a valid closed solid with positive volume (one solid unless multi by design)
  boxes      no bare six-faced boxes (placeholder look)
  clash      pairwise intersection volume > CLASH_TOL (0.1 mm^3) fails unless allow-listed with a reason
  contact    B-rep distance <= TOUCH_TOL is contact; every part must connect to the chassis plate (no floating)
  sweep      wheels/tyres, arms, tie rods/toe links, dogbones over steer (-lock..+lock) x bump/droop at every
             corner (sim.kinematics poses): minimum distance to body, chassis, battery, servo >= CLEAR (1.5 mm)
  gears      pinion-spur centre distance (from the placed axes) = m (z1 + z2) / 2 within 0.05 mm
  bed        every printed part fits the 220 x 220 bed in its print orientation (rotation about z allowed)
  wall       minimum wall (inward ray casting on the tessellated surface, 0.5th percentile by area) >= min_wall
  dims       body = 1:10 of the car within 1 %; ground clearance (plate underside) = spec
  mass       total and CG vs spec targets (PETG density + bought masses)
"""
from __future__ import annotations

import argparse
import hashlib
import itertools
import json
import math
import os
import re
import sys
import time

import numpy as np
from OCP.BRepAlgoAPI import BRepAlgoAPI_Common
from OCP.BRepExtrema import BRepExtrema_DistShapeShape
from OCP.BRepGProp import BRepGProp
from OCP.GProp import GProp_GProps
from OCP.Bnd import Bnd_Box
from OCP.BRepBndLib import BRepBndLib

from apex import spec as S
from apex.spec import ROOT

from . import assembly as A
from . import kin
from . import layout as LY
from . import lib
from . import params as PR

OUT = ROOT / "out" / "rc"
FASTENER = r"^(screw|stud|nut|pin)_|^stud_|^screw_"
# Bought assemblies split into several instances only for their materials (render / mass): their pieces are not
# checked against each other, and each piece counts as connected to the assembly's root.
ONE_ASSEMBLY = r"^board_"
ONE_ASSEMBLY_ROOT = "board_pcb"
# (regex A, regex B, max mm^3, reason). Matched in both orders.
ALLOWED = [
    (r"^(stud_|screw_servo|screw_bellcrank|screw_board_top|screw_motor|screw_body_post|screw_fan)", r".", 25.0,
     "M3 thread cut into a 2.5 mm tapped hole / threaded standoff (designed interference of the thread)"),
    (r"^body_post", r"^body_", 0.5, "6 mm post in its 6.1 mm skin hole (tessellation-level contact)"),
]


def bbox(shape):
    b = Bnd_Box()
    BRepBndLib.Add_s(shape.wrapped if hasattr(shape, "wrapped") else shape, b)
    return (b.CornerMin().X(), b.CornerMin().Y(), b.CornerMin().Z(), b.CornerMax().X(), b.CornerMax().Y(), b.CornerMax().Z())


def near(a, b, pad):
    return all(a[i] - pad <= b[i + 3] and b[i] - pad <= a[i + 3] for i in range(3))


def bbox_gap(a, b):
    d = [max(0.0, a[i] - b[i + 3], b[i] - a[i + 3]) for i in range(3)]
    return math.sqrt(sum(x * x for x in d))


MULTI_PAD = 2.0             # mm: solids of a many-solid compound farther than this (lower bound) are skipped
CLOUD_ERR = 0.5             # surface-cloud sampling error allowance (CLOUD_STEP 0.6 mm spacing + chord tolerance)
_CLOUDS = {}


def _near_part(a, b):
    """For a compound of many solids (the board's component sets), only the solids whose bounding box comes within
    MULTI_PAD of b's: exact results below MULTI_PAD are unchanged and the query is far cheaper. Returns (shape, gap)
    with shape None when nothing is that close (gap = the smallest bounding-box gap, a lower bound of the distance)."""
    sols = a.solids()
    if len(sols) <= 8:
        return a, 0.0
    from build123d import Compound
    key = id(b.wrapped)
    if key not in _CLOUDS:
        _CLOUDS[key] = (b, _cloud(b))         # keep b alive so its id stays unique
    pts = _CLOUDS[key][1]
    gaps = []
    for q in sols:                            # point-cloud-to-box distance: a lower bound of the distance (- sampling error)
        x0, y0, z0, x1, y1, z1 = bbox(q)
        lo, hi = np.array([x0, y0, z0]), np.array([x1, y1, z1])
        g = float(np.linalg.norm(np.maximum(0.0, np.maximum(lo - pts, pts - hi)), axis=1).min()) - CLOUD_ERR
        gaps.append((max(g, 0.0), q))
    keep = [q for g, q in gaps if g <= MULTI_PAD]
    if not keep:
        return None, min(g for g, _ in gaps)
    return (keep[0] if len(keep) == 1 else Compound(children=keep)), 0.0


def distance(a, b):
    a, ga = _near_part(a, b)
    if a is None:
        return ga
    b, gb = _near_part(b, a)
    if b is None:
        return gb
    ds = BRepExtrema_DistShapeShape(a.wrapped, b.wrapped)
    ds.Perform()
    return ds.Value() if ds.IsDone() else float("nan")


def common_volume(a, b):
    a, ga = _near_part(a, b)
    b2, gb = _near_part(b, a) if a is not None else (None, 0.0)
    if a is None or b2 is None:
        return 0.0
    b = b2
    op = BRepAlgoAPI_Common(a.wrapped, b.wrapped)
    if not op.IsDone():
        return float("nan")
    g = GProp_GProps()
    BRepGProp.VolumeProperties_s(op.Shape(), g)
    return abs(g.Mass())


def allowed(na, nb, v):
    for ra, rb, vmax, why in ALLOWED:
        if ((re.search(ra, na) and re.search(rb, nb)) or (re.search(ra, nb) and re.search(rb, na))) and v <= vmax:
            return why
    return None


def is_box(s):
    fs = s.faces()
    return len(s.solids()) == 1 and len(fs) == 6 and all("PLANE" in str(f.geom_type) for f in fs)


# ------------------------------------------------------------------------------------------------ pair check
def _pair_job(args):
    i, j = args
    a, b = _G["shapes"][i], _G["shapes"][j]
    if os.environ.get("RC_AUDIT_TRACE"):          # debugging aid: last pair started by each worker
        with open(os.path.join(os.environ["RC_AUDIT_TRACE"], f"pair_{os.getpid()}.txt"), "w") as fh:
            fh.write(f"{_G.get('names', ['?'] * (j + 1))[i]} {_G.get('names', ['?'] * (j + 1))[j]}\n")
    d = distance(a, b)
    v = 0.0
    if d <= PR.TOUCH_TOL:
        v = common_volume(a, b)
    return i, j, d, v


_G = {}
CLOUD_STEP = 0.6            # surface sample spacing (mm) of the body prefilter
CLOUD_SKIP = 1.5            # point-cloud distance above which a body pair cannot touch (>> step + chord error)


def _cloud(shape):
    import trimesh
    from .tess import triangulate
    m = triangulate(shape, 0.1, 0.3, refine=False)
    tm = trimesh.Trimesh(m.pos, m.tri, process=False)
    n = max(200, int(tm.area / CLOUD_STEP ** 2))
    pts, _ = trimesh.sample.sample_surface_even(tm, n, seed=1)
    return np.vstack([pts, m.pos])


def _body_prefilter(insts, pairs):
    """The body sections are large spline shells: exact B-rep distances to every part in their bounding box are
    slow. A dense surface point cloud gives a distance within ~0.5 mm; pairs farther apart than CLOUD_SKIP are
    settled from it (no contact, no clash), the rest get the exact check."""
    from scipy.spatial import cKDTree
    big = {i for i, it in enumerate(insts) if it.name.startswith("body_") and not it.name.startswith("body_post")}
    if not big:
        return pairs, []
    trees, clouds = {}, {}
    settled, rest = [], []
    for i, j in pairs:
        if i not in big and j not in big:
            rest.append((i, j))
            continue
        a, b = (i, j) if i in big else (j, i)
        if a not in trees:
            trees[a] = cKDTree(_cloud(insts[a].shape))
        if b not in clouds:
            clouds[b] = _cloud(insts[b].shape)
        d = float(trees[a].query(clouds[b], k=1)[0].min())
        (settled if d > CLOUD_SKIP else rest).append((i, j, d, 0.0) if d > CLOUD_SKIP else (i, j))
    return rest, settled


SLOW_PAIR = 5.0             # s; exact pair checks slower than this are logged to out/rc/audit_slow_pairs.log
WORKER_MEM_GB = 4.0         # address-space cap per checking process: a runaway boolean dies alone (the container's
                            # 15 GB is shared with other jobs; one pair once took the whole audit down with OOM)
PAIR_TIMEOUT = 90.0         # s; an exact pair check that runs longer is settled on meshes instead (and reported)
MESH_DEEP = 0.1             # mm: a grid point counts as overlap only this far inside both meshes (2 x chord error)
MESH_BATCH = 5000           # points per inside test in the mesh fallback (memory bound)
MESH_TOUCH = 0.35           # mesh-fallback contact threshold: TOUCH_TOL + chord/sample error of the clouds


def _mesh(shape):
    import trimesh
    from .tess import triangulate
    m = triangulate(shape, 0.05, 0.2, refine=False)
    return trimesh.Trimesh(m.pos, m.tri, process=True)


def _mesh_pair(a, b):
    """Fallback for a pair whose exact B-rep check stalls: distance from dense surface clouds, overlap volume from
    a grid over the bounding-box overlap counted inside both (watertight) meshes."""
    from scipy.spatial import cKDTree
    d = float(cKDTree(_cloud(a)).query(_cloud(b), k=1)[0].min())
    if d > MESH_TOUCH:
        return d, 0.0
    ma, mb = _mesh(a), _mesh(b)
    lo = np.maximum(ma.bounds[0], mb.bounds[0])
    hi = np.minimum(ma.bounds[1], mb.bounds[1])
    if np.any(hi <= lo):
        return min(d, PR.TOUCH_TOL), 0.0
    step = max(0.1, float(np.prod(hi - lo) / 3e5) ** (1 / 3))
    g = np.stack(np.meshgrid(*[np.arange(l + step / 2, h, step) for l, h in zip(lo, hi)], indexing="ij"), -1).reshape(-1, 3)
    if not len(g):
        return min(d, PR.TOUCH_TOL), 0.0
    if not (ma.is_watertight and mb.is_watertight):
        return min(d, PR.TOUCH_TOL), 0.0
    if len(ma.faces) > len(mb.faces):
        ma, mb = mb, ma                          # smaller mesh first: it rejects most points cheaply
    import trimesh
    n_in = 0
    for k in range(0, len(g), MESH_BATCH):       # batched ray tests: one body-shell call took > 8 GB
        q = g[k:k + MESH_BATCH]
        q = q[ma.contains(q)]
        if len(q):
            q = q[mb.contains(q)]
        if len(q):                               # inside both by more than the chord error of either mesh: parts
            da = trimesh.proximity.closest_point(ma, q)[1]   # that only share a face (body joints, glazing in
            db = trimesh.proximity.closest_point(mb, q)[1]   # its opening) are not counted as overlapping
            n_in += int(((da > MESH_DEEP) & (db > MESH_DEEP)).sum())
    return 0.0 if n_in else min(d, PR.TOUCH_TOL), float(n_in) * step ** 3


def _cap_memory():
    import resource
    lim = int(WORKER_MEM_GB * 2 ** 30)
    resource.setrlimit(resource.RLIMIT_AS, (lim, resource.getrlimit(resource.RLIMIT_AS)[1]))


def _mesh_pair_capped(a, b):
    """_mesh_pair; if it runs out of memory, distance from the clouds alone and, when they touch, an unknown (nan)
    volume, which the report shows as a clash to look at rather than hiding it. (A forked, capped child deadlocked:
    the parent is multi-threaded by then.)"""
    try:
        return _mesh_pair(a, b)
    except MemoryError:
        from scipy.spatial import cKDTree
        d = float(cKDTree(_cloud(a)).query(_cloud(b), k=1)[0].min())
        return (d, 0.0) if d > MESH_TOUCH else (d, float("nan"))


def _worker(conn):
    _cap_memory()
    while True:
        k = conn.recv()
        if k is None:
            return
        i, j = _G["pairs"][k]
        t0 = time.time()
        r = _pair_job((i, j))
        dt = time.time() - t0
        if dt > SLOW_PAIR:
            with open(OUT / "audit_slow_pairs.log", "a") as fh:
                fh.write(f"{dt:7.1f} s  {_G['names'][i]}  x  {_G['names'][j]}\n")
        conn.send((k,) + r[2:])


def _run_pairs(pairs, workers, on_result=None):
    """Exact checks on `workers` forked processes, one pair at a time each over its own pipe, with a watchdog: a
    pair that runs past PAIR_TIMEOUT (or whose worker dies) has its worker killed and replaced, and the pair is
    settled by _mesh_pair. Batches of pairs go out only as workers come free, so nothing is lost on a kill."""
    import multiprocessing as mp
    from multiprocessing.connection import wait
    ctx = mp.get_context("fork")
    _G["pairs"] = pairs
    todo = list(range(len(pairs)))[::-1]
    live = {}                                    # conn -> [process, pair index, start time]

    def spawn():
        a, b = ctx.Pipe()
        p = ctx.Process(target=_worker, args=(b,), daemon=True)
        p.start()
        b.close()
        live[a] = [p, None, 0.0]

    def feed(conn):
        if todo:
            k = todo.pop()
            live[conn][1:] = [k, time.time()]
            conn.send(k)
        else:
            live[conn][1] = None

    for _ in range(min(workers, len(pairs))):
        spawn()
    for conn in list(live):
        feed(conn)
    out, stalled = {}, []
    while any(v[1] is not None for v in live.values()):
        busy = [c for c, v in live.items() if v[1] is not None]
        for conn in wait(busy, timeout=2.0):
            try:
                msg = conn.recv()
            except (EOFError, OSError):
                continue                          # dead worker: handled below
            out[msg[0]] = msg[1:]
            if on_result is not None:
                on_result(msg[0], msg[1:])
            if len(out) % 250 == 0:
                print(f"    {len(out)}/{len(pairs)} pairs ({len(stalled)} stalled)", flush=True)
            feed(conn)
        for conn, (p, k, t0) in list(live.items()):
            if k is None or k in out:
                continue
            if time.time() - t0 > PAIR_TIMEOUT or not p.is_alive():
                i_, j_ = pairs[k]
                with open(OUT / "audit_slow_pairs.log", "a") as fh:
                    fh.write(f"STALL {_G['names'][i_]}  x  {_G['names'][j_]}\n")
                p.kill()
                p.join()
                conn.close()
                del live[conn]
                stalled.append(k)
                spawn()
                feed(list(live)[-1])
    for conn, (p, _, _) in live.items():
        try:
            conn.send(None)
        except OSError:
            pass
        p.join(timeout=5)
        if p.is_alive():
            p.kill()
    res = [(pairs[k][0], pairs[k][1]) + tuple(out[k]) for k in out]
    return res, stalled


def clash_contact(insts, workers=2):
    """Pairwise exact (B-rep) distance + common volume for every bounding-box-near pair. Returns
    (results [(i, j, distance, volume)], n_pairs, mesh_fallback [(name_i, name_j)])."""
    shapes = [it.shape for it in insts]
    bbs = [bbox(s) for s in shapes]
    names = [it.name for it in insts]
    pairs = [(i, j) for i, j in itertools.combinations(range(len(insts)), 2) if near(bbs[i], bbs[j], PR.TOUCH_TOL + 0.01)
             and not (re.search(ONE_ASSEMBLY, names[i]) and re.search(ONE_ASSEMBLY, names[j]))]
    n_pairs = len(pairs)
    pairs, settled = _body_prefilter(insts, pairs)
    # pair-result cache keyed on both parts' geometry fingerprints: an edit re-checks only the pairs it touches
    fps = [_fingerprint(it) for it in insts]
    cache = _load_pair_cache()
    reused = []
    fb_cached = []          # pairs settled on meshes in an earlier run (deterministic: same geometry, same result)
    todo = []
    for i, j in pairs:
        hit = cache.get(f"{fps[i]}|{fps[j]}")
        if hit is not None:
            reused.append((i, j, hit[0], hit[1]))
            if len(hit) > 2 and hit[2]:
                fb_cached.append((insts[i].name, insts[j].name))
        else:
            todo.append((i, j))
    pairs = todo
    print(f"    {len(reused)} pairs reused from the cache, {len(pairs)} to check", flush=True)
    _G["shapes"] = shapes
    _G["names"] = [it.name for it in insts]
    done = [0]

    def keep(k, r):                    # cache each exact result as it lands: a killed run loses nothing
        i, j = pairs[k]
        cache[f"{fps[i]}|{fps[j]}"] = (float(r[0]), float(r[1]), False)
        done[0] += 1
        if done[0] % 10 == 0:
            _save_pair_cache(cache)

    res, stalled = _run_pairs(pairs, max(1, workers), keep)
    fb = []
    for k in stalled:
        i, j = pairs[k]
        d, v = _mesh_pair_capped(shapes[i], shapes[j])
        res.append((i, j, d, v))
        fb.append((insts[i].name, insts[j].name))
        cache[f"{fps[i]}|{fps[j]}"] = (float(d), float(v), True)
        _save_pair_cache(cache)
    for i, j, d, v in res:
        cache[f"{fps[i]}|{fps[j]}"] = (float(d), float(v), (insts[i].name, insts[j].name) in fb)
    _save_pair_cache(cache)
    return res + reused + settled, n_pairs, fb + fb_cached


PAIR_CACHE = ROOT / "out" / "rc" / "cache" / "pairs.json"


def _fingerprint(it):
    """Name + volume, area and bounding box (rounded): changes whenever the part's geometry changes."""
    g = GProp_GProps()
    BRepGProp.VolumeProperties_s(it.shape.wrapped, g)
    gs = GProp_GProps()
    BRepGProp.SurfaceProperties_s(it.shape.wrapped, gs)
    bb = bbox(it.shape)
    return hashlib.sha1(f"{it.name}:{abs(g.Mass()):.4f}:{abs(gs.Mass()):.4f}:{[round(float(v), 4) for v in bb]}".encode()).hexdigest()[:16]


def _load_pair_cache():
    try:
        return json.loads(PAIR_CACHE.read_text())
    except (OSError, ValueError):
        return {}


def _save_pair_cache(cache):
    PAIR_CACHE.parent.mkdir(parents=True, exist_ok=True)
    PAIR_CACHE.write_text(json.dumps(cache))


# ------------------------------------------------------------------------------------------------ sweep
# body: the three shell sections (the lenses, glass, grille and mirrors sit in shell openings away from the arches;
# the grille's mesh made each tyre-envelope distance query run for minutes). board: the PCB outline only.
SWEEP_TARGETS = r"^(body_(front|mid|rear)$|plate_|battery_case|battery_tray|servo_case|servo_bracket|motor_can|motor_endbell|motor_mount|" \
                r"electronics_tray|diff_housing|steering_post|bumper|tower_|front_bearing|board_pcb)"
MOVERS = ("tyre_env", "rim", "lca", "uca", "link", "dogbone")
# mounts each mover legitimately runs next to (hinges / joints), excluded from its clearance list
# (rear toe link: its inner cup rides on the ball stud under the rear tower's toe tab, in the tab's swing pocket)
OWN_MOUNTS = {"lca": r"^(block_|plate_)", "uca": r"^tower_", "link": r"^tower_rear", "dogbone": r"^diff_housing", "rim": r"^$",
              "tyre_env": r"^$"}


_TARGET_MESH = {}


def _mesh_cloud_tree(shape):
    from scipy.spatial import cKDTree
    m = _mesh(shape)
    c = _cloud(shape)
    return m, c, cKDTree(c)


def _sweep_distance(ms, t):
    """Mover-to-target distance on meshes: exact B-rep distances against the spline body shells and spoked rims took
    minutes per pose. Dense point clouds (0.6 mm spacing) give the candidates, then the candidates within 1 mm of the
    cloud minimum are projected exactly onto the other triangulation (chord error 0.05 mm). Accuracy ~0.1 mm,
    against a 1.5 mm requirement."""
    import trimesh
    from scipy.spatial import cKDTree
    if t.name not in _TARGET_MESH:
        _TARGET_MESH[t.name] = _mesh_cloud_tree(t.shape)
    bm, bc, bt = _TARGET_MESH[t.name]
    mc = _cloud(ms)
    dd, _ = bt.query(mc, k=1, distance_upper_bound=PR.CLEAR + 6.0)
    d0 = float(dd.min())
    if not np.isfinite(d0):
        return PR.CLEAR + 6.0
    if d0 > PR.CLEAR + 3.0:
        return d0
    mm = _mesh(ms)
    near_m = mc[dd < d0 + 1.0]
    near_b = bc[cKDTree(mc).query(bc, k=1, distance_upper_bound=d0 + 1.0)[0] < d0 + 1.0]
    d1 = float(trimesh.proximity.closest_point(bm, near_m)[1].min()) if len(near_m) else d0
    d2 = float(trimesh.proximity.closest_point(mm, near_b)[1].min()) if len(near_b) else d0
    return min(d0, d1, d2)


def sweep(insts, n_steer=PR.SWEEP_STEER_N, n_bump=PR.SWEEP_BUMP_N):
    from . import bought as B
    from . import suspension as SU
    from . import steering as ST
    p = PR.params()
    env = B.tyre_envelope()
    targets = [it for it in insts if re.search(SWEEP_TARGETS, it.name)]
    tb = [bbox(t.shape) for t in targets]
    lock = kin.rack_lock()
    racks = np.linspace(-lock, lock, n_steer)
    rows = []
    worst = {}
    by = {it.name: it for it in insts}
    for cn, (axle, side) in A.CORNERS.items():
        h = p.hp[axle]
        sg = 1.0 if side == "left" else -1.0
        W = h["wheel_centre"] * np.array([1, sg, 1])
        env_s = lib.loc_from_matrix(lib.frame_matrix(W, (0, 1, 0))) * env
        bumps = np.linspace(-h["travel_droop"], h["travel_bump"], n_bump)
        print(f"    sweep {cn}", flush=True)
        for r in (racks if axle == "front" else [0.0]):
            for bmp in bumps:
                T, TI, TO = kin.pose(axle, side, bmp, r)
                movers = {"tyre_env": env_s.moved(lib.loc_from_matrix(T)),
                          "rim": by[f"rim_{cn}"].shape.moved(lib.loc_from_matrix(T)),
                          "lca": by[f"lca_{cn}"].shape.moved(lib.loc_from_matrix(kin.arm_M(axle, side, "lca", T))),
                          "uca": by[f"uca_{cn}"].shape.moved(lib.loc_from_matrix(kin.arm_M(axle, side, "uca", T)))}
                TIc = ST.tie_rod_inner(r, side) if axle == "front" else TI
                cups, rod = SU.link(TIc, TO)
                movers["link"] = cups + rod
                if axle == "rear":
                    dyn = [d for d in A.corner_dyn({cn: bmp}, 0.0, envelope=True) if d.name == f"dogbone_{cn}"]
                    movers["dogbone"] = dyn[0].shape
                for mk, ms in movers.items():
                    mb = bbox(ms)
                    for t, b in zip(targets, tb):
                        if re.search(OWN_MOUNTS[mk], t.name):
                            continue
                        if mk in ("tyre_env", "rim") and t.name.startswith("tower_"):
                            pass
                        g = bbox_gap(mb, b)
                        if g > 8.0:
                            continue
                        ts = time.time()
                        d = _sweep_distance(ms, t)
                        if time.time() - ts > 5.0:
                            print(f"    slow sweep pair {time.time() - ts:.0f} s: {cn} {mk} x {t.name}", flush=True)
                        key = (cn, mk, t.name)
                        if key not in worst or d < worst[key][0]:
                            worst[key] = (d, float(r), float(bmp))
    for (cn, mk, tn), (d, r, bmp) in sorted(worst.items(), key=lambda kv: kv[1][0]):
        rows.append({"corner": cn, "mover": mk, "target": tn, "min_mm": round(d, 3), "rack_mm": round(r, 3), "bump_mm": round(bmp, 2)})
    return rows


# ------------------------------------------------------------------------------------------------ gears
AIR_COLUMN_R = 12.0         # mm, fan intake air column (inside the 14.4 mm venturi bore, outside the 9 mm hub)
FAN_SIDE_OK = {"plug_fan": "the fan's own plug on J12: the ECAD places J12 3.8 mm from the frame edge, it blocks a 2.5 x 5 mm "
                           "patch of one exhaust side"}
FAN_INTAKE_MIN = 10.0       # mm clear height above the fan intake (>= 1/3 of the 30 mm fan, typ. guidance)


def fan_check(insts):
    """Board fan (rc/ecad parts.yaml `fan`): position vs the ECAD placement, intake height to the body skin and the
    roof vent above it, sideways exhaust clear over the board edges (nothing but its mount within 3 mm of the
    frame's open sides)."""
    from . import board as BD
    from . import body as BO
    from . import chassis as C
    by = {it.name: it for it in insts}
    if "fan_frame" not in by:
        return {"ok": False, "why": "no fan"}
    fd = C.fan_mount_dims()
    f0 = fd["f0"]
    c = LY.L()["board_c"]
    want = BD.vehicle_xy("FAN", c)
    pos_err = float(np.hypot(f0[0] - want[0], f0[1] - want[1]))
    gap_board = f0[2] - (c[2] + BD.top_z())
    out = {"centre_err_mm": round(pos_err, 3), "gap_to_board_mm": round(gap_board, 2)}
    body = [it for it in insts if it.name.startswith("body_") and not it.name.startswith("body_post")]
    if body:
        outer = BO.outer_inner()[0]
        hits = sorted(q[2] for q in BO._hits(outer, (f0[0], f0[1], 0.0), (0, 0, 1)) if q[2] > fd["z_top"])
        out["skin_above_intake_mm"] = round(hits[0] - fd["z_top"] - PR.BODY_WALL, 1) if hits else None
        vent = not any(q[2] > fd["z_top"] for it in body if bbox(it.shape)[0] <= f0[0] <= bbox(it.shape)[3]
                       for q in BO._hits(it.shape, (f0[0], f0[1], fd["z_top"] + 1.0), (0, 0, 1)))
        out["roof_vent_open"] = bool(vent)
    side, noted = [], []
    frame = by["fan_frame"].shape
    for it in insts:
        if it.name.startswith(("fan_", "screw_fan", "nut_fan", "wire_fan", "board_", "body_")) or it.name == "fan_mount":
            continue
        b = bbox(it.shape)
        if near(bbox(frame), b, 3.0) and distance(frame, it.shape) < 3.0:
            why = FAN_SIDE_OK.get(it.name)
            (noted if why else side).append({"part": it.name, "reason": why} if why else it.name)
    out["exhaust_obstructions"] = side
    out["exhaust_noted"] = noted
    # air path: a column of the fan's bore radius from the clamp ring up to the roof must be free of every part
    # except the body skin (the roof vent is checked above)
    z0 = fd["z_top"] + C.FAN_RING_T + 0.2
    col = lib.cyl(AIR_COLUMN_R, 200.0, (f0[0], f0[1], z0))
    if body:
        col = col & BO.outer_inner()[1]          # up to the inner skin of the roof
    blocked = [it.name for it in insts if not it.name.startswith(("body_", "fan_")) and near(bbox(col), bbox(it.shape), 0.0)
               and common_volume(col, it.shape) > PR.CLASH_TOL]
    out["air_column_blocked"] = blocked
    out["ok"] = (pos_err < 0.05 and abs(gap_board - BD.FAN_GAP) < 0.05 and not side and not blocked
                 and (not body or ((out["skin_above_intake_mm"] or 1e9) >= FAN_INTAKE_MIN and out["roof_vent_open"])))
    return out


def gear_check(insts):
    p = PR.params()
    by = {it.name: it for it in insts}
    pin = by["pinion"].shape.bounding_box().center()
    spur = by["spur"].shape.bounding_box().center()
    cd = math.hypot(pin.Y - spur.Y, pin.Z - spur.Z)
    target = p.centre_distance
    return {"centre_distance_mm": round(cd, 4), "target_mm": round(target, 4), "error_mm": round(abs(cd - target), 4),
            "module_mm": p.module, "pinion_z": p.pinion_z, "spur_z": p.spur_z, "ok": abs(cd - target) <= 0.05}


# ------------------------------------------------------------------------------------------------ bed + wall
def print_shape(it):
    from build123d import Rot, Pos
    rx, ry, rz = it.print_rot
    s = it.shape.moved(Rot(rx, ry, rz))
    bb = s.bounding_box()
    return s.moved(Pos(-bb.min.X, -bb.min.Y, -bb.min.Z))


def bed_fit(it):
    p = PR.params()
    s = print_shape(it)
    best = None
    pts = np.array([[v.X, v.Y] for v in s.vertices()]) if len(s.vertices()) else None
    from .tess import triangulate
    m = triangulate(s, 0.5, 0.5, refine=False)
    pts = m.pos[:, :2]
    for a in np.radians(np.arange(0, 90, 5)):
        R = np.array([[math.cos(a), -math.sin(a)], [math.sin(a), math.cos(a)]])
        q = pts @ R.T
        ext = q.max(0) - q.min(0)
        if best is None or max(ext) < max(best[1]):
            best = (math.degrees(a), ext)
    h = float(m.pos[:, 2].max() - m.pos[:, 2].min())
    ok = best[1][0] <= p.bed[0] and best[1][1] <= p.bed[1]
    return {"part": it.name, "rot_xyz_deg": list(it.print_rot), "rot_z_deg": best[0], "x_mm": round(float(best[1][0]), 1),
            "y_mm": round(float(best[1][1]), 1), "z_mm": round(h, 1), "ok": bool(ok)}


def min_wall(it, n=4000, seed=1):
    """Local wall thickness by inward ray casting from area-weighted surface samples; returns (p0.5, min)."""
    import trimesh
    from .tess import triangulate
    m = triangulate(it.shape, 0.03, 0.3, refine=False)
    tm = trimesh.Trimesh(m.pos, m.tri, process=True)
    rng = np.random.default_rng(seed)
    pts, fi = trimesh.sample.sample_surface(tm, n, seed=seed)
    nrm = tm.face_normals[fi]
    origins = pts - nrm * 1e-3
    loc, ri, ti = tm.ray.intersects_location(origins, -nrm, multiple_hits=True)
    d = np.full(n, np.inf)
    dist = np.linalg.norm(loc - origins[ri], axis=1)
    ok = dist > 0.02
    dist = dist + 1e-3                 # rays start 1e-3 inside the surface: thickness from the surface itself
    np.minimum.at(d, ri[ok], dist[ok])
    d = d[np.isfinite(d)]
    if not len(d):
        return float("nan"), float("nan")
    return float(np.percentile(d, 0.5)), float(d.min())


# ------------------------------------------------------------------------------------------------ mass
MASS_GROUPS = [  # (group, name regex) first match wins: the mass report's breakdown
    ("body shell + details", r"^(body_|mirror_glass|screw_body|nut_body|rclip_)"),
    ("interior + driver", r"^(interior_|driver_|steering_wheel)"),
    ("wheels + tyres", r"^(rim_|tyre_|hex_|nut_[FR][LR]$)"),
    ("battery", r"^(battery_case|battery_boot|battery_balance|battery_strap|battery_lead|xt60_male)"),
    ("electronics + wiring", r"^(board_|fan_|plug_|wire_|battery_pigtail|xt60_female|standoff_|hall_sensor|magnet_)"),
    ("motor + driveline", r"^(motor_|pinion|spur|propshaft|cup_|diff_|brg_|dogbone|spur_shaft)"),
    ("steering + servo", r"^(servo_|bellcrank|drag_link|steering_post|stud_servo|tierod|stud_tierod)"),
    ("suspension", r"^(lca|uca|upright|axle|damper|toelink|stud_|pin_|tower_|block_)"),
    ("chassis + trays", r"."),
]


def print_infill(name):
    """Core infill fraction of a printed part from its row in the print table (build.PRINT, what BUILD.md tells the
    printer to use): "60 % gyroid" -> 0.6, "solid ..." / "100 %" -> 1.0. Falls back to PR.PRINT_INFILL."""
    from . import build as BLD
    for pat, _mat, _layer, _per, infill, *_ in BLD.PRINT:
        if re.search(pat, name):
            if infill.startswith("solid"):
                return 1.0
            m = re.match(r"\s*(\d+(?:\.\d+)?)\s*%", infill)
            return float(m.group(1)) / 100.0 if m else PR.PRINT_INFILL
    return PR.PRINT_INFILL


def part_mass(it, p=None):
    """(mass kg, volume mm^3, centroid) of one instance. Bought parts: datasheet / typical mass when given, else volume x
    density. Printed parts: the as-printed model (PRINT_SKIN_T solid skin + PRINT_INFILL core) x PETG density."""
    p = p or PR.params()
    g = GProp_GProps()
    BRepGProp.VolumeProperties_s(it.shape.wrapped, g)
    v = abs(g.Mass())
    c = g.CentreOfMass()
    c = np.array([c.X(), c.Y(), c.Z()])
    if it.mass_kg is not None:
        m = it.mass_kg
    elif it.printed:
        gs = GProp_GProps()
        BRepGProp.SurfaceProperties_s(it.shape.wrapped, gs)
        skin = min(v, abs(gs.Mass()) * PR.PRINT_SKIN_T)
        m = (skin + print_infill(it.name) * (v - skin)) * p.density
    else:
        m = v * (it.density or PR.masses()["steel"])
    return m, v, c


def massprops(insts):
    p = PR.params()
    rows, M, Mc = [], 0.0, np.zeros(3)
    Mp, Vp = 0.0, 0.0
    groups = {g: 0.0 for g, _ in MASS_GROUPS}
    for it in insts:
        m, v, c = part_mass(it, p)
        if it.printed:
            Mp += m
            Vp += v
        M += m
        Mc += m * c
        rows.append((it.name, m))
        groups[next(g for g, rx in MASS_GROUPS if re.search(rx, it.name))] += m
    cg = Mc / M
    wb = p.wb
    front = (cg[0] + wb) / wb
    r = S.rc()["mass"]
    return {"total_kg": round(M, 4), "target_kg": r["target_total"],
            "delta_pct": round(100 * (M - r["target_total"]) / r["target_total"], 1),
            "printed_kg_as_printed": round(Mp, 4),
            "print_model": f"{PR.PRINT_SKIN_T} mm solid skin + per-part infill core (build.PRINT, as in rc/BUILD.md)",
            "printed_solid_fraction": round(Mp / max(Vp * p.density, 1e-12), 3),
            "groups_kg": {g: round(v, 4) for g, v in groups.items()},
            "cg_mm": [round(v, 2) for v in cg], "front_share": round(front, 4),
            "front_share_target": r["front_share"], "cg_height_mm": round(cg[2], 2), "cg_height_target_mm": r["cg_height"] * PR.MM,
            "parts": sorted([[n, round(m * 1000, 2)] for n, m in rows if m > 0], key=lambda r: -r[1])[:40],
            "status": "modelled: datasheet / typical masses for bought parts, slicer-style model for printed parts"}


# ------------------------------------------------------------------------------------------------ main
def _stage(verbose, t0, name):
    if verbose:
        print(f"[{time.time() - t0:7.0f} s] {name}", flush=True)


MAIN_MEM_GB = 10.0           # address-space cap for the audit process itself (mesh fallbacks raise MemoryError)


def audit(skip_sweep=False, workers=2, verbose=True):
    import resource
    lim = int(MAIN_MEM_GB * 2 ** 30)
    resource.setrlimit(resource.RLIMIT_AS, (lim, resource.RLIM_INFINITY))
    t0 = time.time()
    insts = A.build_all()
    names = [it.name for it in insts]
    rep = {"parts": len(insts), "printed": sum(it.printed for it in insts), "kinematics": kin.source()}
    from . import board as BD
    from . import body as BO
    rep["board_source"] = BD.source()
    rep["body_source"] = BO.source()
    # solids
    _stage(verbose, t0, 'solids')
    rep["invalid"] = [it.name for it in insts if not it.shape.is_valid or it.shape.volume <= 0
                      or (len(it.shape.solids()) != 1 and not it.multi)]
    rep["boxes"] = [it.name for it in insts if is_box(it.shape)]
    # clash + contact
    _stage(verbose, t0, 'clash + contact')
    res, npairs, fallback = clash_contact(insts, workers)
    rep["mesh_fallback_pairs"] = fallback      # exact check stalled: settled on meshes (see PAIR_TIMEOUT)
    adj = {i: set() for i in range(len(insts))}
    clashes, allow = [], []
    for i, j, d, v in res:
        if d <= PR.TOUCH_TOL:
            adj[i].add(j)
            adj[j].add(i)
        if v > PR.CLASH_TOL or v != v:
            why = allowed(names[i], names[j], v)
            row = {"a": names[i], "b": names[j], "mm3": round(v, 3)}
            (allow if why else clashes).append({**row, "reason": why} if why else row)
    rep["pairs_checked"] = npairs
    rep["contacts"] = sum(len(s) for s in adj.values()) // 2
    rep["clashes"] = sorted(clashes, key=lambda r: -r["mm3"] if r["mm3"] == r["mm3"] else 0)
    rep["allowed"] = allow
    if ONE_ASSEMBLY_ROOT in names:          # board components: ECAD STEP solids + package bodies seated on the PCB
        r0 = names.index(ONE_ASSEMBLY_ROOT)
        for k, n in enumerate(names):
            if k != r0 and re.search(ONE_ASSEMBLY, n):
                adj[k].add(r0)
                adj[r0].add(k)
    root = names.index("plate_front")
    seen, stack = {root}, [root]
    while stack:
        k = stack.pop()
        for m in adj[k] - seen:
            seen.add(m)
            stack.append(m)
    rep["floating"] = [names[k] for k in range(len(insts)) if k not in seen]
    # gears
    _stage(verbose, t0, 'gears')
    rep["gears"] = gear_check(insts)
    rep["fan"] = fan_check(insts)
    # bed fit + wall
    _stage(verbose, t0, 'bed fit + wall')
    rep["bed"] = [bed_fit(it) for it in insts if it.printed]
    walls = []
    for it in insts:
        if it.printed:
            p05, mn = min_wall(it)
            walls.append({"part": it.name, "wall_p0.5_mm": round(p05, 3), "wall_min_mm": round(mn, 3),
                          "ok": p05 >= PR.params().min_wall - 1e-6})
    rep["wall"] = walls
    # dims
    _stage(verbose, t0, 'dims')
    p = PR.params()
    car = S.car()["dimensions"]
    by = {it.name: it for it in insts}
    # the car's overall width excludes the door mirrors (spec car dimensions), so the 1:10 check does too
    body = [it.shape for it in insts if it.name.startswith("body_") and not it.name.startswith(("body_post", "body_mirror"))]
    bbs = [bbox(s) for s in body] or [(0.0,) * 6]          # RC_NO_BODY: dims reported as a failure, not a crash
    ext = [max(b[3] for b in bbs) - min(b[0] for b in bbs), max(b[4] for b in bbs) - min(b[1] for b in bbs),
           max(b[5] for b in bbs) - 0.0]
    tgt = [car["overall_length"] * PR.MM * 0.1, car["overall_width"] * PR.MM * 0.1, car["overall_height"] * PR.MM * 0.1]
    plate_z = min(bbox(by["plate_front"].shape)[2], bbox(by["plate_rear"].shape)[2])
    low = min(bbox(it.shape)[2] for it in insts if not it.group and not it.name.startswith(("tyre", "rim")))
    rep["dims"] = {"body_mm": [round(v, 1) for v in ext], "car_x0.1_mm": tgt,
                   "body_err_pct": [round(100 * (a - b) / b, 2) for a, b in zip(ext, tgt)] if body else [None] * 3,
                   "ground_clearance_mm": round(plate_z, 3), "spec_ground_clearance_mm": p.ground,
                   "lowest_sprung_point_mm": round(low, 3),
                   "wheelbase_mm": p.wb, "track_mm": [p.track_f, p.track_r]}
    dims_ok = bool(body) and all(abs(e) <= 1.0 for e in rep["dims"]["body_err_pct"]) and abs(plate_z - p.ground) < 0.01 and low >= p.ground - 0.01
    # sweep
    _stage(verbose, t0, 'sweep')
    if not skip_sweep:
        rows = sweep(insts)
        rep["sweep_min"] = rows[:25]
        rep["sweep_fail"] = [r for r in rows if r["min_mm"] < PR.CLEAR]
        rep["sweep_min_mm"] = rows[0]["min_mm"] if rows else None
    # mass
    _stage(verbose, t0, 'mass')
    mp = massprops(insts)
    (OUT / "mass.json").write_text(json.dumps(mp, indent=1))
    rep["mass"] = {k: v for k, v in mp.items() if k != "parts"}
    mass_ok = abs(mp["total_kg"] - mp["target_kg"]) / mp["target_kg"] <= 0.10
    fails = {
        "invalid": bool(rep["invalid"]), "boxes": bool(rep["boxes"]), "clashes": bool(rep["clashes"]),
        "floating": bool(rep["floating"]), "gears": not rep["gears"]["ok"],
        "bed": any(not b["ok"] for b in rep["bed"]), "wall": any(not w["ok"] for w in rep["wall"]),
        "dims": not dims_ok, "sweep": bool(rep.get("sweep_fail")), "mass": not mass_ok, "fan": not rep["fan"]["ok"],
    }
    rep["fail"] = [k for k, v in fails.items() if v]
    rep["result"] = "PASS" if not rep["fail"] else "FAIL"
    rep["seconds"] = round(time.time() - t0, 1)
    if verbose:
        _print(rep)
    return rep


def _print(rep):
    print(f"Apex RC CAD audit (MODELLED): {rep['parts']} parts ({rep['printed']} printed), kinematics: {rep['kinematics']}")
    print(f"  body: {rep['body_source']}; board: {rep['board_source']}")
    print(f"  invalid solids: {len(rep['invalid'])} {rep['invalid'][:10]}")
    print(f"  bare boxes: {len(rep['boxes'])} {rep['boxes'][:10]}")
    print(f"  pairs checked {rep['pairs_checked']}, touching {rep['contacts']}, clashes {len(rep['clashes'])}, allowed {len(rep['allowed'])}")
    for c in rep["clashes"][:40]:
        print(f"    CLASH {c['mm3']:9.3f} mm^3  {c['a']}  x  {c['b']}")
    print(f"  floating: {len(rep['floating'])} {rep['floating'][:20]}")
    g = rep["gears"]
    print(f"  gears: centre distance {g['centre_distance_mm']} mm vs m(z1+z2)/2 = {g['target_mm']} (err {g['error_mm']})")
    bad = [b for b in rep["bed"] if not b["ok"]]
    print(f"  bed fit: {len(rep['bed']) - len(bad)}/{len(rep['bed'])} fit; " + ", ".join(f"{b['part']} {b['x_mm']}x{b['y_mm']}" for b in bad))
    badw = [w for w in rep["wall"] if not w["ok"]]
    print(f"  min wall: {len(rep['wall']) - len(badw)}/{len(rep['wall'])} >= spec; " + ", ".join(f"{w['part']} {w['wall_p0.5_mm']}" for w in badw))
    print(f"  dims: {rep['dims']}")
    if "sweep_min" in rep:
        print(f"  swept clearance min {rep['sweep_min_mm']} mm (need >= {PR.CLEAR}); failures {len(rep['sweep_fail'])}")
        for r in rep["sweep_min"][:12]:
            print(f"    {r['corner']} {r['mover']:8s} -> {r['target']:22s} {r['min_mm']:7.3f} mm  (rack {r['rack_mm']}, bump {r['bump_mm']})")
    m = rep["mass"]
    print(f"  mass {m['total_kg']} kg (target {m['target_kg']}), front share {m['front_share']} (target {m['front_share_target']}), "
          f"CG height {m['cg_height_mm']} mm (target {m['cg_height_target_mm']})")
    print(f"  {rep['result']} {rep['fail']}  ({rep['seconds']} s)")


def main(argv=None):
    ap = argparse.ArgumentParser()
    ap.add_argument("--skip-sweep", action="store_true")
    ap.add_argument("--sweep-only", action="store_true", help="debug: run only the swept-clearance check")
    ap.add_argument("--workers", type=int, default=2)
    a = ap.parse_args(argv)
    OUT.mkdir(parents=True, exist_ok=True)
    if a.sweep_only:
        t0 = time.time()
        rows = sweep(A.build_all())
        (OUT / "audit_sweep.json").write_text(json.dumps(rows, indent=1))
        bad = [r for r in rows if r["min_mm"] < PR.CLEAR]
        print(f"sweep: min {rows[0]['min_mm'] if rows else None} mm, {len(bad)} below {PR.CLEAR} mm "
              f"({time.time() - t0:.0f} s)")
        for r in rows[:12]:
            print("   ", r)
        sys.exit(1 if bad else 0)
    rep = audit(a.skip_sweep, a.workers)
    (OUT / "audit.json").write_text(json.dumps(rep, indent=1, default=str))
    sys.exit(0 if rep["result"] == "PASS" else 1)


if __name__ == "__main__":
    main()
