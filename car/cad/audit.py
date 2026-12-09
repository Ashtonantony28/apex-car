"""Audit of the Apex GT CAD (CLAUDE.md rule 6): `python -m car.cad.audit [--jobs 2] [--skip-sweep]`.

Exits non-zero if any requirement fails. Writes out/car/audit.json and docs/CAR-CAD.md. All results MODELLED.

1. Solids: every solid is_valid; no bare-box placeholders (a solid whose faces are six planes).
2. Interference: exact B-rep common volume of every pair of solids that can touch; > CLASH_MM3 fails unless the pair
   is on ALLOW with a reason.
3. Contact graph: parts closer than GAP_TOL are connected; every part must reach the spaceframe.
4. Swept wheels: tyre envelope and rim of all four corners over the full steer x travel grid against everything
   that does not turn with the wheel (body, frame, arms, links, dampers, powertrain, steering); the body arches
   need ARCH_MIN, everything else SWEEP_MIN.
5. Extreme poses: the interference check repeated for every pair involving a moving part at full lock both ways
   with the car rolled both ways (full bump one side, full droop the other).

Method: candidate pairs come from bounding boxes, then from surface point clouds (SAMPLE mm spacing, so a cloud
distance above NEAR cannot hide a gap below GAP_TOL); only those pairs get the exact OCCT distance
(BRepExtrema_DistShapeShape) and, when they touch, the exact common volume (BRepAlgoAPI_Common). Pair results are
cached on a geometric fingerprint of both solids, so a re-run after a local change is quick.
"""
from __future__ import annotations

import argparse
import fnmatch
import gc
import hashlib
import json
import multiprocessing as mp
import sys
import time
from pathlib import Path

import numpy as np
from scipy.spatial import cKDTree

from apex import spec as apex_spec
from car.cad import util as U

CLASH_MM3 = 1.0          # interference threshold (task requirement)
GAP_TOL = 0.6            # mm: parts this close are in contact (modelled running clearances are <= 0.5 mm)
SAMPLE = 6.0             # mm: surface sampling for the candidate search
NEAR = 12.0              # mm: cloud distance below which a pair gets the exact check (> 2 * SAMPLE / sqrt(2) + GAP_TOL)
ARCH_MIN = 15.0          # mm: swept tyre to body (task requirement)
SWEEP_MIN = 5.0          # mm: swept tyre / rim to anything else that does not turn with the wheel
SWEEP_NEAR = 45.0        # mm: cloud distance below which a swept pair gets the exact distance
N_STEER, N_BUMP = 9, 7   # swept grid (same as sim.kinematics.sweep_envelope)
CLOUD_ERR = 12.0         # mm: max error of a cloud-to-cloud distance (wheel cloud at 10 mm, part clouds at SAMPLE)
PROBE_FACES, PROBE_DEPTH = 40, 0.02   # verification of a reported overlap: faces probed per common solid, depth (mm)
PAIR_CACHE = U.CACHE / "audit_pairs.json"
# Skin x skin pairs (two spline body panels that follow one another along a seam for hundreds of mm): the exact
# B-rep distance / common of two such lofts takes minutes per pair, so they are checked by sampling instead:
SKIN_MIN_LENGTH = 800.0  # mm: both solids are spline-surfaced body panels / glass at least this long -> sampled method
#                          (the sills, 10 faces and 1.6 m long, took 440 s per pair with the exact method)
SKIN_SPACING = 1.0       # mm: surface sampling of the faces near the other panel
SKIN_BAND = 2.0          # mm: sampled points this close to the other panel are classified inside / outside it
SKIN_DEPTH = 0.05        # mm: a surface point of one panel this deep inside the other counts as penetration
SKIN_EXACT = 3           # closest sampled points per side refined with an exact point-to-face distance
SKIN_K = 4               # nearest samples of the other panel whose tangent planes a point must all lie behind
SKIN_VERIFY = 12         # penetration candidates per side confirmed with the exact solid classifier

# (pattern a, pattern b, reason): pairs allowed to share volume. fnmatch patterns on part names, either order.
ALLOW = [
]
# Pairs wholly inside the imported Redline engine are not re-audited here (its press fits, threads and gaskets are
# audited by redline-engine cad/audit.py); they still count for the contact graph. Engine x anything else is audited.
DELEGATED = "engine/"

_PARTS = None            # worker globals (fork)
MEMORY_LIMIT_MB = 5000   # per process: abort with a traceback instead of letting the kernel OOM-kill the container


_CURRENT = ""            # pair a pool worker is computing (reported by the memory guard)


def _worker_init(parent: int) -> None:
    memory_guard(parent=parent)


def memory_guard(limit_mb: float = MEMORY_LIMIT_MB, parent: int = 0) -> None:
    """Start a daemon thread that dumps all Python stacks and exits (code 3) if this process' resident memory
    passes limit_mb (a runaway OCCT boolean or mesh otherwise takes the whole container down)."""
    import faulthandler
    import os
    import threading

    def watch():
        while True:
            time.sleep(0.25)
            with open("/proc/self/statm") as f:
                mb = int(f.read().split()[1]) * os.sysconf("SC_PAGE_SIZE") / 1e6
            if mb > limit_mb:
                sys.stderr.write(f"MEMORY GUARD: resident {mb:.0f} MB > {limit_mb:.0f} MB in pid {os.getpid()} {_CURRENT}\n")
                faulthandler.dump_traceback(all_threads=True)
                sys.stderr.flush()
                if parent:                       # a pool worker: a lost task would hang the pool, so stop the run
                    import signal
                    os.kill(parent, signal.SIGTERM)
                os._exit(3)
    threading.Thread(target=watch, daemon=True).start()


# ------------------------------------------------------------------------------------------------ geometry
def fingerprint(shape) -> str:
    bb = shape.bounding_box()
    txt = f"{shape.volume:.3f}|{shape.area:.3f}|" + "|".join(f"{v:.3f}" for v in (*bb.min, *bb.max))
    return hashlib.sha256(txt.encode()).hexdigest()[:16]


def bbox(shape) -> np.ndarray:
    bb = shape.bounding_box()
    return np.array([bb.min.X, bb.min.Y, bb.min.Z, bb.max.X, bb.max.Y, bb.max.Z])


def box_gap(a: np.ndarray, b: np.ndarray) -> float:
    d = np.maximum(np.maximum(a[:3] - b[3:], b[:3] - a[3:]), 0.0)
    return float(np.linalg.norm(d))


def triangles(shape, lin: float = 0.2, ang: float = 0.3):
    """(vertices, triangles) of a shape; faces OCCT cannot mesh are skipped (their edges are still sampled by
    the neighbouring faces)."""
    from OCP.BRep import BRep_Tool
    from OCP.BRepMesh import BRepMesh_IncrementalMesh
    from OCP.TopLoc import TopLoc_Location
    BRepMesh_IncrementalMesh(shape.wrapped, lin, False, ang, True)
    V, T, n0 = [], [], 0
    for f in shape.faces():
        loc = TopLoc_Location()
        poly = BRep_Tool.Triangulation_s(f.wrapped, loc)
        if poly is None:
            continue
        tr = loc.Transformation()
        for i in range(1, poly.NbNodes() + 1):
            p = poly.Node(i).Transformed(tr)
            V.append((p.X(), p.Y(), p.Z()))
        for i in range(1, poly.NbTriangles() + 1):
            a, b, c = poly.Triangle(i).Get()
            T.append((n0 + a - 1, n0 + b - 1, n0 + c - 1))
        n0 += poly.NbNodes()
    return np.array(V, float).reshape(-1, 3), np.array(T, dtype=np.int64).reshape(-1, 3)


def cloud(shape, spacing: float = SAMPLE) -> np.ndarray:
    """Points on the surface of a shape, no further apart than `spacing` (from a fine tessellation)."""
    V, T = triangles(shape)
    if len(T) == 0:
        return V
    tri = V[T]                                                    # (n, 3, 3)
    # sample each triangle on a lattice along the two edges at the corner where their step counts multiply to
    # the least (long thin triangles on tubes then cost ~ length / spacing points, not its square)
    E = np.linalg.norm(tri[:, [1, 2, 0]] - tri, axis=2)           # edge k: vertex k -> k + 1
    N = np.clip(np.ceil(E / spacing).astype(int), 1, 2000)
    cost = np.stack([N[:, 0] * N[:, 2], N[:, 1] * N[:, 0], N[:, 2] * N[:, 1]], axis=1)   # corner k: edges k and k - 1
    k0 = np.argmin(cost, axis=1)
    idx = np.arange(len(tri))
    A, B, C = tri[idx, k0], tri[idx, (k0 + 1) % 3], tri[idx, (k0 + 2) % 3]
    nu, nw = N[idx, k0], N[idx, (k0 + 2) % 3]
    out = [V]
    code = nu.astype(np.int64) * 4096 + nw
    for cd in np.unique(code):
        a_, b_ = int(cd // 4096), int(cd % 4096)
        if a_ == 1 and b_ == 1:
            continue
        m = code == cd
        i, j = np.meshgrid(np.arange(a_ + 1) / a_, np.arange(b_ + 1) / b_, indexing="ij")
        ok = i + j <= 1.0 + 1e-9
        u, w = i[ok], j[ok]
        Pm = A[m][:, None, :] * (1 - u - w)[None, :, None] + B[m][:, None, :] * u[None, :, None] + C[m][:, None, :] * w[None, :, None]
        out.append(Pm.reshape(-1, 3))
    return np.vstack(out).astype(np.float32).astype(float)


def distance(a, b) -> float:
    from OCP.BRepExtrema import BRepExtrema_DistShapeShape
    d = BRepExtrema_DistShapeShape(a.wrapped, b.wrapped)
    d.Perform()
    return float(d.Value()) if d.IsDone() else float("nan")


def common_volume(a, b) -> float:
    """Volume shared by two solids (mm^3), verified.

    BRepAlgoAPI_Common alone is not trusted: when two solids only touch on coincident faces (a stud in its bore,
    a disc clamped against a hub) OCCT can classify one whole solid as inside the other and return its full
    volume. A reported overlap therefore only counts if a point just inside the common shape is inside BOTH
    solids according to the independent point classifier (BRepClass3d_SolidClassifier)."""
    from OCP.BRepAlgoAPI import BRepAlgoAPI_Common
    from OCP.BRepGProp import BRepGProp
    from OCP.GProp import GProp_GProps
    op = BRepAlgoAPI_Common(a.wrapped, b.wrapped)
    op.Build()
    if not op.IsDone():
        return float("nan")
    g = GProp_GProps()
    BRepGProp.VolumeProperties_s(op.Shape(), g)
    v = abs(float(g.Mass()))
    if v <= CLASH_MM3:
        return v
    from build123d import Compound
    probes, hits = 0, 0
    for sol in Compound(op.Shape()).solids():
        for f in sol.faces()[:PROBE_FACES]:
            try:
                p0 = f.position_at(0.5, 0.5)
                n = f.normal_at(p0)
            except Exception:                                      # noqa: BLE001
                continue
            for sgn in (-1.0, 1.0):
                q = (p0.X + sgn * PROBE_DEPTH * n.X, p0.Y + sgn * PROBE_DEPTH * n.Y, p0.Z + sgn * PROBE_DEPTH * n.Z)
                if contains_point(sol, q):
                    probes += 1
                    hits += contains_point(a, q) and contains_point(b, q)
                    break
    if probes and hits == 0:
        return 0.0                 # kernel artefact: nothing of the reported common shape is inside both solids
    return v


def contains_point(solid, pt) -> bool:
    from OCP.BRepClass3d import BRepClass3d_SolidClassifier
    from OCP.gp import gp_Pnt
    from OCP.TopAbs import TopAbs_IN
    c = BRepClass3d_SolidClassifier(solid.wrapped, gp_Pnt(*map(float, pt)), 1e-6)
    return c.State() == TopAbs_IN


def is_bare_box(solid) -> bool:
    from build123d import GeomType
    fs = solid.faces()
    return len(fs) == 6 and all(f.geom_type == GeomType.PLANE for f in fs)


# ------------------------------------------------------------------------------------------------ items
class Item:
    """One solid of one part."""
    __slots__ = ("name", "part", "shape", "bb", "fp", "pts", "tree", "system", "moving", "skin")

    def __init__(self, name, part, shape, moving=False):
        self.name, self.part, self.shape, self.moving = name, part, shape, moving
        self.system = part.system
        self.bb = bbox(shape)
        self.fp = None
        self.skin = None
        self.pts = None
        self.tree = None

    def prepare(self):
        if self.pts is None:
            self.fp = fingerprint(self.shape)
            self.pts = cloud(self.shape)
            self.tree = cKDTree(self.pts)
        return self


def items_of(parts, moving=False) -> list:
    out = []
    for p in parts:
        ss = p.shape.solids()
        for k, s in enumerate(ss):
            out.append(Item(p.name if len(ss) == 1 else f"{p.name}#{k + 1}", p, s, moving))
    return out


def cloud_distance(a: Item, b: Item, bound: float) -> float:
    """Min distance between the two point clouds, or inf if above `bound`."""
    small, big = (a, b) if len(a.pts) <= len(b.pts) else (b, a)
    d, _ = big.tree.query(small.pts, k=1, distance_upper_bound=bound)
    return float(d.min())


def allowed(n1: str, n2: str):
    for pa, pb, why in ALLOW:
        if (fnmatch.fnmatch(n1, pa) and fnmatch.fnmatch(n2, pb)) or (fnmatch.fnmatch(n2, pa) and fnmatch.fnmatch(n1, pb)):
            return why
    return None


def delegated(n1: str, n2: str) -> bool:
    return n1.startswith(DELEGATED) and n2.startswith(DELEGATED)


def is_skin(it) -> bool:
    """A long spline-surfaced body panel or glass (not a post, stay, lens or mirror)."""
    if it.skin is None:
        from build123d import GeomType
        it.skin = bool(it.name.startswith("body/") and float((it.bb[3:] - it.bb[:3]).max()) >= SKIN_MIN_LENGTH
                       and any(f.geom_type == GeomType.BSPLINE for f in it.shape.faces()))
    return it.skin


def _local(shape, bb, tol):
    from build123d import Compound
    fs = [f for f in shape.faces() if box_gap(bbox(f), bb) < tol]
    return Compound(fs) if fs else None


def _pt_dist(pt, shape) -> float:
    from build123d import Vertex
    return distance(Vertex(*map(float, pt)), shape)


def cloud_normals(shape, spacing: float):
    """(points, outward unit normals) sampled on the faces of a shape no further apart than `spacing`."""
    from OCP.BRep import BRep_Tool
    from OCP.BRepMesh import BRepMesh_IncrementalMesh
    from OCP.TopAbs import TopAbs_REVERSED
    from OCP.TopLoc import TopLoc_Location
    BRepMesh_IncrementalMesh(shape.wrapped, 0.2, False, 0.3, False)   # serial: runs in forked workers
    P_, N_ = [], []
    for f in shape.faces():
        loc = TopLoc_Location()
        poly = BRep_Tool.Triangulation_s(f.wrapped, loc)
        if poly is None:
            continue
        tr = loc.Transformation()
        V = np.array([(q.X(), q.Y(), q.Z()) for q in (poly.Node(i).Transformed(tr) for i in range(1, poly.NbNodes() + 1))])
        T = np.array([poly.Triangle(i).Get() for i in range(1, poly.NbTriangles() + 1)], dtype=np.int64) - 1
        if f.wrapped.Orientation() == TopAbs_REVERSED:
            T = T[:, [0, 2, 1]]
        tri = V[T]
        nrm = np.cross(tri[:, 1] - tri[:, 0], tri[:, 2] - tri[:, 0])
        ln = np.linalg.norm(nrm, axis=1)
        ok = ln > 1e-12
        tri, nrm = tri[ok], nrm[ok] / ln[ok, None]
        E = np.linalg.norm(tri[:, [1, 2, 0]] - tri, axis=2).max(axis=1)
        n = np.clip(np.ceil(E / spacing).astype(int), 1, 400)
        for k in np.unique(n):
            m = n == k
            i, j = np.meshgrid(np.arange(k + 1) / k, np.arange(k + 1) / k, indexing="ij")
            keep = i + j <= 1.0 + 1e-9
            u, w = i[keep], j[keep]
            pts = (tri[m][:, None, 0, :] * (1 - u - w)[None, :, None] + tri[m][:, None, 1, :] * u[None, :, None]
                   + tri[m][:, None, 2, :] * w[None, :, None])
            P_.append(pts.reshape(-1, 3))
            N_.append(np.repeat(nrm[m], len(u), axis=0))
    if not P_:
        return np.zeros((0, 3)), np.zeros((0, 3))
    return np.vstack(P_), np.vstack(N_)


def skin_pair(a, b) -> tuple:
    """(distance, overlap volume estimate) of two skin panels by sampling (see SKIN_* above).

    Distance: the faces of each panel near the other are sampled at SKIN_SPACING with their outward normals; the
    SKIN_EXACT closest points of each side are refined with the exact point-to-face distance, so the result is
    an upper bound within SKIN_SPACING^2 / (8 x local radius) of the true gap on smooth faces. Overlap: a
    surface point of one panel is a penetration candidate when it lies behind the tangent planes of all its
    SKIN_K nearest samples of the other panel by more than SKIN_DEPTH (all of them, so a point beside a convex
    edge is not miscounted); up to SKIN_VERIFY candidates are confirmed with the exact solid classifier and the
    confirmed share scales the estimate, each candidate counting SKIN_SPACING^2 x its depth. An overlap smaller
    than about one sample cell (1 mm^2) can be missed."""
    la, lb = _local(a, bbox(b), NEAR), _local(b, bbox(a), NEAR)
    if la is None or lb is None:
        return float("inf"), 0.0

    def crop(pn, bb):
        m = np.all((pn[0] >= bb[:3] - NEAR) & (pn[0] <= bb[3:] + NEAR), axis=1)
        return pn[0][m], pn[1][m]
    (pa, na), (pb, nb) = crop(cloud_normals(la, SKIN_SPACING), bbox(lb)), crop(cloud_normals(lb, SKIN_SPACING), bbox(la))
    if len(pa) == 0 or len(pb) == 0:
        return float("inf"), 0.0
    ta, tb = cKDTree(pa), cKDTree(pb)
    da, _ = tb.query(pa, k=1, distance_upper_bound=NEAR)
    db, _ = ta.query(pb, k=1, distance_upper_bound=NEAR)
    d = min(float(da.min()), float(db.min()))
    if d > NEAR:
        return d, 0.0
    for pts, dd, other in ((pa, da, lb), (pb, db, la)):
        for k in np.argsort(dd)[:SKIN_EXACT]:
            d = min(d, _pt_dist(pts[k], other))
    vol = 0.0
    if d < SKIN_DEPTH:
        for pts, dd, tree, op, on, solid in ((pa, da, tb, pb, nb, b), (pb, db, ta, pa, na, a)):
            cand = pts[dd < SKIN_BAND]
            if len(cand) == 0:
                continue
            _, idx = tree.query(cand, k=SKIN_K)
            depth = -np.einsum("nkj,nkj->nk", cand[:, None, :] - op[idx], on[idx]).max(axis=1)   # least depth of the k planes
            deep = depth > SKIN_DEPTH
            if not deep.any():
                continue
            q, dq = cand[deep], depth[deep]
            pick = np.linspace(0, len(q) - 1, min(len(q), SKIN_VERIFY)).astype(int)
            share = float(np.mean([contains_point(solid, q[k]) for k in pick]))
            vol += share * SKIN_SPACING ** 2 * float(dq.sum())
    return d, vol


# ------------------------------------------------------------------------------------------------ pair engine
def _exact(ij):
    global _CURRENT
    i, j = ij
    a, b = _PARTS[i], _PARTS[j]
    _CURRENT = f"({a.name} x {b.name})"
    t = time.time()
    try:
        if is_skin(a) and is_skin(b):
            d, v = skin_pair(a.shape, b.shape)
            return i, j, d, v, time.time() - t, ""
        d = distance(a.shape, b.shape)
        # pairs inside the imported engine are only needed for the contact graph (their fits are audited upstream)
        v = common_volume(a.shape, b.shape) if d < 1e-4 and not delegated(a.name, b.name) else 0.0
    except Exception as e:                                      # noqa: BLE001
        return i, j, float("nan"), float("nan"), time.time() - t, repr(e)
    return i, j, d, v, time.time() - t, ""


def check_pairs(items: list, pairs: list, jobs: int, label: str, cache: dict) -> list:
    """Exact (distance, common volume) for the candidate index pairs; returns [(i, j, d, v)]."""
    global _PARTS
    res, todo = [], []
    for i, j in pairs:
        key = "|".join(sorted((items[i].fp, items[j].fp)))
        if key in cache:
            res.append((i, j, *cache[key]))
        else:
            todo.append((i, j))
    print(f"[{label}] {len(pairs)} near pairs, {len(todo)} to compute", flush=True)
    if todo:
        _PARTS = items
        t0 = time.time()
        with mp.get_context("fork").Pool(jobs, initializer=_worker_init, initargs=(__import__("os").getpid(),)) as pool:
            for k, (i, j, d, v, dt, err) in enumerate(pool.imap_unordered(_exact, todo, chunksize=2)):
                if err:
                    print(f"  ! {items[i].name} x {items[j].name}: {err}", flush=True)
                key = "|".join(sorted((items[i].fp, items[j].fp)))
                cache[key] = (d, v)
                res.append((i, j, d, v))
                if dt > 60:
                    print(f"  slow pair {dt:.0f} s: {items[i].name} x {items[j].name}", flush=True)
                    save_cache(cache)
                if (k + 1) % 100 == 0:
                    print(f"  {k + 1}/{len(todo)} ({time.time() - t0:.0f} s)", flush=True)
                    save_cache(cache)
        save_cache(cache)
    return res


def load_cache() -> dict:
    if PAIR_CACHE.exists():
        return {k: tuple(v) for k, v in json.loads(PAIR_CACHE.read_text()).items()}
    return {}


def save_cache(cache: dict) -> None:
    PAIR_CACHE.parent.mkdir(parents=True, exist_ok=True)
    PAIR_CACHE.write_text(json.dumps(cache))


RIGID_GROUPS = ("fixed", "upright", "lca", "uca")   # suspension motion groups (Part.note set by suspension.corner_left)


def same_rigid_group(a, b) -> bool:
    """Both solids belong to the same rigid motion group of the same corner: their relative position is the same
    in every pose, so the static check already covers the pair."""
    return (a.moving and b.moving and a.part.note in RIGID_GROUPS and a.part.note == b.part.note
            and a.name.split("/")[0] == b.name.split("/")[0])


def near_pairs(items: list, only_moving: bool = False) -> tuple:
    """(pairs whose clouds are within NEAR, pairs where one solid lies wholly inside the other's bounding box).
    only_moving (posed re-checks): pairs of two fixed parts and pairs inside one rigid motion group are skipped."""
    n = len(items)
    B = np.array([it.bb for it in items])
    order = np.argsort(B[:, 0])
    near, inside = [], []
    for a_pos, i in enumerate(order):
        for j in order[a_pos + 1:]:
            if B[j, 0] > B[i, 3] + NEAR:
                break
            if only_moving and (not (items[i].moving or items[j].moving) or same_rigid_group(items[i], items[j])):
                continue
            if items[i].part is items[j].part:
                continue
            if box_gap(B[i], B[j]) > NEAR:
                continue
            a, b = items[i], items[j]
            if cloud_distance(a, b, NEAR) <= NEAR:
                near.append((min(i, j), max(i, j)))
            else:
                for s, big in ((a, b), (b, a)):
                    if np.all(s.bb[:3] >= big.bb[:3]) and np.all(s.bb[3:] <= big.bb[3:]) and contains_point(big.shape, s.pts[0]):
                        inside.append((s.name, big.name))
    return near, inside


def analyse(items: list, res: list) -> dict:
    """Clashes, allowed overlaps and contact edges from exact pair results."""
    clashes, allowed_hits, edges, errors = [], [], [], []
    for i, j, d, v in res:
        a, b = items[i].name, items[j].name
        if d != d or v != v:
            errors.append([a, b])
            continue
        if d <= GAP_TOL:
            edges.append((i, j))
        if v > CLASH_MM3:
            why = allowed(a, b)
            (allowed_hits if why else clashes).append({"a": a, "b": b, "volume_mm3": round(v, 2), **({"reason": why} if why else {})})
    return {"clashes": clashes, "allowed": allowed_hits, "edges": edges, "errors": errors}


def floating(items: list, edges: list) -> list:
    """Parts with no chain of contacts to a spaceframe tube."""
    part_ids = {}
    for it in items:
        part_ids.setdefault(id(it.part), it.part)
    adj = {k: set() for k in part_ids}
    for i, j in edges:
        a, b = id(items[i].part), id(items[j].part)
        adj[a].add(b)
        adj[b].add(a)
    seen = {k for k, p in part_ids.items() if p.name.startswith("frame/")}
    stack = list(seen)
    while stack:
        k = stack.pop()
        for m in adj[k]:
            if m not in seen:
                seen.add(m)
                stack.append(m)
    return sorted(p.name for k, p in part_ids.items() if k not in seen)


# ------------------------------------------------------------------------------------------------ swept wheels
def tyre_envelope(axle: str):
    """Smooth solid of revolution that contains the tyre (its profile without the tread pattern), wheel frame."""
    from build123d import Axis, revolve
    from car.cad import wheels as W
    d = W.dims(axle)
    ro, rr, w, wr = d["ro"], d["rr"], d["w"] / 2, d["wr"] / 2
    h = ro - rr
    outer = [(rr + 2.0, wr + 1.0), (rr + 0.16 * h, wr + 7.0), (rr + 0.50 * h, w), (rr + 0.80 * h, w - 5.0), (ro - 9.0, w - 16.0),
             (ro - 2.0, w - 34.0), (ro, 0.0)]
    mir = lambda pts: [(r, -a) for r, a in pts]
    face = U.ra_face([("S", outer, (1, 0.6), (0, -1)), ("S", mir(outer[::-1]), (0, -1), (-1, 0.6)), ("L", mir(outer[:1])[0], outer[0])])
    return revolve(face, Axis.Z)


def sweep_grid(axle: str):
    from sim import kinematics as K
    s = apex_spec.car()["suspension"][axle]
    bumps = np.linspace(-s["travel_droop"], s["travel_bump"], N_BUMP)
    steers = np.linspace(-K.rack_lock("car"), K.rack_lock("car"), N_STEER) if axle == "front" else np.array([0.0])
    return steers, bumps


def swept(fixed_items: list, jobs: int) -> dict:
    """Min clearance of each wheel (tyre envelope, rim) over the grid, per obstacle class and overall."""
    from build123d import Location
    from car.cad import suspension as S
    cls = lambda it: {"body": "body", "glass": "body", "chassis": "frame", "powertrain": "powertrain", "steering": "steering",
                      "interior": "interior", "electrics": "interior"}.get(it.system, "suspension")
    fixed_items = [it for it in fixed_items if not it.moving]
    B = np.array([it.bb for it in fixed_items])
    out = {}
    worst = {}
    for axle, side in S.CORNERS:
        tag = ("F" if axle == "front" else "R") + ("L" if side == "left" else "R")
        Bw, wc = S.wheel_frame(axle)
        Lw = U.loc_from_matrix(Bw, wc)
        env = Lw * tyre_envelope(axle)
        rim = [sh for n, sh, m, g in S.corner_static(axle) if n == "rim"][0]
        wheel = {"tyre": env, "rim": rim}
        base_pts = {k: cloud(v, 10.0) for k, v in wheel.items()}
        steers, bumps = sweep_grid(axle)
        rec = {"poses": int(len(steers) * len(bumps)), "min": {}, "at": {}}
        for st in steers:
            for bp in bumps:
                parts = S.corner(axle, side, float(bp), float(st), skip_groups=("upright",))   # the wheel's own group is not an obstacle
                locs, _ = S.group_locations(axle, float(bp), float(st) if side == "left" else -float(st))
                T = locs["upright"]
                tr = T.wrapped.Transformation()
                R = np.array([[tr.Value(r + 1, c + 1) for c in range(3)] for r in range(3)])
                tv = np.array([tr.Value(r + 1, 4) for r in range(3)])
                mirror = np.array([1.0, -1.0 if side == "right" else 1.0, 1.0])
                moving = [it for it in items_of([p for p in parts if p.note != "upright"], True)]
                if axle == "front":
                    from car.cad import steering
                    moving += items_of([p for p in steering.build(float(st)) if "rack" in p.name], True)
                arb = S.antiroll(axle, float(bp), float(bp), float(st))
                moving += items_of([p for p in arb if not p.name.endswith("_R" if side == "left" else "_L")], True)
                for kind, shape in wheel.items():
                    pts = (base_pts[kind] @ R.T + tv) * mirror
                    posed = U.placed(shape, T)
                    if side == "right":
                        posed = U.mirror_y(posed)
                    wb = np.concatenate([pts.min(axis=0), pts.max(axis=0)])
                    tree = cKDTree(pts)
                    cands = [it for k, it in enumerate(fixed_items) if box_gap(wb, B[k]) < SWEEP_NEAR] + \
                            [it for it in moving if box_gap(wb, it.bb) < SWEEP_NEAR]
                    for it in cands:
                        it.prepare()
                        key = f"{kind}:{cls(it)}"
                        # cloud distance bounds the true distance from above; less CLOUD_ERR it bounds it from below.
                        # The exact distance is only needed when that lower bound could beat the running minimum.
                        bound = min(rec["min"].get(key, 1e9), SWEEP_NEAR)
                        d, _ = tree.query(it.pts, k=1, distance_upper_bound=bound + CLOUD_ERR)
                        if d.min() - CLOUD_ERR > bound:
                            continue
                        dist = distance(posed, it.shape)
                        if dist < rec["min"].get(key, 1e9):
                            rec["min"][key] = round(dist, 2)
                            rec["at"][key] = {"part": it.name, "steer_mm": round(float(st) * 1000, 1), "bump_mm": round(float(bp) * 1000, 1)}
            gc.collect()                                           # posed copies hold reference cycles
            print(f"[sweep] {tag} steer {st * 1000:+.1f} mm done: {rec['min']}", flush=True)
        out[tag] = rec
        for k, v in rec["min"].items():
            if v < worst.get(k, (1e9,))[0]:
                worst[k] = (v, tag, rec["at"][k])
    out["worst"] = {k: {"clearance_mm": v[0], "corner": v[1], **v[2]} for k, v in worst.items()}
    return out


# ------------------------------------------------------------------------------------------------ main
def run(jobs: int = 2, skip_sweep: bool = False, skip_extreme: bool = False, body: bool = True) -> dict:
    from car import frame as fr
    from car.cad import assembly as A
    from sim import kinematics as K
    t0 = time.time()
    fixed = list(A.fixed_parts(body))
    moving = A.moving_parts()
    items = items_of(fixed) + items_of(moving, True)
    print(f"{len(fixed) + len(moving)} parts, {len(items)} solids; sampling surfaces ...", flush=True)
    for it in items:
        it.prepare()
    rep = {"modelled": True, "parts": len(fixed) + len(moving), "solids": len(items),
           "tolerances": {"clash_mm3": CLASH_MM3, "contact_gap_mm": GAP_TOL, "arch_min_mm": ARCH_MIN, "sweep_min_mm": SWEEP_MIN},
           "methods": {"default": "exact B-rep distance and boolean common per near pair, overlap verified with the solid classifier",
                       "skin_x_skin": f"pairs of spline-surfaced body panels / glass (both >= {SKIN_MIN_LENGTH:g} mm long) are sampled at {SKIN_SPACING} mm: closest "
                                      f"points refined with exact point-to-face distance, penetration deeper than {SKIN_DEPTH} mm "
                                      "confirmed with the exact solid classifier; overlap volume is an estimate",
                       "engine_internal": "pairs inside the imported Redline engine: distance only (audited upstream)"}}
    rep["static_skin_pairs"] = 0
    rep["invalid"] = [it.name for it in items if not it.shape.is_valid]
    rep["placeholder_boxes"] = [it.name for it in items if is_bare_box(it.shape)]
    by_system = {}
    for p in fixed + moving:
        by_system[p.system] = by_system.get(p.system, 0) + 1
    rep["parts_by_system"] = by_system
    cache = load_cache()
    near, inside = near_pairs(items)
    res = check_pairs(items, near, jobs, "static", cache)
    rep["static_skin_pairs"] = sum(1 for i, j in near if is_skin(items[i]) and is_skin(items[j]))
    an = analyse(items, res)
    rep["static"] = {"near_pairs": len(near), "contacts": len(an["edges"]),
                     "delegated_engine_pairs": sum(1 for i, j in near if delegated(items[i].name, items[j].name)), "clashes": an["clashes"], "allowed": an["allowed"],
                     "errors": an["errors"], "enclosed": inside}
    rep["floating"] = floating(items, an["edges"])
    print(f"static: {len(an['clashes'])} clashes, {len(rep['floating'])} floating, {time.time() - t0:.0f} s", flush=True)
    fixed_items = [it for it in items if not it.moving]
    if not skip_extreme:
        lock = K.rack_lock("car")
        tb = apex_spec.car()["suspension"]["front"]["travel_bump"]
        td = apex_spec.car()["suspension"]["front"]["travel_droop"]
        rep["extreme"] = {}
        for name, steer, bumps in (("lock_left_roll_right", lock, (tb, -td, tb, -td)), ("lock_left_roll_left", lock, (-td, tb, -td, tb)),
                                   ("lock_right_roll_right", -lock, (tb, -td, tb, -td)), ("lock_right_roll_left", -lock, (-td, tb, -td, tb)),
                                   ("full_bump", 0.0, (tb, tb, tb, tb)), ("full_droop", 0.0, (-td, -td, -td, -td))):
            its = fixed_items + [it.prepare() for it in items_of(A.moving_parts(steer, bumps), True)]
            nr, ins = near_pairs(its, only_moving=True)
            an2 = analyse(its, check_pairs(its, nr, jobs, name, cache))
            rep["extreme"][name] = {"near_pairs": len(nr), "clashes": an2["clashes"], "errors": an2["errors"], "enclosed": ins}
            print(f"{name}: {len(an2['clashes'])} clashes", flush=True)
            del its, nr, an2
            gc.collect()
    if not skip_sweep:
        rep["swept"] = swept(fixed_items, jobs)
    # frame facts (the FEA result itself comes from `python -m sim.report`)
    nodes, members = fr.frame_members()
    rep["frame"] = {"nodes": len(nodes), "members": len(members), "tube_mass_kg": round(fr.frame_mass(), 2),
                    "crossing_members": len(fr.crossing_members())}
    fails = []
    if rep["invalid"]:
        fails.append(f"{len(rep['invalid'])} invalid solids")
    if rep["placeholder_boxes"]:
        fails.append(f"{len(rep['placeholder_boxes'])} bare-box placeholders")
    if rep["static"]["clashes"]:
        fails.append(f"{len(rep['static']['clashes'])} static clashes")
    if rep["static"]["errors"]:
        fails.append(f"{len(rep['static']['errors'])} pairs could not be evaluated")
    if rep["static"]["enclosed"]:
        fails.append(f"{len(rep['static']['enclosed'])} solids enclosed in another")
    if rep["floating"]:
        fails.append(f"{len(rep['floating'])} floating parts")
    for k, v in rep.get("extreme", {}).items():
        if v["clashes"] or v["errors"] or v["enclosed"]:
            fails.append(f"{len(v['clashes'])} clashes at {k}")
    for k, v in rep.get("swept", {}).get("worst", {}).items():
        need = ARCH_MIN if k == "tyre:body" else SWEEP_MIN
        if v["clearance_mm"] < need:
            fails.append(f"swept {k} clearance {v['clearance_mm']} mm < {need} mm ({v['part']})")
    rep["failures"] = fails
    rep["pass"] = not fails
    rep["seconds"] = round(time.time() - t0)
    return rep


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("--jobs", type=int, default=2)
    ap.add_argument("--skip-sweep", action="store_true")
    ap.add_argument("--skip-extreme", action="store_true")
    ap.add_argument("--no-body", action="store_true", help="chassis only (development aid; never writes audit.json)")
    a = ap.parse_args(argv)
    memory_guard()
    rep = run(a.jobs, a.skip_sweep, a.skip_extreme, not a.no_body)
    U.OUT.mkdir(parents=True, exist_ok=True)
    full = not (a.skip_sweep or a.skip_extreme or a.no_body)
    (U.OUT / ("audit.json" if full else "audit_partial.json")).write_text(json.dumps(rep, indent=1))
    if full:
        from car.cad import report
        report.write_docs(rep)
    print(json.dumps({k: rep[k] for k in ("parts", "solids", "invalid", "placeholder_boxes", "floating", "failures", "pass", "seconds")}, indent=1))
    for c in rep["static"]["clashes"][:60]:
        print("CLASH", c)
    return 0 if rep["pass"] else 1


if __name__ == "__main__":
    sys.exit(main())
