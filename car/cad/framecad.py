"""Spaceframe weldment swept along car/frame.py members (same nodes and members as the FEA).

Joints: at every node the two highest-priority tubes (largest OD first, then member order) are mitred on
their bisector plane; every other tube arriving at the node is coped (fish-mouthed) around those two and
around any larger tube already placed, so tubes touch without overlapping and no filler spheres are used.
"""
from __future__ import annotations

import numpy as np
from build123d import Box, Compound, Cylinder, Pos

from apex import spec as apex_spec
from car import frame as fr
from car.cad import params as P
from car.cad import util as U


def _order(members):
    """Member indices by joint priority: larger OD first, then listing order."""
    od = [fr.tube(t)["od"] for _, _, t in members]
    return sorted(range(len(members)), key=lambda i: (-od[i], i))


def _raw(a, b, r, ext_a, ext_b, solid=True, r_in=0.0):
    d = U.unit(b - a)
    p0, p1 = a - d * ext_a, b + d * ext_b
    return U.rod(p0, p1, r) if solid else U.tube(p0, p1, r, r_in)


def _half_space(point, normal):
    """Big box on the +normal side of the plane through point."""
    R = U.basis_from_z(normal)
    return U.loc_from_matrix(R, point) * Pos(0, 0, P.MITRE_BOX / 2) * Box(P.MITRE_BOX, P.MITRE_BOX, P.MITRE_BOX)


def build_tubes(only=None) -> dict:
    """{member name 'A-B': coped hollow tube solid} in car coordinates (mm)."""
    nodes, members = fr.frame_members()
    N = {k: U.mm(v) for k, v in nodes.items()}
    rad = [fr.tube(t)["od"] * U.MM / 2 for _, _, t in members]
    wall = [fr.tube(t)["wall"] * U.MM for _, _, t in members]
    order = _order(members)
    rank = {m: k for k, m in enumerate(order)}
    at_node = {}
    for i, (a, b, _) in enumerate(members):
        at_node.setdefault(a, []).append(i)
        at_node.setdefault(b, []).append(i)
    for k in at_node:
        at_node[k].sort(key=lambda i: rank[i])
    ext = {k: P.TUBE_END_EXTENSION * 2 * max(rad[i] for i in v) for k, v in at_node.items()}

    def away(i, node):
        """Unit vector of member i pointing away from node."""
        a, b, _ = members[i]
        other = b if a == node else a
        return U.unit(N[other] - N[node])

    out = {}
    for i, (a, b, _) in enumerate(members):
        if only and f"{a}-{b}" not in only:
            continue
        shape = _raw(N[a], N[b], rad[i], ext[a], ext[b])
        for node in (a, b):
            lst = at_node[node]
            pos = lst.index(i)
            if len(lst) == 1:
                continue
            if pos < 2:                       # one of the mitred pair
                j = lst[1 - pos]
                di, dj = away(i, node), away(j, node)
                n = dj - di                    # plane normal pointing to j's side: remove that side from i
                if np.linalg.norm(n) < 1e-6:
                    continue
                shape = shape - _half_space(N[node], n)
                # a butt/mitre leaves a stub on the far side of a third, larger-or-equal tube: none can exist here
            else:
                for j in lst[:pos]:           # cope around every higher-priority tube at this node
                    aj, bj, _ = members[j]
                    shape = shape - _raw(N[aj], N[bj], rad[j], ext[aj], ext[bj])
                # the mitred pair leave a wedge empty past their bisector plane; trim what would poke through
        solids = shape.solids()
        if len(solids) > 1:                   # keep the member body, then bore it (bore after coping is robust)
            mid = (N[a] + N[b]) / 2
            solids = sorted(solids, key=lambda s: np.linalg.norm(np.array(tuple(s.center())) - mid))
        bore = _raw(N[a], N[b], rad[i] - wall[i], 2 * ext[a], 2 * ext[b])
        solids = (solids[0] - bore).solids()
        if len(solids) > 1:                   # coping can sever the stub past the node: keep the member body
            mid = (N[a] + N[b]) / 2
            solids = sorted(solids, key=lambda s: np.linalg.norm(np.array(tuple(s.center())) - mid))
        out[f"{a}-{b}"] = U.healed(solids[0])
    if only:
        return out
    # Safety net: where the mitred pair and a coped tube meet at a shallow angle the mitre plane can leave a
    # sliver of the lower-priority tube inside the other. Trim any pair at a node that still shares volume.
    name = lambda i: f"{members[i][0]}-{members[i][1]}"
    for node, lst in at_node.items():
        for pos, j in enumerate(lst):
            for i in lst[:pos]:
                v = _common(out[name(i)], out[name(j)])
                if v > P.COPE_RESIDUAL_MM3:
                    ai, bi, _ = members[i]
                    rest = (out[name(j)] - _raw(N[ai], N[bi], rad[i], ext[ai], ext[bi])).solids()
                    mid = (N[members[j][0]] + N[members[j][1]]) / 2
                    out[name(j)] = U.healed(min(rest, key=lambda q: np.linalg.norm(np.array(tuple(q.center())) - mid)))
    return out


def _common(a, b) -> float:
    from OCP.BRepAlgoAPI import BRepAlgoAPI_Common
    from OCP.BRepGProp import BRepGProp
    from OCP.GProp import GProp_GProps
    op = BRepAlgoAPI_Common(a.wrapped, b.wrapped)
    op.Build()
    g = GProp_GProps()
    BRepGProp.VolumeProperties_s(op.Shape(), g)
    return abs(float(g.Mass()))


def frame_solid_list():
    import sys
    key = U.source_hash(sys.modules[__name__], extra=f"{P.TUBE_END_EXTENSION}{P.MITRE_BOX}{P.COPE_RESIDUAL_MM3}")
    comp = U.cached("frame_tubes", key, lambda: Compound(children=list(build_tubes().values())))
    return list(comp.solids())


if __name__ == "__main__":
    import time
    t = time.time()
    tubes = build_tubes()
    print(len(tubes), "tubes", time.time() - t, "s")
    bad = [k for k, s in tubes.items() if not s.is_valid]
    print("invalid", bad)
    vol = sum(s.volume for s in tubes.values())
    print("steel mass kg", vol * 1e-9 * apex_spec.car()["chassis"]["tube_material"]["density"], "vs line model",
          fr.frame_mass())
