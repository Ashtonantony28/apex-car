"""Fast sanity tests of the spaceframe data (car/frame.py). No CAD kernel work; runs in well under a second.

The torsional stiffness itself is a physics result: tests/test_sim_structures.py and `python -m sim.report`.
"""
import numpy as np

from apex import spec as apex_spec
from car import frame as fr

PICKUP_BRACKET_MAX = 0.150   # m: no suspension pickup hangs further than this from its frame node (bracket length)
MASS_RANGE = (60.0, 140.0)   # kg: tube mass of a steel spaceframe for a 1.1 t two-seater (sanity window, not a target)


def test_members_reference_nodes_and_have_length():
    nodes, members = fr.frame_members()
    assert len(nodes) > 40 and len(members) > 100
    seen = set()
    for a, b, t in members:
        assert a in nodes and b in nodes
        assert np.linalg.norm(nodes[a] - nodes[b]) > 0.03, (a, b)
        assert frozenset((a, b)) not in seen, f"duplicate member {a}-{b}"
        seen.add(frozenset((a, b)))
        s = fr.tube(t)
        assert 0.0 < s["wall"] < s["od"] / 2


def test_frame_is_symmetric_and_connected():
    nodes, members = fr.frame_members()
    for k, v in nodes.items():
        if k.endswith("L"):
            assert np.allclose(nodes[k[:-1] + "R"], v * np.array([1.0, -1.0, 1.0])), k
        if k.endswith("C"):
            assert abs(v[1]) < 1e-12
    adj = {k: set() for k in nodes}
    for a, b, _ in members:
        adj[a].add(b)
        adj[b].add(a)
    assert all(len(v) >= 2 for v in adj.values()), [k for k, v in adj.items() if len(v) < 2]
    seen, stack = set(), [next(iter(nodes))]
    while stack:
        k = stack.pop()
        if k not in seen:
            seen.add(k)
            stack.extend(adj[k] - seen)
    assert seen == set(nodes)


def test_no_members_cross_between_nodes():
    assert fr.crossing_members() == []


def test_pickups_sit_on_frame_nodes():
    nodes, _ = fr.frame_members()
    offs = fr.pickup_offsets()
    assert len(offs) >= 2 * 2 * 5          # per corner: four wishbone inners and the damper top at least
    for key, name in fr.pickup_nodes().items():
        assert name in nodes
        assert np.linalg.norm(offs[key]) < PICKUP_BRACKET_MAX, (key, offs[key])


def test_frame_inside_spec_envelope_and_mass_plausible():
    nodes, _ = fr.frame_members()
    d = apex_spec.car()["dimensions"]
    P = np.array(list(nodes.values()))
    assert P[:, 0].max() < d["front_overhang"] and P[:, 0].min() > d["front_overhang"] - d["overall_length"]
    assert np.abs(P[:, 1]).max() < d["overall_width"] / 2
    assert P[:, 2].min() >= d["ground_clearance"] and P[:, 2].max() < d["overall_height"]
    assert MASS_RANGE[0] < fr.frame_mass() < MASS_RANGE[1]
    for a, b in fr.removable_members():
        assert a in nodes and b in nodes
