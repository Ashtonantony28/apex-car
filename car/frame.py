"""Apex GT tubular spaceframe as plain data: the ONE definition used by the beam FEA (sim/) and the CAD (car/cad).

    nodes, members = frame_members()
    nodes:   {name: np.array([x, y, z])}  metres, ISO 8855 (ADR 0001), origin on the ground below the front axle
    members: [(node_a, node_b, tube_key)] tube_key in spec `chassis`: main_tube / secondary_tube / roll_hoop_tube

No build123d import. Suspension hardpoints, interior points and the engine position are read from the spec at
call time, so the frame follows a retuned spec. Node names end in L / R (left y > 0 / right) or C (centreline).

Every suspension inner pickup has a frame node `PICKUP_OFFSET` inboard of it (the tube carries a welded
clevis; the bushing cannot sit on the tube axis): `pickup_nodes()` maps (axle, side, hardpoint) -> node name
and `pickup_offsets()` gives the vector node -> pickup, for rigid links in the FEA.

Layout (x stations): nose bulkhead N, front suspension box F/U with shock towers ST (the engine mounts sit on F2), footwell post E
and toe-board member E1-EA, scuttle
(dash) hoop D with A-pillars to the windscreen header W, sills S, waist rails, backbone tunnel T (lower) / TU
(upper) around gearbox and propshaft, main roll hoop H behind the seats with back-stays to the rear shock
towers RST, rear suspension box R/RU around the differential, tail bulkhead RE.

Bays left open on purpose (no member may pass): under the sump and beside the exhaust header (the bottom of
the engine bay is braced by the V to C0 ahead of the engine), across the engine top (bonnet opening), and the
half-shaft windows in the rear side trusses (inverted V from RM instead of a diagonal).
"""
from __future__ import annotations

import numpy as np

from apex import spec as apex_spec
from car import layout

MAIN, SEC, HOOP = "main_tube", "secondary_tube", "roll_hoop_tube"

# --- packaging constants (m), each with its reason ------------------------------------------------------
PICKUP_OFFSET = 0.045       # tube axis inboard of a pickup: main tube radius 19 + bushing housing radius 21 + 5 weld
FLOOR_MARGIN = 0.001        # floor tube underside above the spec ground clearance
NOSE_X = 0.46               # nose bulkhead: behind the radiator/fan pack, 0.36 m crush length to the bumper skin
NOSE_LOWER_Y, NOSE_LOWER_Z = 0.25, 0.17     # raised 30 mm for the approach angle
NOSE_UPPER_Y, NOSE_UPPER_Z = 0.30, 0.44
C0_X = 0.0                  # floor apex of the engine-bay V: ahead of the sump (nothing can cross under it)
FOOTWELL_POST_DX = 0.16     # footwell post E ahead of the heel point (toe board is 0.20 ahead)
FOOTWELL_POST_Y = 0.50      # inside the steered front tyre (inner rear corner reaches y ~ 0.50 at x ~ -0.31)
FOOTWELL_POST_TOP_Z = 0.52  # above the driver's toes
SCUTTLE_DX = 0.40           # scuttle hoop ahead of the steering-wheel centre (door front edge / A-pillar foot)
SILL_Y = 0.70               # sill tube axis: inside the door inner skin, outside the seat (seat edge 0.59)
WAIST_Z_FRONT, WAIST_Z_MID, WAIST_Z_REAR = 0.50, 0.47, 0.56   # door-opening side rail (side-impact bar)
COWL_Y, COWL_Z = 0.66, 0.86  # A-pillar foot / cowl tube: above the throttle body, below the windscreen base
HEADER_DX, HEADER_Y, HEADER_Z = -0.10, 0.50, 1.135   # windscreen header rel. to the wheel centre x (62 deg rake)
SEAT_FRONT_DX = 0.30        # seat front crossmember ahead of the H-point
SEAT_REAR_DX = -0.12        # seat rear crossmember behind the H-point
HOOP_DX = -0.45             # main hoop behind the H-point (behind the reclined seat back)
HOOP_TOP_Y, HOOP_TOP_Z = 0.46, 1.150   # under the roof skin (overall height 1.24)
HARNESS_Z = 0.84            # harness bar at shoulder height (FIA: 0-20 deg below the shoulder line)
COWL_BRACE_Y = 0.25         # cowl node DL: outboard of the intake runners (y to 0.241), inboard of the column
TUNNEL_Y_FRONT = 0.30       # lower tunnel rail at the scuttle: outside the header collector (y to 0.27)
TUNNEL_Y = 0.17             # tunnel half-width beside gearbox tail and propshaft (seat inner edge 0.16 above it)
TUNNEL_TOP_Y_FRONT = 0.21   # outside the bellhousing (radius 0.165)
TUNNEL_TOP_ABOVE_CRANK = (0.205, 0.160, 0.125)  # upper tunnel rail above the crank axis at scuttle / seat / hoop
RM_SPLIT = 0.5              # RM node at mid-span of the rear lower rail: apex of the half-shaft window
TOE_BRACKET_Z_FRACTION = None   # computed: RT node at the toe-link inner height on the rear post
TAIL_X_BEHIND_AXLE = 0.40   # tail bulkhead behind the rear axle (muffler hangs behind it)
TAIL_LOWER = (0.25, 0.20)   # (y, z)
TAIL_UPPER = (0.30, 0.46)
FOOTWELL_INNER_Y = 0.335    # toe-board lower member ends here: 20 mm outside the header secondaries (y to 0.296)

# Extra (x, y) shift of a pickup node from "PICKUP_OFFSET inboard of the hardpoint" (m). The wishbone bush sits
# beside the fore-aft rail, not at the node; a node directly inboard of a bush sends its outboard diagonals
# (F2-E1, S3-R1, H1-RU1 ...) straight through the bush housing. Shifting the node along the rail (x) or further
# inboard (y) clears the 21 mm housing; found with the CAD interference audit (python -m car.cad.audit). F2 moves only 50 mm:
# further aft its F2-E2 diagonal reaches the exhaust header (5 mm gap left).
PICKUP_SHIFT = {"F2": (-0.050, 0.0), "R1": (0.065, 0.0), "RU1": (0.065, 0.0), "U1": (0.0, -0.012), "U2": (0.0, -0.015),
                "RU2": (0.0, -0.010)}

PICKUPS = {  # hardpoint -> node stem
    "front": {"lca_front_inner": "F1", "lca_rear_inner": "F2", "uca_front_inner": "U1", "uca_rear_inner": "U2",
              "damper_upper": "ST"},
    "rear": {"lca_front_inner": "R1", "lca_rear_inner": "R2", "uca_front_inner": "RU1", "uca_rear_inner": "RU2",
             "damper_upper": "RST", "toe_link_inner": "RT"},
}


def _stations() -> dict:
    c = apex_spec.car()
    it = layout.interior()
    hip, wheel, heel = it["seat_hip_point"], it["steering_wheel_centre"], it["pedal_heel_point"]
    return {
        "zf": c["dimensions"]["ground_clearance"] + c["chassis"]["main_tube"]["od"] / 2 + FLOOR_MARGIN,
        "xe": heel[0] + FOOTWELL_POST_DX, "xd": wheel[0] + SCUTTLE_DX, "xw": wheel[0] + HEADER_DX,
        "xs1": hip[0] + SEAT_FRONT_DX, "xs2": hip[0] + SEAT_REAR_DX, "xb": hip[0] + HOOP_DX,
        "crank_z": c["powertrain"]["engine_crank_z"], "wheelbase": c["dimensions"]["wheelbase"],
    }


def _left_nodes() -> tuple[dict, dict]:
    """Left-side nodes (y > 0) and centre nodes."""
    s = _stations()
    hf, hr = apex_spec.hardpoints("car", "front"), apex_spec.hardpoints("car", "rear")
    inb = np.array([0.0, -PICKUP_OFFSET, 0.0])
    zf, zc = s["zf"], s["crank_z"]
    n = {}
    for axle, hp in (("front", hf), ("rear", hr)):
        for key, stem in PICKUPS[axle].items():
            if stem != "RT":
                dx, dy = PICKUP_SHIFT.get(stem, (0.0, 0.0))
                n[stem] = hp[key] + inb + np.array([dx, dy, 0.0])
    n["N1"] = np.array([NOSE_X, NOSE_LOWER_Y, NOSE_LOWER_Z])
    n["N2"] = np.array([NOSE_X, NOSE_UPPER_Y, NOSE_UPPER_Z])
    n["EA"] = np.array([s["xe"], FOOTWELL_INNER_Y, zf])
    n["E1"] = np.array([s["xe"], FOOTWELL_POST_Y, zf])
    n["E2"] = np.array([s["xe"], FOOTWELL_POST_Y, FOOTWELL_POST_TOP_Z])
    n["S1"] = np.array([s["xd"], SILL_Y, zf])
    n["S2"] = np.array([s["xs1"], SILL_Y, zf])
    n["S2b"] = np.array([s["xs2"], SILL_Y, zf])
    n["S3"] = np.array([s["xb"], SILL_Y, zf])
    n["D1"] = np.array([s["xd"], SILL_Y, WAIST_Z_FRONT])
    n["D2"] = np.array([s["xd"], COWL_Y, COWL_Z])
    n["DL"] = np.array([s["xd"], COWL_BRACE_Y, COWL_Z])
    n["W1"] = np.array([s["xs1"], SILL_Y, WAIST_Z_MID])
    n["WH"] = np.array([s["xw"], HEADER_Y, HEADER_Z])
    n["H1"] = np.array([s["xb"], SILL_Y, WAIST_Z_REAR])
    n["H3"] = np.array([s["xb"], HOOP_TOP_Y, HOOP_TOP_Z])
    t = (HARNESS_Z - WAIST_Z_REAR) / (HOOP_TOP_Z - WAIST_Z_REAR)
    n["H2"] = n["H1"] + t * (n["H3"] - n["H1"])                     # harness-bar node on the hoop leg
    n["T1"] = np.array([s["xd"], TUNNEL_Y_FRONT, zf])
    n["T2"] = np.array([s["xs1"], TUNNEL_Y, zf])
    n["T2b"] = np.array([s["xs2"], TUNNEL_Y, zf])
    n["T3"] = np.array([s["xb"], TUNNEL_Y, zf])
    n["TU1"] = np.array([s["xd"], TUNNEL_TOP_Y_FRONT, zc + TUNNEL_TOP_ABOVE_CRANK[0]])
    n["TU2"] = np.array([s["xs1"], TUNNEL_Y, zc + TUNNEL_TOP_ABOVE_CRANK[1]])
    n["TU3"] = np.array([s["xb"], TUNNEL_Y, zc + TUNNEL_TOP_ABOVE_CRANK[2]])
    n["RM"] = n["R1"] + RM_SPLIT * (n["R2"] - n["R1"])
    f = (hr["toe_link_inner"][2] - n["R2"][2]) / (n["RU2"][2] - n["R2"][2])
    n["RT"] = n["R2"] + f * (n["RU2"] - n["R2"])                    # toe-link bracket node on the rear post
    xt = -s["wheelbase"] - TAIL_X_BEHIND_AXLE
    n["RE1"] = np.array([xt, TAIL_LOWER[0], TAIL_LOWER[1]])
    n["RE2"] = np.array([xt, TAIL_UPPER[0], TAIL_UPPER[1]])
    centre = {"C0": np.array([C0_X, 0.0, zf])}
    return n, centre


# members within one side (stems), mirrored to both sides
SIDE_MEMBERS = [
    # nose and front suspension box
    ("N1", "N2", MAIN), ("N1", "F1", MAIN), ("N2", "U1", MAIN), ("N1", "U1", SEC), ("N2", "ST", SEC),
    ("F1", "F2", MAIN), ("U1", "U2", MAIN), ("F1", "U1", MAIN), ("F2", "U2", MAIN),
    ("F1", "U2", SEC), ("U1", "ST", MAIN), ("U2", "ST", MAIN),
    # engine bay sides / footwell
    ("F2", "E1", MAIN), ("U2", "E2", MAIN), ("E1", "E2", MAIN), ("F2", "E2", SEC), ("ST", "E2", SEC),
    ("ST", "D2", MAIN), ("E2", "D2", SEC), ("E1", "S1", MAIN), ("E2", "D1", MAIN), ("E2", "S1", SEC),
    ("E1", "EA", MAIN), ("EA", "T1", MAIN), ("EA", "S1", SEC),
    # scuttle hoop, A-pillar, roof
    ("S1", "D1", HOOP), ("D1", "D2", HOOP), ("D2", "WH", HOOP), ("WH", "H3", MAIN),
    ("D1", "TU1", MAIN), ("S1", "T1", MAIN), ("T1", "TU1", MAIN), ("D2", "TU1", SEC), ("D2", "DL", HOOP),
    # engine-bay torsion bracing (the bay cannot take an X: the engine fills it; see docs/CAR-CAD.md).
    # ST-DL: bolted, removable shock-tower-to-cowl braces beside the cam cover; E2-DL, TU1-DL, TU2-DL: welded
    # stays that carry the cowl node into the footwell post and the tunnel (dash-to-tunnel stays).
    ("ST", "DL", MAIN), ("E2", "DL", MAIN), ("TU1", "DL", MAIN), ("TU2", "DL", MAIN),
    # sill, waist rail, floor
    ("S1", "S2", MAIN), ("S2", "S2b", MAIN), ("S2b", "S3", MAIN), ("D1", "W1", MAIN), ("W1", "H1", MAIN),
    ("S2", "W1", MAIN), ("S1", "W1", SEC), ("W1", "S3", SEC),
    ("T1", "T2", MAIN), ("T2", "T2b", MAIN), ("T2b", "T3", MAIN), ("S2", "T2", MAIN), ("S2b", "T2b", MAIN),
    ("S3", "T3", MAIN), ("S1", "T2", SEC), ("S2", "T2b", SEC), ("S2b", "T3", SEC),
    # tunnel side truss
    ("TU1", "TU2", MAIN), ("TU2", "TU3", MAIN), ("T2", "TU2", MAIN), ("T3", "TU3", MAIN), ("T1", "TU2", SEC),
    ("T2", "TU3", SEC),
    # main hoop and rear bulkhead
    ("S3", "H1", HOOP), ("H1", "H2", HOOP), ("H2", "H3", HOOP), ("H1", "TU3", MAIN), ("S3", "TU3", SEC),
    ("H2", "TU3", SEC),
    # cabin to rear subframe
    ("T3", "R1", MAIN), ("S3", "R1", MAIN), ("T3", "RU1", SEC), ("H1", "RU1", MAIN), ("H1", "R1", SEC),
    ("H2", "RST", MAIN),
    # rear suspension box (inverted V from RM leaves the half-shaft window)
    ("R1", "RM", MAIN), ("RM", "R2", MAIN), ("RU1", "RU2", MAIN), ("R1", "RU1", MAIN), ("R2", "RT", MAIN),
    ("RT", "RU2", MAIN), ("RM", "RU1", SEC), ("RM", "RU2", SEC), ("RU1", "RST", MAIN), ("RU2", "RST", MAIN),
    # tail
    ("R2", "RE1", MAIN), ("RU2", "RE2", MAIN), ("RE1", "RE2", MAIN), ("R2", "RE2", SEC), ("RST", "RE2", SEC),
]
# members from a left node to a right node (stems), listed once
CROSS_MEMBERS = [
    ("N1", "N1", MAIN), ("N2", "N2", MAIN), ("F1", "F1", MAIN), ("U1", "U1", MAIN), ("ST", "ST", MAIN),
    ("DL", "DL", HOOP), ("TU1", "TU1", MAIN), ("WH", "WH", HOOP), ("H3", "H3", HOOP), ("H2", "H2", MAIN),
    ("T2", "T2", MAIN), ("T2b", "T2b", SEC), ("T3", "T3", MAIN), ("TU2", "TU2", SEC), ("TU3", "TU3", MAIN),
    ("R1", "R1", MAIN), ("RM", "RM", MAIN), ("R2", "R2", MAIN), ("RU1", "RU1", MAIN), ("RU2", "RU2", MAIN),
    ("RST", "RST", MAIN), ("RE1", "RE1", MAIN), ("RE2", "RE2", MAIN),
]
# single diagonals across the car (left stem -> right stem)
CROSS_DIAGONALS = [
    ("N1", "N2", SEC), ("F1", "U1", SEC), ("TU1", "TU2", SEC), ("TU2", "TU3", SEC), ("T2", "T2b", SEC),
    ("T2b", "T3", SEC), ("WH", "H3", SEC), ("R1", "RM", SEC), ("RM", "R2", SEC), ("R2", "RU2", SEC),
    ("RE1", "RE2", SEC),
]
# members to centreline nodes: (centre node, side stem, tube)
CENTRE_MEMBERS = [("C0", "F1", MAIN), ("C0", "F2", MAIN)]


def frame_members():
    """(nodes, members) of the spaceframe; see the module docstring."""
    left, centre = _left_nodes()
    mirror = np.array([1.0, -1.0, 1.0])
    nodes = {}
    for k, v in left.items():
        nodes[k + "L"] = v.copy()
        nodes[k + "R"] = v * mirror
    for k, v in centre.items():
        nodes[k + "C"] = v.copy()
    members = []
    for a, b, t in SIDE_MEMBERS:
        members += [(a + "L", b + "L", t), (a + "R", b + "R", t)]
    members += [(a + "L", b + "R", t) for a, b, t in CROSS_MEMBERS + CROSS_DIAGONALS]
    for c, a, t in CENTRE_MEMBERS:
        members += [(c + "C", a + "L", t), (c + "C", a + "R", t)]
    return nodes, members


REMOVABLE = [("ST", "DL")]   # side stems of members with bolted ends (engine removal)


def removable_members() -> list:
    """[(node_a, node_b)] of the members that are bolted in, not welded (same stiffness in the FEA)."""
    return [(a + s, b + s) for a, b in REMOVABLE for s in "LR"]


def pickup_nodes() -> dict:
    """{(axle, side, hardpoint): node name} for every suspension pickup carried by the frame."""
    return {(axle, side, key): stem + ("L" if side == "left" else "R")
            for axle, m in PICKUPS.items() for key, stem in m.items() for side in ("left", "right")}


def pickup_offsets() -> dict:
    """{(axle, side, hardpoint): vector (m) from the frame node to the pickup} (bracket length)."""
    nodes, _ = frame_members()
    out = {}
    for (axle, side, key), name in pickup_nodes().items():
        out[(axle, side, key)] = apex_spec.hardpoints("car", axle, side)[key] - nodes[name]
    return out


def tube(key: str) -> dict:
    """Tube section (od, wall in m) for a member's tube key."""
    return apex_spec.car()["chassis"][key]


def frame_mass() -> float:
    """Tube mass (kg) from member lengths (node to node) and the spec sections."""
    nodes, members = frame_members()
    rho = apex_spec.car()["chassis"]["tube_material"]["density"]
    m = 0.0
    for a, b, t in members:
        s = tube(t)
        area = np.pi / 4 * (s["od"] ** 2 - (s["od"] - 2 * s["wall"]) ** 2)
        m += rho * area * float(np.linalg.norm(nodes[a] - nodes[b]))
    return m


def segment_distance(p1, q1, p2, q2) -> float:
    """Minimum distance between segments p1-q1 and p2-q2."""
    p1, q1, p2, q2 = (np.asarray(v, float) for v in (p1, q1, p2, q2))
    d1, d2, r = q1 - p1, q2 - p2, p1 - p2
    a, e, f = d1 @ d1, d2 @ d2, d2 @ r
    c, b = d1 @ r, d1 @ d2
    den = a * e - b * b
    s = np.clip((b * f - c * e) / den, 0.0, 1.0) if den > 1e-12 else 0.0
    t = (b * s + f) / e
    if t < 0.0:
        t, s = 0.0, np.clip(-c / a, 0.0, 1.0)
    elif t > 1.0:
        t, s = 1.0, np.clip((b - c) / a, 0.0, 1.0)
    return float(np.linalg.norm(p1 + s * d1 - p2 - t * d2))


def crossing_members(margin: float = 0.002) -> list:
    """Pairs of members that do not share a node yet pass closer than their radii + margin (must be empty)."""
    nodes, members = frame_members()
    bad = []
    for i, (a, b, t) in enumerate(members):
        for c, d, u in members[i + 1:]:
            if {a, b} & {c, d}:
                continue
            gap = segment_distance(nodes[a], nodes[b], nodes[c], nodes[d]) - (tube(t)["od"] + tube(u)["od"]) / 2
            if gap < margin:
                bad.append((a, b, c, d, gap))
    return bad


if __name__ == "__main__":
    nodes, members = frame_members()
    print(f"{len(nodes)} nodes, {len(members)} members, tube mass {frame_mass():.1f} kg")
    for row in crossing_members():
        print("CROSSING", row)
    for k, v in sorted(pickup_offsets().items()):
        print(k, np.round(v, 3))
