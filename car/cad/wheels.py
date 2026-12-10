"""Wheels and tyres: 17 in ten-spoke alloy rims (rim widths from the spec) and tyres with a sidewall profile,
circumferential grooves and shoulder slots. Built in the WHEEL FRAME (mm): origin at the wheel centre, local
+z = spin axis pointing outboard, so one left-hand solid serves all corners after placement / mirroring.
"""
from __future__ import annotations

import math
import sys

from build123d import (Axis, BuildLine, BuildSketch, Circle, Cylinder, Line, Plane, PolarLocations, Polygon, Pos,
                       Polyline, Rot, Spline, add, fillet, make_face, revolve, extrude, Compound)

from apex import spec as apex_spec
from car.cad import params as P
from car.cad import util as U

IN = 25.4
_ME = sys.modules[__name__]


def _key(axle):
    return U.source_hash(_ME, extra=axle + str([getattr(P, k) for k in dir(P) if k.startswith(("WHEEL", "RIM", "TYRE", "TREAD"))]))


def dims(axle: str) -> dict:
    t = apex_spec.car()["tyres"][axle]
    return {"ro": apex_spec.tyre_radius("car", axle) * U.MM, "rr": t["rim_in"] * IN / 2, "w": t["section"] * U.MM,
            "wr": t["rim_width_in"] * IN}


def _rev(pts):
    """Revolve a closed (r, a) polygon about the spin axis (local z)."""
    return revolve(U.ra_poly(pts), Axis.Z)


def tyre(axle: str):
    def build():
        d = dims(axle)
        ro, rr, w, wr = d["ro"], d["rr"], d["w"] / 2, d["wr"] / 2
        h = ro - rr
        # outer half-profile (r, a) from the bead to the crown, smooth; mirrored about a = 0
        outer = [(rr + 2.0, wr + 1.0), (rr + 0.16 * h, wr + 7.0), (rr + 0.50 * h, w), (rr + 0.80 * h, w - 5.0),
                 (ro - 9.0, w - 16.0), (ro - 2.0, w - 34.0), (ro, 0.0)]
        t = P.TYRE_WALL
        inner = [(rr + 2.0, wr - 6.0), (rr + 0.3 * h, w - t - 2.0), (rr + 0.72 * h, w - t - 5.0), (ro - t - 11.0, w - 38.0),
                 (ro - t - 6.0, 0.0)]
        mir = lambda pts: [(r, -a) for r, a in pts]
        face = U.ra_face([("S", outer, (1, 0.6), (0, -1)), ("S", mir(outer[::-1]), (0, -1), (-1, 0.6)),
                          ("L", mir(outer[:1])[0], mir(inner[:1])[0]), ("S", mir(inner), (1, -0.5), (0, 1)),
                          ("S", inner[::-1], (0, 1), (-1, -0.5)), ("L", inner[0], outer[0])])
        body = revolve(face, Axis.Z)
        gw, gd = P.TREAD_GROOVE_W / 2, P.TREAD_GROOVE_D
        cuts = [_rev([(ro - gd, a - gw), (ro + 5, a - gw - 1.5), (ro + 5, a + gw + 1.5), (ro - gd, a + gw)])
                for a in (g * w / P.TREAD_REF_HALF_WIDTH for g in P.TREAD_GROOVES)]
        slot = Pos(ro - 3.0, 0, 0) * Rot(0, 0, 0) * U.box(-4.0, 12.0, -2.2, 2.2, 0.0, 30.0)
        slots = []
        for sgn in (1, -1):
            base = Pos(0, 0, sgn * (w - 36.0)) * (slot if sgn > 0 else slot.mirror(Plane.XY))
            for k in range(P.TREAD_SLOTS):
                ang = 360.0 * (k + (0.5 if sgn < 0 else 0.0)) / P.TREAD_SLOTS
                slots.append(Rot(0, 0, ang) * base)
        out = body.cut(*cuts).cut(*slots).solids()
        if len(out) != 1:
            raise RuntimeError(f"tyre {axle}: tread cuts split the carcass into {len(out)} solids")
        # the beads conform to the rim flanges: seat the carcass on the rim solid
        # (the bead toes the flanges cut off are dropped: the carcass ends on the flange faces)
        seated = sorted(out[0].cut(rim(axle)).solids(), key=lambda q: -q.volume)
        if len(seated) > 1 and seated[1].volume > 0.02 * seated[0].volume:
            raise RuntimeError(f"tyre {axle}: seating on the rim split the carcass")
        return U.healed(seated[0])
    return U.cached(f"tyre_{axle}", _key(axle), build)


def spoke_inboard(axle: str) -> tuple:
    """Inboard face of the spoke dish as a profile segment in (r, a): from the wheel pad up to the outboard bead
    seat. The brake caliper lives under this curve (tests/test_car_corner.py checks the clearance)."""
    rb = dims(axle)["rr"] - P.RIM_WALL + 1.0
    a0 = P.WHEEL_ET
    return ("S", [(80.0, a0 + 2.0), (104.0, 69.0), (150.0, 74.0), (rb, 70.0)], (0.3, 1), (1, -0.1))


def spoke_inboard_samples(axle: str, n: int = 240):
    """[(r, a)] points along spoke_inboard (the same spline the rim solid is revolved from)."""
    _, pts, t0, t1 = spoke_inboard(axle)
    P3 = lambda q: (float(q[0]), 0.0, float(q[1]))
    sp = Spline(*[P3(q) for q in pts], tangents=[P3(t0), P3(t1)])
    return [(v.X, v.Z) for v in (sp.position_at(k / (n - 1)) for k in range(n))]


def barrel_inner_radius(axle: str) -> float:
    """Smallest inside radius of the barrel (under the drop centre), mm."""
    return dims(axle)["rr"] - P.RIM_DROP - P.RIM_WALL


def rim(axle: str):
    def build():
        d = dims(axle)
        rr, wr = d["rr"], d["wr"] / 2
        t, fh, drop = P.RIM_WALL, P.RIM_FLANGE_H, P.RIM_DROP
        d0, d1 = 6.0, 54.0                  # drop centre between these axial stations; the spokes join the bead seat outboard of it
        outer = [(rr + fh, -wr - 8), (rr + fh, -wr), (rr, -wr + 3), (rr, d0 - 14), (rr - drop, d0), (rr - drop, d1),
                 (rr, d1 + 14), (rr, wr - 3), (rr + fh, wr), (rr + fh, wr + 8)]
        innr = [(rr + fh - t, wr + 8), (rr + fh - t, wr + 3), (rr - t, wr - 3), (rr - t, d1 + 12), (rr - drop - t, d1 - 2),
                (rr - drop - t, d0 + 2), (rr - t, d0 - 12), (rr - t, -wr + 3), (rr + fh - t, -wr - 3), (rr + fh - t, -wr - 8)]
        barrel = _rev(outer + innr)
        # dished spoke disc: revolve a curved band from the mounting pad to the barrel, then cut the windows
        a0 = P.WHEEL_ET
        rb = rr - t + 1.0                   # joins the inside of the outboard bead seat
        cb, pt = P.WHEEL_CENTRE_BORE_R, P.WHEEL_PAD_T
        # inboard face of the dish from the pad to the barrel, then the outboard (visible) face back to the bore
        face = U.ra_face([("L", (cb, a0), (80.0, a0)), ("L", (80.0, a0), (80.0, a0 + 2.0)),
                          spoke_inboard(axle),
                          ("L", (rb, 70.0), (rb, 84.0)),
                          ("S", [(rb, 84.0), (150.0, 88.0), (112.0, 84.0), (90.0, a0 + pt + 12.0), (cb, a0 + pt + 6.0)],
                           (-1, 0.2), (-1, 0)),
                          ("L", (cb, a0 + pt + 6.0), (cb, a0))])
        if not face.is_valid:
            raise RuntimeError(f"rim {axle}: spoke-disc profile is not a valid face")
        disc = revolve(face, Axis.Z)
        # ten spokes in five pairs (pair axes on the wheel studs): a slot inside each pair, a window between pairs.
        # The spokes are WHEEL_SPOKE_W wide at the back of the dish and drafted WHEEL_SPOKE_DRAFT_DEG a side towards
        # the face (the windows open outboard like a cast wheel's), so the spoke flanks catch the light
        n = P.WHEEL_SPOKES
        sw = P.WHEEL_SPOKE_W / 2
        z_back = 20.0                       # the window prisms start inboard of the dish
        r1 = rb - 14.0

        def window(a_mid, half, r0, fil):
            a_in, a_out = half - math.asin(sw / r0), half - math.asin(sw / r1)
            pts = [(r0 * math.cos(-a_in), r0 * math.sin(-a_in)), (r1 * math.cos(-a_out), r1 * math.sin(-a_out)),
                   (r1 * math.cos(a_out), r1 * math.sin(a_out)), (r0 * math.cos(a_in), r0 * math.sin(a_in))]
            with BuildSketch(Plane.XY.offset(z_back)) as wsk:
                Polygon(*pts, align=None)
                fillet(wsk.vertices(), fil)
            return Rot(0, 0, math.degrees(a_mid)) * extrude(wsk.sketch, 90.0, taper=-P.WHEEL_SPOKE_DRAFT_DEG)
        pair = math.radians(P.WHEEL_PAIR_DEG)
        wins = []
        for k in range(n // 2):
            a = 4 * math.pi * k / n
            wins.append(window(a, pair, P.WHEEL_SLOT_R0, 6.0))
            wins.append(window(a + 2 * math.pi / n, 2 * math.pi / n - pair, P.WHEEL_WINDOW_R0, 9.0))
        holes = [Rot(0, 0, 72.0 * k) * Pos(P.WHEEL_PCD / 2, 0, a0 - 1) * Cylinder(P.WHEEL_STUD_R + 1.0, 40.0, align=U.BOTTOM)
                 for k in range(5)]
        seats = [Rot(0, 0, 72.0 * k) * Pos(P.WHEEL_PCD / 2, 0, a0 + P.WHEEL_PAD_T) * Cylinder(13.0, 40.0, align=U.BOTTOM)
                 for k in range(5)]
        wheel = (barrel + disc.cut(*wins)).cut(*holes).cut(*seats)
        return U.healed(max(wheel.solids(), key=lambda s: s.volume))
    return U.cached(f"rim_{axle}", _key(axle), build)


def wheel_nuts():
    """Five M12 x 1.5 wheel nuts (one compound part) seated on the pad face: hexagon WHEEL_NUT_AF across flats with
    a 30 deg chamfered crown and a round seat collar."""
    from build123d import RegularPolygon
    a0 = P.WHEEL_ET + P.WHEEL_PAD_T
    af, h = P.WHEEL_NUT_AF, P.WHEEL_NUT_H
    rc = af / math.sqrt(3)
    with BuildSketch() as hx:
        RegularPolygon(rc, 6)
    nut = extrude(hx.sketch, h)
    crown = _rev([(0, 0), (rc + 1, 0), (rc + 1, h - (rc - af / 2 + 1.5) * math.tan(math.radians(30))), (af / 2 - 1.5, h), (0, h)])
    nut = (nut & crown) + Cylinder(af / 2 + 1.0, 3.0, align=U.BOTTOM) - Cylinder(P.WHEEL_STUD_R, h + 1, align=U.BOTTOM)
    nut = max(nut.solids(), key=lambda q: q.volume)
    return Compound(children=[(Rot(0, 0, 72.0 * k) * Pos(P.WHEEL_PCD / 2, 0, a0) * nut) for k in range(5)])


def centre_cap():
    """Centre cap: a plug in the centre bore with a domed face, a raised rim and a recessed badge disc."""
    a0 = P.WHEEL_ET + P.WHEEL_PAD_T + 6.0
    cb = P.WHEEL_CENTRE_BORE_R
    return _rev([(0, a0 - 14), (cb, a0 - 14), (cb, a0), (30.0, a0 + 3.0), (30.0, a0 + 6.5), (26.0, a0 + 8.0), (22.0, a0 + 8.0),
                 (21.0, a0 + 6.5), (0, a0 + 7.5)])


if __name__ == "__main__":
    import time
    from build123d import export_brep
    for ax in ("front", "rear"):
        t = time.time()
        ty, r = tyre(ax), rim(ax)
        print(ax, "tyre", ty.is_valid, round(ty.volume / 1e6, 2), "rim", r.is_valid, round(r.volume / 1e6, 2),
              round(time.time() - t, 1), "s", "clash", (ty & r).volume if (ty & r) else 0)
    sp = "/tmp/claude-0/-home-user/ed60e354-b514-57f6-808e-c9d9740e6b47/scratchpad/"
    export_brep(Rot(-90, 0, 0) * tyre("front"), sp + "tyre.brep")
    export_brep(Rot(-90, 0, 0) * rim("front"), sp + "rim.brep")
