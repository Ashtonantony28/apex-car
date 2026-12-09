"""Driveline behind the engine (stub header, completed below)."""
from __future__ import annotations

import numpy as np

from apex import spec as apex_spec
from car import layout
from car.cad import params as P
from car.cad import util as U


def diff_centre() -> np.ndarray:
    """Differential centre (mm): on the centre plane at the rear axle station, DIFF_Z above the ground."""
    wc = apex_spec.hardpoints("car", "rear")["wheel_centre"] * U.MM
    return np.array([wc[0], 0.0, P.DIFF_Z])


def diff_output_centre() -> np.ndarray:
    """Nominal inner CV joint centre of the LEFT half-shaft (mm)."""
    return diff_centre() + np.array([0.0, P.DIFF_CV_Y, 0.0])


def half_shaft_length() -> float:
    """Joint-centre to joint-centre length (mm): fixed, the inner (plunging) joint slides in its housing."""
    from car.cad import suspension as S
    B, wc = S.wheel_frame("rear")
    jo = wc + B[:, 2] * P.CV_OUTER_A
    return float(np.linalg.norm(jo - diff_output_centre()))


# =============================================================================================== parts
import math
import sys
from functools import lru_cache

from build123d import Axis, Box, Cone, Cylinder, Location, Plane, PolarLocations, Pos, Rot, Sphere, Spline, Wire, revolve
from OCP.BRepOffsetAPI import BRepOffsetAPI_ThruSections

from car.cad.util import Part

_ME = sys.modules[__name__]
XV, YV, ZV = np.eye(3)


def _key() -> str:
    return U.source_hash(_ME, extra=str(sorted((k, str(v)) for k, v in vars(P).items() if k.isupper())))


def stations() -> dict:
    return {k: (v * U.MM) for k, v in layout.driveline_stations().items()}


def crank_point(x: float) -> np.ndarray:
    return np.array([x, 0.0, stations()["crank_z"]])


def _rear_loc(x: float):
    """Frame at the crank axis station x with local +z pointing rearward (-x), local x = car y."""
    return U.loc_from_matrix(np.column_stack([YV, ZV, -XV]) @ np.diag([1.0, 1.0, 1.0]), crank_point(x)) if False else \
        U.loc_from_matrix(np.column_stack([-YV, ZV, -XV]), crank_point(x))


def _superellipse(a: float, b: float, n: float = 2.6, m: int = 40):
    t = np.linspace(0, 2 * np.pi, m, endpoint=False)
    c, s = np.cos(t), np.sin(t)
    return np.column_stack([a * np.sign(c) * np.abs(c) ** (2 / n), b * np.sign(s) * np.abs(s) ** (2 / n)])


def _loft_x(sections, smooth=True):
    """Loft closed (y, z) sections given as [(x, pts)] into a solid."""
    b = BRepOffsetAPI_ThruSections(True, not smooth, 1e-3)
    for x, pts in sections:
        b.AddWire(Wire([Spline(*[(x, float(q[0]), float(q[1])) for q in pts], periodic=True)]).wrapped)
    b.CheckCompatibility(False)
    b.Build()
    from build123d import Solid
    return Solid(b.Shape())


def _backplate():
    s = stations()
    t = P.BACKPLATE_T
    plate = _rear_loc(s["block_rear"]) * (Cylinder(P.BELL_R_FRONT + 18.0, t, align=U.BOTTOM) - Cylinder(62.0, t, align=U.BOTTOM))
    return plate


def _bellhousing():
    s = stations()
    L = s["bell_front"] - s["bell_rear"]
    r0, r1, w = P.BELL_R_FRONT, P.BELL_R_REAR, P.BELL_WALL
    prof = [(r0, 0), (r0 + 18.0, 0), (r0 + 18.0, 12.0), (r0 + w, 12.0), (r1 + w, L - 12.0), (r1 + 14.0, L - 12.0), (r1 + 14.0, L),
            (70.0, L), (70.0, L - 10.0), (r1, L - 10.0)]
    bell = revolve(U.ra_poly(prof), Axis.Z)
    ribs = [Rot(0, 0, 45.0 * k + 22.5) * U.box(r1, r0 + 16.0, -4.0, 4.0, 12.0, L - 12.0) for k in range(8)]
    cone_out = revolve(U.ra_poly([(0, 0), (r0 + 18.0, 0), (r0 + 18.0, 12.0), (r0 + w + 9.0, 12.0), (r1 + w + 9.0, L - 12.0),
                                  (r1 + 14.0, L - 12.0), (r1 + 14.0, L), (0, L)]), Axis.Z)
    cone_in = revolve(U.ra_poly([(0, -1), (r0, -1), (r0, 0), (r1, L - 10.0), (0, L - 10.0)]), Axis.Z)
    body = (bell.fuse(*ribs) & cone_out) - cone_in
    return _rear_loc(s["bell_front"]) * U.largest(body)


def gearbox_section(f: float):
    """(half width, half height) of the casing at fraction f of its length."""
    tab = np.array(P.GEARBOX_SECTIONS)
    return float(np.interp(f, tab[:, 0], tab[:, 1])), float(np.interp(f, tab[:, 0], tab[:, 2]))


def _gearbox():
    s = stations()
    x0, x1 = s["bell_rear"], s["gearbox_rear"]
    zc = s["crank_z"]
    L = x0 - x1
    secs = []
    for f in np.linspace(0.0, 1.0, 11):
        a, b = gearbox_section(f)
        pts = _superellipse(a, b, 2.4 + 1.2 * (1 - f))
        secs.append((x0 - f * L, pts + np.array([0.0, zc])))
    case = _loft_x(secs)
    add = []
    for f in (0.03, 0.47, 0.985):                                   # joint flanges of the three casing sections
        a, b = gearbox_section(f)
        x = x0 - f * L
        add.append(_loft_x([(x + 7.0, _superellipse(a + 9.0, b + 9.0, 3.0) + np.array([0.0, zc])),
                            (x - 7.0, _superellipse(a + 9.0, b + 9.0, 3.0) + np.array([0.0, zc]))], smooth=False))
    for f in (0.2, 0.3, 0.4):                                       # stiffening ribs
        a, b = gearbox_section(f)
        x = x0 - f * L
        add.append(_loft_x([(x + 3.0, _superellipse(a + 5.0, b + 5.0, 3.0) + np.array([0.0, zc])),
                            (x - 3.0, _superellipse(a + 5.0, b + 5.0, 3.0) + np.array([0.0, zc]))], smooth=False))
    xs = x1 + P.SHIFTER_X_FROM_REAR
    add.append(Pos(xs, 0, zc) * Cylinder(30.0, 105.0, align=U.BOTTOM))                 # shift turret
    add.append(U.box(xs - 30.0, xs + 40.0, -36.0, 36.0, zc - 95.0, zc - 20.0))         # mount pad (flat underside)
    add.append(_rear_loc(x1 + 2.0) * Cylinder(P.GEARBOX_FLANGE_R, 14.0, align=U.BOTTOM))  # output flange
    add.append(Pos(x0 - 0.25 * L, 0, zc - gearbox_section(0.25)[1] + 4.0) * Cylinder(14.0, 12.0, align=(U.CENTER[0], U.CENTER[1], __import__("build123d").Align.MAX)))
    return U.healed(U.largest(case.fuse(*add)))


def gearbox_mount_face() -> np.ndarray:
    """Centre of the flat mount face under the gearbox tail (mm)."""
    s = stations()
    return np.array([s["gearbox_rear"] + P.SHIFTER_X_FROM_REAR + 5.0, 0.0, s["crank_z"] - 95.0])


def shifter_top() -> np.ndarray:
    s = stations()
    return np.array([s["gearbox_rear"] + P.SHIFTER_X_FROM_REAR, 0.0, s["crank_z"] + 105.0])


def prop_points() -> dict:
    """Propshaft joint centres and flange faces (mm)."""
    from car.cad.steering import UJ_LEN
    s = stations()
    g = np.array([s["gearbox_rear"] - 12.0, 0.0, s["crank_z"]])        # gearbox output flange face
    d = diff_centre() + XV * P.DIFF_NOSE_LEN                           # diff pinion flange face
    return {"gearbox_face": g, "diff_face": d, "uj_front": g - XV * UJ_LEN, "uj_rear": d + XV * UJ_LEN}


def _diff():
    c = diff_centre()
    R, hw = P.DIFF_CARRIER_R, P.DIFF_HALF_WIDTH
    prof = [(0, -hw - 22.0), (34.0, -hw - 22.0), (34.0, -hw), (62.0, -hw + 6.0), (R * 0.93, -hw * 0.45), (R, 0.0), (R * 0.93, hw * 0.45),
            (62.0, hw - 6.0), (34.0, hw), (34.0, hw + 22.0), (0, hw + 22.0)]
    from build123d import Spline as Sp
    carrier = U.loc_z(c, c + YV) * revolve(U.ra_face([("L", prof[0], prof[1]), ("L", prof[1], prof[2]), ("L", prof[2], prof[3]),
                                                      ("S", prof[3:8], (1, 0.6), (-1, 0.6)), ("L", prof[7], prof[8]),
                                                      ("L", prof[8], prof[9]), ("L", prof[9], prof[10]), ("L", prof[10], prof[0])]), Axis.Z)
    L = P.DIFF_NOSE_LEN
    nose = U.loc_z(c, c + XV) * revolve(U.ra_poly([(0, 40.0), (86.0, 40.0), (62.0, L - 60.0), (46.0, L - 30.0), (46.0, L - 12.0), (52.0, L - 12.0),
                                                   (52.0, L), (0, L)]), Axis.Z)
    cover = U.loc_z(c, c - XV) * revolve(U.ra_face([("L", (0, 40.0), (98.0, 40.0)), ("L", (98.0, 40.0), (98.0, 62.0)),
                                                    ("S", [(98.0, 62.0), (80.0, 96.0), (40.0, 116.0), (0.0, 120.0)], (0, 1), (-1, 0)),
                                                    ("L", (0.0, 120.0), (0, 40.0))]), Axis.Z)
    fins = [Pos(c[0] - 85.0, y, c[2]) * Box(60.0, 5.0, 150.0) for y in (-45.0, -15.0, 15.0, 45.0)]
    fins = [f & (U.loc_z(c, c - XV) * Cylinder(92.0, 125.0, align=U.BOTTOM)) for f in fins]
    return U.healed(U.largest(carrier.fuse(nose, cover, *fins)))


def _cv_inner():
    """Plunging (tripod) inner CV housing, left: a cup on the diff output stub with a cylindrical bore along the
    output axis in which the shaft's joint ball slides (params.CV_PLUNGE) and tilts; the boot clamps on its rim."""
    c = diff_centre()
    y0 = P.DIFF_HALF_WIDTH + 22.0
    yj = P.DIFF_CV_Y                                   # static joint centre
    ym = yj + P.CV_INNER_MOUTH
    r = P.CV_HOUSING_R
    cup = revolve(U.ra_poly([(0, y0), (34.0, y0), (r, y0 + 16.0), (r, ym - P.CV_BOOT_CUFF_LEN - 9.0), (r + 2.5, ym - P.CV_BOOT_CUFF_LEN - 6.0),
                             (r + 2.5, ym - P.CV_BOOT_CUFF_LEN - 2.0), (r, ym - P.CV_BOOT_CUFF_LEN - 2.0), (r, ym), (0, ym)]), Axis.Z)
    yb = yj - P.CV_BALL_R - P.CV_PLUNGE[0] - 3.0       # bore bottom: ball at full inboard plunge + 3 mm
    bore = Pos(0, 0, yb) * Cylinder(P.CV_BALL_R + P.CONTACT_FIT, ym - yb + 1.0, align=U.BOTTOM)
    lead = Pos(0, 0, ym - 3.0) * Cone(P.CV_BALL_R + P.CONTACT_FIT, P.CV_BALL_R + 3.0, 3.01, align=U.BOTTOM)
    return U.loc_z(c, c + YV) * U.largest(cup.cut(bore, lead))


def _static() -> list:
    from car.cad import engine as E
    from car.cad.steering import ujoint, UJ_LEN
    s = stations()
    out = []
    add = lambda n, sh, m, mass=None: out.append((n, sh, m, mass))
    eng = {n: sh for n, sh, _ in E.instances()}
    block, pan = eng["engine/block"], eng["engine/oil_pan"]
    engine_solids = list(eng.values())
    add("engine_backplate", U.clear_of(_backplate(), engine_solids), "sheet_al")     # pierced for the brackets bolted to the block face
    add("bellhousing", _bellhousing(), "cast_al")
    add("gearbox", _gearbox(), "cast_al", "gearbox")
    # starter motor on the back-plate, left of the block
    xs = s["block_rear"]
    st = U.rod((xs, 150.0, 300.0), (xs + P.STARTER_LEN, 150.0, 300.0), P.STARTER_R) + U.rod((xs + P.STARTER_LEN, 150.0, 300.0), (xs + P.STARTER_LEN + 14.0, 150.0, 300.0), 22.0) \
        + U.rod((xs + 30.0, 150.0, 300.0 + P.STARTER_R + 14.0), (xs + 110.0, 150.0, 300.0 + P.STARTER_R + 14.0), 20.0)
    add("starter_motor", U.largest(st), "steel_dark", 4.0)
    # engine mounts
    for sd, sgn in (("L", 1.0), ("R", -1.0)):
        q, rt, _ = U.nearest_on_frame(np.array([P.ENGINE_MOUNT_X, sgn * 235.0, 150.0]), [f"F1{sd}-F2{sd}"])
        z0 = q[2] + rt + 6.0
        hx, hy = P.ENGINE_PEDESTAL_HALF
        ped = U.box(q[0] - hx, q[0] + hx, q[1] - hy, q[1] + hy, q[2], z0)
        add(f"engine_mount_pedestal_{sd}", U.weld(ped, [q], reach=rt + 5.0), "frame")
        iso_c = np.array([q[0], q[1], z0])
        add(f"engine_mount_rubber_{sd}", Pos(*iso_c) * Cylinder(P.ENGINE_MOUNT_R, P.ENGINE_MOUNT_H, align=U.BOTTOM), "rubber")
        zt = z0 + P.ENGINE_MOUNT_H
        xb0, xb1 = P.ENGINE_BRACKET_X
        arm = U.stadium_plate(iso_c + ZV * (zt - z0 + 6.0), P.ENGINE_MOUNT_R + 4.0, np.array([(xb0 + xb1) / 2, sgn * 112.0, zt + 6.0]), 32.0, ZV, 12.0)
        flange = U.box(xb0, xb1, sgn * 98.0, sgn * 122.0, zt, P.ENGINE_BRACKET_TOP)
        web = U.stadium_plate(np.array([(xb0 + xb1) / 2, sgn * 122.0, zt + 40.0]), 30.0, iso_c + ZV * (zt - z0 + 6.0), 8.0, XV, 8.0)
        br = (arm + flange + web) & U.box(-600, 0, -400, 400, zt, 400)
        add(f"engine_mount_bracket_{sd}", U.clear_of(br, engine_solids, grow_tubes=P.BRACKET_TUBE_CLEAR), "steel_dark")
    # gearbox mount on the T2 crossmember
    mf = gearbox_mount_face()
    q, rt, _ = U.nearest_on_frame(np.array([mf[0], 0.0, 140.0]), ["T2L-T2R"])
    mf = np.array([q[0], 0.0, mf[2]])
    ped = U.box(q[0] - 28.0, q[0] + 28.0, -42.0, 42.0, q[2], mf[2] - 30.0)
    ped = ped - U.box(q[0] - 40.0, q[0] + 40.0, -26.0, 26.0, q[2] + rt + 14.0, mf[2] - 44.0)
    add("gearbox_mount_bracket", U.weld(ped, [np.array([q[0], 0.0, q[2]])], reach=rt + 5.0), "frame")
    add("gearbox_mount_rubber", Pos(mf[0], 0, mf[2] - 30.0) * Cylinder(28.0, 30.0, align=U.BOTTOM), "rubber")
    # propshaft
    pp = prop_points()
    d = U.unit(pp["uj_rear"] - pp["uj_front"])
    ya, cr, yb = ujoint(pp["uj_front"], -XV, d, 1.0, UJ_LEN, P.GEARBOX_FLANGE_R * 0.6)
    add("prop_uj_front_yoke_a", ya, "steel_dark"); add("prop_uj_front_cross", cr, "steel"); add("prop_uj_front_yoke_b", yb, "steel_dark")
    ya, cr, yb = ujoint(pp["uj_rear"], d, -XV, 1.0, UJ_LEN, P.GEARBOX_FLANGE_R * 0.6)
    add("prop_uj_rear_yoke_a", ya, "steel_dark"); add("prop_uj_rear_cross", cr, "steel"); add("prop_uj_rear_yoke_b", yb, "steel_dark")
    a, b = pp["uj_front"] + d * UJ_LEN, pp["uj_rear"] - d * UJ_LEN
    tube = U.rod(a, b, P.PROP_TUBE_R) - U.rod(a + d * 12.0, b - d * 12.0, P.PROP_TUBE_R - P.PROP_TUBE_WALL)
    add("propshaft", tube, "steel")
    # differential and its mounts
    diff = _diff()
    add("differential", diff, "cast_al", "diff")
    c = diff_centre()
    for sd, sgn in (("L", 1.0), ("R", -1.0)):
        add(f"cv_inner_{sd}", _cv_inner() if sgn > 0 else U.mirror_y(_cv_inner()), "steel_dark")
        q, rt, _ = U.nearest_on_frame(np.array([c[0], sgn * 70.0, 160.0]), ["RML-RMR"])
        q = np.array([q[0], sgn * 70.0, q[2]])
        lug = U.stadium_plate(c + YV * sgn * 70.0 - ZV * 60.0, 26.0, q, rt + 6.0, XV, 14.0).cut(diff)
        add(f"diff_mount_lower_{sd}", U.weld(U.largest(lug), [q], reach=rt + 5.0), "frame")
    xn = c[0] + P.DIFF_NOSE_LEN - 120.0
    q, rt, _ = U.nearest_on_frame(np.array([xn, 0.0, 440.0]), ["RU1L-RU1R"])
    q = np.array([q[0], 0.0, q[2]])
    # saddle under the RU1 cross tube: two cheek plates joined by a web, seated on the pinion nose
    hw, tk, hx = P.DIFF_NOSE_MOUNT
    lug = U.box(q[0] - hx, q[0] + hx, -hw, hw, c[2], q[2]) - U.box(q[0] - hx + tk, q[0] + hx - tk, -hw + tk, hw - tk, c[2] - 1.0, q[2] + 1.0)
    lug = lug + U.box(q[0] - tk / 2, q[0] + tk / 2, -hw, hw, c[2], q[2])
    lug = max(lug.cut(diff).solids(), key=lambda so: so.center().Z)
    add("diff_mount_nose", U.weld(lug, [q], reach=rt + 5.0), "frame")
    return out


@lru_cache(maxsize=None)
def static_parts() -> tuple:
    from car.cad import engine as E
    return tuple(U.cached_parts("driveline", _key() + U.source_hash(E), _static))


def build() -> list:
    c = apex_spec.car()["powertrain"]
    parts = []
    stat = static_parts()
    vol = {n: sh.volume for n, sh, _, _ in stat}
    rho = P.MATERIALS["cast_al"][0] * 1e-9
    for name, shape, mat, mass in stat:
        if mass == "gearbox":       # spec gearbox mass covers casing + internals + bellhousing + back-plate
            m = c["gearbox_mass"] - (vol["bellhousing"] + vol["engine_backplate"]) * rho
            parts.append(Part(f"driveline/{name}", shape, mat, "powertrain", m, "mass: spec gearbox_mass less bellhousing and back-plate"))
        elif mass == "diff":
            parts.append(Part(f"driveline/{name}", shape, mat, "powertrain", P.DIFF_MASS, "mass: typ. 7.5 in LSD unit with oil"))
        else:
            parts.append(Part(f"driveline/{name}", shape, mat, "powertrain", mass))
    return parts


if __name__ == "__main__":
    ps = build()
    print(len(ps), [p.name for p in ps if not p.shape.is_valid])
    for p in ps:
        bb = p.shape.bounding_box()
        print(p.name, np.round([*bb.min]), np.round([*bb.max]), round(p.shape.volume / 1e6, 2))
