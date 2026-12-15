# RC mechanical CAD (M3): how it is built and checked

All results here are **modelled**. The code is parametric build123d in `rc/cad/`. Every vehicle-level number
comes from `spec/rc.yaml` through `apex.spec`. Any other constant is a named value in `rc/cad/params.py` (or
at the top of the module that uses it), with its reason or its datasheet source. Frames and units follow
ADR 0001: mm in the CAD; x forward, y left, z up; origin on the ground below the front axle.

## Commands

| Command | What it does |
|---|---|
| `python -m rc.cad.build` | Assembly STEP `out/rc/apex_rc.step`; per-part print STEP/STL in `out/rc/print/`; `out/rc/apex_rc.glb`; `out/rc/mass.json`; `rc/BOM-mech.csv` |
| `python -m rc.cad.audit` | All geometry checks below. Exits 1 on any failure and writes `out/rc/audit.json` |
| `python -m rc.cad.render` | Renders to `out/rc/renders/*.png` (three.js + Playwright, the same pipeline as the car) |
| `pytest -q tests/test_rc_cad_*.py` | Fast checks (< 10 s): spec link, gear centre distance, kinematic identity/mirror, bolt registry, BOM, board placement against the KiCad pos file, fan position/gap, body detail cutters, interior vs air column |

`RC_NO_BODY=1` skips the body for fast iteration on the chassis. Built solids are cached under
`out/rc/cache/` in two halves (chassis, body), each keyed on a hash of the sources it depends on and the spec, so a
body-only edit does not rebuild the chassis.

## Modules

| Module | Contents |
|---|---|
| `params.py` | Spec loader view (`params()`), bought-part dimensions (cited), design constants |
| `layout.py` | Packaging: motor/spur/propshaft/diff axis, battery and board positions, arm-block geometry |
| `kin.py` | Wheel poses from `sim.kinematics.corner_pose` (the single kinematic model) |
| `steering.py` | Servo-saver horn, servo link, drag link and parallelogram bellcranks, matching the sim's drag-link model |
| `chassis.py` | Split plate (dovetail + splice), bolt registry, arm blocks, towers, steering post, servo brackets, motor mount, bearing bracket with hall arm, diff housing, trays, bumper |
| `suspension.py` | Wishbones with ball sockets and caps, uprights/knuckles, axles, dogbones, ball-cup links |
| `bought.py` | Bought parts modelled to their real shape: 540 motor, servo, saver, LiPo, wheels/tyres (five twin-spoke rim echoing the car's, 12 mm hex), hexes, dampers, gear diff |
| `board.py` | Main board from `rc/ecad/fab/apex_rc.step` (PCB + the 97 component models it carries) plus datasheet-size package bodies for the 34 footprints the STEP has no model for, placed from the KiCad pos file (headers: pin-1 origin). Header centres, the fan mount point and the board-to-vehicle mapping |
| `body.py` | 1:10 body from the car's body lines: shell with a true-normal offset wall, floor opening, bumper notch, arches, 3 sections joined on glued splice tabs with M3 screws, posts and R-clips; scale details cut from the shell along the skin normal as separate bevelled parts (clear headlamp lenses with a separate DRL blade, lamp buckets with two projector dishes behind them, black tail band with a red lamp bar, tinted windscreen / backlight / side glass, mesh grilles in the nose intakes and side scoops), mirrors with a stick-on mirror disc |
| `interior.py` | Interior tub (floor with the fan intake hole, transmission tunnel, hollow dash), seat, driver figure (limbs as tapered capsules, helmet, visor), steering wheel and column; right-hand drive like the car |
| `assembly.py` | Part instances (static and posed), cache, wiring (battery -> XT60 -> pigtails, motor bullets, servo, hall and fan leads as cylinder + torus polylines) |
| `audit.py` | Checks |
| `render.py` | Views |
| `build.py` | Exports and BOM |

## Checks (audit)

- **solids**: every instance is valid and closed, with positive volume, and is one solid unless it is multi-body
  by design.
- **boxes**: no bare six-faced boxes.
- **clash**: exact pairwise B-rep common volume. Anything above 0.1 mm³ fails unless it is allow-listed with a
  reason. The allowances are M3 threads in 2.5 mm tapped holes and the fan's thread-forming screws. The board
  (PCB + components) is one assembly: pairs inside it are not checked, and its multi-solid compounds are tested
  solid by solid against a point cloud pre-filter.
- **contact**: B-rep distance of 0.08 mm or less counts as contact. Every part must connect to the chassis plate.
- **sweep**: tyre envelope, rim, both arms and the tie rod / toe link (plus the rear dogbones) are posed at
  `SWEEP_STEER_N` = 7 steer x `SWEEP_BUMP_N` = 5 bump positions (rack -lock..+lock, droop..bump) from
  `sim.kinematics`. Each must stay at least 1.5 mm from the body shell sections, plate, towers, trays, battery,
  servo, motor, diff housing, bumper and the PCB, except at its own mounts (arm blocks, the upper-arm tower legs, the
  rear toe-link tab). Distances are taken on meshes: dense point clouds find the candidates, which are then
  projected exactly onto the other triangulation (about 0.1 mm accuracy). The body's wheel arches are cut with the
  same 7 steer poses at full bump, grown by 2.5 mm. `python -m rc.cad.audit --sweep-only` runs just this check.
- **cache**: exact pair results are cached in `out/rc/cache/pairs.json`, keyed on each part's volume, area and
  bounding box, so a re-run only checks the pairs whose parts changed.
- **gears**: the placed pinion–spur centre distance equals m (z1 + z2) / 2 within 0.05 mm.
- **bed**: every printed part fits the 220 x 220 bed in its print orientation.
- **wall**: minimum wall, measured by ray casting on the tessellation, is at least `print.min_wall`.
- **dims**: the body is within 1 % of `car.cad.body.body_solid(scale=0.1)`. The plate underside sits at
  `ground_clearance`.
- **fan**: fan 30x30x10 at board (5.0, -2.0), frame underside 10 mm above the top copper, nothing on the board
  taller than that gap under the frame, only the J12 plug beside it, and a 24 mm air column from the bracket ring up
  through the interior floor hole and the roof vent with nothing in it.
- **mass**: the total must be within 10 % of `mass.target_total`; front share and CG height are reported against
  `front_share` and `cg_height`. Printed parts: a 1.2 mm solid skin (3 perimeters / top-bottom layers) plus a
  core at the part's infill from the print table (`build.PRINT`, the same numbers BUILD.md gives the printer), times
  PETG density. Bought parts use datasheet masses where cited.

## Design notes

- **Body.** The body is re-lofted from `car.cad.body_lines` at 1:10 through 120 stations and 121 points per half
  section, outer and inner skin alike. The inner skin is the car's skin offset along its true 3D normal by
  `BODY_WALL` (1.30 mm) plus local extras where the surface turns fast along x (`body.wall_at`: cowl, nose tip, tail
  edge, the bonnet's rise behind the nose). Each section has its own inner loft. The 1 % dimension check runs
  against the car's own solid. The audit's bounding boxes are built on the poles of each trimmed face, so a cutter
  wall that reaches far outside the skin widens the box of the part it cut: the arch cutter stands only
  `ARCH_CUT_OUT` (0.6 mm) outside the skin for that reason.
- **Printable edges.** Joints are cut along the skin normals (`joint_keeper`), so the end faces are square to the
  wall. Every inserted piece (glass, lenses, DRL, grilles, tail band) and every mesh hole is cut with a cutter that
  follows the skin normal and breaks both skin edges with a 45 deg bevel (`bevel_cutter`): a small plate with square
  walls fails the wall sampler on any lean of its walls. Lamp outlines are drawn in (x, arc length), not (x, t):
  across the wing crest the section parameter runs several times faster than the surface.
- **Where the RC body leaves the car's lines.** (1) `_blister`: both skins are lifted over the front shock tower
  bridge by a soft maximum. Since the second styling pass the car's own bonnet line clears the bridge by
  `TOWER_CLEAR` (0.6 mm) up to its front edge, so the lift is under 0.4 mm and gone 6.5 mm ahead of it
  (`BLISTER_X`): the lump over the tower is no longer a feature of the RC body, the car's power dome covers it. (2) `bumper_notch`: the chin undertray is cut away round the foam
  bumper, its screws and the servo. (3) The lens tip is held back to x = 77 mm and its outboard edge inboard of the
  wing crest, whose radius at 1:10 is about the wall thickness. (4) Arches take the car's outline form (radius = a + b sin(theta), lower at the ends than at the top) but are
  sized by the 1:10 swept tyre envelope + `BODY_ARCH_CLEAR` + `ARCH_MARGIN`: front 42.7 mm at the ends / 46.5 mm at
  the top, rear 39.7 / 43.7, against 34.6 / 38.4 for the car's lip at 1:10. The RC tyre is larger than scale and
  its steering and bump travel are not 1:10 of the car's, so the arches stay larger than the car's. (5) No shut-line grooves, handle recess or filler flap.
- **Lamps.** The lens is held by its opening; the bucket behind it is glued by its rim and has a 0.12 mm pocket
  under the lens and the DRL (`LAMP_AIR`), so lens and bucket do not share a face.
- **Splice tabs.** Each tab sits `TAB_FIT` (0.06 mm, a glue line inside the audit's contact tolerance) off the
  inner skins: the two sections' inner skins are separate lofts up to 0.05 mm apart and a flush tab cut into one.
- **Steering.** The drag link carries both inner tie-rod balls, as the sim models it. Lateral travel equals
  rack travel, and rack = 12 mm × sin(servo angle).
- **Rear dampers.** They sit at x = −233 mm, moved 12 mm ahead of the axle at the RC CAD's request, so the
  coil-over clears the dogbone. The rear tower's front legs stand ahead of the upper arm's front leg, which
  wraps round the damper.
- **Diff pinion.** The pinion is shimmed 0.5 mm back from the pitch apex (backlash). Its tooth phase was set
  with the B-rep clash check.
- **Walls.** Every screw hole is at least `print.min_wall` + 0.2 mm from a block or flange edge
  (`layout.SCREW_EDGE`). The rear toe-link pocket keeps a min-wall tube round the lower-arm pin. The knuckle
  bearings sit back to back in a straight bore (a 0.4 mm ridge was too thin; a 1.2 mm one pushed the hub into the
  front spring). The upper arm has one continuous hinge sleeve.
- **Board.** The KiCad STEP has models for the small parts only. `board.py` adds datasheet-size bodies for the
  rest (MCU module, MOSFETs, inductors, polymer caps, headers, switches) so the clash check sees the real envelope.
- **Known gaps.** C1-C3 (10 mm polymer caps) reach the fan underside exactly at nominal height and sit 2.7 mm
  inside the fan footprint: the ECAD should move them or use 8 mm parts. The front share is set by the packaging
  (servo, motor, board forward) and is reported, not tuned.
  The driver figure's fists rest against the back of the wheel rim, its torso stops under the chin bar and its
  underside is cut flat on the seat cushion: wrapped round the rim and the cushion it had 0.4 - 0.8 mm shells. The mass is 1.573 kg
  against 1.45 (+8.5 %, inside the ±10 % gate). The CG height is 37.0 mm against 30.
