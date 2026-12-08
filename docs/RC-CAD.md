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
| `pytest -q tests/test_rc_cad_fast.py` | Fast input checks (spec link, gear centre distance, kinematic identity/mirror, bolt registry, BOM) |

`RC_NO_BODY=1` skips the body for fast iteration on the chassis. Built solids are cached under
`out/rc/cache/`, keyed on a hash of the `rc/cad` sources and the spec.

## Modules

| Module | Contents |
|---|---|
| `params.py` | Spec loader view (`params()`), bought-part dimensions (cited), design constants |
| `layout.py` | Packaging: motor/spur/propshaft/diff axis, battery and board positions, arm-block geometry |
| `kin.py` | Wheel poses from `sim.kinematics.corner_pose` (the single kinematic model) |
| `steering.py` | Servo-saver horn, servo link, drag link and parallelogram bellcranks, matching the sim's drag-link model |
| `chassis.py` | Split plate (dovetail + splice), bolt registry, arm blocks, towers, steering post, servo brackets, motor mount, bearing bracket with hall arm, diff housing, trays, bumper |
| `suspension.py` | Wishbones with ball sockets and caps, uprights/knuckles, axles, dogbones, ball-cup links |
| `bought.py` | Bought parts modelled to their real shape: 540 motor, servo, saver, LiPo, wheels/tyres, hexes, dampers, gear diff |
| `board.py` | Main board: the ECAD STEP when `rc/ecad/fab/apex_rc.step` exists, otherwise an envelope model with the main components |
| `body.py` | 1:10 body from the car's body lines: shell, floor opening, arches, 3 sections with lips and screws, posts and R-clips |
| `assembly.py` | Part instances (static and posed), cache |
| `audit.py` | Checks |
| `render.py` | Views |
| `build.py` | Exports and BOM |

## Checks (audit)

- **solids**: every instance is valid and closed, with positive volume, and is one solid unless it is multi-body
  by design.
- **boxes**: no bare six-faced boxes.
- **clash**: exact pairwise B-rep common volume. Anything above 0.1 mm³ fails unless it is allow-listed with a
  reason. The only allowance is M3 threads in 2.5 mm tapped holes.
- **contact**: B-rep distance of 0.08 mm or less counts as contact. Every part must connect to the chassis plate.
- **sweep**: wheels, tyres, arms, tie rods, toe links and dogbones are swept over 7 steer positions x 5 bump
  positions (rack −lock..+lock, droop..bump), with poses from `sim.kinematics`. Each must stay at least
  1.5 mm from the body, chassis, battery and servo.
- **gears**: the placed pinion–spur centre distance equals m (z1 + z2) / 2 within 0.05 mm.
- **bed**: every printed part fits the 220 x 220 bed in its print orientation.
- **wall**: minimum wall, measured by ray casting on the tessellation, is at least `print.min_wall`.
- **dims**: the body is within 1 % of `car.cad.body.body_solid(scale=0.1)`. The plate underside sits at
  `ground_clearance`.
- **mass**: total and CG against `mass.target_total`, `front_share` and `cg_height`. Printed parts use PETG
  density x 0.55 (40 % infill plus perimeters).

## Design notes

- **Body.** The body is re-lofted from `car.cad.body_lines` at 1:10, using 20 mid stations and 17 points per
  half section instead of the car's 46 and 49. Its volume is within 0.2 % of the car's `body_solid(0.1)`.
  The car's full-resolution 1:10 shell is a 400 MB BREP, too heavy for a pairwise audit. The 1 % dimension
  check runs against the car's own solid.
- **Steering.** The drag link carries both inner tie-rod balls, as the sim models it. Lateral travel equals
  rack travel, and rack = 12 mm × sin(servo angle).
- **Rear dampers.** They sit at x = −233 mm, moved 12 mm ahead of the axle at the RC CAD's request, so the
  coil-over clears the dogbone. The rear tower's front legs stand ahead of the upper arm's front leg, which
  wraps round the damper.
- **Diff pinion.** The pinion is shimmed 0.5 mm back from the pitch apex (backlash). Its tooth phase was set
  with the B-rep clash check.
