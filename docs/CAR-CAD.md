# Apex GT: full-size car CAD

Everything on this page is **modelled**: there is no physical car and nothing is measured (CLAUDE.md rule 5).
Geometry comes from `spec/car.yaml` through `apex.spec`; packaging constants live in `car/cad/params.py` and
`car/layout.py`, each with its reason. Frames, units and corner order follow ADR 0001 (CAD in mm, x forward,
y left, z up, origin on the ground under the front axle).

## Verify

```
python -m car.cad.audit            # interference, contact graph, swept wheels, solids; non-zero exit on failure
python -m car.cad.build            # STEP + GLB + out/car/mass.json
python -m car.cad.render           # out/car/renders/*.png (1920 x 1200)
pytest -q tests/test_car_frame.py tests/test_car_body.py tests/test_car_pose.py tests/test_car_corner.py
python -m sim.report               # spaceframe torsion (frame data are shared with the FEA)
```

## What is in the model

| Module | Content |
|---|---|
| `car/frame.py`, `car/cad/framecad.py` | Spaceframe: node/member data shared with the FEA; tubes mitred and coped at every node |
| `car/cad/suspension.py` | Four double-wishbone corners (upright, hub, bearing, vented disc, caliper, wishbones with bushes and ball joints, coil-over, tie rod / toe link), anti-roll bars with drop links, CV half-shafts; `build(steer, bumps)` poses everything with `sim.kinematics.corner_pose` |
| `car/cad/steering.py` | Rack, pinion, gaiters, three-joint column under the dash bar, wheel |
| `car/cad/engine.py` | Redline I4 imported from `redline-engine` (env `REDLINE_ENGINE_ROOT`), never copied |
| `car/cad/driveline.py` | Back-plate, bellhousing, 6-speed gearbox, mounts, propshaft with two UJs, LSD unit, inner CVs |
| `car/cad/ancillaries.py` | Radiator, fan, hoses, exhaust (cat, muffler, tailpipes), fuel tank, battery, floor, pedal box |
| `car/cad/interior.py` | Bucket seats at the H-point on rails, dash with binnacle, tunnel panels, gear lever |
| `car/cad/body.py` | One lofted B-spline skin split into panels along shut lines, glass, clear headlamp lenses over lamp units, tail lamps, mirrors, door handles, filler flap, diffuser, panel posts to the frame |
| `car/cad/assembly.py` | `parts(steer, bumps, body)`: the flat part list used by audit, build and render |

Moving parts: every left-corner solid is built once at static ride height and carries a motion group (fixed,
upright, lower arm, upper arm, link). A pose moves the upright by the kinematics solution, rotates each arm
about its inner axis, and re-places the constant-length links between their solved end points; the right side
is the mirror image at the mirrored rack travel. Ball joints are balls in spherical sockets with a
0.3 mm fit so a posed assembly never overlaps itself.

Packaging decisions that came out of the audit (constants and reasons in `car/cad/params.py`):

- **Cranked front wishbones.** With the ball joints inside the 17 in rim, a straight leg is crossed by the inboard
  rim flange and tyre sidewall at full lock. The front lower rear leg and both front upper legs therefore leave
  the ball joint through the corridor the swept wheel leaves free (`ARM_VIA`); the upper wishbone is a Y: a
  stem that passes behind the damper body, then a fork inboard of it.
- **Plunging inner CV joints.** The half-shaft has a fixed length, so the inner joint centre slides -5.1 .. +2.6 mm
  along the diff output axis over the wheel travel. The inner housing is a tripod-style cup with a cylindrical
  bore (`CV_PLUNGE`), and the inner boot is rebuilt per pose between the housing rim and the shaft.
- **Caliper inside the spoke dish.** The outboard inner corner of each caliper body carries a 45 deg relief
  (`CALIPER_NOSE_CHAMFER`) so it clears the spokes where the dish falls to the wheel pad.
- **Rack ends.** The inner tie-rod sockets are short enough to stay 5 mm outside the rack housing at full lock.
- **Panel posts end on the tubes as built.** Posts are trimmed to the mitred and coped frame solids (trimmed to
  idealised node-to-node cylinders they stopped up to 10 mm short of the wall and the boot lid floated).
- **Diffuser behind the rear lower wishbones.** At full droop the wishbone swings through the height of a plate under
  it, so the diffuser starts behind the R2 pivots (`DIFFUSER_X`); its underside is on the spec ground-clearance line and
  the strakes sit between the R2-RE1 rails.
- **Bonded pods are cut by the panels they sit on.** Mirror stalks, door handles, the filler flap and the lamp units
  are trimmed to a local under-skin loft and then to the panel solids, so they touch without sharing volume.
- **Anti-roll bar drop links** stand on the lower wishbones, so the bar arms are solved for the wishbone angle at
  the actual rack travel, not only the wheel travel.

## Audit result (`python -m car.cad.audit`)

**PASS**: 778 parts, 778 solids, 2293 s.

| Check | Result | Required |
|---|---|---|
| Invalid solids (`is_valid`) | 0 | 0 |
| Bare-box placeholders (six planar faces) | 0 | 0 |
| Static clashes (common volume > 1 mm^3) | 0 | 0 |
| Allow-listed overlaps | 0 | listed with reason |
| Solids enclosed in another solid | 0 | 0 |
| Floating parts (no contact chain to the frame, gap tolerance 0.6 mm) | 0 | 0 |
| Pairs the kernel could not evaluate | 0 | 0 |
| Clashes at pose `lock_left_roll_right` | 0 | 0 |
| Clashes at pose `lock_left_roll_left` | 0 | 0 |
| Clashes at pose `lock_right_roll_right` | 0 | 0 |
| Clashes at pose `lock_right_roll_left` | 0 | 0 |
| Clashes at pose `full_bump` | 0 | 0 |
| Clashes at pose `full_droop` | 0 | 0 |

Candidate pairs examined exactly at static: 2537 (contacts found: 1702). Of these, 384 pairs lie wholly inside the imported Redline engine: they count for the contact graph but their fits are audited in redline-engine, not here.

Method. Default: exact B-rep distance and boolean common per near pair, overlap verified with the solid classifier. Skin against skin (47 pairs): pairs of spline-surfaced body panels / glass (both >= 800 mm long) are sampled at 1.0 mm: closest points refined with exact point-to-face distance, penetration deeper than 0.05 mm confirmed with the exact solid classifier; overlap volume is an estimate; the exact boolean of two long spline panels takes minutes per pair.

### Parts by system

| System | Parts |
|---|---|
| chassis | 268 |
| suspension | 192 |
| powertrain | 189 |
| body | 38 |
| wheels | 32 |
| interior | 23 |
| steering | 23 |
| glass | 11 |
| electrics | 2 |

### Swept wheel clearance

Tyre envelope (the tyre profile without tread grooves) and rim of each wheel over the full grid of rack travel x wheel travel (front: 9 x 7 poses, rear: 7 poses), against everything that does not turn with that wheel. Required: 15 mm to the body, 5 mm to anything else.

| Pair | Min clearance mm | Required mm | Corner | Nearest part | Rack mm | Wheel travel mm |
|---|---|---|---|---|---|---|
| rim to body | 49.8 | 5.0 | RL | `body/arch_liner_RL` | 0.0 | 50.0 |
| rim to suspension | 10.95 | 5.0 | FL | `FL/damper_body` | -63.2 | 50.0 |
| tyre to body | 21.2 | 15.0 | FL | `body/arch_liner_FL` | 63.2 | 50.0 |
| tyre to frame | 30.29 | 5.0 | FL | `frame/STL-E2L` | 63.2 | 50.0 |
| tyre to suspension | 11.85 | 5.0 | FL | `FL/damper_body` | -63.2 | 50.0 |

## Spaceframe

77 nodes, 214 members, 127.84 kg of tube (line model), 0 members crossing between nodes.

## Mass and CG (`python -m car.cad.build`, out/car/mass.json)

solid volume x material density (params.MATERIALS); bought-in items at stated mass; engine at spec dressed mass; items without solids lumped (params.LUMPED). Nothing is tuned to the target.

| Quantity | CAD roll-up | Spec |
|---|---|---|
| Curb mass kg | 809.1 | 1080 (-25.1 %) |
| Front axle share | 51.8 % | 52 % |
| CG height mm | 438.5 | 460 |
| CG x, y mm | -1180.3, -4.5 |  |

| System | Mass kg | Parts | CG x mm | CG z mm |
|---|---|---|---|---|
| powertrain | 242.56 | 53 | -942.1 | 407.4 |
| fluids+lumped | 136.93 | 8 | -1330.6 | 509.5 |
| chassis | 131.94 | 264 | -1292.1 | 476.2 |
| suspension | 101.48 | 192 | -1215.5 | 293.3 |
| wheels | 64.88 | 32 | -1271.0 | 304.0 |
| body | 61.32 | 28 | -1283.2 | 675.7 |
| interior | 43.88 | 23 | -1316.2 | 378.9 |
| glass | 9.86 | 8 | -1461.8 | 1066.9 |
| steering | 8.97 | 23 | -385.8 | 388.6 |
| electrics | 7.24 | 2 | -1875.5 | 247.3 |

Lumped items without solids (estimates, not tuned):

| Item | kg | Basis |
|---|---|---|
| fuel, 90% of 36.4 l usable | 24.43 | tank solid volume x usable share x petrol density |
| coolant | 6.5 | 6 l water/glycol at 1.07 kg/l, between radiator and engine |
| wiring loom, ECU, lamps units | 14.0 | typ. loom 9 kg + ECU/fuses 2 kg + four lamp units 3 kg |
| brake + clutch hydraulics, fuel lines, pump | 6.0 | lines, fluid, reservoirs, in-tank pump: typ. |
| door internals, hinges, latches, seals | 24.0 | 2 x 12 kg: side-impact beam is frame; glass lifter, hinges, latch |
| trim, carpet, heater, wipers, harnesses | 30.0 | minimal trimmed cabin: heater 6, wipers 4, harnesses 5, trim 15 |
| bonded panel returns, flanges, paint | 22.0 | skin solids are the 2.5 mm outer surface only: returns ~ 20 % + paint 5 kg |
| fasteners, brackets, sealant not modelled | 10.0 | allowance, ~ 1 % of curb |

The engine counts at its spec dressed mass (118 kg); its visible CAD solids alone sum to 91.8 kg at material density.

## Renders

`out/car/renders/` (not committed): `chassis.png`, `chassis_rear.png`, `front.png`, `interior.png`, `iso.png`, `lock_bump.png`, `lock_bump_chassis.png`, `rear.png`, `side.png`, `top.png`, `under.png`

## Known gaps

- The body skin is a single 2.5 mm surface per panel: no inner panels, returns, hinges, latches or seals (their
  mass is a lumped estimate in the roll-up). Panels are carried on tubular posts from the frame.
- No wiring, brake lines, fuel lines, wipers or heater in the CAD.
- The Redline engine has no cam cover or alternator model; pistons, rods and valves are hidden, not removed.
- Headlamps are a reflector bowl with a projector sphere behind a clear lens; the tail lamps are lens sections of the
  tail fascia with no unit behind them. No wheel-arch liners: the frame and panel posts show through the arches.
- Door handles, the fuel filler flap and the mirrors are bonded pods on the skin, not mechanisms.
- Swept checks use a 9 x 7 grid of poses, not a continuous sweep.
- Rubber parts are rigid solids: the outer CV boots turn with the shaft, the rack gaiters and inner CV boots are
  rebuilt at each pose rather than deformed. Bushes carry no deflection.
- The cranked wishbone legs are sized by section stiffness only (24 mm solid bar ~ 28 x 2.5 tube); no arm FEA.
