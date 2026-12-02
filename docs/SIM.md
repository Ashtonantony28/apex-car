# Simulation and analysis (`sim/`, milestone M1)

**Everything here is MODELLED.** No full-size car exists and the RC car has not been built; tyre, motor,
battery and thermal parameters are typical values with their source noted in `spec/*.yaml`.

Verify: `make sim` (= `python -m sim.report`, writes `out/sim/summary.json` + plots, exits non-zero on a
FAIL) and `pytest -q tests/test_sim_*.py` (48 analytic/reference tests, ~10 s).

## Modules and methods

| Module | What it does | Reference tests (`tests/`) |
|---|---|---|
| `sim/kinematics.py` | Exact 3D double-wishbone solve: the upright is a rigid body (6 DOF), five link-length constraints + wheel-centre height, Newton on SO(3) with the analytic Jacobian. Steering by rack travel (RC: drag-link travel from the servo arm). Roll centre by the instant-centre construction from the contact-patch velocity; anti-dive/-squat from side-view path slopes; motion ratio from damper length. `sweep_envelope` writes `out/kin/envelope_{car,rc}.json`. | Parallel equal-length arms: zero camber change (1e-8 deg), roll centre on the ground, motion ratio 0.5; hand instant-centre case 70.3 mm (2e-5 m); swing-arm camber rate; link lengths preserved to 1e-10 m at the envelope corners; mirror symmetry |
| `sim/tyre.py` | Magic Formula (B, C, D, E), load sensitivity on the friction coefficient, combined slip by the similarity / friction-ellipse method, linear pneumatic-trail fall-off | Slope at origin = B C D Fz (1e-5); peak = D Fz; load sensitivity; ellipse at combined peak (1e-9) |
| `sim/dynamics.py` | 7-DOF vehicle (planar body + 4 wheel spins), quasi-static load transfer split by roll stiffness (springs x MR^2 + ARB) through the kinematic roll centres, open / torque-biasing rear diff with reflected inertia, optional steering compliance, linearly-implicit wheel integration (momentum-consistent). Pure Python, ~10 us/step | Yaw-rate gain vs linear bicycle model (1 %), understeer gradient K = (Wf/Cf - Wr/Cr)/g + compliance term (0.05 deg/g), load-transfer moment = m ay h (0.5 %), constant-torque braking distance (0.5 %), straight-line acceleration with reflected inertia (1 %) |
| `sim/rc_plant.py` | SIL plant `RCPlant`: brushed motor + slow-decay H-bridge + battery (OCV curve, R_int, SoC) + gearing + open diff + servo (lag + slew) + exact steering linkage + 7-DOF chassis + lumped MOSFET / motor thermal + seeded IMU noise. ~17 us/step (about 55x real time at 1 kHz) | Stall current and sag (closed form, 1e-9), top speed vs torque balance (1.5 %), mode/sign checks, regen, servo slew, coulomb counting, >= 20x real time |
| `sim/performance.py` | Car 0-100 (clutch-slip launch, slip-limited throttle, shifts), top speed (power balance), 100-0 (ideal per-axle ABS, 0.15 s pressure build-up). RC top speed, runtime cycle, servo torque, MOSFET junction | as above |
| `sim/handling.py` | Constant-radius test (understeer gradient 0.1-0.4 g, limit lateral g), step steer, ISO 3888-1 double lane change with a path-tracking driver | sanity bounds; linear-range agreement |
| `sim/structures.py` | 12-DOF Euler-Bernoulli space-frame FEA in numpy; spaceframe from `car/frame.py` with rigid pickup links and dummy (locked) suspension links; torsion test, four inertial load cases with von Mises and Euler buckling; brace sensitivity study; RC printed-arm drop check | Cantilever P L^3/3EI, T L/GJ, P L/EA in arbitrary orientation (1e-8), root stress, pinned beam P L^3/48EI, Euler load, ladder vs triangulated box |
| `sim/report.py` | Runs everything, PASS/FAIL table against `targets`, plots | - |

## Results (2026-12-02, all modelled)

| Check | Result | Target | |
|---|---|---|---|
| Car roll centre front / rear | 47 mm / 71 mm | 20-80 / 40-110 | PASS |
| Car bump steer front / rear, +-50 mm | 0.015 / 0.007 deg | <= 0.15 | PASS |
| Car camber gain front / rear per 25 mm | -0.65 / -0.75 deg | -1.2 .. -0.3 | PASS |
| Car turning circle (36 deg mean lock: 39.9 / 32.1 deg) | 9.9 m | <= 11.0 | PASS |
| Car 0-100 km/h | 7.36 s | <= 7.5 | PASS (ideal slip-limited launch; margin is thin) |
| Car top speed | 227 km/h (6th) | >= 200 | PASS |
| Car 100-0 km/h | **38.7 m** | <= 38.0 | **FAIL** |
| Car skidpad (R = 30 m) | 0.996 g | >= 0.95 | PASS |
| Car understeer gradient | 1.15 deg/g (linear 1.03) | 0.5-2.5 | PASS |
| Car spaceframe torsion (hub to hub) | **8.1 kN m/deg** | >= 12 | **FAIL** |
| Car frame yield SF / buckling SF, spec load cases | 3.1 / 6.1 (worst: 3 g bump) | (no target) | info |
| Car step steer 100 km/h, 0.4 g | overshoot 8.7 %, t90 0.24 s | (no target) | info |
| Car ISO 3888-1 at 80 km/h | passed, 8 cm margin, 0.59 g peak | (no target) | info |
| RC roll centre front / rear | 5.1 / 7.5 mm | 2-8 / 4-11 (scaled) | PASS |
| RC bump steer, camber gain | 0.03 deg; -0.66 / -0.75 deg per 2.5 mm | scaled | PASS |
| RC turning circle (30 deg mean lock) | 1.15 m | <= 1.2 (scaled, see spec) | PASS |
| RC top speed on 2S | 31.0 km/h at 50 % charge (34.1 full) | >= 25 | PASS |
| RC runtime, mixed cycle, 2200 mAh | 45 min (mean 2.8 A) | >= 12 | PASS (optimistic, see limitations) |
| RC MOSFET junction at 30 A | **109.9 C** (97.6 C conduction only) | <= 100 | **FAIL** |
| RC servo torque margin at full lock | 20.9x (0.052 N m needed) | >= 2 | PASS |
| RC printed lower arm, 5 g drop | SF 3.2 | >= 2 | PASS |

### The three misses

1. **Car braking, 38.7 m vs 38.0 m.** The fully developed deceleration is 1.07 g, set by the tyre
   (longitudinal D = 1.10, load sensitivity -0.10) and by the front axle being torque-limited by
   `brakes.max_decel_g` x `front_bias`; the 0.15 s pressure build-up costs 2.1 m. Without the build-up the
   distance would be about 36.8 m. Options (all outside `sim/` ownership): tyre D >= 1.14, or more front brake
   capacity (bias ~0.70 with max_decel_g 1.2) plus a 0.10 s build-up.
2. **Spaceframe torsion, 8.1 vs 12 kN m/deg.** About half of the twist is ahead of the footwell (engine
   bay, x > -0.42 m) and 30 % in the rear box. Most effective single braces (each with its mirror image,
   secondary tube, packaging not checked): scuttle D2 or footwell E2 to the opposite front shock tower ST
   (X across the top of the engine bay): 14.9-15.0 kN m/deg; D2 to the opposite U1: 13.3; roll-hoop top H3
   to the opposite rear shock tower RST: 11.2. A bolt-in X-brace over the engine would meet the target on
   its own. The engine as a stressed member is not counted.
3. **RC MOSFET junction, 109.9 C vs 100 C** at 30 A, 40 C ambient, with `rc/ecad/parts.yaml`
   (Rds_on 1.45 mohm max at 25 C, Rth_ja 31.8 K/W effective, 19.8 K/W self). Conduction alone gives
   97.6 C, which agrees with the ECAD thermal model (99.4 C). The difference is the hard-switching loss
   of the PWM high-side FET: 1/2 x 8.4 V x 30 A x (136 + 68 ns) x 20 kHz = 0.51 W, with the edge times
   from (Qgd + Qgs - Qg(th)) / IDRIVE (150 mA source, 300 mA sink). Options: 10 kHz PWM (-5 C), a 27 A
   continuous limit, or more copper on the high-side FETs.

## Spec changes made by this workstream (reasons are inline in the YAML)

- Suspension hardpoints of both vehicles retuned (ball joints inside the rim, contact patch on the spec
  track, roll centres, camber gain, bump steer, anti-dive 25 %, anti-squat 32 %, Ackermann 57-59 %).
- Rear dampers moved ahead of the half-shaft / dogbone (CAD request); car rear spring 55 -> 65.5 kN/m to
  keep the 33.1 kN/m wheel rate at the new motion ratio 0.711.
- Car gear ratios [3.36, 2.10, 1.49, 1.15, 0.92, 0.76] -> [3.15, 1.90, 1.42, 1.12, 0.92, 0.76]: 100 km/h is
  now reached in 2nd (one shift).
- New `sim:` section in both specs (model-only parameters), `suspension.kinematic_targets` and
  `suspension.front.servo_arm_radius` in `spec/rc.yaml`.

## Limitations

- Tyre coefficients are textbook-typical, not fitted. One Magic Formula set is used for the 205 front and
  225 rear tyres; no camber thrust, temperature or wear. The car's understeer in the linear range comes
  almost entirely from steering compliance (assumed 20 kN m/rad) acting on mechanical + pneumatic trail.
- Load transfer is quasi-static (first-order lag stands in for roll/pitch dynamics); no suspension travel
  states, so no roll steer or camber change in the dynamics (the kinematics show both are small).
- 0-100 assumes an ideal slip-limited launch and a 0.25 s shift; a human launch would be slower.
- Lane-change result depends on the driver model (documented in `spec/car.yaml` `sim`); ISO 3888-1 lane
  offset is taken as 3.5 m between the right-hand lane edges.
- RC runtime is optimistic: the cycle is gentle and the only losses are motor no-load current, 15 %
  driveline loss, rolling resistance 0.025 and a small drag area. At three times the modelled mean
  current the runtime would still be 15 min. RC brake mode uses a discontinuous-conduction approximation.
- RC plant: IMU assumed at the CG, drag link translates (bellcrank arcs ignored), body-diode conduction
  in coast ignored, the open diff has no friction.
- RC step-steer overshoot without yaw control is small (1.4 % at 15 km/h, 0.4 g) because the modelled car
  is neutral and well damped; the firmware yaw-control target needs a harsher manoeuvre to show a gain.
- Frame FEA: rigid welded joints, no joint flexibility or shear deformation, payload on rigid outriggers
  in the load cases, yield and Euler buckling only (no fatigue, no crash). Load cases are quasi-static
  inertial loads balanced by tyre forces, not measured road loads.
- RC arm check covers bending of the arm section only (spec `sim.arm_section`, 16 x 6 mm solid at the
  root), with the damper bottomed; lugs, ball-stud bosses and print defects are not covered.
