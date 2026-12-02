# Apex: a full car in CAD and a buildable 1:10 RC prototype of it

Status: auto-approved by Ashton on 2026-12-02 ("Plan and then that plan is auto-approved").
Everything in this repository is **modelled**: there is no physical full-size car, and the RC car
has not been built yet. Numbers are computed or come from cited datasheets / textbooks.

## 1. What gets built

| # | Deliverable | Where | Verify |
|---|---|---|---|
| 1 | **Apex GT**, a full-size 2-seat front-mid-engine RWD sports coupe in CAD: tubular spaceframe, double-wishbone suspension at all four corners, rack-and-pinion steering, brakes, wheels/tyres, the Redline 2.0 L I4 (from `redline-engine`) + 6-speed gearbox + propshaft + LSD + half-shafts, fuel tank, radiator, exhaust, interior (seats, wheel, column, pedals, dash, shifter, roll hoop), and a spline-surfaced body with glass, lights and doors | `car/cad/` | `make car-cad car-audit` |
| 2 | **Apex RC**, a 1:10 RC car of the same car: printed chassis, scaled double-wishbone suspension, servo steering, brushed 540 motor, gear diff, wheels, printed body shell, electronics tray | `rc/cad/` | `make rc-cad rc-audit` |
| 3 | **Apex RC main board**: ESP32-S3 + brushed H-bridge ESC (DRV8701 + 4 N-MOSFETs) + servo/logic buck supplies + IMU + wheel-speed hall + battery/current sense + lights; schematic in Zener, layout in KiCad 10, ERC/DRC, gerbers, BOM, STEP | `rc/ecad/` | `make rc-ecad` |
| 4 | **Apex RC firmware**: portable C++ core (drive/brake/reverse state machine, current limit, traction control, yaw stability, steering expo, failsafe, low-battery and thermal derate) + ESP32-S3 Arduino HAL (Bluepad32 BLE gamepad) | `rc/firmware/` | `make rc-fw-test rc-fw-build` |
| 5 | **Simulation and analysis** for both vehicles: suspension kinematics, steering geometry, 7-DOF vehicle dynamics with Pacejka tyres, performance, spaceframe torsion FEA, suspension load cases, RC powertrain/thermal, firmware-in-the-loop (SIL) with the real firmware core in a closed loop with the plant | `sim/`, `rc/firmware/sil/` | `make sim sil` |
| 6 | Integration: renders, both assemblies audited, report, repo bundle | `docs/REPORT.md` | `make verify` |

## 2. Key choices (recommended, auto-approved)

- **Car concept.** 2-seat coupe, 4.05 m long, 2.45 m wheelbase, ~1080 kg curb, 52/48 split,
  Redline 2.0 L NA (109 kW, 200 Nm, modelled) mounted longitudinally behind the front axle (front-mid),
  rear-wheel drive. Steel (S355/4130) tubular spaceframe with composite body panels: a spaceframe is
  realistic for a low-volume car and can be checked with a beam FEA. Not a copy of any production car.
- **RC is a true 1:10 scale** of the car's outside (body, wheelbase 245 mm, track ~152 mm, 65 mm wheels),
  with the inside designed for the RC parts and for FDM printing (PETG), M3 hardware and cheap
  standard parts (540 brushed motor, standard servo, 2S LiPo, 1:10 touring gear diff and dogbones).
- **ESC on the main board** rather than a bought ESC, so the electronics are a real design task and the
  firmware owns traction and stability control. A bought 60 A brushed ESC remains a fallback (one header).
- **ESP32-S3**: native USB for flashing and BLE for an Xbox controller via Bluepad32 (the S3 has no
  Classic BT, so only BLE pads: Xbox Series pads on firmware 5.x are BLE). Same controller as NF-3D Lite.
- **Board fab**: 2-layer 2 oz, 1.6 mm, JLCPCB-class rules (0.15 mm track/space min; we design 0.2 mm),
  hand-assembled; parts all hand-solderable (no BGA/QFN without exposed leads except the module).
- **One source of truth**: `spec/car.yaml` and `spec/rc.yaml`. CAD, sims and firmware config read them.
  Suspension hardpoints are owned by the kinematics work; CAD rebuilds from whatever the spec holds.
- **CAD quality bar** (user feedback 2026-11-24): pairwise B-rep clash check, contact graph (no
  floating parts), swept checks at full steering lock x full bump/droop, valid solids, spline surfaces,
  no bare placeholder boxes, then look at the renders before showing.

## 3. Milestones (built in this order, several in parallel)

- **M0** repo, conventions, ADR 0001, spec files, this plan.
- **M1** kinematics + dynamics + structures (`sim/`), hardpoints tuned to targets in the spec.
- **M2** full car CAD + audit + renders.
- **M3** RC CAD + audit + renders (board outline from `spec/rc.yaml`, board STEP once M4 lands).
- **M4** RC board: schematic, ERC, layout, DRC, fab outputs, BOM with prices (CAD $).
- **M5** firmware core + host unit tests + ESP32-S3 build + SIL against the RC plant.
- **M6** integration: rebuild everything from the final spec, `make verify`, report, bundle, repo.

## 4. Acceptance targets (stated before building, never loosened silently)

Full car (modelled): 0-100 km/h <= 7.5 s; top speed >= 200 km/h; 100-0 braking <= 38 m;
skidpad >= 0.95 g; understeer gradient 0.5-2.5 deg/g; spaceframe torsion >= 12 kN m/deg;
front roll centre 20-80 mm, rear 40-110 mm; bump steer <= 0.15 deg over +-50 mm; camber gain
-0.3 to -1.2 deg per 25 mm bump; turning circle <= 11.0 m; 0 clashes, 0 floating parts.

RC (modelled until built): top speed >= 25 km/h on 2S; runtime >= 12 min on 2200 mAh mixed driving;
MOSFET junction <= 100 C at a 30 A continuous limit; servo torque margin >= 2x at full lock on carpet;
printed arms SF >= 2 for a 1 m drop (5 g at the wheel); firmware: 100 % of fault paths unit-tested,
SIL: link-loss stops the car in <= 0.5 s, traction control cuts wheelspin to <= 15 % on mu = 0.4,
yaw control halves the step-steer yaw overshoot vs off; board ERC/DRC 0 errors; 0 CAD clashes.

## 5. Things that need the user

- Create the repo: `gh repo create Ashtonantony28/apex-car --public` (threads cannot create repos).
- Building the RC car: order the board and parts (BOM), print the parts, bench-test per `rc/BUILD.md`.
