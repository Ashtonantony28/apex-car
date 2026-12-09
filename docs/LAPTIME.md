# Lap-time simulation (`sim/laptime.py`)

**Everything here is MODELLED.** No full-size Apex GT exists and the Apex RC has not been built. A quasi-steady-state
(QSS) lap time is optimistic by construction, because it has no transients and no driver error. Use it to
compare design changes, not to predict a stopwatch.

Verify:

```
python -m sim.tracks.gen --check                  # the committed track CSVs match the seeded generator (venv python)
pytest -q tests/test_laptime.py                   # 15 analytic / reference tests, ~20 s
python -m sim.laptime                             # both vehicles -> out/laptime/ (plots, summary.json, run.log), ~3 min
python -m sim.laptime --quick                     # skip the sensitivity study
```

## Method

1. **g-g-v envelope** (`QSSVehicle.envelope()` -> `GGV`). This is the steady-state force balance of the 7-DOF
   model (`sim/dynamics.py`) at each speed v and lateral acceleration ay:
   - **Wheel loads.** Static load, longitudinal transfer m·h·ax/L, lateral transfer per axle through the roll
     centres and the roll-stiffness split, and aero lift. The coefficients come from a `Vehicle7` built from
     the same `VehicleParams`. Load transfer and ax are coupled, so they are solved by fixed-point iteration;
     the limit is found by bisection.
   - **Tyres.** Peak forces come from `sim/tyre.py`, with load sensitivity. Combined slip uses the friction
     ellipse.
   - **Axle lateral forces.** These follow from yaw-moment balance (m·ay·b/L front, m·ay·a/L rear). Whatever
     ellipse is left is available for drive or braking.
   - **Drive.** Rear-wheel drive. An open diff gives 2·min(cap_L, cap_R); a torque-biasing diff gives
     min(sum, (1+TBR)·min).
     - Car: the Redline WOT curve through the best gear, with efficiency. 1st gear is clutch-slip limited
       below `sim.launch_rpm`. Engine and wheel inertia are added as equivalent mass, except while the clutch
       slips.
     - RC: the brushed-motor, battery-sag and current-limit equations of `sim.rc_plant`, with armature inertia.
   - **Brakes.**
     - Car: `brakes.max_decel_g` split by `front_bias`, with per-wheel ABS at the front and select-low at the
       rear.
     - RC: rear short brake only, through the open diff. It is also limited by the short-brake current e/R_loop,
       which fades at low speed.
   - **Resistances.** Drag (Cd·A) and rolling resistance.
   - **Table.** The envelope is tabulated on 121 speeds × 41 lateral points (ay = sin(πu/2)·ay_max).
2. **Speed profile** (`speed_profile`).
   - Corner-speed cap: v²|κ| ≤ ay_max(v), solved exactly inside each table bracket.
   - A forward pass with ax_max and a backward pass with ax_min; the lower speed wins.
   - It is a flying lap that starts at the slowest corner.
   - Car upshifts cost `powertrain.shift_time` with no drive. Hysteresis stops shift hunting; downshifts happen
     only in braking zones.
3. **Racing line** (`racing_line`).
   - The objective is minimum curvature. The Frenet-linearised path curvature is κ_p ≈ κ + κ²α + α″.
   - The offsets α are bounded by the track half-width less the vehicle half-width. This is a convex box QP,
     solved by a primal-dual interior-point method (`box_qp`). scipy `lsq_linear` and ADMM were too slow at
     3500 nodes, and block-pivoting cycled.
   - The solve is re-linearised 3 times. The bounds are always measured to the original edges.
4. **RC energy** (`rc_energy`).
   - Electrical energy per lap comes from the motor current along the QSS trace. Charge per lap is
     ∫ i_batt dt.
   - Laps per pack run down to the `cutoff_v_per_cell` state of charge, for both pack sizes in `spec/rc.yaml`.
5. **Sensitivity.** ±5 % central differences on mass, power, Cd·A, tyre μ and CG height. Each perturbed car
   gets its own envelope, and the racing line is held fixed.

**Tracks** (`sim/tracks/gen.py`) are generated from a seeded corner list with clothoid transitions. They are
closed exactly: least squares on free straight lengths and one corner gives end = start, heading = 2π and the
target length. The generator also checks a minimum edge-to-edge clearance.

| Track | Length | Width | Nodes | Closest approach of non-adjacent edges |
|---|---|---|---|---|
| `gt_circuit` | 3500 m | 12 m | 3500 | 31.9 m |
| `rc_lot` (parking lot) | 60 m | 1.5 m | 1200 | 2.76 m |

## Analytic tests (`tests/test_laptime.py`)

| Test | Reference | Tolerance |
|---|---|---|
| Point-mass circle lap time, 4 radius/μ cases | T = 2πR/√(μgR), v = √(μgR) | 1e-6 relative |
| Load transfer | ΣFz = mg − lift·v² (1e-12); lateral moment m·ay·h, longitudinal m·ax·h/L | 1e-9 relative |
| Straight line vs `sim/performance.py` | car 0-100 / 100-0 / car and RC top speed | 3 % / 2.5 % (after the pressure rise-time correction v0·T/2 − a·T²/24) / 0.5 % |
| QSS skidpad vs time-domain `handling.constant_radius` | max lateral g (QSS never below) | 7 % |
| Racing line on a circle | concentric circle at the **outer** edge (curvature 1/(R+α) falls outward) | offset std < 1 mm, mean within 2 mm, κ within 0.1 % |
| Racing line on an open straight | stays on the centreline | 1e-9 m |
| Racing line inside the track and faster than the centreline | both tracks: lower Σκ², shorter lap | bounds 1e-6 m |
| Speed profile never exceeds the envelope | v ≤ v_cap, \|ay\| ≤ ay_max(v), ax_min ≤ ax ≤ ax_max | 1e-6 |
| Tracks closed and reproducible | `gen --check`, length, heading sum 2π | 1e-6 |
| RC energy bookkeeping | laps × mAh/lap = usable capacity; idle < mean current < limit; heavier car slower, grippier faster | 1e-12 relative |

The brief said the racing line on a circle should be the centreline. For **minimum curvature** that is wrong:
on a circle, the outermost concentric circle has the least curvature. The test checks the analytic answer
instead. The centreline result does hold for a straight, which is also tested.

## Results (2026-12-09, all modelled)

| | Apex GT on `gt_circuit` | Apex RC on `rc_lot` |
|---|---|---|
| Lap, racing line | **95.94 s** | **9.71 s** |
| Lap, centreline | 106.12 s | 10.94 s |
| Racing-line length | 3493.9 m | 62.5 m |
| Sectors | 30.16 / 29.49 / 36.28 s | 2.61 / 3.48 / 3.62 s |
| Speed min / mean / max | 55.8 / 131.1 / 192.6 km/h | 14.3 / 23.2 / 31.1 km/h |
| Full throttle | 77 % of the lap | 61 % |
| Gear use | 2nd 25 %, 3rd 30 %, 4th 28 %, 5th 15 %, 23 upshifts/lap | single speed |
| QSS 0-100 (car) / 0-20 km/h (RC) | 7.17 s (7-DOF: 7.30 s) | 1.04 s (ideal traction control) |
| RC energy | | 11.2 mAh, 308 J per lap; 191 laps / 31 min on 2200 mAh, 287 laps / 46 min on 3300 mAh |

**Sensitivity** (seconds per +1 %):

| Parameter | GT | RC |
|---|---|---|
| mass | +0.156 | +0.002 |
| power | −0.169 | −0.002 |
| Cd·A | +0.030 | +0.000 |
| tyre μ | **−0.182** | **−0.035** |
| CG height | +0.037 | +0.002 |

- **GT.** Grip and power-to-weight matter about equally. Losing 1 % of mass (11.6 kg) is worth about the same
  as gaining 1 % of power (1.1 kW). Aero drag matters little at a 131 km/h average.
- **RC.** The car is grip-limited on a tight 1.5 m lot: it reaches its 31 km/h top speed on the longest straight
  only. Only μ moves the lap. The useful levers are tyre compound and line, not motor or battery.

Plots in `out/laptime/`:
- `car_track.png`, `rc_track.png`: racing line coloured by speed.
- `*_speed.png`: speed trace against the cap, with forward/backward passes, gear and sectors.
- `*_gg.png`: lap points on the g-g-v envelope.
- `*_sensitivity.png`: tornado charts.

Machine-readable output is in `summary.json`.

## Not modelled

- Transients: yaw, roll and pitch dynamics, and tyre relaxation.
- Track features: kerbs, banking and elevation.
- Tyre and brake temperature, and fuel burn.
- Driver error.
- The yaw moment of the longitudinal forces in the axle force split.

Each of these makes the lap time optimistic. The RC 0-20 km/h figure assumes ideal traction control. The SIL
plant, with the firmware traction control, takes 1.6 s open-loop with wheelspin.
