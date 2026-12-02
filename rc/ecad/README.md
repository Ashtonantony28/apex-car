# Apex RC main board (rc/ecad, milestone M4)

70 x 50 mm, 2 layers, 2 oz copper, 4 x M3 corner holes, JLCPCB 0.2 mm rules (vias 0.3 mm drill / 0.6 mm pad).
ESP32-S3-WROOM-1 + DRV8701P brushed H-bridge (8 x CSD17573Q5B, two per switch, 1 mOhm shunt), servo buck
(LMR33630, 6 V / 3 A), logic buck (LMR33630, 3.3 V), ICM-42688-P IMU, USB-C, XT60 / motor wire pads, headers
for servo, ESC, hall, motor NTC, lights and a 30 mm fan. **Everything here is modelled; nothing has been
built or measured** (ADR 0001).

## Sources of truth

| file | what |
| --- | --- |
| `spec/rc.yaml` `electronics` | outline, holes, heights, current limits, PWM frequency (never retyped here) |
| `parts.yaml` | chosen parts, datasheet numbers (each block cites its document), derived numbers the sim reads |
| `io_map.yaml` | firmware signal to GPIO map; the firmware pin header is generated from it (format version 1) |
| `modules/*.zen`, `boards/apex_rc/apex_rc.zen` | schematic (Zener / `pcb`), with datasheet `check()`s run in the build |
| `layout/placement.py` | floorplan: every footprint position, the scripted 30 A pours, test points, silk |

## Build and verify

```sh
cd rc/ecad
pcb build boards/apex_rc/apex_rc.zen          # schematic + checks (157 components)
python design_calcs.py                         # every derived number with its formula and source
layout/run.sh place pre auto finish dump drc plot   # layout (KiCad 10 in docker kicad/kicad:10.0.8); place runs trim.py
layout/run.sh fab                              # gerbers, drill, pos, STEP, renders, bom.csv -> fab/
python -m pytest -q                            # check_design.py + check_layout.py
python thermal.py                              # board thermal model (scenarios S0..S3)
```

Verify command: `cd rc/ecad && python -m pytest -q`.

## Layout pipeline (`layout/`)

Adapted from redline-engine `ecad/layout` for two layers. `place.py` applies `placement.py` (outline, parts,
scripted pours with solid pad connection, F/B ground fills); `preview.py` checks a placement on the host
without KiCad; `preroute.py` adds ground vias at SMD ground pads, thermal via arrays that tie the B.Cu
islands to the F.Cu pours, the SHUNT_GND via array, the Kelvin SP track and escape stubs for the USB-C and
IMU pins; `autoroute.py` is a negotiated-congestion maze router (0.1 mm grid, F + B, B costs extra because
it is the ground pour, foreign nets pay to enter a scripted pour, supply nets neck down at fine-pitch pins);
`route.py finish` prunes dangling vias, tidies silk and refills; `check_layout.py` reads the dump and
KiCad's DRC JSON.

## Key results (modelled)

* **Chop limit** (DRV8701 Eq. 9, VREF = 3V3 / 2): 60.5 / 80.4 / 96.7 A min / nominal / max over AV 18-22,
  VOFF 0-0.25 V, 3V3 3.220-3.412 V (LMR33630 VFB +/- 1.5 %, 1 % FB divider), 1 % VREF divider, 1 % shunt.
  Minimum just above the 60 A peak; maximum 48 A per FET (IDM 400 A), sense 0.098 V < VSP OCP 0.8 V.
* **MOSFET Tj** (`thermal.py` S3, 30 A, 25 C): 80.9 C worst case (PWM high side Q6 at 99 % duty), 77.9 C
  locked rotor; 97.1 C at 40 C ambient. This needs forced air: a 30 mm fan on J12 (h >= 45 W/m2K assumed)
  and the car's own airflow at full duty. Still air: 117.7 C, so the board is a ~20 A continuous design
  without a fan.
* Bulk caps 15 A rms ripple vs 16.8 A rating, 0.34 V pp bus ripple; servo buck 2.8 A peak vs 3.85 A HS
  limit, servo stall 2.5 A vs 2.9 A valley limit; charge pump 2 mA of 8 mA.

## Layout status: NOT fab-ready

KiCad DRC: **0 errors, 16 warnings (silk over copper, dangling stubs), 28 unconnected**: 24 connections the
router left open (congestion round the DRV8701 corridor, the strip between the module and leg A, the
USB-C and the logic buck) plus small ground-fill islands. All 30 A pours are intact (one piece each).
`check_layout.py::test_drc_clean` fails on purpose until these are routed (by hand in KiCad or by a
re-floorplan of the corridor). Fab files in `fab/` are generated for review only.

## Open items (VERIFY before fab)

Numbers marked `verify:` in `parts.yaml` (RDS(on) tempco read off a graph, shunt power rating, polymer
cap data, inductor, ADC full scale), the fan and car-airflow heat-transfer coefficients, the IMU pin 7
ground connection, component heights in `check_layout.py`, and every price in `bom.py` (estimates).
