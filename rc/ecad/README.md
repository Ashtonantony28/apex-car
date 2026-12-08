# Apex RC main board (rc/ecad, milestone M4)

70 x 50 mm, **4 layers** (JLCPCB 4-layer, 1.6 mm, 2 oz outer / 1 oz inner), 4 x M3 corner holes, JLCPCB
rules (0.2 mm track/space, the 2 oz-outer minimum; vias 0.3 mm drill / 0.6 mm pad). ESP32-S3-WROOM-1 +
DRV8701P brushed H-bridge (8 x CSD17573Q5B, two per switch, 1 mOhm shunt), servo buck (LMR33630, 6 V / 3 A),
logic buck (LMR33630, 3.3 V), ICM-42688-P IMU, USB-C, XT60 / motor wire pads, headers for servo, ESC, hall,
motor NTC, lights and the **required** 30 mm cooling fan (J12). **Everything here is modelled; nothing has
been built or measured** (ADR 0001).

## Sources of truth

| file | what |
| --- | --- |
| `spec/rc.yaml` `electronics` | outline, holes, heights, current limits, PWM frequency (never retyped here) |
| `parts.yaml` | chosen parts, datasheet numbers (each block cites its document), derived numbers the sim reads, the fan |
| `io_map.yaml` | firmware signal to GPIO map; the firmware pin header is generated from it (format version 1) |
| `modules/*.zen`, `boards/apex_rc/apex_rc.zen` | schematic (Zener / `pcb`), datasheet `check()`s, the 4-layer stackup |
| `layout/placement.py` | floorplan: every footprint position, the scripted 30 A pours, the inner planes, test points, silk |

## Build and verify

```sh
cd rc/ecad
pcb build boards/apex_rc/apex_rc.zen          # schematic + checks (157 components)
python design_calcs.py                         # every derived number with its formula and source
layout/run.sh place pre auto finish dump drc plot   # full layout (KiCad 10 in docker kicad/kicad:10.0.8)
layout/run.sh place pre apply finish dump drc  # rebuild the released board from layout/routes.json
layout/run.sh reroute finish dump drc plot     # local rip-up of the stragglers (layout/reroute.json)
layout/run.sh fab                              # gerbers (4 Cu), drill, pos, STEP, renders, bom.csv -> fab/
python thermal.py                              # board thermal model (scenarios S0..S4; S4 is the design)
python -m pytest -q                            # check_design.py + check_layout.py
```

Verify command: `cd rc/ecad && python -m pytest -q`.

## Why 4 layers (route c)

The lead's three options for the last opens of the 2-layer board, compared:

* **(a) re-floorplan on 2 layers.** The congestion is structural: the DRV8701's gate, sense and supply
  pins, the ESP32 module's strip and the USB-C all compete for the same F.Cu, while B.Cu has to stay a
  near-solid ground return under the 30 A pours. Earlier re-floorplans moved the opens around rather than
  removing them, and the 2-layer board still needed the fan *and* ran 81 C. No thermal gain.
* **(b) grow to 80 x 56 mm.** +28 % area would relieve routing and lower Tj by a few degrees, but it changes
  `spec/rc.yaml`, the chassis tray and the RC CAD assembly (cross-team churn), and the extra area is mostly
  away from the FETs, so it helps the thermal case less than a plane does.
* **(c) 4 layers, chosen.** The outline and holes are unchanged (no spec or CAD change). In1 becomes a solid
  GND plane (return path and heat spreader right under the FETs, 0.21 mm away), In2 carries the VBAT plane
  under the power stage and a 3V3 plane under the logic, and also takes signal tracks where the router needs
  a third layer. It closes the routing and is the best thermal option: worst-case Tj 72 C vs 80 C on 2
  layers (both with the fan), and 104.5 C vs 117 C in still air.

**JLCPCB availability** (read 2026-12 from https://jlcpcb.com/help/article/jlcpcb-copper-weight,
https://jlcpcb.com/capabilities/pcb-capabilities and https://jlcpcb.com/quote/pcbOrderFaq/Copper%20Weight):
outer copper 1 or 2 oz; inner copper 0.5 oz by default, 1 oz and 2 oz on 4-layer boards only; with 2 oz
outer the minimum track/space is 8 mil (0.2 mm), which is the rule this board already uses.

**Cost** (ESTIMATE, VERIFY on the JLC quote page; no exact figure was published): 5 boards 70 x 50 mm,
4-layer, 1.6 mm, 2 oz outer / 1 oz inner, about US$40-70 before shipping, vs about US$15-25 for the
2-layer 2 oz board, i.e. roughly +US$5-10 per board at prototype quantity. Components (`bom.py`): about
US$30 per board, unchanged by the layer count.

### Stackup (`apex_rc.zen`, `thermal.py` S4)

| layer | copper | use |
| --- | --- | --- |
| F.Cu | 2 oz (0.070 mm) | parts, 30 A pours, signals |
| prepreg | 0.2104 mm (7628) | |
| In1.Cu | 1 oz (0.035 mm) | solid GND plane, no tracks (`check_layout::test_inner_planes`) |
| core | 1.065 mm | |
| In2.Cu | 1 oz (0.035 mm) | VBAT plane (x >= -13.15 mm, power stage) and 3V3 plane (x <= -13.65 mm, logic), 0.5 mm split; signal tracks at a router cost |
| prepreg | 0.2104 mm | |
| B.Cu | 2 oz (0.070 mm) | 30 A pours (bottom islands), passives, IMU, logic buck, GND fill |

## Layout pipeline (`layout/`)

Adapted from redline-engine `ecad/layout`. `place.py` applies `placement.py` (outline, layer count, parts,
scripted pours with solid pad connection, F/B ground fills, the In1/In2 planes); `trim.py` removes the
thermal vias that clash at the 0.3 mm via rule (U2 outer ring, all of U4); `preview.py` checks a placement on
the host; `preroute.py` gives every SMD pad of a plane net its via into the plane (inside the plane, clear of
the In2 split), adds the pour via arrays, the Kelvin SP track and the USB-C / IMU escape stubs; `autoroute.py`
is a negotiated-congestion maze router (0.1 mm grid, F + In2 + B, foreign nets kept out of the 30 A pours,
supply nets neck down at fine-pitch pins); `reroute.py` rips up the router's stragglers and everything
round them (boxes in `reroute.json`) and routes them again first; `route.py finish` + `prune.py` remove
dangling vias and stubs, tidy silk and refill; `check_layout.py` reads the dump and KiCad's DRC JSON.

## Key results (modelled)

* **Chop limit** (DRV8701 Eq. 9, VREF = 3V3 / 2): 60.5 / 80.4 / 96.7 A min / nominal / max over AV 18-22,
  VOFF 0-0.25 V, 3V3 3.220-3.412 V, 1 % dividers, 1 % shunt. Maximum 48 A per FET (IDM 400 A).
* **MOSFET Tj** (`thermal.py` S4, 30 A, design cooling): **72.0 C worst case** (locked rotor, fan only,
  low side Q7) and 70.9 C at 99 % duty (car moving + fan, high side Q6) at 25 C ambient; 87.5 C at 40 C
  ambient. Still air with no fan: 104.5 C. Effective junction-to-ambient per FET 76.2 C/W (self 17.0 C/W,
  switch-equivalent of the paralleled pair 23.7 C/W, `parts.yaml` mosfet; the sim reads the last one).
  IMU site 59.8 C (74.5 C at 40 C; limit 85 C). The inner planes are modelled at 65 % copper
  (`thermal.FILL_INNER`); the routed board measures 70 % (VBAT, 3V3) and 81 % (GND), and
  `check_layout::test_inner_planes` fails if a plane drops below the modelled fill.
* Bulk caps 15 A rms ripple vs 16.8 A rating, 0.34 V pp bus ripple; servo buck load 2.65 A (servo stall
  2.5 A + fan 0.15 A) vs 2.9 A valley limit; charge pump 2 mA of 8 mA.

## Cooling fan on J12 (REQUIRED)

The board misses Tj <= 100 C in still air at 30 A (104.5 C), so the fan is part of the design, not an option.
Numbers from `parts.yaml` `fan` / `thermal.cooling` (the thermal model's assumptions):

* **Size:** 30 x 30 x 10 mm axial fan, 6 V rated (a 5 V-only fan needs a series diode), <= 0.15 A,
  >= 0.1 m3/min free air (~3.5 CFM class). Supply J12 (pin 1 V6 = +6.0 V from the servo buck, pin 2 GND),
  always on.
* **Position:** centred over the power stage at board (x, y) = (5.0, -2.0) mm from the board centre
  (x right, y down, top view), i.e. covering x -10..20 mm, y -17..13 mm; frame underside 10 mm above the
  top copper (no top part under it is taller than that; the 12 mm top envelope is for the parts, the fan
  sits above it).
* **Mounting:** not a board part. It hangs from a chassis bracket (rc/cad) by its frame holes; the board
  has no fan holes.
* **Airflow:** blowing DOWN onto the top face (intake from above / a body-shell opening), exhausting
  sideways across the board edges. h >= 45 W/m2K over that 30 x 30 mm area is an impinging-jet estimate:
  VERIFY on the first board.

## Layout status

**KiCad 10 DRC (`layout/run.sh drc`): 0 errors, 0 warnings, 0 unconnected, 0 schematic-parity issues.**
No warning is waived: the silk, dangling-track, dangling-via and hole-to-hole warnings of the earlier passes
were fixed at the source (moved silk text, `prune.py`, preroute's hole-to-hole check), not excluded.
All 30 A pours are one piece each; In1 GND, In2 VBAT and In2 3V3 are each one piece.

The released route is committed as `layout/routes.json` (router output after the steps below);
`layout/run.sh place pre apply finish dump drc` rebuilds this exact board from it. How the last connections
were closed:

* full maze-router run (`auto`, seed 1) left 5 open; `reroute` then ripped up everything inside small boxes
  round them and routed the stragglers first, in three passes (U2 / USB, then nFAULT / USB D- / the 3V3
  island, then the servo buck; `layout/reroute.json` holds the last pass); the V6 sense spur was a final
  straggler-only router pass over the finished copper;
* hand-placed escapes in `preroute.py`: DRV8701 GH2, SH2 and nFAULT pins drop to vias next to the pin
  (`U2_ESCAPES`), the USB-C D+ pair is joined behind the receptacle row through two vias and an In2 link,
  and the servo buck BOOT pin gets its own via (`HAND_ESCAPES`);
* placement: the IDRIVE strap resistor moved one row up (`placement.py`) to free a column above the DRV8701
  top row; the servo buck VCC cap C36 moved 0.2 mm for the BOOT via;
* the servo buck switch node is a scripted 0.6 mm F.Cu link from the LMR33630 SW pin straight onto the L1
  pad (the router had taken the 3 A switch current through In2 and three vias);
* In2 rules (`check_layout::test_inner_planes`): no tracks on In1; the 3 A nets stay off In2 except a
  dead-end sense spur (V6 to the V6_SENSE divider top R52, microamps) and the logic-buck nets VSW /
  LG_SW (about 0.3 A / 0.6 A, logic buck only); the router keeps In2 tracks out of the 3V3 plane on
  reroutes (`AUTOROUTE_KEEP_PLANES`), because a track there had cut an island out of it.

Fab set in `fab/`: gerbers for F.Cu, In1.Cu, In2.Cu, B.Cu, paste, silk, mask and edge, Excellon PTH / NPTH
drill + maps, pick-and-place CSV, STEP (`apex_rc.step`), top / bottom renders, `bom.csv` (157 parts,
~US$29.9 of components per board, estimates). Order as JLCPCB 4-layer, 1.6 mm, 2 oz outer / 1 oz inner.

## Open items (VERIFY before fab)

Numbers marked `verify:` in `parts.yaml` (RDS(on) tempco read off a graph, shunt power rating, polymer
cap data, inductor, ADC full scale), the fan part, its height above the board and the fan / car-airflow
heat-transfer coefficients, the JLC 4-layer stackup name and price, the IMU pin 7 ground connection,
component heights in `check_layout.py`, and every price in `bom.py` (estimates).
