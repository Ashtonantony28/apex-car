# Apex RC (1:10): mechanical build guide

Everything here is **modelled**. No part has been printed or test-fitted yet. The CAD comes from
`python -m rc.cad.build` and is checked by `python -m rc.cad.audit`. Printed parts are written as STEP and STL
files, already in print orientation, to `out/rc/print/`. Quantities and estimated prices are in
`rc/BOM-mech.csv`.

## Printing (PETG)

| Setting | Value | Why |
|---|---|---|
| Nozzle / layer | 0.4 mm / 0.2 mm (0.16 mm for the body) | 1.2 mm minimum wall = 3 perimeters |
| Perimeters | 4 (chassis, arms, uprights, towers), 2 (body) | strength comes from the walls |
| Infill | 40 % gyroid (structural), 15 % (trays, body lips) | the audit's mass model uses a 0.55 solid fraction |
| Nozzle / bed | 240 °C / 80 °C, cooling fan at 30 % | PETG |
| Supports | Only for the diff housing snouts and the body sections (tree supports, touching the build plate only) | |
| Bed | 220 x 220 mm. Every part fits in its exported orientation (audit `bed`) | |

Orientation notes:
- **Arms**: print flat, with the hinge sleeves horizontal.
- **Uprights**: print with the hub axis vertical.
- **Motor mount and front bearing bracket**: print standing on their foot flange (exported that way).
- **Diff housing**: each half prints on its split face.
- **Body sections**: print upright, open underside down. Use 2 perimeters and 0.16 mm layers, and sand them
  before priming.

Post-processing:
- Ream the 3 mm hinge-pin bores to 3.05 mm and the 10 mm bearing seats to size.
- Tap the 2.5 mm pilot holes M3: ball-stud bosses, tower lugs, servo bracket ears, steering post, drag link.
- Press the M3 nuts into the hex pockets on the underside of the plate.

## Assembly order

1. **Chassis plate.** Slide the front half's dovetail into the rear half. Bolt the splice plate on top (2 x M3).
   Press in all the underside nuts.
2. **Lower-arm blocks and arms.** Fit each arm on its 3 mm hinge pin between its two blocks, and secure the
   pin with e-clips. Screw the blocks down. Their 4 screws also clamp the tower foot flanges, so leave them
   finger-tight for now.
3. **Shock towers.** Fit the upper arms on their hinge pins through the tower legs. Torque the block screws.
   Fit the damper-top ball studs (2 mm neck) to the tower lugs, and the rear toe-link inner studs to the rear
   tower tabs.
4. **Uprights.**
   - Press two 5x10x4 bearings into each upright and slide in the axle.
   - Front: the stub-axle head sits on the inner race.
   - Rear: the CVD cup faces inboard.
   - Fit the 12 mm hex and its pin.
   - Screw the 0.5 mm-neck ball studs into the lower and upper bosses, and the link stud into the arm tab.
   - Snap the arm sockets onto the balls and screw down the socket caps.
5. **Driveline.**
   - Bearings into the motor mount and the front bearing bracket. Spur shaft with the 70T spur.
   - Glue the two 3x2 magnets into the spur face pockets. Seat the hall sensor in the bracket pocket.
   - Bolt the motor to the mount through the slots with the pinion on. Set the mesh with a strip of paper and
     tighten. The audit checks the nominal centre distance (30.00 mm).
   - Diff: gears and case into the front housing half (10x15x4 bearings), pinion on its two 5x10x4 bearings
     with the 0.5 mm backlash shim. Close with the rear half and bolt the feet to the plate.
   - Propshaft with its pinned ends into the outdrive cups. Rear dogbones into the diff outdrives and the
     axle cups.
6. **Steering.**
   - Steering post. Bellcranks on M3 shoulder screws. Drag link on the bellcrank pins.
   - Servo into its two brackets (4 x M3 into the ears). Servo saver on the 25T spline, with the horn
     centred at neutral.
   - Short servo link from the horn ball to the drag-link stud.
   - Tie rods: set each turnbuckle to the model length, which gives 0° toe at neutral.
7. **Dampers.** Fill them with oil (typ. 400 cSt), bleed, and set the preload collars. Snap the eyes onto
   the lower-arm studs and the tower studs.
8. **Trays and electronics.**
   - Battery tray (countersunk screws from the top), battery and strap.
   - Electronics tray, the 4 x 12 mm nylon standoffs, then the board (4 x M3).
   - Plug the battery's XT60 into the board's vertical XT60 socket, and the motor leads into the board's
     bullet sockets.
   - Run the servo lead over the servo and the driveline to the 3-pin header (the route in the CAD stays off
     every moving part).
9. **Bumper.** Bumper and foam (2 x M3).
10. **Body.**
    - Join the three sections at their internal lips (4 x M3 + nuts per joint).
    - Fit the four 6 mm posts on the tower bridges (M3 from below).
    - Drop the body over the posts and pin it with R-clips.

## Checks before the first run

- With the battery out, turn the wheels by hand. The drivetrain should turn freely with no tight spot in the
  mesh.
- Steer from lock to lock with the suspension compressed. Nothing should touch. This is the audit's swept
  check, repeated on the real car.
- Ride height: the plate underside should sit 6 mm off the ground. Adjust with the damper collars.
