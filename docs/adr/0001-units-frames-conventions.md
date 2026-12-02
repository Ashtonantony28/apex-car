# ADR 0001: Units, frames and conventions

Status: Accepted
Date: 2026-12-02

## Context
Two vehicles (full car and 1:10 RC) share CAD, kinematics, dynamics and firmware code. Mixing units or
axes between them is the most likely source of silent errors.

## Decision
- **Spec files** (`spec/*.yaml`) use SI: metres, kilograms, seconds, radians unless a key ends in a unit
  suffix (`_mm`, `_deg`, `_g`, `_rpm`, `_mah`). Exponents carry an explicit sign (PyYAML reads `1e5` as a string).
- **CAD** works in millimetres and converts from the spec at the boundary (`* 1000`).
- **Vehicle frame** ISO 8855: x forward, y left, z up. Origin on the ground plane, on the car centreline,
  directly below the **front axle** centre. Rear axle at x = -wheelbase. Hardpoints are given for the
  **left** side (y > 0) and mirrored.
- Positive steer angle = wheels turn left (counter-clockwise seen from above). Positive camber = top
  of the wheel out. Toe-in positive. Bump = wheel moves up (+z) relative to the body.
- Corner order everywhere (arrays, firmware, sims): FL, FR, RL, RR.
- Firmware command units: throttle and steering normalised to [-1, 1]; currents in A; voltages in V;
  angles in rad; rates in rad/s; time in microseconds (uint32, wrap-safe) in the core.
- All reported results are labelled **modelled** unless measured on hardware.

## Consequences
Every module converts at its boundary; tests check a mirrored corner gives mirrored results.
