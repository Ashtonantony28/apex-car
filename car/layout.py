"""Packaging layout of the Apex GT: plain data shared by car/frame.py (FEA + CAD frame) and car/cad/.

No build123d import here. Everything is SI, ISO 8855 (ADR 0001). Values come from spec/car.yaml; the named
constants below are packaging decisions with their reason, or envelope numbers measured on the Redline CAD
(checked against the built engine by car/cad/audit.py `engine_envelope`).
"""
from __future__ import annotations

import numpy as np

from apex import spec as apex_spec

def spec_value(section: str, key: str):
    """Spec value, read at call time (the spec is the only source)."""
    return apex_spec.car()[section][key]


# --- Redline engine envelope, engine frame (m): x along the crank, origin on the crank axis at the block
# mid-length, +x towards the flywheel, +y exhaust side, +z up (cylinder axis). Measured on the CAD.
ENG_BLOCK_HALF_LENGTH = 0.218     # block front/rear faces at -/+ this
ENG_FLYWHEEL_REAR_X = 0.2542      # rear face of the flywheel
ENG_DAMPER_FRONT_X = -0.282       # crank nose / damper front
ENG_BLOCK_HALF_WIDTH = 0.108
ENG_SUMP_BOTTOM_Z = -0.196
ENG_HEAD_TOP_Z = 0.3413
ENG_TOP_Z = 0.503                 # intake plenum top
ENG_INTAKE_Y = -0.241             # intake manifold outer extent (engine -y = car left)
ENG_HEADER_Y = 0.3255             # exhaust header outer extent (engine +y = car right)
ENG_HEADER_REAR_X = 0.518         # outlet flange rear face
ENG_HEADER_BOTTOM_Z = -0.2535     # outlet flange lowest point


def engine_origin() -> np.ndarray:
    """Car-frame position (m) of the engine-frame origin. The engine is turned half a turn about z, so its
    front (belt) end faces car +x, the intake is on the car's left and the exhaust on the right."""
    p = apex_spec.car()["powertrain"]
    return np.array([spec_value("powertrain", "engine_position_x") - ENG_BLOCK_HALF_LENGTH, 0.0,
                     p["engine_crank_z"]])


def engine_to_car(pt) -> np.ndarray:
    """Engine-frame point (m) -> car frame (m)."""
    q = np.asarray(pt, float)
    o = engine_origin()
    return np.array([o[0] - q[0], o[1] - q[1], o[2] + q[2]])


# --- driveline stations (car x, m), all behind the engine ------------------------------------------------
BELLHOUSING_LENGTH = 0.130        # flywheel + single-plate clutch + release bearing
GEARBOX_LENGTH = 0.600            # 6-speed longitudinal box incl. tail housing (typical RWD 6-speed: 0.58-0.65 m)


def driveline_stations() -> dict:
    o = engine_origin()
    x_block_rear = o[0] - ENG_BLOCK_HALF_LENGTH
    x_bell_rear = x_block_rear - BELLHOUSING_LENGTH - 0.012      # 12 mm engine back-plate
    return {"block_front": o[0] + ENG_BLOCK_HALF_LENGTH, "block_rear": x_block_rear,
            "bell_front": x_block_rear - 0.012, "bell_rear": x_bell_rear,
            "gearbox_rear": x_bell_rear - GEARBOX_LENGTH, "crank_z": o[2]}


def interior() -> dict:
    """Interior reference points (m, left/driver side)."""
    return {k: np.array(spec_value("interior", k), float)
            for k in ("seat_hip_point", "steering_wheel_centre", "pedal_heel_point")}
