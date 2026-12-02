"""Single source of truth loader for spec/car.yaml and spec/rc.yaml (ADR 0001: SI units, ISO 8855)."""
from __future__ import annotations

from functools import lru_cache
from pathlib import Path

import numpy as np
import yaml

ROOT = Path(__file__).resolve().parent.parent
SPEC = ROOT / "spec"


@lru_cache(maxsize=None)
def load(name: str) -> dict:
    """Return the parsed spec ('car' or 'rc'). Treat the result as read-only."""
    with open(SPEC / f"{name}.yaml") as f:
        return yaml.safe_load(f)


def car() -> dict:
    return load("car")


def rc() -> dict:
    return load("rc")


def hardpoints(name: str, axle: str, side: str = "left") -> dict[str, np.ndarray]:
    """Suspension hardpoints (m) of one corner; side='right' mirrors y (ADR 0001)."""
    s = load(name)["suspension"][axle]
    out = {k: np.array(v, dtype=float) for k, v in s.items() if isinstance(v, list) and len(v) == 3}
    if side == "right":
        for v in out.values():
            v[1] = -v[1]
    return out


def tyre_radius(name: str, axle: str = "front") -> float:
    """Unloaded tyre radius (m)."""
    if name == "rc":
        return load("rc")["wheels"]["diameter"] / 2
    t = load("car")["tyres"][axle]
    return (t["rim_in"] * 0.0254 + 2 * t["section"] * t["aspect"]) / 2
