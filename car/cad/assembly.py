"""The whole Apex GT as a flat list of placed parts.

    parts(steer=0.0, bumps=(0, 0, 0, 0), body=True) -> [Part]

steer = rack travel (m, + = left), bumps = wheel travel per corner (m, FL FR RL RR, + = bump): the same inputs as
sim.kinematics.corner_pose. Everything that does not move with the suspension or steering is built once.
"""
from __future__ import annotations

from functools import lru_cache

from car import frame as fr
from car.cad import util as U
from car.cad.util import Part


@lru_cache(maxsize=None)
def frame_parts() -> tuple:
    from car.cad import framecad
    _, members = fr.frame_members()
    solids = framecad.frame_solid_list()
    if len(solids) != len(members):
        raise RuntimeError("frame cache does not match car.frame.frame_members()")
    removable = {frozenset(m) for m in fr.removable_members()}
    return tuple(Part(f"frame/{a}-{b}", s, "frame", "chassis", note="bolted" if frozenset((a, b)) in removable else "welded")
                 for (a, b, _), s in zip(members, solids))


@lru_cache(maxsize=None)
def fixed_parts(body: bool = True) -> tuple:
    from car.cad import ancillaries, driveline, engine, interior
    out = list(frame_parts())
    out += [Part(n, s, m, "powertrain") for n, s, m in engine.instances()]
    out += driveline.build() + ancillaries.build() + interior.build()
    if body:
        from car.cad import body as B
        out += B.parts()
    return tuple(out)


def parts(steer: float = 0.0, bumps=(0.0, 0.0, 0.0, 0.0), body: bool = True) -> list:
    from car.cad import steering, suspension
    return list(fixed_parts(body)) + suspension.build(steer, tuple(bumps)) + steering.build(steer)


def moving_parts(steer: float = 0.0, bumps=(0.0, 0.0, 0.0, 0.0)) -> list:
    from car.cad import steering, suspension
    return suspension.build(steer, tuple(bumps)) + steering.build(steer)


if __name__ == "__main__":
    import collections
    import time
    t = time.time()
    ps = parts(body=False)
    print(len(ps), "parts", round(time.time() - t, 1), "s")
    print(collections.Counter(p.system for p in ps))
    print("invalid:", [p.name for p in ps if not p.shape.is_valid])
