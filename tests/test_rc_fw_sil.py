"""Firmware-in-the-loop (rc/firmware/sil): the C++ core as a shared library against sim.rc_plant.RCPlant.
Results are MODELLED. Each scenario's pass criterion is defined in rc/firmware/sil/run.py and docs/FIRMWARE.md."""
import ctypes as C
import shutil

import pytest

pytestmark = pytest.mark.skipif(shutil.which("g++") is None, reason="needs g++ to build the core library")


@pytest.fixture(scope="module")
def sil():
    from rc.firmware.sil import run
    run.OUT.mkdir(parents=True, exist_ok=True)
    return run


def test_ctypes_mirror_matches_c_layout(sil):
    core = sil.Core()  # raises if sizeof(apex_inputs/apex_outputs) differ from the ctypes mirror
    lib = core.lib
    lib.apex_core_abi_version.restype = C.c_uint32
    assert lib.apex_core_abi_version() == 1
    assert lib.apex_core_sizeof_inputs() == C.sizeof(sil.Inputs)
    assert lib.apex_core_sizeof_outputs() == C.sizeof(sil.Outputs)


def test_simulation_is_deterministic(sil):
    def drv(t, log):
        return (0.5, 0.0, 0.2)
    a = sil.simulate(sil.arm_then(drv), 1.5, seed=3)
    b = sil.simulate(sil.arm_then(drv), 1.5, seed=3)
    assert a["vx"] == b["vx"] and a["duty"] == b["duty"]


@pytest.mark.parametrize("name", ["link_loss", "tc", "step_steer", "current", "lvc", "thermal"])
def test_scenario_passes(sil, name):
    ok, res = sil.SCENARIOS[name]()
    assert ok, res
