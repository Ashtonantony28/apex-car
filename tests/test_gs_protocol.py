"""Ground-station protocol: the JS (groundstation/js/protocol.js) and Python (groundstation/protocol.py) decoders
against the firmware core (rc/firmware/core/telemetry.*), plus seeded fuzzing on both sides.

The C++ side's own fuzz (200 kB random + bit flips, under ASan/UBSan) is in rc/firmware/tests/test_telemetry.cpp;
here the same core, built as the SIL shared library, is fuzzed through its C API (ctypes)."""
from __future__ import annotations

import json
import random
import re
import struct
import subprocess
from pathlib import Path

import pytest
import yaml

from groundstation import protocol as P
from groundstation import testutil as TU

ROOT = Path(__file__).resolve().parent.parent
FW = ROOT / "rc" / "firmware"
JS = (ROOT / "groundstation" / "js" / "protocol.js").read_text()
HPP = (FW / "core" / "telemetry.hpp").read_text()
IO_H = (FW / "core" / "apex_io.h").read_text()

needs_node = pytest.mark.skipif(not TU.have_node(), reason="node not installed")


def _enum(src: str, prefix: str) -> dict:
    return {m.group(1): int(m.group(2), 0) for m in re.finditer(rf"\b{prefix}([A-Z_0-9]+)\s*=\s*(0x[0-9A-Fa-f]+|\d+)", src)}


def _js_obj(name: str) -> dict:
    body = re.search(rf"export const {name} = Object\.freeze\(\{{(.*?)\}}\)", JS, re.S).group(1)
    return {k: int(v, 0) for k, v in re.findall(r"([A-Z_]+):\s*(0x[0-9a-fA-F]+|\d+)", body)}


# ------------------------------------------------------------------------------------------- constants
def test_message_ids_match_firmware():
    fw = {**_enum(HPP, "MSG_"), **_enum(HPP, "CMD_")}
    assert _js_obj("MSG") == fw
    assert P.MSG == fw


def test_ack_codes_match_firmware():
    fw = _enum(HPP, "ACK_")
    assert _js_obj("ACK") == fw
    assert P.ACK == fw


def test_fault_bits_match_firmware():
    bits = {m.group(1): int(m.group(2)) for m in re.finditer(r"APEX_F_([A-Z_0-9]+)\s*=\s*1u\s*<<\s*(\d+)", IO_H)}
    js = re.search(r"export const FAULT_BITS = \[(.*?)\]", JS, re.S).group(1)
    names = re.findall(r"'([A-Z_0-9]+)'", js)
    assert names == [n for n, _ in sorted(bits.items(), key=lambda kv: kv[1])]
    assert [bits[n] for n in names] == list(range(len(names)))


def test_version_and_sizes_match_spec():
    tun = yaml.safe_load((FW / "tuning.yaml").read_text())["telemetry"]
    js_ver = int(re.search(r"PROTOCOL_VERSION = (\d+)", JS).group(1))
    params = (FW / "core" / "params.hpp").read_text()
    gen_ver = int(re.search(r"kTlmProtocolVersion = (\d+)", params).group(1))
    assert js_ver == P.PROTOCOL_VERSION == gen_ver == tun["protocol_version"]
    hpp_max = int(re.search(r"kMaxPayload = (\d+)", HPP).group(1))
    assert int(re.search(r"MAX_PAYLOAD = (\d+)", JS).group(1)) == P.MAX_PAYLOAD == hpp_max


# ------------------------------------------------------------------------------------------- Python codec
def test_python_codec_known_answers():
    assert P.crc16(b"123456789") == 0x29B1                       # CRC-16/CCITT-FALSE check value
    r = bytes(range(1, 255))
    vectors = [(b"\x00", b"\x01\x01"), (b"\x11\x22\x00\x33", b"\x03\x11\x22\x02\x33"), (r, b"\xff" + r),
               (r + b"\xff", b"\xff" + r + b"\x02\xff")]               # Wikipedia COBS examples
    for raw, enc in vectors:
        assert P.cobs_encode(raw) == enc
        assert P.cobs_decode(enc) == raw


def test_python_codec_fuzz():
    rng = random.Random(7)
    dec = P.StreamDecoder()
    sent, stream = [], bytearray()
    for i in range(3000):
        mid = rng.choice(list(P.MSG.values()))
        body = bytes(rng.choice((0, rng.randrange(256))) for _ in range(rng.randrange(62)))
        sent.append((mid, i & 0xFF))
        stream += P.encode_frame(mid, i & 0xFF, body)
    got = []
    k = 0
    while k < len(stream):
        n = rng.randrange(1, 80)
        got += dec.push(bytes(stream[k:k + n]))
        k += n
    assert [(m["id"], m["seq"]) for m in got] == sent
    # bit flips never accepted
    flips = 0
    for i in range(3000):
        f = bytearray(P.encode_frame(0x02, i & 0xFF, bytes(rng.randrange(256) for _ in range(41))))
        f[rng.randrange(len(f) - 1)] ^= 1 << rng.randrange(8)
        flips += len(P.StreamDecoder().push(bytes(f)))
    assert flips == 0
    g = P.StreamDecoder()
    assert len(g.push(bytes(rng.randrange(256) for _ in range(200_000)))) <= 1


# ------------------------------------------------------------------------------------------- JS fuzz
@needs_node
def test_js_protocol_fuzz():
    """Seeded property tests of protocol.js (COBS vectors and round trips, 20k-frame chunked stream, 20k single-bit
    flips all rejected, 1 MiB garbage without a throw, total decodePayload, overflow resync, command encoder)."""
    r = subprocess.run(["node", str(ROOT / "groundstation" / "tests" / "fuzz.mjs"), "1", "20000"], capture_output=True,
                       text=True, timeout=120, env=TU.node_env())
    res = json.loads(r.stdout.strip().splitlines()[-1])
    assert r.returncode == 0 and res["ok"], res["fail"]
    assert res["garbage_stats"]["frames"] <= 2


# ------------------------------------------------------------------------------------------- C core via ctypes
@pytest.fixture(scope="module")
def link():
    from groundstation.bridge import _load_lib
    from rc.firmware.sil import run as sil
    core = sil.Core()
    lib = _load_lib(core)
    core.init(0)
    lib.apex_core_tlm_reset(0)
    yield core, lib
    lib.apex_core_params_defaults()                 # the SIL library is process-global: leave defaults behind


def _tx(lib, now_us: int) -> bytes:
    import ctypes as C
    buf = C.create_string_buffer(2048)
    n = lib.apex_core_tlm_tx(now_us, buf, 2048)
    return buf.raw[:n]


def _capture(core, lib, seconds: float = 2.0) -> bytes:
    """Run the core with a constant mid-throttle input and capture what the link sends."""
    from rc.firmware.sil import run as sil
    sens = sil.Sensors(3)
    inp = core.inp
    inp.link_connected, inp.imu_ok, inp.tc_enable, inp.yaw_enable = 1, 1, 1, 1
    obs = {"ax": 0.5, "ay": -0.3, "gz": 0.1, "v_batt": 8.2, "mosfet_temp_c": 31.0, "motor_temp_c": 35.0,
           "i_motor": 5.0}
    out = bytearray()
    enc = P.CommandEncoder()
    f = enc.param_get()[1]
    lib.apex_core_tlm_rx(f, len(f))
    for k in range(int(seconds / sil.DT)):
        t = int(k * sil.DT * 1e6)
        inp.now_us = inp.imu_stamp_us = inp.link_last_rx_us = t
        inp.throttle_trigger = 0.0 if k * sil.DT < 0.5 else 0.4
        sens.fill(inp, obs, 1, 0.4, 5.0)
        core.step()
        if k == 100:
            f = enc.ping()[1]
            lib.apex_core_tlm_rx(f, len(f))
        out += _tx(lib, t)
    return bytes(out)


@needs_node
def test_c_core_stream_decodes_identically_in_python_and_js(link, tmp_path):
    core, lib = link
    cap = _capture(core, lib)
    py = P.StreamDecoder()
    msgs = py.push(cap)
    assert py.stats["frames"] == len(msgs) and sum(v for k, v in py.stats.items() if k != "frames") == 0
    types = {m["type"] for m in msgs}
    assert {"hello", "status", "imu", "power", "thermal", "control", "faults", "param", "ack", "log"} <= types
    f = tmp_path / "cap.bin"
    f.write_bytes(cap)
    r = subprocess.run(["node", str(ROOT / "groundstation" / "tests" / "decode.mjs"), str(f)], capture_output=True,
                       text=True, timeout=60, env=TU.node_env())
    js = json.loads(r.stdout)
    assert js["stats"]["frames"] == len(msgs)
    jm = js["messages"]
    assert [(m["type"], m["seq"]) for m in jm] == [(m["type"], m["seq"]) for m in msgs]
    pairs = {"status": [("vEst", "v_est"), ("faults", "faults"), ("duty", "duty"), ("state", "state")],
             "power": [("vbatt", "vbatt"), ("iMotor", "i_motor"), ("chargeMah", "charge_mah")],
             "thermal": [("tMosfet", "t_mosfet"), ("tMotorMax", "t_motor_max")],
             "imu": [("ax", "ax"), ("gz", "gz")], "control": [("slip", "slip"), ("servoUs", "servo_us")],
             "param": [("pid", "pid"), ("value", "value"), ("max", "max"), ("name", "name"), ("unit", "unit")],
             "hello": [("protocol", "protocol"), ("paramCount", "param_count"), ("controlHz", "control_hz"),
                       ("telemetryHz", "telemetry_hz"), ("fwVersion", "fw_version")],
             "ack": [("cmd", "cmd"), ("status", "status")], "log": [("text", "text"), ("level", "level")]}
    for a, b in zip(jm, msgs):
        for kj, kp in pairs.get(b["type"], []):
            assert a[kj] == b[kp], (b["type"], kj, a[kj], b[kp])
    hello = next(m for m in msgs if m["type"] == "hello")
    assert hello["param_count"] == lib.apex_core_param_count()


def test_c_core_rx_fuzz(link):
    """Random bytes, mutated frames and structure-aware commands with VALID CRCs (random ids, lengths and values)
    into the core's receive path: it never crashes, everything it sends back is well formed, every ACK status is
    a known code, the tunables stay inside their limits, and it still answers a PING afterwards."""
    core, lib = link
    rng = random.Random(11)
    dec = P.StreamDecoder()
    acks, t = [], 0
    lo_hi = {}

    def pump():
        nonlocal t
        t += 2000
        for m in dec.push(_tx(lib, t)):
            if m["type"] == "ack":
                acks.append(m)
            if m["type"] == "param":
                lo_hi[m["pid"]] = (m["min"], m["max"])

    f = P.encode_frame(0x81, 0, b"\xff")
    lib.apex_core_tlm_rx(f, len(f))
    for _ in range(20):
        pump()
    n_rx = 0
    for i in range(6000):
        kind = rng.random()
        if kind < 0.3:
            data = bytes(rng.randrange(256) for _ in range(rng.randrange(1, 200)))
        elif kind < 0.6:
            data = bytearray(P.encode_frame(rng.randrange(0x80, 0x86), i & 0xFF, bytes([rng.randrange(8)])))
            data[rng.randrange(len(data) - 1)] ^= 1 << rng.randrange(8)
            data = bytes(data)
        else:
            mid = rng.choice([0x80, 0x81, 0x82, 0x84, 0x85, rng.randrange(256)])
            if mid == 0x82:
                v = rng.choice([rng.uniform(-1e3, 1e3), float("nan"), float("inf"), -float("inf"), 0.0, 1e30])
                body = struct.pack("<Bf", rng.randrange(10), v)[:rng.choice([5, 5, 5, 3, 6])]
            else:
                body = bytes(rng.randrange(256) for _ in range(rng.randrange(4)))
            ver = 1 if rng.random() > 0.05 else rng.randrange(256)
            data = P.encode_frame(mid, i & 0xFF, body, version=ver)
        lib.apex_core_tlm_rx(data, len(data))
        n_rx += len(data)
        if i % 3 == 0:
            pump()
    for _ in range(50):
        pump()
    assert sum(v for k, v in dec.stats.items() if k != "frames") == 0
    assert acks and all(a["status"] in P.ACK_NAMES for a in acks)
    seen = {a["status_name"] for a in acks}
    assert {"OK", "CLAMPED", "BAD_ID", "BAD_VALUE", "BAD_LENGTH", "UNKNOWN"} <= seen, seen
    assert len(lo_hi) == lib.apex_core_param_count()
    for pid, (lo, hi) in lo_hi.items():
        v = lib.apex_core_param_get(pid)
        assert lo - 1e-6 <= v <= hi + 1e-6, (pid, v, lo, hi)
    # still alive
    acks.clear()
    f = P.encode_frame(0x80, 0x5A, b"")
    lib.apex_core_tlm_rx(b"\x00" + f, len(f) + 1)
    pump()
    assert any(a["cmd"] == 0x80 and a["cmd_seq"] == 0x5A and a["status_name"] == "OK" for a in acks)
    assert n_rx > 100_000
