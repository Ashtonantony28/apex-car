"""SIL bridge (python -m groundstation.bridge) driven by a Python WebSocket client: the real firmware core streams
its protocol, answers PING / PARAM_GET / PARAM_SET / PARAM_SAVE, the save lands in the emulated flash and is loaded
on the next start, and the SIL side channel (radio drop, surface mu) reaches the plant. MODELLED."""
from __future__ import annotations

import json
import struct
import time

import pytest

from groundstation import protocol as P
from groundstation import testutil as TU
from groundstation import ws

TUN_YAW_GAIN, TUN_THROTTLE_LIMIT = 2, 4
STATE_ARMED, STATE_FAILSAFE = 1, 2


class Client:
    def __init__(self, port: int):
        self.c = ws.connect("127.0.0.1", port)
        self.c.sock.settimeout(10)
        self.dec = P.StreamDecoder()
        self.enc = P.CommandEncoder()
        self.msgs, self.sil = [], []

    def pump(self, until, timeout: float = 20.0):
        t0 = time.time()
        while time.time() - t0 < timeout:
            op, data = self.c.recv()
            if op == ws.OP_TEXT:
                self.sil.append(json.loads(data))
            else:
                self.msgs += self.dec.push(data)
            r = until()
            if r:
                return r
        raise TimeoutError

    def send(self, seq_frame):
        seq, frame = seq_frame
        self.c.send_binary(frame)
        return seq

    def ack(self, seq):
        return self.pump(lambda: next((m for m in self.msgs if m["type"] == "ack" and m["cmd_seq"] == seq), None))


@pytest.fixture()
def nvs(tmp_path):
    return tmp_path / "nvs.bin"


def test_bridge_streams_and_params_roundtrip(nvs):
    proc, port = TU.start_bridge(nvs)
    try:
        cl = Client(port)
        hello = cl.pump(lambda: next((m for m in cl.sil if m["sil"] == "hello"), None))
        assert hello["modelled"] and hello["track"]["name"] == "rc_lot"
        seq = cl.send(cl.enc.ping())
        assert cl.ack(seq)["status_name"] == "OK"
        fw_hello = cl.pump(lambda: next((m for m in cl.msgs if m["type"] == "hello"), None))
        assert fw_hello["protocol"] == P.PROTOCOL_VERSION and fw_hello["param_count"] == 6
        # the driver arms the car and gets it rolling
        cl.pump(lambda: any(m["type"] == "status" and m["state"] == STATE_ARMED and m["v_est"] > 1.0 for m in cl.msgs),
                timeout=30)
        n0 = sum(m["type"] == "status" for m in cl.msgs)
        t0 = time.time()
        cl.pump(lambda: time.time() - t0 > 2.0)
        rate = (sum(m["type"] == "status" for m in cl.msgs) - n0) / (time.time() - t0)
        assert rate > 10, rate                                  # 50 Hz nominal; >= 10 even on a loaded machine
        # PARAM_SET -> PARAM reply -> ACK; out-of-range is clamped; SAVE writes the flash blob
        seq = cl.send(cl.enc.param_set(TUN_THROTTLE_LIMIT, 0.6))
        assert cl.ack(seq)["status_name"] == "OK"
        seq = cl.send(cl.enc.param_set(TUN_YAW_GAIN, 9.0))
        assert cl.ack(seq)["status_name"] == "CLAMPED"
        cl.msgs.clear()
        cl.send(cl.enc.param_get())
        params = cl.pump(lambda: (lambda ps: ps if len(ps) == 6 else None)(
            {m["pid"]: m for m in cl.msgs if m["type"] == "param"}))
        assert abs(params[TUN_THROTTLE_LIMIT]["value"] - 0.6) < 1e-6 and params[TUN_THROTTLE_LIMIT]["modified"]
        assert params[TUN_YAW_GAIN]["value"] == params[TUN_YAW_GAIN]["max"]
        seq = cl.send(cl.enc.param_save())
        assert cl.ack(seq)["status_name"] == "OK"
        blob = nvs.read_bytes()
        assert blob[:4] == b"APXT"
        assert struct.unpack_from("<f", blob, 8 + 4 * TUN_THROTTLE_LIMIT)[0] == pytest.approx(0.6)
        # the throttle limit is in force: duty never above it from here on
        cl.msgs.clear()
        t0 = time.time()
        cl.pump(lambda: time.time() - t0 > 1.5)
        duties = [m["duty"] for m in cl.msgs if m["type"] == "status" and m["mode"] == 1]
        assert duties and max(duties) <= 0.6 + 1e-6
        # SIL side channel: radio drop -> FAILSAFE (LINK_LOST) -> re-armed by the driver
        cl.c.send_text(json.dumps({"sil": "link_drop", "s": 1.0}))
        fs = cl.pump(lambda: next((m for m in cl.msgs if m["type"] == "status" and m["state"] == STATE_FAILSAFE), None))
        assert fs["faults"] & 1
        cl.msgs.clear()
        cl.pump(lambda: any(m["type"] == "status" and m["state"] == STATE_ARMED for m in cl.msgs), timeout=20)
        cl.c.send_text(json.dumps({"sil": "mu", "value": 0.5}))
        st = cl.pump(lambda: next((m for m in reversed(cl.sil) if m["sil"] == "status" and m["mu"] == 0.5), None))
        assert st["rt"] > 0.2 and st["autopilot"]
        assert sum(v for k, v in cl.dec.stats.items() if k != "frames") == 0
        cl.c.close()
    finally:
        TU.stop(proc)
    # restart: the saved tunables come back from the emulated flash
    proc, port = TU.start_bridge(nvs)
    try:
        cl = Client(port)
        cl.send(cl.enc.param_get(TUN_THROTTLE_LIMIT))
        p = cl.pump(lambda: next((m for m in cl.msgs if m["type"] == "param"), None))
        assert p["value"] == pytest.approx(0.6) and p["modified"]
        cl.c.close()
    finally:
        TU.stop(proc)
