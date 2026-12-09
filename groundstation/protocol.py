"""Python mirror of the Apex RC telemetry protocol (rc/firmware/core/framing.hpp, telemetry.hpp;
groundstation/js/protocol.js). Used by the SIL bridge's tests and for offline CSV / log tooling.
    frame   = COBS(payload || CRC-16/CCITT-FALSE little-endian) || 0x00
    payload = version u8, message id u8, sequence u8, body (little-endian)"""
from __future__ import annotations

import struct

PROTOCOL_VERSION = 1
MSG = {"HELLO": 0x01, "STATUS": 0x02, "IMU": 0x03, "POWER": 0x04, "THERMAL": 0x05, "CONTROL": 0x06,
       "FAULTS": 0x07, "PARAM": 0x10, "ACK": 0x11, "LOG": 0x20, "PING": 0x80, "PARAM_GET": 0x81,
       "PARAM_SET": 0x82, "PARAM_SAVE": 0x83, "PARAM_DEFAULTS": 0x84, "CLEAR_FAULTS": 0x85}
ACK = {"OK": 0, "CLAMPED": 1, "BAD_ID": 2, "BAD_VALUE": 3, "BAD_LENGTH": 4, "UNKNOWN": 5, "SAVE_FAILED": 6,
       "BUSY": 7, "BAD_VERSION": 8}
ACK_NAMES = {v: k for k, v in ACK.items()}
PARAM_ALL = 0xFF
MAX_PAYLOAD = 64


def crc16(data: bytes, crc: int = 0xFFFF) -> int:
    for b in data:
        crc ^= b << 8
        for _ in range(8):
            crc = ((crc << 1) ^ 0x1021) & 0xFFFF if crc & 0x8000 else (crc << 1) & 0xFFFF
    return crc


def cobs_encode(data: bytes) -> bytes:
    """Same algorithm as framing.cpp / protocol.js: a final 254-byte block gets no trailing 01."""
    out = bytearray([0])
    code_at, code = 0, 1
    for r, b in enumerate(data):
        if b == 0:
            out[code_at] = code
            code, code_at = 1, len(out)
            out.append(0)
        else:
            out.append(b)
            code += 1
            if code == 0xFF and r + 1 < len(data):
                out[code_at] = code
                code, code_at = 1, len(out)
                out.append(0)
    out[code_at] = code
    return bytes(out)


def cobs_decode(data: bytes) -> bytes | None:
    """None if data is not valid COBS."""
    out, r, n = bytearray(), 0, len(data)
    while r < n:
        code = data[r]
        r += 1
        if code == 0 or r + code - 1 > n:
            return None
        blk = data[r:r + code - 1]
        if 0 in blk:
            return None
        out += blk
        r += code - 1
        if code != 0xFF and r < n:
            out.append(0)
    return bytes(out)


def encode_frame(msg_id: int, seq: int, body: bytes = b"", version: int = PROTOCOL_VERSION) -> bytes:
    p = bytes([version, msg_id, seq & 0xFF]) + bytes(body)
    return cobs_encode(p + struct.pack("<H", crc16(p))) + b"\x00"


def _cstr(b: bytes) -> str:
    return b.split(b"\x00", 1)[0].decode(errors="replace")


def decode_payload(p: bytes) -> dict:
    mid, seq, b = p[1], p[2], p[3:]
    base = {"id": mid, "seq": seq, "version": p[0]}
    n = len(b)
    try:
        if mid == MSG["HELLO"] and n >= 20:
            pr, cnt, chz, thz, fw, up, rxf, rxe = struct.unpack_from("<BBHHIIIH", b)
            return {**base, "type": "hello", "protocol": pr, "param_count": cnt, "control_hz": chz,
                    "telemetry_hz": thz, "fw_version": fw, "uptime_s": up / 1e6, "rx_frames": rxf, "rx_errors": rxe}
        if mid == MSG["STATUS"] and n >= 41:
            t, st, esc, mode, lights, faults = struct.unpack_from("<IBBBBI", b)
            fl = struct.unpack_from("<7f", b, 12)
            flags = b[40]
            return {**base, "type": "status", "t_us": t, "state": st, "esc": esc, "mode": mode, "lights": lights,
                    "faults": faults, **dict(zip(("v_est", "v_wheel", "throttle", "steer", "road_wheel", "duty",
                                                   "derate"), fl)),
                    "tc": bool(flags & 1), "yaw": bool(flags & 2), "link": bool(flags & 4), "imu": bool(flags & 8)}
        if mid == MSG["IMU"] and n >= 28:
            v = struct.unpack_from("<I6f", b)
            return {**base, "type": "imu", **dict(zip(("t_us", "ax", "ay", "az", "gz", "yaw_ref", "yaw_excess"), v))}
        if mid == MSG["POWER"] and n >= 32:
            v = struct.unpack_from("<I7f", b)
            return {**base, "type": "power", **dict(zip(("t_us", "vbatt", "vbatt_filt", "i_motor", "i_batt",
                                                         "i_limit", "i2t", "charge_mah"), v))}
        if mid == MSG["THERMAL"] and n >= 20:
            v = struct.unpack_from("<I4f", b)
            return {**base, "type": "thermal", **dict(zip(("t_us", "t_mosfet", "t_motor", "t_mosfet_max",
                                                           "t_motor_max"), v))}
        if mid == MSG["CONTROL"] and n >= 32:
            v = struct.unpack_from("<I7f", b)
            return {**base, "type": "control", **dict(zip(("t_us", "slip", "accel_bias", "tc_scale", "yaw_scale",
                                                           "servo_rad", "servo_us", "tail_duty"), v))}
        if mid == MSG["FAULTS"] and n >= 13:
            t, f, lat, st = struct.unpack_from("<IIIB", b)
            return {**base, "type": "faults", "t_us": t, "faults": f, "latched": lat, "state": st}
        if mid == MSG["PARAM"] and n >= 42:
            pid, flags, val, lo, hi, d = struct.unpack_from("<BB4f", b)
            return {**base, "type": "param", "pid": pid, "integer": bool(flags & 1), "modified": bool(flags & 2),
                    "value": val, "min": lo, "max": hi, "def": d, "name": _cstr(b[18:34]), "unit": _cstr(b[34:42])}
        if mid == MSG["ACK"] and n >= 4:
            return {**base, "type": "ack", "cmd": b[0], "cmd_seq": b[1], "status": b[2], "arg": b[3],
                    "status_name": ACK_NAMES.get(b[2], f"?{b[2]}")}
        if mid == MSG["LOG"] and n >= 5:
            return {**base, "type": "log", "t_us": struct.unpack_from("<I", b)[0], "level": b[4],
                    "text": b[5:].decode(errors="replace")}
    except struct.error:
        pass
    return {**base, "type": "unknown"}


class StreamDecoder:
    """Feed arbitrary byte chunks; returns the decoded, CRC-valid messages. Never raises on bad input."""

    def __init__(self, max_frame: int = MAX_PAYLOAD + 6):
        self.max = max_frame
        self.buf = bytearray()
        self.overflow = False
        self.stats = {"frames": 0, "crc": 0, "cobs": 0, "length": 0, "overflow": 0, "version": 0}

    def push(self, chunk: bytes) -> list[dict]:
        out = []
        for b in chunk:
            if b == 0:
                if self.overflow:
                    self.stats["overflow"] += 1
                elif self.buf:
                    m = self._frame(bytes(self.buf))
                    if m is not None:
                        out.append(m)
                self.buf.clear()
                self.overflow = False
            elif len(self.buf) < self.max:
                self.buf.append(b)
            else:
                self.overflow = True
        return out

    def _frame(self, enc: bytes):
        d = cobs_decode(enc)
        if d is None:
            self.stats["cobs"] += 1
            return None
        if len(d) < 5:
            self.stats["length"] += 1
            return None
        pl = len(d) - 2
        if struct.unpack_from("<H", d, pl)[0] != crc16(d[:pl]):
            self.stats["crc"] += 1
            return None
        if d[0] != PROTOCOL_VERSION:
            self.stats["version"] += 1
            return None
        self.stats["frames"] += 1
        return decode_payload(d[:pl])


class CommandEncoder:
    def __init__(self):
        self.seq = 0

    def _next(self) -> int:
        s = self.seq
        self.seq = (self.seq + 1) & 0xFF
        return s

    def ping(self):
        s = self._next()
        return s, encode_frame(MSG["PING"], s)

    def param_get(self, pid: int = PARAM_ALL):
        s = self._next()
        return s, encode_frame(MSG["PARAM_GET"], s, bytes([pid]))

    def param_set(self, pid: int, value: float):
        s = self._next()
        return s, encode_frame(MSG["PARAM_SET"], s, struct.pack("<Bf", pid, value))

    def param_save(self):
        s = self._next()
        return s, encode_frame(MSG["PARAM_SAVE"], s)

    def param_defaults(self):
        s = self._next()
        return s, encode_frame(MSG["PARAM_DEFAULTS"], s)

    def clear_faults(self):
        s = self._next()
        return s, encode_frame(MSG["CLEAR_FAULTS"], s)
