"""Minimal RFC 6455 WebSocket (stdlib only): server handshake over an http.server handler, client handshake,
and frame read / write for binary + text messages. Enough for the SIL bridge and its tests; no extensions,
no fragmentation on send (received fragments are reassembled)."""
from __future__ import annotations

import base64
import hashlib
import os
import socket
import struct
import threading

GUID = "258EAFA5-E914-47DA-95CA-C5AB0DC85B11"
OP_CONT, OP_TEXT, OP_BIN, OP_CLOSE, OP_PING, OP_PONG = 0x0, 0x1, 0x2, 0x8, 0x9, 0xA
MAX_MESSAGE = 1 << 20


def accept_key(key: str) -> str:
    return base64.b64encode(hashlib.sha1((key + GUID).encode()).digest()).decode()


class Closed(Exception):
    pass


class WebSocket:
    """One connection. is_client selects masking (clients mask, servers must not)."""

    def __init__(self, sock: socket.socket, is_client: bool, rfile=None):
        self.sock = sock
        self.is_client = is_client
        self.rfile = rfile if rfile is not None else sock.makefile("rb")
        self._wlock = threading.Lock()
        self.closed = False

    # ------------------------------------------------------------------ send
    def _send(self, op: int, data: bytes):
        n = len(data)
        hdr = bytearray([0x80 | op])
        mask_bit = 0x80 if self.is_client else 0
        if n < 126:
            hdr.append(mask_bit | n)
        elif n < 1 << 16:
            hdr.append(mask_bit | 126)
            hdr += struct.pack(">H", n)
        else:
            hdr.append(mask_bit | 127)
            hdr += struct.pack(">Q", n)
        if self.is_client:
            key = os.urandom(4)
            hdr += key
            data = bytes(b ^ key[i & 3] for i, b in enumerate(data))
        with self._wlock:
            if self.closed:
                raise Closed()
            try:
                self.sock.sendall(bytes(hdr) + data)
            except OSError as e:
                self.closed = True
                raise Closed() from e

    def send_binary(self, data: bytes):
        self._send(OP_BIN, bytes(data))

    def send_text(self, text: str):
        self._send(OP_TEXT, text.encode())

    def close(self):
        try:
            self._send(OP_CLOSE, b"\x03\xe8")
        except Closed:
            pass
        self.closed = True
        try:
            self.sock.shutdown(socket.SHUT_RDWR)
        except OSError:
            pass
        self.sock.close()

    # ------------------------------------------------------------------ receive
    def _read(self, n: int) -> bytes:
        b = self.rfile.read(n)
        if b is None or len(b) < n:
            self.closed = True
            raise Closed()
        return b

    def recv(self):
        """Next complete message as (opcode, payload): OP_TEXT -> str, OP_BIN -> bytes. Raises Closed."""
        parts, first_op = [], None
        while True:
            b0, b1 = self._read(2)
            fin, op = b0 & 0x80, b0 & 0x0F
            n = b1 & 0x7F
            if n == 126:
                n = struct.unpack(">H", self._read(2))[0]
            elif n == 127:
                n = struct.unpack(">Q", self._read(8))[0]
            if n > MAX_MESSAGE:
                raise Closed()
            key = self._read(4) if b1 & 0x80 else None
            data = self._read(n) if n else b""
            if key:
                data = bytes(c ^ key[i & 3] for i, c in enumerate(data))
            if op == OP_CLOSE:
                self.closed = True
                raise Closed()
            if op == OP_PING:
                self._send(OP_PONG, data)
                continue
            if op == OP_PONG:
                continue
            if op != OP_CONT:
                first_op = op
            parts.append(data)
            if fin:
                msg = b"".join(parts)
                return (OP_TEXT, msg.decode()) if first_op == OP_TEXT else (OP_BIN, msg)


def server_upgrade(handler) -> WebSocket | None:
    """Complete the handshake inside a BaseHTTPRequestHandler.do_GET; returns the WebSocket or None."""
    key = handler.headers.get("Sec-WebSocket-Key")
    if not key or "websocket" not in handler.headers.get("Upgrade", "").lower():
        handler.send_error(400, "expected a WebSocket upgrade")
        return None
    handler.send_response(101, "Switching Protocols")
    handler.send_header("Upgrade", "websocket")
    handler.send_header("Connection", "Upgrade")
    handler.send_header("Sec-WebSocket-Accept", accept_key(key))
    handler.end_headers()
    handler.wfile.flush()
    handler.close_connection = True
    return WebSocket(handler.connection, is_client=False, rfile=handler.rfile)


def connect(host: str, port: int, path: str = "/ws", timeout: float = 10.0) -> WebSocket:
    sock = socket.create_connection((host, port), timeout=timeout)
    key = base64.b64encode(os.urandom(16)).decode()
    req = (f"GET {path} HTTP/1.1\r\nHost: {host}:{port}\r\nUpgrade: websocket\r\nConnection: Upgrade\r\n"
           f"Sec-WebSocket-Key: {key}\r\nSec-WebSocket-Version: 13\r\n\r\n")
    sock.sendall(req.encode())
    rfile = sock.makefile("rb")
    status = rfile.readline()
    if b" 101 " not in status:
        raise ConnectionError(f"handshake failed: {status!r}")
    accept = None
    while True:
        line = rfile.readline().strip()
        if not line:
            break
        k, _, v = line.decode().partition(":")
        if k.strip().lower() == "sec-websocket-accept":
            accept = v.strip()
    if accept != accept_key(key):
        raise ConnectionError("bad Sec-WebSocket-Accept")
    return WebSocket(sock, is_client=True, rfile=rfile)
