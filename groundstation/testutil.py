"""Helpers for tests/test_gs_*.py: start the SIL bridge / a static file server as subprocesses."""
from __future__ import annotations

import os
import shutil
import socket
import subprocess
import sys
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
NODE_PATH = os.environ.get("NODE_PATH", "/opt/node-tools/node_modules")
PW_BROWSERS = os.environ.get("PLAYWRIGHT_BROWSERS_PATH", "/opt/pw-browsers")


def free_port() -> int:
    with socket.socket() as s:
        s.bind(("127.0.0.1", 0))
        return s.getsockname()[1]


def start_bridge(nvs: Path, *args: str, timeout: float = 60.0):
    """Returns (proc, port). The bridge prints its URL once the core is loaded and the socket listens."""
    proc = subprocess.Popen([sys.executable, "-m", "groundstation.bridge", "--port", "0", "--nvs", str(nvs), *args],
                            cwd=ROOT, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)
    t0 = time.time()
    while time.time() - t0 < timeout:
        line = proc.stdout.readline()
        if not line:
            break
        if "ws://" in line:
            port = int(line.rsplit(":", 1)[1].split("/")[0])
            return proc, port
    proc.kill()
    raise RuntimeError("bridge did not start")


def start_static(directory: Path):
    port = free_port()
    proc = subprocess.Popen([sys.executable, "-m", "http.server", str(port), "--bind", "127.0.0.1", "--directory",
                             str(directory)], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    for _ in range(100):
        try:
            with socket.create_connection(("127.0.0.1", port), timeout=0.2):
                return proc, port
        except OSError:
            time.sleep(0.05)
    proc.kill()
    raise RuntimeError("static server did not start")


def stop(proc):
    if proc and proc.poll() is None:
        proc.terminate()
        try:
            proc.wait(5)
        except subprocess.TimeoutExpired:
            proc.kill()


def node_env() -> dict:
    return {**os.environ, "NODE_PATH": NODE_PATH, "PLAYWRIGHT_BROWSERS_PATH": PW_BROWSERS}


def have_node() -> bool:
    return shutil.which("node") is not None


def have_playwright() -> bool:
    return have_node() and (Path(NODE_PATH) / "playwright").exists() and Path(PW_BROWSERS).exists()
