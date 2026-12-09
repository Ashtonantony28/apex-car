"""Ground-station page end to end (Playwright, headless Chromium via Node): the SIL bridge plus a separate static
file server, the page connects over the WebSocket and the checks in groundstation/tests/e2e.mjs run: gauges update,
a parameter round-trips (write, read back, clamp, save to the emulated flash), radio-drop failsafe shows in the
fault panel, record to CSV and replay, defaults restore, no console or framing errors. Writes the screenshot used
in docs/GROUNDSTATION.md to out/gs/screenshot.png. MODELLED."""
from __future__ import annotations

import json
import struct
import subprocess
from pathlib import Path

import pytest

from groundstation import testutil as TU

ROOT = Path(__file__).resolve().parent.parent
SHOT = ROOT / "out" / "gs" / "screenshot.png"


@pytest.mark.skipif(not TU.have_playwright(), reason="node + playwright + browsers not installed")
def test_groundstation_page_end_to_end(tmp_path):
    nvs = tmp_path / "nvs.bin"
    bridge, port = TU.start_bridge(nvs)
    static, sport = TU.start_static(ROOT / "groundstation")
    try:
        SHOT.parent.mkdir(parents=True, exist_ok=True)
        r = subprocess.run(["node", str(ROOT / "groundstation" / "tests" / "e2e.mjs"),
                            f"http://127.0.0.1:{sport}/index.html", f"ws://127.0.0.1:{port}/ws", str(tmp_path),
                            str(SHOT)], capture_output=True, text=True, timeout=240, env=TU.node_env())
    finally:
        TU.stop(bridge)
        TU.stop(static)
    assert r.stdout.strip(), r.stderr
    res = json.loads(r.stdout.strip().splitlines()[-1])
    failed = {k: v for k, v in res["checks"].items() if not v["ok"]}
    assert not res.get("failed") and not failed, (failed, res.get("exception"))
    for name in ("gauges_update", "param_roundtrip", "param_clamped", "param_save", "failsafe_and_rearm",
                 "record_csv", "replay", "param_defaults", "no_console_errors", "no_rx_errors"):
        assert res["checks"][name]["ok"], name
    # the page's Save to flash wrote the blob the bridge loads at start-up: throttle_limit 0.75 (pid 4)
    blob = nvs.read_bytes()
    assert blob[:4] == b"APXT" and struct.unpack_from("<f", blob, 8 + 4 * 4)[0] == pytest.approx(0.75)
    assert SHOT.exists() and SHOT.stat().st_size > 20_000
