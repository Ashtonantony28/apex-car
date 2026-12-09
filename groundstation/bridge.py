"""Ground-station SIL bridge: the real firmware core (rc/firmware/core, built as the SIL shared library) in a
closed loop with sim.rc_plant.RCPlant, driven around the RC parking-lot track (sim/tracks/rc_lot.csv) by a
pure-pursuit "driver", streaming the firmware's own telemetry protocol over a local WebSocket.
Everything here is MODELLED: there is no built car.

    python -m groundstation.bridge                    # http://127.0.0.1:8765/  (serves the app + /ws)
    python -m groundstation.bridge --port 0 --duration 30 --nvs out/gs/test_nvs.bin

WebSocket /ws:
  binary  both ways: raw protocol bytes (COBS frames), exactly what the ESP32 sends / receives over USB-CDC
  text    SIL-only JSON side channel (not part of the firmware protocol):
            client -> bridge  {"sil": "autopilot", "on": bool} | {"sil": "speed", "value": m/s}
                              {"sil": "mu", "value": x} | {"sil": "link_drop", "s": seconds} | {"sil": "reset"}
            bridge -> client  {"sil": "hello", "track": {...}} once, then {"sil": "status", ...} at 10 Hz
PARAM_SAVE writes the tunables blob to the --nvs file (the emulated flash); it is loaded at start-up, as the
sketch does with Preferences.

The sensor model and the 500 Hz control / 1 ms plant step are rc/firmware/sil/run.py's (Sensors, Core); the bridge
only adds pacing, the driver and the protocol plumbing.
"""
from __future__ import annotations

import argparse
import ctypes as C
import functools
import json
import math
import queue
import sys
import threading
import time
from http.server import SimpleHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path

HERE = Path(__file__).resolve().parent
ROOT = HERE.parent
sys.path.insert(0, str(ROOT))

from groundstation import ws as wsmod  # noqa: E402
from rc.firmware.sil import run as sil  # noqa: E402

G = sil.G
DT = sil.DT
SUB = sil.SUB
PLANT_DT = sil.PLANT_DT
WHEELBASE = sil.SPEC["dimensions"]["wheelbase"]
STATUS_HZ = 10.0
MAX_LAG_S = 0.25                 # if the sim falls further behind the wall clock, drop the backlog (rt < 1)
TX_BUF = 2048

# driver (pure pursuit + speed loop); a stand-in for a person with the pad, not part of the firmware
AP = {
    "lookahead_min_m": 0.5, "lookahead_s": 0.30,           # Ld = max(min, v * s)
    "preview_m": 2.5,                                      # curvature preview for the corner speed
    "lat_g": 0.55,                                         # target lateral acceleration, fraction of mu * g
    "v_set_mps": 4.0, "v_set_max_mps": 12.0,
    "thr_ff": 0.12, "thr_kp": 0.45, "brk_kp": 0.6, "brk_band_mps": 0.25,
}
TUN_STEERING_EXPO = 0


def _load_lib(core: sil.Core):
    lib = core.lib
    lib.apex_core_tlm_reset.argtypes = [C.c_uint32]
    lib.apex_core_tlm_rx.argtypes = [C.c_char_p, C.c_size_t]
    lib.apex_core_tlm_tx.argtypes = [C.c_uint32, C.c_void_p, C.c_size_t]
    lib.apex_core_tlm_tx.restype = C.c_size_t
    lib.apex_core_tlm_log.argtypes = [C.c_uint8, C.c_char_p, C.c_uint32]
    lib.apex_core_tlm_take_save.argtypes = [C.c_void_p, C.c_size_t]
    lib.apex_core_tlm_take_save.restype = C.c_size_t
    lib.apex_core_tlm_save_done.argtypes = [C.c_int]
    lib.apex_core_params_load.argtypes = [C.c_char_p, C.c_size_t]
    lib.apex_core_params_load.restype = C.c_int
    lib.apex_core_param_get.argtypes = [C.c_uint8]
    lib.apex_core_param_get.restype = C.c_float
    return lib


def inv_expo(y: float, e: float) -> float:
    """Inverse of the firmware's stick expo (input_shaping.cpp: (1-e) x + e x^3), so the driver's road-wheel
    request survives whatever expo the user tunes."""
    y = max(-1.0, min(1.0, y))
    x = y
    for _ in range(20):
        f = (1.0 - e) * x + e * x ** 3 - y
        d = (1.0 - e) + 3.0 * e * x * x
        if d <= 1e-9:
            break
        x -= f / d
    return max(-1.0, min(1.0, x))


class Driver:
    def __init__(self, track):
        self.tr = track
        self.n = len(track.x)
        self.ds = track.length / self.n
        self.idx = 0

    def nearest(self, x: float, y: float) -> int:
        best, bi = 1e18, self.idx
        for k in range(-40, 120):
            i = (self.idx + k) % self.n
            d = (self.tr.x[i] - x) ** 2 + (self.tr.y[i] - y) ** 2
            if d < best:
                best, bi = d, i
        if best > 4.0:                                  # lost (reset / spun off): global search
            bi = min(range(self.n), key=lambda i: (self.tr.x[i] - x) ** 2 + (self.tr.y[i] - y) ** 2)
        self.idx = bi
        return bi

    def command(self, obs: dict, v_set: float, mu: float, expo: float, max_rw: float):
        x, y, psi, v = obs["x"], obs["y"], obs["psi"], obs["vx"]
        i = self.nearest(x, y)
        ld = max(AP["lookahead_min_m"], AP["lookahead_s"] * v)
        j = (i + int(round(ld / self.ds))) % self.n
        dx, dy = self.tr.x[j] - x, self.tr.y[j] - y
        alpha = math.atan2(dy, dx) - psi
        alpha = math.atan2(math.sin(alpha), math.cos(alpha))
        delta = math.atan2(2.0 * WHEELBASE * math.sin(alpha), math.hypot(dx, dy))
        steer = inv_expo(delta / max_rw, expo)
        k_max = max(abs(self.tr.kappa[(i + k) % self.n]) for k in range(0, int(AP["preview_m"] / self.ds) + 1))
        v_t = min(v_set, math.sqrt(AP["lat_g"] * mu * G / max(k_max, 1e-6)))
        if v > v_t + AP["brk_band_mps"]:
            return 0.0, min(1.0, AP["brk_kp"] * (v - v_t)), steer, v_t
        thr = max(0.0, min(1.0, AP["thr_ff"] + AP["thr_kp"] * (v_t - v)))
        return thr, 0.0, steer, v_t


class SilBridge:
    """Owns the core + plant; run() is the simulation thread."""

    def __init__(self, nvs: Path, seed: int = 0, rate: float = 1.0, autopilot: bool = True):
        from sim.laptime import load_track
        from sim.rc_plant import RCPlant

        self.track = load_track("rc_lot")
        self.nvs = Path(nvs)
        self.seed = seed
        self.rate = rate
        self.autopilot = autopilot
        self.v_set = AP["v_set_mps"]
        self.mu = 1.0
        self.core = sil.Core()
        self.lib = _load_lib(self.core)
        self.plant = RCPlant(mu=self.mu, seed=seed)
        self.sens = sil.Sensors(seed + 1)
        self.driver = Driver(self.track)
        self.max_rw = math.radians(sil.SPEC["steering"]["max_road_wheel_angle_deg"])
        self.rx = queue.Queue()
        self.ctl = queue.Queue()
        self.clients: list[wsmod.WebSocket] = []
        self.clients_lock = threading.Lock()
        self.stop = threading.Event()
        self.lock = threading.Lock()
        self.t = 0.0
        self.rt = 0.0
        self.link_down_until = -1.0
        self.saves = 0
        self.status = {}
        self._reset_sim(first=True)

    # ------------------------------------------------------------------ sim
    def _reset_sim(self, first: bool = False):
        tr = self.track
        self.obs = self.plant.reset(x=float(tr.x[0]), y=float(tr.y[0]), psi=float(tr.psi[0]))
        self.plant.set_mu(self.mu)
        self.sens = sil.Sensors(self.seed + 1)
        self.driver = Driver(tr)
        self.t0_us = 0
        self.t = 0.0
        self.mode, self.duty, self.i_avg = 0, 0.0, 0.0
        self.core.init(self.t0_us)
        self.lib.apex_core_tlm_reset(self.t0_us)
        loaded = False
        if self.nvs.exists():
            blob = self.nvs.read_bytes()
            loaded = bool(self.lib.apex_core_params_load(blob, len(blob)))
        inp = self.core.inp
        inp.tc_enable, inp.yaw_enable, inp.imu_ok, inp.link_connected = 1, 1, 1, 1
        self.last_rx = self.t0_us
        self.log(1, f"SIL start: rc_lot {tr.length:.0f} m, params {'loaded from flash' if loaded else 'defaults'}")

    def log(self, level: int, text: str):
        self.lib.apex_core_tlm_log(level, text.encode()[:48], self._now_us())

    def _now_us(self) -> int:
        return (self.t0_us + int(round(self.t * 1e6))) & 0xFFFFFFFF

    def _control(self, msg: dict):
        cmd = msg.get("sil")
        if cmd == "autopilot":
            self.autopilot = bool(msg.get("on", True))
            self.log(1, f"SIL autopilot {'on' if self.autopilot else 'off'}")
        elif cmd == "speed":
            self.v_set = max(0.0, min(AP["v_set_max_mps"], float(msg.get("value", self.v_set))))
            self.log(1, f"SIL speed set {self.v_set:.1f} m/s")
        elif cmd == "mu":
            self.mu = max(0.1, min(1.5, float(msg.get("value", 1.0))))
            self.plant.set_mu(self.mu)
            self.log(1, f"SIL surface mu {self.mu:.2f}")
        elif cmd == "link_drop":
            s = max(0.0, min(10.0, float(msg.get("s", 2.0))))
            self.link_down_until = self.t + s
            self.log(2, f"SIL radio link dropped for {s:.1f} s")
        elif cmd == "reset":
            self._reset_sim()

    def step(self):
        """One 2 ms control period: driver -> core (with protocol rx/tx) -> plant."""
        inp, lib = self.core.inp, self.lib
        while True:
            try:
                self._control(self.ctl.get_nowait())
            except queue.Empty:
                break
            except (TypeError, ValueError):
                pass
        while True:
            try:
                data = self.rx.get_nowait()
            except queue.Empty:
                break
            lib.apex_core_tlm_rx(data, len(data))
        t_us = self._now_us()
        link_ok = self.t >= self.link_down_until
        if link_ok:
            self.last_rx = t_us
        inp.link_connected = 1 if link_ok else 0
        v_t = 0.0
        # the driver holds neutral unless the core is ARMED: that is also how the core (re-)arms (supervisor.cpp)
        if self.autopilot and link_ok and self.core.out.state == sil.ARMED:
            expo = lib.apex_core_param_get(TUN_STEERING_EXPO)
            thr, brk, st, v_t = self.driver.command(self.obs, self.v_set, self.mu, expo, self.max_rw)
        else:
            thr, brk, st = 0.0, 0.0, 0.0
            self.driver.nearest(self.obs["x"], self.obs["y"])
        inp.now_us, inp.imu_stamp_us, inp.link_last_rx_us = t_us, t_us, self.last_rx
        inp.throttle_trigger, inp.brake_trigger, inp.steer = thr, brk, st
        self.sens.fill(inp, self.obs, self.mode, self.duty, self.i_avg)
        o = self.core.step()
        self.mode, self.duty = o.bridge_mode, o.duty
        i_sum = 0.0
        for j in range(SUB):
            self.obs = self.plant.step(self.mode, self.duty, o.servo_rad, PLANT_DT)
            self.sens.hall(self.obs["spur_rad_s"], (t_us + int(j * PLANT_DT * 1e6)) & 0xFFFFFFFF, PLANT_DT)
            i_sum += self.obs["i_motor"]
        self.i_avg = i_sum / SUB
        self.t += DT
        # emulated flash
        blob = C.create_string_buffer(256)
        n = lib.apex_core_tlm_take_save(blob, len(blob))
        if n:
            try:
                self.nvs.parent.mkdir(parents=True, exist_ok=True)
                self.nvs.write_bytes(blob.raw[:n])
                ok = 1
                self.saves += 1
            except OSError:
                ok = 0
            lib.apex_core_tlm_save_done(ok)
        buf = C.create_string_buffer(TX_BUF)
        n = lib.apex_core_tlm_tx(self._now_us(), buf, TX_BUF)
        if n:
            self.broadcast_bin(buf.raw[:n])
        self.v_target = v_t

    def run(self):
        wall0, sim0 = time.monotonic(), self.t
        next_status = 0.0
        while not self.stop.is_set():
            with self.lock:
                self.step()
            target_wall = wall0 + (self.t - sim0) / self.rate
            now = time.monotonic()
            if target_wall - now > 0.002:
                time.sleep(target_wall - now)
            elif now - target_wall > MAX_LAG_S:
                wall0, sim0 = now, self.t                   # can't keep up: run slower than real time
            if now >= next_status:
                el = now - self._rt_wall if hasattr(self, "_rt_wall") else 0.0
                if el > 0:
                    self.rt = (self.t - self._rt_sim) / el
                self._rt_wall, self._rt_sim = now, self.t
                next_status = now + 1.0 / STATUS_HZ
                self.broadcast_text(json.dumps(self.status_msg()))

    def status_msg(self) -> dict:
        o = self.obs
        return {"sil": "status", "t": round(self.t, 3), "rt": round(self.rt, 3), "mu": self.mu,
                "autopilot": self.autopilot, "v_set": self.v_set, "v_target": round(getattr(self, "v_target", 0.0), 3),
                "x": round(o["x"], 3), "y": round(o["y"], 3), "psi": round(o["psi"], 4), "vx": round(o["vx"], 3),
                "soc": round(o["soc"], 5), "link": self.t >= self.link_down_until, "saves": self.saves}

    def hello_msg(self) -> dict:
        tr = self.track
        step = max(1, len(tr.x) // 300)
        return {"sil": "hello", "modelled": True, "track": {
            "name": tr.name, "length_m": tr.length, "x": [round(float(v), 3) for v in tr.x[::step]],
            "y": [round(float(v), 3) for v in tr.y[::step]], "psi": [round(float(v), 4) for v in tr.psi[::step]],
            "w_left": float(tr.w_left[0]), "w_right": float(tr.w_right[0])}}

    # ------------------------------------------------------------------ clients
    def broadcast_bin(self, data: bytes):
        self._broadcast(lambda c: c.send_binary(data))

    def broadcast_text(self, text: str):
        self._broadcast(lambda c: c.send_text(text))

    def _broadcast(self, fn):
        with self.clients_lock:
            clients = list(self.clients)
        for c in clients:
            try:
                fn(c)
            except wsmod.Closed:
                self.drop(c)

    def drop(self, c):
        with self.clients_lock:
            if c in self.clients:
                self.clients.remove(c)

    def serve_client(self, c: wsmod.WebSocket):
        c.send_text(json.dumps(self.hello_msg()))
        with self.clients_lock:
            self.clients.append(c)
        try:
            while True:
                op, data = c.recv()
                if op == wsmod.OP_BIN:
                    self.rx.put(bytes(data))
                else:
                    try:
                        msg = json.loads(data)
                    except ValueError:
                        continue
                    if isinstance(msg, dict):
                        self.ctl.put(msg)
        except (wsmod.Closed, OSError):
            pass
        finally:
            self.drop(c)


def make_handler(bridge: SilBridge, static_dir: Path):
    class Handler(SimpleHTTPRequestHandler):
        def __init__(self, *a, **kw):
            super().__init__(*a, directory=str(static_dir), **kw)

        def log_message(self, fmt, *args):  # quiet
            pass

        def end_headers(self):
            self.send_header("Cache-Control", "no-store")
            super().end_headers()

        def do_GET(self):
            if self.path.split("?")[0] == "/ws":
                c = wsmod.server_upgrade(self)
                if c is not None:
                    bridge.serve_client(c)
                return
            super().do_GET()

    return Handler


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0], formatter_class=argparse.RawTextHelpFormatter)
    ap.add_argument("--host", default="127.0.0.1")
    ap.add_argument("--port", type=int, default=8765, help="0 = any free port (printed on stdout)")
    ap.add_argument("--nvs", default=str(ROOT / "out" / "gs" / "sil_nvs.bin"), help="emulated flash file")
    ap.add_argument("--rate", type=float, default=1.0, help="sim speed / real time")
    ap.add_argument("--seed", type=int, default=0)
    ap.add_argument("--duration", type=float, default=0.0, help="exit after this many wall seconds (0 = run)")
    ap.add_argument("--no-autopilot", action="store_true")
    a = ap.parse_args(argv)
    bridge = SilBridge(Path(a.nvs), seed=a.seed, rate=a.rate, autopilot=not a.no_autopilot)
    httpd = ThreadingHTTPServer((a.host, a.port), make_handler(bridge, HERE))
    httpd.daemon_threads = True
    port = httpd.server_address[1]
    print(f"apex SIL bridge (MODELLED) on http://{a.host}:{port}/  ws://{a.host}:{port}/ws", flush=True)
    sim_thread = threading.Thread(target=bridge.run, daemon=True)
    sim_thread.start()
    srv = threading.Thread(target=functools.partial(httpd.serve_forever, 0.2), daemon=True)
    srv.start()
    try:
        if a.duration > 0:
            time.sleep(a.duration)
        else:
            while True:
                time.sleep(3600)
    except KeyboardInterrupt:
        pass
    bridge.stop.set()
    httpd.shutdown()
    sim_thread.join(2.0)
    return 0


if __name__ == "__main__":
    sys.exit(main())
