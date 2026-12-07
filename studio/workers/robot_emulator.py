"""A stand-in for the real robot: the dry-run's robot in MuJoCo, stepped in real time, behind the TCP protocol of
dryrun/src/dryrun/backends. To rehearse a hardware run (the driver, the pacing, the monitor, the operator's steps)
without the robot. Runs in the MuJoCo venv:

    python -I robot_emulator.py --config emulator.json --port 5555     (`studio hardware emulate SPEC` writes it)

config: {"model", "actuator" (as the dry-run sends them), "start" (recorded frame), "joints", "dt",
         "noise" (rad, on the angles read), "latency_steps" (commands take effect this many ticks late),
         "watchdog" (s: no command for this long after the first one, and the joints are damped)}

Like a real robot: before the first command it holds its start pose with the actuator's gains; it damps (kp = 0,
kd = the last damp's or the actuator's) when told to or when commands stop. Angles read are the encoder's
(q + encoder offset), the frame the commands are in.
"""

from __future__ import annotations

import argparse
import json
import socket
import sys
import threading
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[2]))  # the studio package, without installing it here

import numpy as np  # noqa: E402

from studio.workers.dryrun_mujoco import MujocoBackend  # noqa: E402


class Robot:
    def __init__(self, cfg: dict):
        self.cfg = cfg
        self.b = MujocoBackend(cfg["model"], cfg["actuator"], np.asarray(cfg["start"], float))
        self.nj = len(cfg["joints"])
        self.dt = float(cfg["dt"])
        a = cfg["actuator"]
        self.kp0 = np.broadcast_to(np.asarray(a["kp"], float), (self.nj,)).copy()
        self.kd0 = np.broadcast_to(np.asarray(a["kd"], float), (self.nj,)).copy()
        s = self.b.state()
        z = np.zeros(self.nj)
        self.cmd = {"q": s["q_enc"], "dq": z, "tau": z, "kp": self.kp0, "kd": self.kd0}
        self.queue: list[dict] = []
        self.lat = int(cfg.get("latency_steps", 0))
        self.noise = float(cfg.get("noise", 0.0))
        self.watchdog = float(cfg.get("watchdog", 0.1))
        self.last_cmd = None
        self.damped = False
        self.t = 0.0
        self.lock = threading.Lock()
        self.rng = np.random.default_rng(0)
        self.running = True

    def _damp_cmd(self, kd) -> dict:
        z = np.zeros(self.nj)
        return {"q": self.b.state()["q_enc"], "dq": z, "tau": z, "kp": z, "kd": np.asarray(kd, float)}

    def loop(self) -> None:
        nxt = time.perf_counter()
        while self.running:
            with self.lock:
                if self.last_cmd is not None and not self.damped and time.perf_counter() - self.last_cmd > self.watchdog:
                    self.damped = True  # the robot's own watchdog
                    self.cmd = self._damp_cmd(self.kd0)
                    print("emulator: no command for", self.watchdog, "s: damping", flush=True)
                if self.queue and len(self.queue) > self.lat:
                    self.cmd = self.queue.pop(0)
                cmd = self.cmd
                if self.damped:
                    cmd = {**cmd, "q": self.b.state()["q_enc"]}
                self.b.apply(cmd)
                self.t += self.dt
            nxt += self.dt
            left = nxt - time.perf_counter()
            if left > 0:
                time.sleep(left)
            else:
                nxt = time.perf_counter()

    def handle(self, msg: dict) -> dict:
        op = msg.get("op")
        with self.lock:
            if op == "hello":
                return {"ok": True, "joints": self.cfg["joints"], "rate": 1.0 / self.dt, "emulator": True}
            if op == "read":
                s = self.b.state()
                q = s["q_enc"] + (self.rng.normal(0, self.noise, self.nj) if self.noise else 0.0)
                return {"ok": True, "t": self.t, "q": q.tolist(), "dq": s["dq"].tolist(), "tau": s["tau"].tolist(),
                        "extra": {"damped": [float(self.damped)] * self.nj}}
            if op == "command":
                if self.damped:
                    return {"ok": False, "error": "damped: reconnect to command again"}
                c = {k: np.asarray(msg[k], float) for k in ("q", "dq", "kp", "kd", "tau")}
                self.queue.append(c)
                self.last_cmd = time.perf_counter()
                return {"ok": True}
            if op == "damp":
                self.damped = True
                self.queue.clear()
                self.cmd = self._damp_cmd(msg.get("kd", self.kd0))
                return {"ok": True}
            if op == "close":
                return {"ok": True}
        return {"ok": False, "error": f"unknown op {op!r}"}


def serve(cfg: dict, host: str, port: int) -> None:
    robot = Robot(cfg)
    threading.Thread(target=robot.loop, daemon=True).start()
    srv = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
    srv.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    srv.bind((host, port))
    srv.listen(1)
    print(f"emulator: {len(robot.cfg['joints'])} joints at {1 / robot.dt:g} Hz on {host}:{srv.getsockname()[1]}",
          flush=True)
    while True:
        conn, _ = srv.accept()
        conn.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
        with robot.lock:  # a new client: the robot takes commands again
            robot.damped, robot.last_cmd = False, None
            robot.queue.clear()
        buf = b""
        with conn:
            while True:
                try:
                    chunk = conn.recv(1 << 16)
                except ConnectionError:
                    break
                if not chunk:
                    break
                buf += chunk
                while b"\n" in buf:
                    line, buf = buf.split(b"\n", 1)
                    reply = robot.handle(json.loads(line))
                    conn.sendall((json.dumps(reply) + "\n").encode())
                    if reply.get("ok") and json.loads(line).get("op") == "close":
                        break
        print("emulator: client gone", flush=True)


def main() -> None:
    p = argparse.ArgumentParser()
    p.add_argument("--config", required=True)
    p.add_argument("--host", default="127.0.0.1")
    p.add_argument("--port", type=int, default=5555)
    a = p.parse_args()
    serve(json.loads(Path(a.config).read_text()), a.host, a.port)


if __name__ == "__main__":
    main()
