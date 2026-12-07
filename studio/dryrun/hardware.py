"""The real robot behind the run loop (studio/dryrun/sequence.py): the same plan, the same safety monitor and the same
recording as the simulator's dry-run, sent to a robot at the spec's rate.

Drivers (spec `hardware.driver`):

  tcp       a bridge on the robot's side (its SDK, ROS, a fieldbus master) that speaks JSON lines over TCP:
              -> {"op": "hello"}                                <- {"ok": true, "joints": [names], "rate": Hz}
              -> {"op": "read"}                                 <- {"ok": true, "t": s, "q": [], "dq": [], "tau": [],
                                                                    "extra": {"current": [], "temperature": [], ...}}
              -> {"op": "command", "seq": k, "q": [], "dq": [], "kp": [], "kd": [], "tau": []}   <- {"ok": true}
              -> {"op": "damp", "kd": []}                       <- {"ok": true}     kp = 0: the joints go soft
              -> {"op": "close"}
            Arrays in the robot's joint order (hello's), its units (rad, rad/s, N m). The robot is expected to damp
            on its own when commands stop coming (its watchdog); `t` is its clock (the monitor's watchdog uses it).
  python    a class of yours around the robot's SDK, in a file (examples/dryrun/hardware/driver_template.py):
            connect() -> {"joints", "rate"}, read() -> {"t", "q", "dq", "tau", "extra"}, command(q, dq, kp, kd, tau),
            damp(kd), close(); the same arrays.
  emulator  studio/workers/robot_emulator.py: the spec's robot in MuJoCo, in real time, behind the TCP protocol
            (`studio hardware emulate SPEC`, or started by `studio dryrun SPEC --on hardware`), to rehearse.

Calibration: robot = sign * model + offset for angles (speeds and torques: times sign), joint_map: the robot's name
or index for each of the spec's joints.

    backend = HardwareBackend(driver, hw, names, dt)   # state(), apply(), damp(), close(): sequence.run's backend
"""

from __future__ import annotations

import importlib.util
import json
import socket
import time
from pathlib import Path

import numpy as np


class DriverError(RuntimeError):
    pass


class TcpDriver:
    def __init__(self, host: str, port: int, timeout: float = 0.5):
        self.addr, self.timeout = (host, int(port)), float(timeout)
        self.sock = None
        self.buf = b""

    def _call(self, msg: dict) -> dict:
        self.sock.sendall((json.dumps(msg) + "\n").encode())
        while b"\n" not in self.buf:
            chunk = self.sock.recv(1 << 16)
            if not chunk:
                raise DriverError("the robot closed the connection")
            self.buf += chunk
        line, self.buf = self.buf.split(b"\n", 1)
        reply = json.loads(line)
        if not reply.get("ok", False):
            raise DriverError(f"the robot refused {msg.get('op')}: {reply.get('error', reply)}")
        return reply

    def connect(self) -> dict:
        self.sock = socket.create_connection(self.addr, timeout=max(self.timeout, 2.0))
        self.sock.settimeout(self.timeout)
        self.sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
        return self._call({"op": "hello"})

    def read(self) -> dict:
        return self._call({"op": "read"})

    def command(self, q, dq, kp, kd, tau, seq: int = 0) -> None:
        self._call({"op": "command", "seq": seq, "q": list(map(float, q)), "dq": list(map(float, dq)),
                    "kp": list(map(float, kp)), "kd": list(map(float, kd)), "tau": list(map(float, tau))})

    def damp(self, kd) -> None:
        self._call({"op": "damp", "kd": list(map(float, kd))})

    def close(self) -> None:
        if self.sock is not None:
            try:
                self._call({"op": "close"})
            except Exception:
                pass
            self.sock.close()
            self.sock = None


def python_driver(module: str, cls: str, args: dict, folder: Path):
    """An instance of your driver class, from a .py file (relative to the spec's folder)."""
    path = (folder / module).expanduser()
    spec = importlib.util.spec_from_file_location(f"studio_driver_{path.stem}", path)
    if spec is None or spec.loader is None:
        raise DriverError(f"cannot load the driver {path}")
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return getattr(mod, cls)(**(args or {}))


def _per(x, n) -> np.ndarray:
    return np.broadcast_to(np.asarray(x, float), (n,)).copy()


class HardwareBackend:
    """sequence.run's backend on a driver: calibration, pacing at the rate, and timing recorded per tick."""

    def __init__(self, driver, names: list[str], dt: float, joint_map: dict | None = None, sign=1.0, offset=0.0,
                 send_gains: bool = True, rate: float | None = None, log=print):
        self.drv, self.names, self.log = driver, list(names), log
        info = driver.connect() or {}
        robot = list(info.get("joints") or names)
        jm = joint_map or {}
        idx = []
        for n in names:
            r = jm.get(n, n)
            if isinstance(r, int):
                idx.append(r)
            elif r in robot:
                idx.append(robot.index(r))
            else:
                raise DriverError(f"the robot has no joint '{r}' (for '{n}'); its joints: {', '.join(robot)}")
        missing = [robot[i] for i in range(len(robot)) if i not in idx]
        if missing:
            raise DriverError(f"the robot's joints {', '.join(missing)} are not in the spec: every joint the robot "
                              f"takes a command for must be in `joints` (or mapped in hardware.joint_map)")
        self.idx = np.array(idx)
        self.nr = len(robot)
        self.sign, self.offset = _per(sign, len(names)), _per(offset, len(names))
        if not np.all(np.abs(self.sign) == 1):
            raise DriverError("hardware.sign: +1 or -1 per joint")
        self.send_gains = send_gains
        self.dt = 1.0 / rate if rate else dt
        if abs(self.dt - dt) > 1e-9:
            log(f"[hardware] the robot runs at {1 / self.dt:g} Hz, the spec's dt is {dt * 1e3:g} ms: the commands are "
                f"sent at the robot's rate, a step each")
        self.robot_info = info
        self.k = 0
        self.t_start = None
        self.deadline = None
        self.last_t, self.last_change = None, None
        self.timing: dict = {}

    # robot <-> model
    def _to_model(self, a, angle=False) -> np.ndarray:
        a = np.asarray(a, float)[self.idx]
        return (a - self.offset) * self.sign if angle else a * self.sign

    def _to_robot(self, x, angle=False) -> np.ndarray:
        out = np.zeros(self.nr)
        x = np.asarray(x, float)
        out[self.idx] = x * self.sign + self.offset if angle else x * self.sign
        return out

    def state(self) -> dict:
        t0 = time.perf_counter()
        if self.t_start is None:
            self.t_start = t0
            self.deadline = t0 + self.dt
        r = self.drv.read()
        now = time.perf_counter()
        q = self._to_model(r["q"], True)
        st = {"q": q, "q_enc": q, "dq": self._to_model(r["dq"]),
              "tau": self._to_model(r["tau"]) if r.get("tau") is not None else np.full(len(self.names), np.nan),
              "wall": now - self.t_start, "read_latency": now - t0}
        t_robot = r.get("t")
        if t_robot is not None:
            st["t_robot"] = float(t_robot)
            if t_robot != self.last_t:
                self.last_t, self.last_change = t_robot, now
            st["age"] = now - self.last_change
        else:
            st["age"] = now - t0
        extra = {}
        for k, v in (r.get("extra") or {}).items():
            v = np.asarray(v, float)
            extra[k] = self._to_model(v) if v.shape == (self.nr,) else v
        st["extra"] = extra
        return st

    def apply(self, c: dict) -> dict:
        n = len(self.names)
        kp = np.broadcast_to(np.asarray(c["kp"], float), (n,))
        kd = np.broadcast_to(np.asarray(c["kd"], float), (n,))
        q, dq, tau = self._to_robot(c["q"], True), self._to_robot(c["dq"]), self._to_robot(c["tau"])
        gk, gd = np.zeros(self.nr), np.zeros(self.nr)
        gk[self.idx], gd[self.idx] = kp, kd
        t0 = time.perf_counter()
        if self.send_gains:
            self.drv.command(q, dq, gk, gd, tau, seq=self.k) if isinstance(self.drv, TcpDriver) else \
                self.drv.command(q, dq, gk, gd, tau)
        else:
            self.drv.command(q, dq, None, None, tau)
        t1 = time.perf_counter()
        self.k += 1
        while True:  # wait for the next tick: sleep, then spin the last half millisecond
            left = self.deadline - time.perf_counter()
            if left <= 0:
                break
            if left > 6e-4:
                time.sleep(left - 5e-4)
        now = time.perf_counter()
        late = now - self.deadline  # how late the next tick starts (> 0: this one ran over, or the OS woke us late)
        self.deadline += self.dt
        if self.deadline < now:  # a whole tick behind: go on from now (no burst of ticks to catch up)
            self.deadline = now + self.dt
        return {"send_latency": t1 - t0, "late": late}

    def damp(self, kd) -> None:
        g = np.zeros(self.nr)
        g[self.idx] = np.broadcast_to(np.asarray(kd, float), (len(self.names),))
        try:
            self.drv.damp(g)
        except Exception as e:  # the robot's own watchdog is the fallback
            self.log(f"[hardware] the damping command failed: {e}")

    def close(self) -> None:
        self.drv.close()


def make_driver(hw, folder: Path):
    if hw.driver in ("tcp", "emulator"):
        return TcpDriver(hw.host, hw.port, hw.timeout)
    if not hw.module or not hw.cls:
        raise DriverError("hardware.driver python needs module (a .py file) and cls (the class in it)")
    return python_driver(hw.module, hw.cls, hw.args, folder)


# ---- analysis of a recording on the robot ----------------------------------------------------------------------
def as_sim(out: dict, act: dict) -> dict:
    """A recording on the robot in the simulator's arrays, for analyze.check: the PD torque from the commands and the
    measured state, the motor's limits (actuator.py), the measured torque as the torque; no friction, stop or contact
    torques (not measured); the speed after a step: the next sample's."""
    from studio.dryrun.actuator import DCMotorPD

    q, dq = out["q"], out["dq"]
    tau_pd = out["kp"] * (out["target"] - out["q_enc"]) + out["kd"] * (out["dq_target"] - dq) + out["tau_ff"]
    motor = DCMotorPD(act["kp"], act["kd"], act["effort_limit"], act["saturation"], act["velocity_limit"])
    lo, hi = motor.limits(dq)
    tau_clip = np.clip(tau_pd, lo, hi)
    tau = out["tau"] if np.isfinite(out["tau"]).any() else tau_clip
    z = np.zeros_like(q)
    sim = dict(out)
    sim.update({"q_sim": q, "tau_pd": tau_pd, "tau_clip": tau_clip, "tau": tau, "friction": z, "limit": z,
                "contact": np.zeros(len(q)), "dq_next": np.vstack([dq[1:], dq[-1:]]) if len(dq) else dq,
                "contacts": [], "blew_up": None,
                "info": {"simulator": "hardware", "friction_in_solver": True, "measured_torque": bool(np.isfinite(out["tau"]).any())}})
    return sim


def timing(out: dict, dt: float) -> dict:
    """How well the loop kept its rate, and how far the joints were from their targets (record phase)."""
    wall = out.get("wall")
    res = {}
    if wall is not None and len(wall) > 1:
        d = np.diff(wall)
        res.update({"period_mean_ms": float(np.mean(d) * 1e3), "period_p99_ms": float(np.percentile(d, 99) * 1e3),
                    "period_max_ms": float(np.max(d) * 1e3), "late_ticks": int(np.sum(out.get("late", np.zeros(1)) > 0.2 * dt)),
                    "read_latency_p99_ms": float(np.percentile(out["read_latency"], 99) * 1e3) if "read_latency" in out else None,
                    "send_latency_p99_ms": float(np.percentile(out["send_latency"], 99) * 1e3) if "send_latency" in out else None})
    rec = out["phase"] == 4
    if rec.any():
        err = out["target"][rec] - out["q_enc"][rec]
        res["tracking_rms"] = np.sqrt(np.mean(err ** 2, 0)).tolist()
        res["tracking_max"] = np.max(np.abs(err), 0).tolist()
    return res
