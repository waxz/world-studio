"""A real robot behind the run loop (dryrun/sequence.py): the same plan, the same safety monitor and the same
recording as in a simulator, sent to the robot at the spec's rate.

A robot is a Driver; Paced makes it the run loop's backend:

    driver.connect() -> {"joints": [names], "rate": Hz}      the robot's joints, in its order
    driver.read()    -> {"t", "q", "dq", "tau", "extra"}      its clock, the state, anything else per joint
    driver.command(q, dq, kp, kd, tau)                        one command for every joint
    driver.damp(kd)                                           kp = 0: the joints go soft
    driver.close()

Arrays are in the robot's joint order and units (rad, rad/s, N m). The robot is expected to damp on its own when
commands stop coming (its watchdog). Drivers: backends/tcp.py (a bridge speaking JSON lines over TCP, and the
emulator behind it), backends/user.py (a class of yours around the robot's SDK).

Calibration: robot = sign * model + offset for angles (speeds and torques: times sign), joint_map: the robot's name
or index for each of the spec's joints.

    backend = Paced(driver, names, dt, joint_map, sign, offset)   # state(), apply(), damp(), close()
"""

from __future__ import annotations

import time

import numpy as np


class DriverError(RuntimeError):
    pass


def _per(x, n) -> np.ndarray:
    return np.broadcast_to(np.asarray(x, float), (n,)).copy()


class Paced:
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
            self.drv.command(q, dq, gk, gd, tau, seq=self.k) if getattr(self.drv, "takes_seq", False) else \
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


HardwareBackend = Paced  # its earlier name
