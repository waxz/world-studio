"""The real robot: the runner's backend on motors driven by motorlab (the motor-driver repo's Python bindings: Damiao
motors on a USB2CAN adapter today). The runner's loop, its link, its tasks and its collision check stay as they are; a
controller and the studio cannot tell it from a simulator, except that it runs in real time.

    runner:
      kind: hardware
      dt: 0.004                       # s a step: every motor is sent a command and answers each step (6 Damiao motors
                                      # on one adapter: ~4 ms)
      hardware:
        driver: damiao_arm6.json      # motorlab's driver config: a file (relative to this config) or its keys inline
        motorlab: ~/dev/motor-driver/out/build/linux-release/python   # where motorlab is, if not importable
                                      # (else $MOTORLAB_PATH, else that folder when it is there)
        joints: {shoulder_pan_joint: J1, ...}   # each joint's motor, by the driver's name (default: in order)
        sign: [1, -1, 1, 1, 1, 1]     # +1 / -1: the motor turns with / against the joint
        offset: [0, 0, 0, 0, 0, 0]    # rad: the joint's angle when the motor reads 0
        kp: 10                        # N m/rad, N m s/rad: the gains when a command has none (holding); a number, or
        kd: 0.5                       #   one a joint
        max_velocity: 2.0             # rad/s, the safety guard's (default: the URDF's, else 2)
        max_torque: 5.0               # N m, the guard's (default: the URDF's effort, else 1)
        range: {wrist_3_joint: [-3.14, 3.14]}   # rad: a joint's range for the guard (default: the URDF's limits)
        margin: 0.05                  # rad: near an end of the range, motion out tapers to 0
        overshoot: 0.05               # rad past the range: a soft stop (twice: a hard stop, every motor disabled)
        timeouts: 25                  # steps in a row a motor does not answer: a hard stop
        motor_timeout: 0.5            # s: the motor's own watchdog (Damiao register TIMEOUT): it disables itself when
                                      # commands stop this long (a SIGKILL, a crash, a cable); 0: off. Not under 0.2:
                                      # writing it takes ~0.1 s a motor, when the motors get no command

Each joint has a motorlab SafetyGuard (in the motor's own angles). A command goes through it every step; past its
range, speed or torque it brakes (a soft stop); past twice the overshoot or hard_factor x max_velocity, or a motor not
answering, every motor is disabled (a hard stop) and the runner goes on publishing the state, reading the motors, until
it is restarted. At the start every motor is enabled and must say so, must be inside its joint's range, and is switched
to impedance (MIT) mode holding where it is; on any failure every motor is disabled and the runner does not start.
close() disables every motor: the runner's end, an error, Ctrl-C, SIGTERM, SIGHUP, SIGQUIT (made a KeyboardInterrupt
while the motors are on), the interpreter's exit (atexit). SIGKILL cannot be caught by any process: for it (and a
crash, a frozen loop, a cable) each motor's own watchdog (motor_timeout) disables it when its commands stop.

    python -m robotnode bringup CONFIG [--hold S]   connect, enable, print each joint against its range, (hold S seconds
                                                    where it is,) disable: a bring-up check
"""

from __future__ import annotations

import os
import sys
import xml.etree.ElementTree as ET
from pathlib import Path

import numpy as np

from robotnode.mechanism import only_mujoco

KEYS = {"driver", "motorlab", "joints", "sign", "offset", "kp", "kd", "max_velocity", "max_torque", "range", "margin",
        "overshoot", "timeouts", "motor_timeout"}
STOP_SIGNALS = ("SIGTERM", "SIGHUP", "SIGQUIT")  # made a KeyboardInterrupt while the motors are on (SIGINT is one)
DEFAULT_MOTORLAB = "~/dev/motor-driver/out/build/linux-release/python"


def import_motorlab(path: str | None = None):
    """motorlab: importable, else from path, $MOTORLAB_PATH or the motor-driver repo's release build."""
    try:
        import motorlab

        return motorlab
    except ImportError:
        pass
    tried = [p for p in (path, os.environ.get("MOTORLAB_PATH"), DEFAULT_MOTORLAB) if p]
    for p in tried:
        d = Path(p).expanduser()
        if (d / "motorlab").is_dir():
            sys.path.insert(0, str(d))
            try:
                import motorlab

                return motorlab
            except ImportError as e:
                sys.path.remove(str(d))
                raise ImportError(f"motorlab in {d} does not load in this Python ({sys.version.split()[0]}): {e}; "
                                  "build it for this Python (motor-driver's README: Python bindings)") from e
    raise ImportError("no motorlab (the motor-driver repo's Python bindings): build it, then runner.hardware.motorlab, "
                      f"$MOTORLAB_PATH or PYTHONPATH (tried {', '.join(tried)})")


def urdf_limits(urdf: Path, joints: list[str]) -> dict[str, dict]:
    """Each joint's URDF limit: {lower, upper, velocity, effort} (None when the URDF gives none: continuous)."""
    root = ET.parse(urdf).getroot()
    out = {}
    for j in root.iter("joint"):
        if j.get("name") in joints:
            lim = j.find("limit")
            g = lambda k: None if lim is None or lim.get(k) is None else float(lim.get(k))  # noqa: E731
            cont = j.get("type") == "continuous"
            out[j.get("name")] = {"lower": None if cont else g("lower"), "upper": None if cont else g("upper"),
                                  "velocity": g("velocity"), "effort": g("effort")}
    missing = [j for j in joints if j not in out]
    if missing:
        raise ValueError(f"{Path(urdf).name}: no joint {', '.join(missing)}")
    return out


def _per_joint(v, names: list[str], key: str, default) -> np.ndarray:
    """A number for every joint, a list (one a joint) or {joint: number} (the rest the default)."""
    n = len(names)
    if v is None:
        return np.asarray(default, float).copy() if np.ndim(default) else np.full(n, float(default))
    if isinstance(v, dict):
        bad = set(v) - set(names)
        if bad:
            raise ValueError(f"runner.hardware.{key}: no joint {', '.join(sorted(bad))}")
        out = np.asarray(default, float).copy() if np.ndim(default) else np.full(n, float(default))
        for k, x in v.items():
            out[names.index(k)] = float(x)
        return out
    if np.ndim(v) == 0:
        return np.full(n, float(v))
    a = np.asarray(v, float)
    if a.shape != (n,):
        raise ValueError(f"runner.hardware.{key}: {n} numbers (one a joint), a number or {{joint: number}}")
    return a


class HardwareRobot:
    """A robot (runner/base.py's backend) on motorlab's motors. driver: an opened motorlab driver (tests: one on a
    fake adapter), else opened from runner.hardware.driver."""

    def __init__(self, cfg, log=print, driver=None):
        only_mujoco(cfg.robot.urdf, "the hardware runner")
        hw = dict(cfg.runner.hardware or {})
        unknown = set(hw) - KEYS
        if unknown:
            raise ValueError(f"runner.hardware: unknown {', '.join(sorted(unknown))} ({', '.join(sorted(KEYS))})")
        self.log = log
        self.ml = ml = import_motorlab(hw.get("motorlab"))
        self.names, self.dt = list(cfg.robot.joints), float(cfg.runner.dt)
        n = len(self.names)
        if cfg.runner.speed != 1.0:
            log(f"[hardware] runner.speed {cfg.runner.speed:g}: the real robot runs in real time (1)")
            cfg.runner.speed = 1.0
        if driver is None:
            d = hw.get("driver")
            if not d:
                raise ValueError("runner.hardware.driver: motorlab's driver config (a JSON file, or its keys inline)")
            driver = ml.open_driver_file(str(d)) if isinstance(d, str) else ml.open_driver(dict(d))
        self.drv = drv = driver
        motors = list(drv.names())
        jm = hw.get("joints")
        if jm is None:
            if len(motors) != n:
                raise ValueError(f"runner.hardware: the driver has {len(motors)} motors ({', '.join(motors)}), the robot "
                                 f"{n} joints: name each joint's motor (joints: {{joint: motor}})")
            jm = dict(zip(self.names, motors))
        bad = [j for j in self.names if j not in jm] + [m for m in jm.values() if m not in motors]
        if bad or set(jm) - set(self.names) or len(set(jm.values())) != len(jm):
            raise ValueError(f"runner.hardware.joints: each of the robot's joints ({', '.join(self.names)}) to a motor of "
                             f"its own ({', '.join(motors)}); wrong: {', '.join(map(str, bad)) or 'a motor twice'}")
        self.motor = [motors.index(jm[j]) for j in self.names]
        self.motor_names = [jm[j] for j in self.names]
        self.sign = _per_joint(hw.get("sign"), self.names, "sign", 1.0)
        if not np.all(np.abs(self.sign) == 1.0):
            raise ValueError("runner.hardware.sign: +1 or -1 a joint")
        self.offset = _per_joint(hw.get("offset"), self.names, "offset", 0.0)
        self.kp = _per_joint(hw.get("kp"), self.names, "kp", 10.0)
        self.kd = _per_joint(hw.get("kd"), self.names, "kd", 0.5)
        lim = urdf_limits(cfg.robot.urdf, self.names)
        rng = dict(hw.get("range") or {})
        if set(rng) - set(self.names):
            raise ValueError(f"runner.hardware.range: no joint {', '.join(sorted(set(rng) - set(self.names)))}")
        self.lower, self.upper = np.zeros(n), np.zeros(n)
        for i, j in enumerate(self.names):
            lo, hi = rng.get(j) or (lim[j]["lower"], lim[j]["upper"])
            if lo is None or hi is None or not float(lo) < float(hi):
                raise ValueError(f"{j}: no range (a continuous joint): runner.hardware.range: {{{j}: [lower, upper]}}")
            self.lower[i], self.upper[i] = float(lo), float(hi)
        self.max_velocity = _per_joint(hw.get("max_velocity"), self.names, "max_velocity",
                                       [lim[j]["velocity"] or 2.0 for j in self.names])
        self.max_torque = _per_joint(hw.get("max_torque"), self.names, "max_torque",
                                     [lim[j]["effort"] or 1.0 for j in self.names])
        margin, overshoot = float(hw.get("margin", 0.05)), float(hw.get("overshoot", 0.05))
        self.timeouts = max(1, int(hw.get("timeouts", 25)))
        self.motor_timeout = float(hw.get("motor_timeout", 0.5))
        if 0 < self.motor_timeout < 0.2:
            raise ValueError("runner.hardware.motor_timeout: 0 (off) or 0.2 s and more (writing it takes ~0.1 s a motor, "
                             "while no motor gets a command)")
        self.stopped: str | None = None  # a hard stop's reason: every motor disabled
        self._closed = False
        self._missed = np.zeros(n, int)
        self._soft = [False] * n
        self.fb: list = [None] * n
        self.target = None
        self._slow = [0, 0.0, None]  # steps, their time, the window's start: steps slower than dt are said
        self._signals = {}
        self._catch_signals()
        import atexit

        atexit.register(self.close)
        try:
            self._start(margin, overshoot)
        except BaseException:
            self.close()
            raise
        self.t0 = drv.now()

    def _catch_signals(self) -> None:
        """SIGTERM, SIGHUP, SIGQUIT as Ctrl-C (a KeyboardInterrupt: the runner's loop ends, close() disables the
        motors), while the motors are on. Only in the main thread (Python's signal handlers live there)."""
        import signal
        import threading

        if threading.current_thread() is not threading.main_thread():
            self.log("[hardware] not the main thread: SIGTERM and the like end the process without disabling the "
                     "motors (their own watchdog, motor_timeout, still does)")
            return

        def stop(signum, _frame):
            raise KeyboardInterrupt(signal.Signals(signum).name)

        for name in STOP_SIGNALS:
            sig = getattr(signal, name, None)
            if sig is not None:
                self._signals[sig] = signal.signal(sig, stop)

    # ---- frames: the joint's angle = sign x the motor's + offset ------------------------------------------------------
    def _joint(self, i: int, f) -> tuple[float, float, float]:
        s = self.sign[i]
        return s * f.position + self.offset[i], s * f.velocity, s * f.torque

    def _start(self, margin: float, overshoot: float) -> None:
        ml, drv = self.ml, self.drv
        for i, m in enumerate(self.motor):  # enabled, and saying so
            drv.enable(m)
            f = drv.read(m)
            if not f.enabled:
                raise RuntimeError(f"{self.names[i]}: motor {self.motor_names[i]} does not answer as enabled (state "
                                   f"{f.error}): check its id, master id and power")
            self.fb[i] = f
        q = np.array([self._joint(i, f)[0] for i, f in enumerate(self.fb)])
        out = [f"{j} at {q[i]:+.3f} rad, its range [{self.lower[i]:+.3f}, {self.upper[i]:+.3f}]"
               for i, j in enumerate(self.names) if not self.lower[i] - overshoot <= q[i] <= self.upper[i] + overshoot]
        if out:
            raise RuntimeError("outside its range (move it in by hand, or check sign, offset, range): " + "; ".join(out))
        self.guards = []
        for i, m in enumerate(self.motor):  # MIT mode, holding where it is; a guard in the motor's angles
            pos = self.fb[i].position
            f = drv.send(m, ml.Command(mode=ml.Mode.Impedance, position=pos, kp=float(self.kp[i]), kd=float(self.kd[i])))
            if f.rejected:
                raise RuntimeError(f"{self.names[i]}: motor {self.motor_names[i]} did not switch to impedance (MIT) mode")
            self.fb[i] = f
            a, b = sorted(((self.lower[i] - self.offset[i]) * self.sign[i], (self.upper[i] - self.offset[i]) * self.sign[i]))
            self.guards.append(ml.SafetyGuard(ml.SafetyLimits(
                position_min=a, position_max=b, margin=min(margin, 0.25 * (b - a)), overshoot=overshoot,
                max_velocity=float(self.max_velocity[i]), max_torque=float(self.max_torque[i]))))
        self._watchdogs()
        self.log(f"[hardware] {len(self.motor)} motors enabled, impedance mode, holding"
                 + (f", their watchdog {self.motor_timeout:g} s" if self.motor_timeout > 0 and hasattr(drv, "set_timeout") else "")
                 + ": "
                 + ", ".join(f"{j}={self.motor_names[i]} {self._joint(i, self.fb[i])[0]:+.3f}" for i, j in enumerate(self.names)))

    def _hold_all(self) -> None:
        """A hold command to every motor (where it is): their watchdogs' counters start again."""
        ml = self.ml
        for i, m in enumerate(self.motor):
            f = self.drv.send(m, ml.Command(mode=ml.Mode.Impedance, position=float(self.fb[i].position),
                                            kp=float(self.kp[i]), kd=float(self.kd[i])))
            if not f.stale:
                self.fb[i] = f

    def _watchdogs(self) -> None:
        """Each motor's own watchdog (motor_timeout), written once every motor holds: one motor at a time, every motor
        held before and after each (the write takes ~0.1 s, when none gets a command, and a motor's watchdog counts
        from its last command: one held long ago would trip as soon as it is set); each must still be enabled after."""
        drv = self.drv
        if self.motor_timeout <= 0:
            self.log("[hardware] motor_timeout 0: no motor watchdog; a SIGKILL or a crash leaves the motors enabled, "
                     "holding their last command")
            return
        if not hasattr(drv, "set_timeout"):
            self.log(f"[hardware] the {type(drv).__name__} driver has no motor watchdog (set_timeout): a SIGKILL or a "
                     "crash leaves the motors enabled, holding their last command")
            return
        for i, m in enumerate(self.motor):
            self._hold_all()  # every motor commanded just now: the watchdog counts from a motor's last command
            if not drv.set_timeout(m, self.motor_timeout):
                raise RuntimeError(f"{self.names[i]}: motor {self.motor_names[i]} did not take its watchdog "
                                   f"(motor_timeout {self.motor_timeout:g} s)")
            self._hold_all()
        off = [f"{self.names[i]} (state {f.error})" for i, f in enumerate(self.fb) if not f.enabled]
        if off:
            raise RuntimeError("disabled after its watchdog was written (the write itself, or longer than "
                               f"motor_timeout without a command): {', '.join(off)}; a longer motor_timeout, or 0")

    # ---- the runner's calls ------------------------------------------------------------------------------------------
    def state(self):
        rows = np.array([self._joint(i, f) for i, f in enumerate(self.fb)])
        return float(self.drv.now() - self.t0), rows[:, 0], rows[:, 1], rows[:, 2]

    def apply(self, q, dq, tau_ff, kp, kd) -> None:
        n = len(self.names)
        b = lambda v: np.broadcast_to(np.asarray(v, float), (n,))  # noqa: E731
        self.target = (b(q), b(dq), b(tau_ff), b(kp), b(kd))

    def step(self) -> None:
        ml, drv = self.ml, self.drv
        if self.stopped is not None or self.target is None:
            for i, m in enumerate(self.motor):  # the state goes on: read
                self.fb[i] = drv.read(m)
            return
        import time

        t_start = time.monotonic()
        self._step(drv, ml)
        # the loop's pace: steps, the motors' time in them, the window's start (said every 2 s when behind dt)
        w = self._slow
        w[0], w[1] = w[0] + 1, w[1] + time.monotonic() - t_start
        w[2] = t_start if w[2] is None else w[2]
        if t_start - w[2] >= 2.0:
            period, motors = (t_start - w[2]) / (w[0] - 1), w[1] / w[0]
            if period > 1.2 * self.dt:
                self.log(f"[hardware] behind: a step every {period * 1e3:.1f} ms ({1 / period:.0f} Hz), runner.dt "
                         f"{self.dt * 1e3:g} ms; the motors take {motors * 1e3:.1f} ms of it"
                         + ("" if motors > 0.6 * period else ", the rest the runner (its collision check, the link)")
                         + ": raise runner.dt")
            self._slow[:] = [1, 0.0, t_start]

    def _step(self, drv, ml) -> None:
        q, dq, tau, kp, kd = self.target
        for i, m in enumerate(self.motor):
            s, f = self.sign[i], self.fb[i]
            if np.isfinite(q[i]):
                cmd = ml.Command(mode=ml.Mode.Impedance, position=float((q[i] - self.offset[i]) * s),
                                 velocity=float(dq[i] * s), torque=float(tau[i] * s), kp=float(kp[i]), kd=float(kd[i]))
            else:  # no angle: no position term (speed and torque only)
                cmd = ml.Command(mode=ml.Mode.Impedance, position=float(f.position), velocity=float(dq[i] * s),
                                 torque=float(tau[i] * s), kp=0.0, kd=float(kd[i]))
            g = self.guards[i]
            safe = g.apply(cmd, f, drv.now())
            if g.hard_stop():
                self._stop(f"{self.names[i]}: {g.reason()}")
                return
            if g.ok() == self._soft[i]:  # a soft stop starts or ends
                self._soft[i] = not g.ok()
                self.log(f"[hardware] {self.names[i]}: " + (f"soft stop ({g.reason()}): braking" if self._soft[i] else "ok again"))
            f = drv.send(m, safe)
            if f.stale:  # no reply: the last values stay
                self._missed[i] += 1
                if self._missed[i] >= self.timeouts:
                    self._stop(f"{self.names[i]}: motor {self.motor_names[i]} did not answer {self._missed[i]} steps in a row")
                    return
                continue
            self._missed[i] = 0
            self.fb[i] = f
            if f.rejected or not f.enabled:
                self._stop(f"{self.names[i]}: motor {self.motor_names[i]} "
                           + ("did not take the command (its mode)" if f.rejected
                              else "disabled itself: its watchdog (no command for motor_timeout: the loop stalled?)"
                              if f.timed_out else f"is not enabled (state {f.error})"))
                return

    def _stop(self, why: str) -> None:
        self.stopped = why
        self._disable_all()
        self.log(f"[hardware] HARD STOP: {why}: every motor disabled; restart the runner to go on")

    def _disable_all(self) -> None:
        for m in getattr(self, "motor", []):
            try:
                self.drv.disable(m)
            except Exception as e:  # noqa: BLE001  (the others still)
                self.log(f"[hardware] disabling motor {m}: {e}")

    def close(self) -> None:
        """Every motor disabled (once), the signals as they were. A second signal meanwhile is ignored: the disabling
        is not cut short."""
        if self._closed:
            return
        import signal

        if self._signals:   # (the main thread's: the only one that may set them)
            self._signals.setdefault(signal.SIGINT, signal.getsignal(signal.SIGINT))   # Ctrl-C pressed again too
        for sig in self._signals:
            signal.signal(sig, signal.SIG_IGN)
        try:
            self._disable_all()
            self._closed = True   # only now: cut short by anything, the next close() (atexit's) disables them all again
            self.log("[hardware] every motor disabled")
        finally:
            for sig, old in self._signals.items():
                signal.signal(sig, old)
            self._signals = {}


def main(argv=None) -> int:
    import argparse
    import time

    from robotnode.config import load

    ap = argparse.ArgumentParser(prog="robotnode bringup",
                                 description="A bring-up check: connect, enable, each joint against its range, disable.")
    ap.add_argument("config")
    ap.add_argument("--hold", type=float, default=0.0, help="s to hold where it is (impedance, the hold gains)")
    a = ap.parse_args(argv)
    cfg = load(a.config)
    r = HardwareRobot(cfg, log=lambda *x: print(*x, flush=True))
    try:
        t, q, dq, tau = r.state()
        for i, j in enumerate(r.names):
            print(f"  {j:>24} = {r.motor_names[i]:<6} {q[i]:+8.3f} rad  [{r.lower[i]:+.3f}, {r.upper[i]:+.3f}]  "
                  f"{dq[i]:+6.2f} rad/s  {tau[i]:+6.2f} N m")
        if a.hold > 0:
            r.apply(q, np.zeros_like(q), np.zeros_like(q), r.kp, r.kd)
            end = time.monotonic() + a.hold
            while time.monotonic() < end and r.stopped is None:
                r.step()
                time.sleep(r.dt)
            t, q2, *_ = r.state()
            print(f"held {a.hold:g} s: moved at most {np.max(np.abs(q2 - q)):.4f} rad"
                  + (f"; stopped: {r.stopped}" if r.stopped else ""))
    finally:
        r.close()
    return 1 if r.stopped else 0


if __name__ == "__main__":
    sys.exit(main())
