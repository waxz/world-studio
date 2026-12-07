"""The safety monitor every tick of a run goes through (studio/dryrun/sequence.py), on the real robot and in the
simulator alike. numpy only: the simulator's worker runs it too.

It looks at the state measured before a tick and the command about to be sent, all in the controller's frame (the
encoder's angle: targets and angles compare directly):

  nan            a measured value is not a number
  joint_limit    a measured angle within `position_margin` of a real joint limit
  command_limit  a target beyond a real limit less the margin
  tracking       |target - angle| above max_tracking_error while the PD holds a position (kp > 0; not while the
                 joints are released at the end)
  speed          |speed| above max_speed
  torque         |torque| (the last measured or applied) above max_torque
  target_step    a target this far from the last one: a jump in the command
  watchdog       no new state from the robot for `watchdog` s (the robot's own timestamp, when it sends one)

Every trip is kept (the first per kind and joint). With `enforce` the first one stops the run: the loop sends the
damping command (kp = 0, kd = damping) and ends. In the simulator, without it, the trips say where the robot would
have stopped.
"""

from __future__ import annotations

import numpy as np

KINDS = ["nan", "joint_limit", "command_limit", "tracking", "speed", "torque", "target_step", "watchdog"]


def _vec(x, n, default=np.inf) -> np.ndarray:
    if x is None:
        return np.full(n, default)
    return np.broadcast_to(np.asarray(x, float), (n,)).copy()


class Monitor:
    def __init__(self, cfg: dict, joints: list[str], dt: float):
        """cfg: lower, upper (the controller's frame, +-inf where no real stop), position_margin, max_tracking_error,
        max_speed, max_torque, max_target_step, watchdog (s), enforce (bool)."""
        n = len(joints)
        self.names, self.dt = list(joints), dt
        self.lower = _vec(cfg.get("lower"), n, -np.inf)
        self.upper = _vec(cfg.get("upper"), n, np.inf)
        self.margin = float(cfg.get("position_margin", 0.02))
        self.track = _vec(cfg.get("max_tracking_error"), n)
        self.speed = _vec(cfg.get("max_speed"), n)
        self.torque = _vec(cfg.get("max_torque"), n)
        self.step = _vec(cfg.get("max_target_step"), n)
        self.watchdog = cfg.get("watchdog")
        self.enforce = bool(cfg.get("enforce", False))
        self.trips: list[dict] = []
        self._seen: set[tuple[str, str]] = set()
        self._last = None

    def config(self) -> dict:
        f = lambda x: [None if not np.isfinite(v) else float(v) for v in x]  # noqa: E731
        return {"lower": f(self.lower), "upper": f(self.upper), "position_margin": self.margin,
                "max_tracking_error": f(self.track), "max_speed": f(self.speed), "max_torque": f(self.torque),
                "max_target_step": f(self.step), "watchdog": self.watchdog, "enforce": self.enforce}

    def check(self, k: int, t: float, phase: str, state: dict, cmd: dict) -> list[dict]:
        """The trips of this tick (new ones only: a kind and joint trips once)."""
        q, dq = np.asarray(state["q_enc"], float), np.asarray(state["dq"], float)
        tau = state.get("tau")
        target = np.asarray(cmd["q"], float)
        kp = np.broadcast_to(np.asarray(cmd["kp"], float), q.shape)
        out = []

        def trip(kind, mask, value, limit, text):
            for i in np.where(mask)[0]:
                key = (kind, self.names[i] if i >= 0 else "")
                if key in self._seen:
                    continue
                self._seen.add(key)
                out.append({"kind": kind, "joint": self.names[i], "step": k, "t": t, "phase": phase,
                            "value": float(value[i]), "limit": float(limit[i]), "text": text(i)})

        n = self.names
        fin = np.isfinite(self.lower) & np.isfinite(self.upper)
        mid = np.where(fin, (np.where(fin, self.lower, 0) + np.where(fin, self.upper, 0)) / 2, 0.0)
        bad = ~(np.isfinite(q) & np.isfinite(dq))
        trip("nan", bad, np.where(bad, 0.0, 0.0), np.zeros_like(q), lambda i: f"{n[i]}: the state is not a number")
        if not bad.any():
            near = (q < self.lower + self.margin) | (q > self.upper - self.margin)
            trip("joint_limit", near, q, np.where(q > mid, self.upper, self.lower),
                 lambda i: f"{n[i]} at {q[i]:+.3f} rad, within {self.margin} of its stop "
                           f"({self.lower[i]:+.3f}..{self.upper[i]:+.3f})")
            err = np.abs(target - q)
            holding = (kp > 0) & (phase != "release")  # let go on purpose: the angle may leave the target
            trip("tracking", holding & (err > self.track), err, self.track,
                 lambda i: f"{n[i]} {err[i]:.3f} rad from its target (allowed {self.track[i]:g})")
            trip("speed", np.abs(dq) > self.speed, np.abs(dq), self.speed,
                 lambda i: f"{n[i]} at {abs(dq[i]):.2f} rad/s (allowed {self.speed[i]:g})")
            if tau is not None:
                tau = np.asarray(tau, float)
                trip("torque", np.abs(tau) > self.torque, np.abs(tau), self.torque,
                     lambda i: f"{n[i]} at {abs(tau[i]):.1f} N m (allowed {self.torque[i]:g})")
        beyond = (target < self.lower + self.margin) | (target > self.upper - self.margin)
        trip("command_limit", beyond, target, np.where(target > mid, self.upper, self.lower),
             lambda i: f"{n[i]} commanded to {target[i]:+.3f} rad (limits {self.lower[i]:+.3f}..{self.upper[i]:+.3f}, "
                       f"margin {self.margin})")
        if self._last is not None:
            jump = np.abs(target - self._last)
            trip("target_step", jump > self.step, jump, self.step,
                 lambda i: f"{n[i]}'s target jumps {jump[i]:.3f} rad in one step (allowed {self.step[i]:g})")
        self._last = target
        age = state.get("age")
        if self.watchdog is not None and age is not None and age > self.watchdog:
            key = ("watchdog", "")
            if key not in self._seen:
                self._seen.add(key)
                out.append({"kind": "watchdog", "joint": "", "step": k, "t": t, "phase": phase, "value": float(age),
                            "limit": float(self.watchdog),
                            "text": f"no new state from the robot for {age * 1e3:.0f} ms (allowed {self.watchdog * 1e3:.0f})"})
        self.trips += out
        return out
