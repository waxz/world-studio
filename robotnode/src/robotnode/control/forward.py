"""A forward task: joint commands of your own program passed on to the runner, through a simple guard.

The controller's other tasks plan (IK, the joint and line S-curves, replays); this one does not: your program streams
joint commands on link.forward (linkmsg JointCommand: q, and dq, tau_ff, kp, kd where it has them, at its own rate) and
the controller sends each on, every control step, after the guard:

  refused   a frame with an angle that is not a number, or older than `timeout` when it comes: dropped (counted, said)
  range     an angle outside the joint's range (the URDF's, `margin` inside it): clipped to it
  speed     a step from the command before larger than max_speed x dt: rate-limited (a jump becomes a ramp at
            max_speed); the speed sent is clipped to max_speed too
  stale     no new frame for `timeout` s: the arm held where the last command left it (phase wait), until frames come
  fill      no tau_ff in the frame: inverse dynamics at the command (controller.feedforward); no gains: the controller's

Params (the task's): timeout (s, default 0.1), max_speed (rad/s, a number or one a joint; default controller.max_speed),
margin (rad, default 0). The runner keeps its own checks (the collision check; on the real robot each motor's safety
guard and watchdog).

    from robotnode.link import JointStream
    s = JointStream(cfg)                  # starts a forward task (TaskClient) and writes on link.forward
    s.send(q)                             # (dq=, tau_ff=, kp=, kd= too), at your rate
    s.stop()                              # the task stopped: the arm brought to rest and held

    python -m robotnode stream CONFIG --csv FILE   # a CSV (t, then a column a joint) streamed in real time
"""

from __future__ import annotations

import time

import numpy as np


class Forward:
    def __init__(self, cfg, kin, reader, order, params: dict, log=print):
        c = cfg.controller
        n = len(cfg.robot.joints)
        self.names = list(cfg.robot.joints)
        self.reader, self.order, self.log = reader, order, log
        self.timeout = float(params.get("timeout", 0.1))
        if not self.timeout > 0:
            raise ValueError("forward: timeout > 0 s")
        ms = params.get("max_speed", c.max_speed)
        self.max_speed = np.broadcast_to(np.asarray(ms, float), (n,)).copy()
        if self.max_speed.shape != (n,) or not np.all(self.max_speed > 0):
            raise ValueError(f"forward: max_speed > 0, a number or {n} (one a joint)")
        margin = float(params.get("margin", 0.0))
        self.lower, self.upper = kin.lower + margin, kin.upper - margin
        if np.any(self.lower >= self.upper):
            raise ValueError("forward: margin larger than a joint's half range")
        self.period = 1.0 / c.rate
        self.want = None  # the newest frame passed: (q, dq, tau_ff, kp, kd)
        self.got = None  # when it came (monotonic)
        self.frames = self.refused = self.old = 0
        self.notes: dict[str, float] = {}  # what the guard did lately -> when (said for a second)
        self._flush()

    def _flush(self) -> None:
        """A frame left on the topic from before the task is not a command for it."""
        self.reader.latest()

    def _note(self, text: str) -> None:
        if text not in self.notes:
            self.log(f"[forward] {text}")
        self.notes[text] = time.monotonic()

    def message(self) -> str:
        now = time.monotonic()
        self.notes = {k: t for k, t in self.notes.items() if now - t < 1.0}
        return "; ".join(self.notes) or f"forwarding: {self.frames} frames"

    def _read(self) -> None:
        f = self.reader.latest()
        if f is None:
            return
        if time.time() - f.wall > self.timeout:
            self.old += 1
            self._note(f"frames older than {self.timeout:g} s dropped")
            return
        take = lambda k: self.order.take(f, k)  # noqa: E731
        q = take("q")
        if q.shape != (len(self.names),) or not np.all(np.isfinite(q)):
            self.refused += 1
            self._note("a frame refused: every joint needs an angle")
            return
        self.want = (q, take("dq"), take("tau_ff"), take("kp"), take("kd"))
        self.got = time.monotonic()
        self.frames += 1

    def step(self, q_cmd: np.ndarray, dt: float):
        """(q, dq, tau_ff or None where to fill, kp, kd, phase) for this step, from the command before (q_cmd)."""
        self._read()
        n = len(self.names)
        nan = np.full(n, np.nan)
        if self.want is None or time.monotonic() - self.got > self.timeout:
            if self.want is not None:
                self._note(f"no frame for {self.timeout:g} s: held")
            return q_cmd.copy(), np.zeros(n), nan, nan, nan, "wait"
        q, dq, tau, kp, kd = self.want
        goal = np.clip(q, self.lower, self.upper)
        clipped = [self.names[i] for i in np.flatnonzero(goal != q)]
        if clipped:
            self._note(f"clipped to the range: {', '.join(clipped)}")
        h = max(dt, self.period)
        lim = self.max_speed * h
        step = np.clip(goal - q_cmd, -lim, lim)
        limited = not np.allclose(step, goal - q_cmd, atol=1e-12)
        q_out = q_cmd + step
        if limited:
            self._note("rate-limited to max_speed")
            dq_out = step / h
        else:
            dq_out = np.clip(np.where(np.isfinite(dq), dq, 0.0), -self.max_speed, self.max_speed)
        return q_out, dq_out, tau, kp, kd, "move"
