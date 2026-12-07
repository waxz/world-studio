"""The runner's loop, the same for a simulator and (later) the real robot: each step the newest command is applied, the
robot steps, and every `publish_every` steps its state goes out.

A command's parts, per joint: the target angle and speed, a feed-forward torque, the gains. Missing (NaN): no target
angle means no position term; no speed, 0; no torque, 0; no gains, the runner's (config runner.kp, kd). Before the
first command, and when commands stop for `command_timeout` s (wall time), the robot is held where it is with the
runner's gains.

A robot (a backend) has: names, dt, state() -> (t, q, dq, tau), apply(q, dq, tau_ff, kp, kd), step(), close().
"""

from __future__ import annotations

import time

import numpy as np

from robotnode.config import Config


class Runner:
    def __init__(self, cfg: Config, robot, bus=None, log=print):
        from robotnode.link import RobotSide

        self.cfg, self.robot, self.log = cfg, robot, log
        self.side = RobotSide(cfg, bus)
        self.kp, self.kd = cfg.runner.kp, cfg.runner.kd
        self.k = 0
        self.cmd = None
        self.cmd_at = None  # wall time the newest command came
        self.hold_q = None
        self.held = False
        self.commands = 0

    def _target(self, q: np.ndarray):
        now = time.monotonic()
        c = self.side.command()
        if c is not None:
            self.cmd, self.cmd_at, self.held = c, now, False
            self.commands += 1
        stale = self.cmd is None or now - self.cmd_at > self.cfg.runner.command_timeout
        if stale:
            if not self.held:
                self.hold_q, self.held = q.copy(), True
                if self.cmd is not None:
                    self.log(f"[runner] no command for {self.cfg.runner.command_timeout:g} s: holding where it is")
            return self.hold_q, np.zeros_like(q), np.zeros_like(q), self.kp, self.kd
        c = self.cmd
        fill = lambda a, d: np.where(np.isfinite(a), a, d)  # noqa: E731
        return c.q, fill(c.dq, 0.0), fill(c.tau_ff, 0.0), fill(c.kp, self.kp), fill(c.kd, self.kd)

    def tick(self) -> None:
        t, q, dq, tau = self.robot.state()
        if self.k % self.cfg.runner.publish_every == 0:
            self.side.publish(t, q, dq, tau)
        self.robot.apply(*self._target(q))
        self.robot.step()
        self.k += 1

    def run(self, duration: float | None = None, poll=None, stop=None) -> None:
        """Steps until `duration` s of the robot's time (None: the config's; still None: until stop() is true or
        Ctrl-C). Paced to the wall clock at runner.speed (0: as fast as it goes). poll(): called after every step
        (a controller in the same process)."""
        duration = self.cfg.runner.duration if duration is None else duration
        speed, dt = self.cfg.runner.speed, self.robot.dt
        wall0, k0 = time.monotonic(), self.k
        try:
            while duration is None or (self.k - k0) * dt < duration - 1e-12:
                self.tick()
                if poll is not None:
                    poll()
                if stop is not None and stop():
                    break
                if speed > 0:
                    wait = wall0 + (self.k - k0) * dt / speed - time.monotonic()
                    if wait > 0:
                        time.sleep(wait)
        except KeyboardInterrupt:
            self.log("[runner] stopped")
        t, q, dq, tau = self.robot.state()
        self.side.publish(t, q, dq, tau)
