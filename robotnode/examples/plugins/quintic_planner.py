"""An example planner for the teleop controller (robotnode/plugins.py): the joints to the target on one quintic
polynomial each, all ending together, from the speed and acceleration they have now (no jump), at rest at the end.

    controller:
      planners: {quintic: plugins/quintic_planner.py:QuinticPlanner}
      path: quintic            # or choose it per target (the studio's planner switch, a target's meta.path)

The duration: the slowest joint's, so that no joint goes over max_speed or max_acc (a rest-to-rest quintic peaks at
15/8 d/T in speed and 10/sqrt(3) d/T^2 in acceleration; the start's own speed and acceleration add to it).
"""

from __future__ import annotations

import numpy as np


class QuinticPlanner:
    def __init__(self, cfg, kin):
        self.cfg, self.kin = cfg, kin
        self.vmax, self.amax = cfg.controller.max_speed, cfg.controller.max_acc
        self.coef = None
        self.T = self.t = 0.0
        self.goal = None
        self.message = ""

    def start(self, q, v, a, target) -> None:
        q, v, a = (np.asarray(x, float) for x in (q, v, a))
        if "joints" in target:
            goal = np.asarray(target["joints"], float)
        else:
            goal, _, _ = self.kin(target["frame"]).ik(target["pos"], target["R"], q0=q)
        d = np.abs(goal - q)
        T = max(float(np.max(15.0 / 8.0 * d / self.vmax)), float(np.max(np.sqrt(10.0 / np.sqrt(3.0) * d / self.amax))),
                float(np.max(np.abs(v))) / self.amax * 2.0, 0.05)
        # q(s) = c0 + c1 s + ... + c5 s^5 per joint, with q, v, a at s = 0 and goal, 0, 0 at s = T
        A = np.array([[T ** 3, T ** 4, T ** 5], [3 * T ** 2, 4 * T ** 3, 5 * T ** 4], [6 * T, 12 * T ** 2, 20 * T ** 3]])
        rhs = np.stack([goal - (q + v * T + a * T * T / 2), -(v + a * T), -a])
        c345 = np.linalg.solve(A, rhs)
        self.coef = np.stack([q, v, a / 2, *c345])
        self.T, self.t, self.goal = T, 0.0, goal
        self.message = f"quintic: {T:.2f} s"

    def step(self, dt: float):
        self.t = min(self.t + dt, self.T)
        s, c = self.t, self.coef
        q = sum(c[k] * s ** k for k in range(6))
        v = sum(k * c[k] * s ** (k - 1) for k in range(1, 6))
        a = sum(k * (k - 1) * c[k] * s ** (k - 2) for k in range(2, 6))
        if self.t >= self.T:
            return self.goal.copy(), np.zeros_like(q), np.zeros_like(q)
        return q, v, a

    @property
    def done(self) -> bool:
        return self.coef is not None and self.t >= self.T
