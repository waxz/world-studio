"""A person (or any soft body) touching the arm, as a force computed here and applied in the simulation step: no geometry, no contact solver.

A simulator's own contact is made to keep bodies apart: its stiffness follows the masses and the time step, not the tissue, and two shapes that already overlap are
thrown apart. Here the body is a mass on a line behind a spring, the picture of ISO/TS 15066 (Annex A), and only its force goes to the simulator:

    depth   d  = x_body - x_arm            along u, the direction the arm is pushed; it starts at -gap (0: just touching), so never overlapping
    force   F  = k d (1 + loss d')         on the arm along +u and on the body along -u; never pulling. loss 0: elastic (the most force on a second impact);
                                           above 0: a Hunt-Crossley damper, which is zero at first touch, so the force has no jump
    body    m x_body'' = press - F         m None: it cannot move (trapped against a table); press: a steady push from behind (N; a hand pushing)

A stiff body meets the arm for a few milliseconds, two or three simulation steps. Given the arm's apparent mass along u (1 / (a M^-1 a), a = J^T u), the contact is
solved inside the step in small steps, both masses moving, and its mean force goes to the simulator: the right impulse at a coarse step. Without the mass the force of the
step's start is used (stable below phase 2: `check`), and the peak reads high at a coarse step. k and m: a hand is 75 N/mm and 0.6 kg (ISO/TS 15066). loss is NOT in the standard: 0 unless measured."""
from __future__ import annotations

import numpy as np

HAND = {"k": 75000.0, "m": 0.6}


class BodyContact:
    def __init__(self, k: float = HAND["k"], m: float | None = HAND["m"], loss: float = 0.0, press: float = 0.0, speed: float = 0.0, gap: float = 0.0):
        """speed: the body's own speed along u at the start (m/s; above 0: toward the arm)."""
        self.k, self.m = float(k), None if m is None else float(m)
        self.loss, self.press, self.v, self.gap = float(loss), float(press), float(speed), float(gap)
        vals = [self.k, self.loss, self.press, self.v, self.gap] + ([] if self.m is None else [self.m])
        if not np.all(np.isfinite(vals)) or self.k <= 0 or self.loss < 0 or self.press < 0 or self.gap < 0 or (self.m is not None and self.m <= 0):
            raise ValueError("contact: k and m above 0; loss, press and gap 0 or more")
        if self.m is None and (self.press or self.v):
            raise ValueError("contact: a trapped body (m: null) neither moves nor pushes: no press, no speed")
        self.x = None
        self.v0, self.arm = 0.0, None   # arm: where and how fast the solved step left the arm's point
        self.f = self.peak = self.depth = self.impulse = 0.0

    def _force(self, d: float, rate: float) -> float:
        return max(self.k * d * (1.0 + self.loss * rate), 0.0) if d > 0 else 0.0

    def step(self, x_arm: float, v_arm: float, dt: float, m_arm: float | None = None) -> float:
        """The force (N) on the arm along u for the step that starts now; x_arm, v_arm: the arm's point along u (m, m/s); m_arm: its apparent mass along u (kg)."""
        if self.x is None:
            self.x, self.v0 = x_arm - self.gap, v_arm
        if m_arm is not None:
            # (the simulators move a step at its END speed: half a step of the speed's change ahead of the true motion, taken back here)
            x, v = x_arm - 0.5 * dt * (v_arm - self.v0), float(v_arm)
            if self.arm is not None:
                # where the last step's small steps left it, plus what the arm's other forces did to its speed; drawn slowly to the simulator's place (0.1 s)
                mine = self.arm[0] + 0.5 * dt * (v - self.arm[1])
                x = mine + (x - mine) * min(dt / 0.1, 1.0)
            n = max(int(np.ceil(self.check(m_arm, dt)["phase"] / 0.05)), 1)
            h, total = dt / n, 0.0
            for i in range(n):
                x, self.x = x + 0.5 * h * v, self.x + 0.5 * h * self.v
                f = self._force(self.x - x, self.v - v)
                v += h * f / m_arm
                if self.m is not None:
                    self.v += h * (self.press - f) / self.m
                self.depth, self.peak, total = max(self.depth, self.x - x), max(self.peak, f), total + f
                x, self.x = x + 0.5 * h * v, self.x + 0.5 * h * self.v
            self.f, self.arm = total / n, (x, v)
            self.impulse += self.f * dt
            return self.f
        d = self.x - x_arm
        self.f = self._force(d, self.v - v_arm)
        if self.m is not None:
            self.v += dt * (self.press - self.f) / self.m
            self.x += dt * self.v
        self.depth, self.peak = max(self.depth, d), max(self.peak, self.f)
        self.impulse += self.f * dt
        return self.f

    def check(self, m_arm: float, dt: float) -> dict:
        """How well the step resolves the contact, for the arm's apparent mass along u: phase = w dt. Unstable at 2; the peak force reads high by about phase^2 / 8."""
        mu = 1.0 / (1.0 / m_arm + (0.0 if self.m is None else 1.0 / self.m))
        w = float(np.sqrt(self.k / mu)) * dt
        return {"phase": w, "stable": w < 2.0, "error_pct": 100.0 * (1.0 / np.sqrt(1.0 - w * w / 4.0) - 1.0) if w < 2.0 else None}
