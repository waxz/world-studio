"""An example control law for the teleop controller's compliance modes (robotnode/plugins.py, control/compliance.py): translational
ADMITTANCE control. A stiff position-controlled arm is made to give way to a force: the force on the tool is estimated from the joints'
torque (no force sensor), a virtual mass, damper and spring turn it into an offset, and the offset is added to the planner's pose:

    M a = F - D v - K x         x: the offset of the tool from where the planner puts it (m)       F: the estimated force (N)
    q* = q_planner + J^+ x      dq* = dq_planner + J^+ v                the drive's own PD (the config's gains) does the rest

    controller:
      compliance: {admittance: plugins/admittance.py:Admittance}

The force estimate is quasi-static: a joint's applied torque tau and the gravity torque g(q) satisfy tau + J^T F = g, so F = pinv(J^T)(g - tau)
(inertial and friction torques are left out: it is good for pushes slower than the arm's own motion, and a dead band hides its noise).
Use it on an arm whose drives hold position well (a high kp); an impedance mode (kp 0, torque by J^T F) is the choice when they do not.

Interface (what a law is): `label`, `help`, `needs` ("pd": a position setpoint is enough; "mit": kp, kd, torque each cycle: the
default), `params` (name -> default, unit, help: the Control panel shows them), set(params), reset(),
step(t, dt, state, cmd, lam) -> the command {q, dq, tau_ff, kp, kd} the drive takes (MIT: tau = kp (q* - q) + kd (dq* - dq) + tau_ff),
`info` (optional: force [6], error [6], note). state: the measured q, dq, tau; cmd: what position control would send; lam: 0..1, the ramp
in. The drive may be a PD drive or an MIT drive: the command is the same.
"""

from __future__ import annotations

import numpy as np


class Admittance:
    label = "Admittance"
    needs = "pd"   # it moves the position setpoint: a PD drive follows it (a law that writes torque says "mit")
    help = ("The arm yields to a push: the tool's force is estimated from the joint torques and turned into a motion by a virtual mass, "
            "damper and spring. Lower the stiffness and damping for a lighter touch; the dead band hides torque noise.")
    params = {
        "mass": {"default": 2.0, "unit": "kg", "help": "virtual mass: the larger, the slower it responds"},
        "damping": {"default": 60.0, "unit": "N·s/m", "help": "virtual damper: the speed a steady push gives (F / D)"},
        "stiffness": {"default": 150.0, "unit": "N/m", "help": "virtual spring back to the planner's pose (0: it stays where pushed)"},
        "deadband": {"default": 1.5, "unit": "N", "help": "forces under this are ignored"},
        "max_offset": {"default": 0.08, "unit": "m", "help": "the offset is limited to this"},
        "filter": {"default": 0.05, "unit": "s", "help": "the force estimate's low-pass time constant"},
    }

    def __init__(self, cfg, kin):
        self.cfg, self.kin = cfg, kin(cfg.robot.tip)
        self.n = len(cfg.robot.joints)
        self.p = {k: v["default"] for k, v in self.params.items()}
        self.reset()

    def set(self, params: dict) -> None:
        p = {**self.p, **{k: float(v) for k, v in params.items()}}
        if p["mass"] <= 0 or p["damping"] <= 0 or p["stiffness"] < 0 or p["deadband"] < 0 or p["max_offset"] <= 0 or p["filter"] < 0:
            raise ValueError("admittance: mass and damping above 0; stiffness, dead band and filter not below 0; max_offset above 0")
        self.p = p

    def reset(self) -> None:
        self.x = np.zeros(3)
        self.v = np.zeros(3)
        self.F = np.zeros(3)
        self.info = {}

    def step(self, t, dt, state, cmd, lam):
        p, q, tau = self.p, state["q"], state["tau"]
        qr = np.asarray(cmd["q"], float)
        if tau is None or dt <= 0:
            return cmd
        g = self.kin.inverse_dynamics(q, np.zeros(self.n), np.zeros(self.n))
        F = np.linalg.pinv(self.kin.jacobian(q)[:3].T) @ (g - tau)        # tau + J^T F = g
        a = 1.0 if p["filter"] <= 0 else 1.0 - np.exp(-dt / p["filter"])
        self.F += a * (F - self.F)
        f = self.F * max(0.0, 1.0 - p["deadband"] / max(float(np.linalg.norm(self.F)), 1e-9))   # a dead band: the part over it
        acc = (f - p["damping"] * self.v - p["stiffness"] * self.x) / p["mass"]
        self.v += acc * dt
        self.x += self.v * dt
        n = float(np.linalg.norm(self.x))
        if n > p["max_offset"]:
            self.x *= p["max_offset"] / n
            self.v *= 0.0
        Jp = np.linalg.pinv(self.kin.jacobian(qr)[:3], rcond=1e-3)
        out = dict(cmd)
        out["q"] = qr + lam * (Jp @ self.x)
        out["dq"] = np.asarray(cmd["dq"], float) + lam * (Jp @ self.v)
        self.info = {"force": [*self.F, 0.0, 0.0, 0.0], "error": [*self.x, 0.0, 0.0, 0.0],
                     "note": f"offset {1000 * float(np.linalg.norm(self.x)):.0f} mm"}
        return out
