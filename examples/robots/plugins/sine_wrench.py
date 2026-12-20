"""An example control law that writes the drive's MIT command itself (robotnode/plugins.py; see admittance.py for the interface): the tool
held by a spring and damper at the planner's pose, with a sinusoidal force added along one axis: a probing or palpation motion, or a
vibration test, with the torque going straight through the MIT command's tau_ff (kp 0, a little joint damping).

    F = K (x_planner - x) - D v + A sin(2 pi f t) e_axis        tau_ff = g(q) + J^T F       kp = 0, kd = joint_damping

    controller:
      compliance: {sine_wrench: plugins/sine_wrench.py:SineWrench}
"""

from __future__ import annotations

import numpy as np


class SineWrench:
    label = "Sine force"
    needs = "mit"   # it writes torque (tau_ff, kp 0): a drive that takes the whole MIT command
    help = ("The tool is held softly at its target and pushed with a sinusoidal force along one axis (0 x, 1 y, 2 z): palpation, "
            "a vibration test. Torque goes out through the drive's tau_ff; keep the amplitude small.")
    params = {
        "amplitude": {"default": 3.0, "unit": "N", "help": "the sine's peak force"},
        "frequency": {"default": 1.0, "unit": "Hz", "help": "how fast it pushes"},
        "axis": {"default": 2, "unit": "0 x · 1 y · 2 z", "help": "the base-frame axis the force acts along"},
        "stiffness": {"default": 300.0, "unit": "N/m", "help": "the spring holding the tool at its target"},
        "damping": {"default": 40.0, "unit": "N·s/m", "help": "damping on the tool's speed"},
        "joint_damping": {"default": 1.0, "unit": "N·m·s/rad", "help": "the drive's kd, for stability"},
    }

    def __init__(self, cfg, kin):
        self.kin = kin(cfg.robot.tip)
        self.n = len(cfg.robot.joints)
        self.p = {k: v["default"] for k, v in self.params.items()}
        self.t0 = None
        self.info = {}

    def set(self, params: dict) -> None:
        p = {**self.p, **{k: float(v) for k, v in params.items()}}
        if int(p["axis"]) not in (0, 1, 2) or p["frequency"] < 0 or p["amplitude"] < 0 or p["damping"] <= 0 or p["stiffness"] < 0:
            raise ValueError("sine_wrench: axis 0, 1 or 2; frequency and amplitude not below 0; damping above 0")
        self.p = p

    def reset(self) -> None:
        self.t0 = None

    def step(self, t, dt, state, cmd, lam):
        p, q, dq = self.p, state["q"], state["dq"]
        self.t0 = t if self.t0 is None else self.t0
        x, _ = self.kin.tip_pose(q)
        xr, _ = self.kin.tip_pose(np.asarray(cmd["q"], float))
        J = self.kin.jacobian(q)[:3]
        F = p["stiffness"] * (xr - x) - p["damping"] * (J @ dq)
        F[int(p["axis"])] += p["amplitude"] * np.sin(2 * np.pi * p["frequency"] * (t - self.t0)) * lam
        g = self.kin.inverse_dynamics(q, np.zeros(self.n), np.zeros(self.n))
        out = dict(cmd)
        out.update(dq=np.zeros(self.n), kp=(1 - lam) * np.nan_to_num(np.asarray(cmd["kp"], float)),
                   kd=(1 - lam) * np.nan_to_num(np.asarray(cmd["kd"], float)) + lam * p["joint_damping"],
                   tau_ff=(1 - lam) * np.asarray(cmd["tau_ff"] if cmd.get("tau_ff") is not None else np.zeros(self.n), float) + lam * (g + J.T @ F))
        self.info = {"force": [*F, 0.0, 0.0, 0.0], "error": [*(xr - x), 0.0, 0.0, 0.0]}
        return out
