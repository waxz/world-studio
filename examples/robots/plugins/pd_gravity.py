"""An example joint controller for the simulator runner (robotnode/plugins.py): the torque each physics step is a PD on
the command plus the command's feed-forward torque; without one, Pinocchio's gravity torque at the measured angles.

    runner:
      joint_controller: plugins/pd_gravity.py:PDGravity

The gains: the command's kp, kd; where it has none (NaN), the actuator's (runner.actuator). Before the first command
it holds the angles it started at.

A torque law runs explicitly, one physics step at a time: a PD is stable only while kd dt / I < 2 (I: the joint's
inertia with its armature). Light joints need their drives' armature (runner.actuator.armature; the UR5e's last
wrist spins off without it); the runner warns at the start when a joint is over 1.
"""

from __future__ import annotations

import numpy as np


class PDGravity:
    def __init__(self, cfg, names):
        from robotnode.control.kinematics import Kinematics
        from robotnode.runner.mujoco import actuator

        a = actuator(cfg)
        self.kp0, self.kd0 = np.asarray(a["kp"], float), np.asarray(a["kd"], float)
        self.kin = Kinematics(cfg.robot.urdf, list(names), cfg.robot.tip or list(names)[-1])
        self.hold = None

    def reset(self) -> None:
        self.hold = None

    def __call__(self, t, q, dq, cmd):
        q, dq = np.asarray(q, float), np.asarray(dq, float)
        if self.hold is None:
            self.hold = q.copy()
        if cmd is None:
            q_t, dq_t, ff, kp, kd = self.hold, np.zeros_like(q), None, self.kp0, self.kd0
        else:
            q_t = np.where(np.isfinite(cmd.q), cmd.q, q)
            dq_t = np.where(np.isfinite(cmd.dq), cmd.dq, 0.0)
            ff = cmd.tau_ff if np.all(np.isfinite(cmd.tau_ff)) else None
            kp = np.where(np.isfinite(cmd.kp), cmd.kp, self.kp0)
            kd = np.where(np.isfinite(cmd.kd), cmd.kd, self.kd0)
        if ff is None:
            ff = self.kin.inverse_dynamics(q, np.zeros_like(q), np.zeros_like(q))  # gravity
        return kp * (q_t - q) + kd * (dq_t - dq) + ff
