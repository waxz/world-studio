"""Step 4, the actuator: a PD controller on the encoder's angle, a DC motor's torque-speed limit and a torque delay.
numpy only: the simulator's worker runs it in its own venv, and the studio uses it to explain a run.

This is PACE's PaceDCMotor (Isaac Lab's DCMotor with an encoder bias and a delay on the torque):

    q_enc = q + enc_offset                                  the angle the encoder reports
    tau_pd = kp (q* - q_enc) - kd dq                        "computed" torque
    tau_max = clip(sat (1 - dq/v_max), 0, effort)            the DC motor's torque-speed line, capped at the effort
    tau_min = clip(sat (-1 - dq/v_max), -effort, 0)          limit (sat = inf: a flat +-effort)
    tau_clip = clip(tau_pd, tau_min, tau_max)               "applied" torque
    tau = tau_clip from delay_steps steps ago               what the joint gets (the first value until the buffer fills)

The joint's own armature, viscous damping and Coulomb friction are not here: the simulator applies them.

Bias conventions (PACE): "released" fits put the simulated angle at the encoder's angle + bias (enc_offset = -bias,
and the angle the encoder records is q - bias); "q_plus_bias" fits have the encoder read q + bias (enc_offset = +bias)
and record the simulated angle itself.
"""

from __future__ import annotations

import numpy as np


def frames(bias: np.ndarray, convention: str) -> tuple[np.ndarray, np.ndarray]:
    """(enc_offset, shift): encoder angle = q + enc_offset; recorded angle = q - shift (q: the simulated angle)."""
    bias = np.asarray(bias, float)
    if convention == "released":
        return -bias, bias
    if convention == "q_plus_bias":
        return bias, np.zeros_like(bias)
    raise ValueError(f"unknown bias convention {convention!r}")


class DCMotorPD:
    def __init__(self, kp, kd, effort_limit, saturation, velocity_limit, delay_steps: int = 0, enc_offset=0.0):
        self.kp, self.kd = np.asarray(kp, float), np.asarray(kd, float)
        self.effort = np.asarray(effort_limit, float)
        self.sat = np.asarray(saturation, float)
        self.vmax = np.asarray(velocity_limit, float)
        self.enc_offset = np.asarray(enc_offset, float)
        self.delay = int(delay_steps)
        self.buf: list[np.ndarray] = []

    def reset(self) -> None:
        self.buf = []

    def limits(self, dq: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
        with np.errstate(invalid="ignore"):  # sat = inf: inf * (1 - v/vmax) is inf, or nan when v = vmax
            hi = self.sat * (1.0 - dq / self.vmax)
            lo = self.sat * (-1.0 - dq / self.vmax)
        hi = np.where(np.isfinite(self.sat), hi, self.effort)
        lo = np.where(np.isfinite(self.sat), lo, -self.effort)
        return np.clip(lo, -self.effort, 0.0), np.clip(hi, 0.0, self.effort)

    def __call__(self, target: np.ndarray, q: np.ndarray, dq: np.ndarray) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
        """(tau_pd, tau_clip, tau): before the limits, after them, after the delay."""
        tau_pd = self.kp * (target - (q + self.enc_offset)) - self.kd * dq
        lo, hi = self.limits(dq)
        tau_clip = np.clip(tau_pd, lo, hi)
        if not self.buf:  # Isaac Lab's DelayBuffer: the first value fills the history
            self.buf = [tau_clip.copy()] * (self.delay + 1)
        else:
            self.buf = self.buf[1:] + [tau_clip.copy()]
        return tau_pd, tau_clip, self.buf[0]
