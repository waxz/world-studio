"""Step 4, the actuator: a PD controller on the encoder's angle, a DC motor's torque-speed limit and a torque delay.
numpy only: the simulator's worker runs it in its own venv, and the studio uses it to explain a run.

This is PACE's PaceDCMotor (Isaac Lab's DCMotor with an encoder bias and a delay on the torque), the "pd_dc_motor"
actuator; tests/test_dryrun.py checks it against Isaac Lab's own class when Isaac Lab is installed:

    q_enc = q + enc_offset                                  the angle the encoder reports
    tau_pd = kp (q* - q_enc) + kd (dq* - dq) + tau_ff       "computed" torque (dq* = 0, tau_ff = 0: PACE's)
    v = clip(dq, +-v_max (1 + effort/sat))                  where the line meets the effort limit
    tau_max = min(sat (1 - v/v_max), effort)                the DC motor's four-quadrant torque-speed line, capped
    tau_min = max(sat (-1 - v/v_max), -effort)              at the effort limit (sat = inf: a flat +-effort)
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
        """(lowest, highest) torque at this speed: Isaac Lab's DCMotor._clip_effort (the same in Isaac Lab 2 and 3).
        The speed is first clipped to where the line meets the effort limit, so beyond the no-load speed the motor
        brakes (the upper bound goes negative, down to -effort); without a stall torque, a flat +-effort
        (IdealPDActuator)."""
        flat = ~np.isfinite(self.sat)
        sat = np.where(flat, 1.0, self.sat)
        v = np.clip(dq, -self.vmax * (1 + self.effort / sat), self.vmax * (1 + self.effort / sat))
        hi = np.minimum(sat * (1.0 - v / self.vmax), self.effort)
        lo = np.maximum(sat * (-1.0 - v / self.vmax), -self.effort)
        return np.where(flat, -self.effort, lo), np.where(flat, self.effort, hi)

    def __call__(self, target: np.ndarray, q: np.ndarray, dq: np.ndarray, dq_target=None, tau_ff=None, kp=None,
                 kd=None) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
        """(tau_pd, tau_clip, tau): before the limits, after them, after the delay. dq_target (velocity target),
        tau_ff (feed-forward torque), kp and kd (this step's gains, else the actuator's) as a low-level joint command
        carries them (q*, dq*, kp, kd, tau)."""
        kp = self.kp if kp is None else kp
        kd = self.kd if kd is None else kd
        tau_pd = kp * (target - (q + self.enc_offset)) + kd * ((0.0 if dq_target is None else dq_target) - dq)
        if tau_ff is not None:
            tau_pd = tau_pd + tau_ff
        lo, hi = self.limits(dq)
        tau_clip = np.clip(tau_pd, lo, hi)
        if not self.buf:  # Isaac Lab's DelayBuffer: the first value fills the history
            self.buf = [tau_clip.copy()] * (self.delay + 1)
        else:
            self.buf = self.buf[1:] + [tau_clip.copy()]
        return tau_pd, tau_clip, self.buf[0]
