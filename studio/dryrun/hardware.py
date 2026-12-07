"""A run on the real robot, for the analysis: its recording in the simulator's arrays (analyze.check). The robot
itself is driven by the standalone package (dryrun/src/dryrun/backends)."""

from __future__ import annotations

import numpy as np

from dryrun.actuator import DCMotorPD


def as_sim(out: dict, act: dict) -> dict:
    """A recording on the robot in the simulator's arrays, for analyze.check: the PD torque from the commands and the
    measured state, the motor's limits (actuator.py), the measured torque as the torque; no friction, stop or contact
    torques (not measured); the speed after a step: the next sample's."""

    q, dq = out["q"], out["dq"]
    tau_pd = out["kp"] * (out["target"] - out["q_enc"]) + out["kd"] * (out["dq_target"] - dq) + out["tau_ff"]
    motor = DCMotorPD(act["kp"], act["kd"], act["effort_limit"], act["saturation"], act["velocity_limit"])
    lo, hi = motor.limits(dq)
    tau_clip = np.clip(tau_pd, lo, hi)
    tau = out["tau"] if np.isfinite(out["tau"]).any() else tau_clip
    z = np.zeros_like(q)
    sim = dict(out)
    sim.update({"q_sim": q, "tau_pd": tau_pd, "tau_clip": tau_clip, "tau": tau, "friction": z, "limit": z,
                "contact": np.zeros(len(q)), "dq_next": np.vstack([dq[1:], dq[-1:]]) if len(dq) else dq,
                "contacts": [], "blew_up": None,
                "info": {"simulator": "hardware", "friction_in_solver": True, "measured_torque": bool(np.isfinite(out["tau"]).any())}})
    return sim


