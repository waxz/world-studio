"""The precheck: the command on the model alone (Pinocchio and Coal, no simulator): could the robot follow it?

Along the targets, as if the joints followed them exactly:
  - beyond the joint limits (the URDF's; placeholder limits are said to be placeholders);
  - commanded speed against the speed limit (the URDF's velocity, or the actuator's);
  - torque the motion needs: RNEA(q*, dq*, ddq*) + armature ddq* + damping dq* + friction sign(dq*), against the
    effort limit and the motor's torque-speed line;
  - clearance between the robot's own collision shapes (Coal).
A target that jumps (a step) needs an infinite torque here; the simulator then says what the PD controller makes of it.
"""

from __future__ import annotations

import numpy as np

from dryrun.actuator import DCMotorPD
from dryrun.commands import Command
from dryrun.analysis.model import RobotModel


def derivatives(x: np.ndarray, dt: float) -> tuple[np.ndarray, np.ndarray]:
    v = np.gradient(x, dt, axis=0)
    return v, np.gradient(v, dt, axis=0)


def precheck(cmd: Command, model: RobotModel, act: dict, gravity, checks, speed_limit: np.ndarray,
             enc_offset: np.ndarray) -> dict:
    dt = float(np.median(np.diff(cmd.t)))
    q = cmd.targets - enc_offset  # where the joints go: encoder angle = q + offset
    dq, ddq = derivatives(q, dt)
    rnea = model.inverse(q, dq, ddq, np.asarray(gravity))
    need = rnea + act["armature"] * ddq + act["damping"] * dq + act["friction"] * np.sign(dq)
    motor = DCMotorPD(act["kp"], act["kd"], act["effort_limit"], act["saturation"], act["velocity_limit"])
    lo, hi = motor.limits(dq)
    over_torque = (need > hi + 1e-9) | (need < lo - 1e-9)
    real = np.array([not j.placeholder for j in model.joints])
    beyond = ((q < model.lower) | (q > model.upper)) & real
    fast = np.abs(dq) > speed_limit
    clear = model.clearance(q, checks.clearance_stride, checks.clearance_range)
    findings = []
    names = model.names

    def first(mask, i):
        k = int(np.argmax(mask[:, i]))
        return float(cmd.t[k])

    for i, n in enumerate(names):
        if beyond[:, i].any():
            worst = q[:, i].min() if (q[:, i] < model.lower[i]).any() else q[:, i].max()
            findings.append({"kind": "command_limit", "joint": n, "t": first(beyond, i),
                             "text": f"{n}: target {worst:+.3f} rad beyond the limits "
                                     f"[{model.lower[i]:+.3f}, {model.upper[i]:+.3f}]"})
        if fast[:, i].any():
            findings.append({"kind": "speed", "joint": n, "t": first(fast, i),
                             "text": f"{n}: target speed {np.abs(dq[:, i]).max():.2f} rad/s above {speed_limit[i]:.2f}"})
        if over_torque[:, i].any():
            frac = over_torque[:, i].mean()
            findings.append({"kind": "torque", "joint": n, "t": first(over_torque, i),
                             "text": f"{n}: following the target needs up to {np.abs(need[:, i]).max():.0f} N m, "
                                     f"above the motor's limit for {frac * cmd.t.size * dt:.2f} s"})
    if len(clear["min"]) and clear["min"].min() < 0:
        k = int(np.argmin(clear["min"]))
        a, b = clear["pairs"][clear["pair"][k]]
        findings.append({"kind": "contact", "joint": "", "t": float(cmd.t[clear["index"][k]]),
                         "text": f"{a} and {b} overlap by {-clear['min'][k] * 1e3:.1f} mm along the targets"})
    return {"t": cmd.t, "q": q, "dq": dq, "ddq": ddq, "rnea": rnea, "need": need, "clearance": clear,
            "findings": findings,
            "max_speed": np.abs(dq).max(0), "max_need": np.nanmax(np.abs(need), 0)}
