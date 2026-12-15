"""The runner's actuator, copied from dryrun (spec.py's ActuatorSpec, per_joint and actuator_arrays; actuator.py's
frames and DCMotorPD; 2026-12-08) so robotnode does not need dryrun. Isaac Lab's models, so one file serves every
simulator runner and PACE's identified models load as they are (from_file).

The explicit drive, "pd_dc_motor": PACE's PaceDCMotor (Isaac Lab's DCMotor with an encoder bias and a torque delay):

    q_enc = q + enc_offset                                  the angle the encoder reports
    tau_pd = kp (q* - q_enc) + kd (dq* - dq) + tau_ff       "computed" torque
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

import fnmatch
import json
from pathlib import Path
from typing import Literal

import numpy as np
from pydantic import BaseModel, ConfigDict

PerJoint = float | list[float] | dict[str, float]


class _Strict(BaseModel):
    model_config = ConfigDict(extra="forbid")


def per_joint(value: PerJoint | None, joints: list[str], default: float = 0.0) -> np.ndarray:
    """A per-joint setting as an array in joint order."""
    if value is None:
        return np.full(len(joints), float(default))
    if isinstance(value, (int, float)):
        return np.full(len(joints), float(value))
    if isinstance(value, list):
        if len(value) != len(joints):
            raise ValueError(f"{len(value)} values for {len(joints)} joints")
        return np.asarray(value, float)
    out = np.full(len(joints), float(value.get("*", default)))
    for i, j in enumerate(joints):
        for pattern, v in value.items():
            if pattern != "*" and (pattern == j or fnmatch.fnmatchcase(j, pattern)):
                out[i] = float(v)
    return out


class ActuatorSpec(_Strict):
    """How the joints are driven, as Isaac Lab models actuators, plus the joint's own armature, viscous damping and
    Coulomb friction, which the simulator applies.

      pd_dc_motor  explicit (Isaac Lab's DCMotor; with encoder bias and torque delay, PACE's PaceDCMotor): the PD
                   torque is computed every step (actuator.py), clipped by the DC motor's torque-speed
                   line and the effort limit, delayed, and applied as a joint torque. Without `saturation`, a flat
                   effort limit (IdealPDActuator)
      implicit     Isaac Lab's ImplicitActuator: the simulator's own joint drive does the PD inside its solver (PhysX
                   drive stiffness kp, damping kd, max force = effort limit; MuJoCo: a position actuator, kp and kv,
                   force range +-effort). No torque-speed line, no delay; the encoder bias shifts the target."""
    kind: Literal["pd_dc_motor", "implicit"] = "pd_dc_motor"
    kp: PerJoint = 85.0  # N m/rad
    kd: PerJoint = 0.6  # N m s/rad
    effort_limit: PerJoint | None = None  # N m; None: the URDF's effort limit (the peak torque the drive can give)
    rated_torque: PerJoint | None = None  # N m; the continuous (rated) torque; None: not known (only the checks read it)
    # The limits from the motor, when effort_limit / rated_torque are not given:
    #   peak  = motor_torque x current x ratio x efficiency     (effort_limit)
    #   rated = peak x hold                                     (rated_torque)
    motor_torque: PerJoint | None = None  # N m; the motor's holding torque at its rated current
    # or, the motor's own two ratings (before the gearing: the rotor's torque):
    #   peak  = motor_peak x current x ratio x efficiency
    #   rated = motor_rated x ratio x efficiency            (the continuous torque of the motor, holding included)
    motor_peak: PerJoint | None = None  # N m; the motor's peak (stall, short) torque
    motor_rated: PerJoint | None = None  # N m; the motor's rated (continuous) torque
    current: PerJoint = 1.0  # the driver's moving current, as a share of the motor's rated current (the torque follows it)
    hold: PerJoint = 1.0  # the holding current, as a share of the moving current
    ratio: PerJoint | None = None  # the reduction (gearbox x belt) from motor to joint
    efficiency: PerJoint = 1.0  # of the gearing: the share of motor torque x ratio that reaches the joint
    saturation: PerJoint | None = None  # stall torque of the torque-speed line, N m; None: a flat effort limit
    velocity_limit: PerJoint | None = None  # no-load speed of the torque-speed line, rad/s; None: the URDF's velocity
    delay_steps: int = 0  # the torque is applied this many steps after it is computed
    armature: PerJoint = 0.0  # kg m^2
    damping: PerJoint = 0.0  # N m s/rad
    friction: PerJoint = 0.0  # N m (Coulomb)
    encoder_bias: PerJoint = 0.0  # rad
    bias_convention: Literal["released", "q_plus_bias"] = "released"  # released: encoder = q - bias
    from_file: str | None = None  # a PACE model file (pace_repro / pace_safety JSON): fills the joint parameters
    name: str = ""


def actuator_arrays(act: ActuatorSpec, joints: list[str], urdf_effort: np.ndarray, urdf_velocity: np.ndarray,
                    folder: Path) -> dict:
    """Every actuator setting as an array in joint order (what the worker runs), with a model file's values filled
    in. A model file (PACE JSON) gives armature, damping, friction, bias, delay and gains for its joints."""
    a = act.model_dump()
    name = act.name or "actuator from the spec"
    if act.from_file:
        f = Path(act.from_file).expanduser()
        f = f if f.is_absolute() else (folder / f).resolve()
        m = json.loads(f.read_text())
        if m.get("type", "pace") != "pace":
            raise ValueError(f"{f}: a '{m.get('type')}' model; only PACE models (PD + DC motor) can be used")
        names = m["joints"]
        for k in ("armature", "damping", "friction"):
            a[k] = dict(zip(names, m[k]))
        a["encoder_bias"] = dict(zip(names, m["bias"]))
        a["bias_convention"] = m.get("bias_convention", "released")
        a["delay_steps"] = int(m.get("delay_steps", 0))
        if m.get("delay_mode", "torque") != "torque":
            raise ValueError(f"{f}: delay_mode '{m.get('delay_mode')}' is not supported (torque delay only)")
        for k in ("kp", "kd"):
            if k in m:
                a[k] = float(m[k])
        name = act.name or m.get("name", f.name)
        missing = [j for j in joints if j not in names]
        if missing:
            raise ValueError(f"{f} has no values for {', '.join(missing)}")
    out = {k: per_joint(a[k], joints) for k in ("kp", "kd", "armature", "damping", "friction", "encoder_bias")}
    mt, ra, mp, mr = a.get("motor_torque"), a.get("ratio"), a.get("motor_peak"), a.get("motor_rated")
    if mt is not None and mp is not None:
        raise ValueError("motor_torque (one rating and a hold share) or motor_peak / motor_rated (two ratings): not both")
    if mr is not None and mp is None:
        raise ValueError("motor_rated goes with motor_peak")
    out["motor_torque"] = per_joint(mt, joints, np.nan)
    out["ratio"] = per_joint(ra, joints, np.nan)
    out["current"], out["hold"], out["efficiency"] = (per_joint(a[k], joints, 1.0) for k in ("current", "hold", "efficiency"))
    if (mt is None and mp is None) != (ra is None):
        raise ValueError("motor_torque (or motor_peak) and ratio go together: the joint's torque limit is worked out from both")
    if mp is not None:
        out["motor_peak"] = per_joint(mp, joints, np.nan)
        out["motor_rated"] = per_joint(mr, joints, np.nan)
        from_motor = out["motor_peak"] * out["current"] * out["ratio"] * out["efficiency"]
        rated_motor = out["motor_rated"] * out["ratio"] * out["efficiency"]
    else:  # the one-rating form, put as two ratings (what the Drives card shows)
        out["motor_peak"] = out["motor_torque"].copy()
        out["motor_rated"] = out["motor_torque"] * out["current"] * out["hold"]
        from_motor = out["motor_torque"] * out["current"] * out["ratio"] * out["efficiency"]  # NaN where the motor is not given
        rated_motor = None  # peak x hold, below (the peak may be given)
    has_motor = mt is not None or mp is not None
    if a["effort_limit"] is not None:
        out["effort_limit"] = per_joint(a["effort_limit"], joints)
    elif has_motor:
        out["effort_limit"] = from_motor
    else:
        out["effort_limit"] = urdf_effort.copy()
    if rated_motor is None and has_motor:
        rated_motor = out["effort_limit"] * out["hold"]
    out["rated_torque"] = (per_joint(a["rated_torque"], joints) if a["rated_torque"] is not None
                           else rated_motor if has_motor else np.full(len(joints), np.nan))
    out["velocity_limit"] = urdf_velocity.copy() if a["velocity_limit"] is None else per_joint(a["velocity_limit"], joints)
    out["saturation"] = (np.full(len(joints), np.inf) if a["saturation"] is None else per_joint(a["saturation"], joints))
    out["delay_steps"] = int(a["delay_steps"])
    out["bias_convention"] = a["bias_convention"]
    out["name"] = name
    out["kind"] = act.kind
    out["notes"] = []
    if act.kind == "implicit":
        if out["delay_steps"] and not act.from_file:
            raise ValueError("an implicit actuator has no delay (the solver applies the drive): use pd_dc_motor")
        if out["delay_steps"]:
            out["notes"].append(f"the model file's delay ({out['delay_steps']} steps) is not used: an implicit "
                                f"actuator has none")
            out["delay_steps"] = 0
        out["saturation"] = np.full(len(joints), np.inf)  # the drive has a max force only
    return out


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
