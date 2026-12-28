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

The MIT-mode drive, "mit" (MITDrive; the command and firmware of Damiao / RobStride / Cheetah-style integrated drives): the same
law, but acted on the way the drive sees it. A command is five numbers (q*, dq*, kp, kd, tau_ff), sent as integers over CAN:

    c = round_to_LSB(clip(c, +-range))       each channel on its range and bit width (mit_ranges, mit_bits)
    c delayed cmd_delay_steps steps          the bus and the drive's receive latency
    tau_pd recomputed every loop_steps steps from the newest command and the measured q, dq (zero-order hold between:
                                             the drive's own loop rate), then the same torque-speed line and effort limit
    tau_i = tau_i + a (tau_clip - tau_i)     the current loop: a first-order lag, a = 1 - exp(-dt / current_tau)
    tau = tau_i from delay_steps steps ago   the same torque delay as pd_dc_motor

With the ranges unset, the position range is +-12.5 rad (16 bit), the speed the no-load speed, kp 0..500 and kd 0..5 (12 bit), the
torque +-the effort limit (12 bit): the Damiao MIT protocol's usual frame; set them to the motor's own (they are per motor, from its
parameter page). Defaults for the loop and the latencies are zero (an ideal drive, equal to pd_dc_motor but for the quantisation).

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
                   force range +-effort). No torque-speed line, no delay; the encoder bias shifts the target.
      stepper      a hybrid stepper through its gearing, open loop: the driver turns the commanded angle into steps (rounded to
                   the microstep, 2 pi / (360 / step_angle x microsteps x ratio) at the joint) and the rotor's magnetic detent holds
                   it there. Its stiffness is the motor's, not a gain: torque x pole pairs (360 / (4 step_angle), 50 for 1.8 deg)
                   x ratio at the joint, up to the joint's torque (effort_limit, from motor_torque x current x ratio x efficiency).
                   No feed-forward torque (the driver takes steps only), no gains from the controller; kd: the damping the
                   driver and the motor's back-EMF give. Run as `implicit` (inside the solver: stable however stiff). A load past
                   the torque slips the joint while it lasts (a real stepper loses those steps for good: not modelled).

    Not in the simulator's step (robotnode/geometry_errors.py: applied where the arm is measured, the benchmark's true angles; the
    drives' encoders sit before the gearing or there are none, so the controller never sees them), 0 (off) unless set:
      backlash          rad at the joint (any kind), the gearing's play (belts, planetary stages; 5 arcmin = 0.00145 rad): the link
                        rests half the play off the motor, on the side the drive's torque pushes it to
      microstep_error   kind stepper: the microsteps' error, as a share of a full step: microstep_error x a full step x
                        sin(4 x the electrical angle) (the torque curve's 4th harmonic; nil at the full steps). ~0.05: a good driver
    sensor: what the drives report, the hardware's own (runner/sensor.py's keys: delay, noise, noise_dq, noise_tau, encoder_bits):
      the runner reads the joints through it; runner.sensor overrides it key by key, the benchmark's conditions replace it."""
    kind: Literal["pd_dc_motor", "implicit", "mit", "stepper"] = "pd_dc_motor"
    # What the drive takes from the controller each cycle (see command_support): "mit" = q*, dq*, kp, kd and a feed-forward torque
    # per joint (a torque-capable drive: impedance and force control possible); "pd" = a position setpoint with the drive's own
    # gains (a PD servo: position control only). None: "mit" for kind mit, else "pd". Say "mit" for a PD-law drive whose real
    # counterpart does take gains and torque each cycle (the simulation would run either way).
    command: Literal["pd", "mit"] | None = None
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
    # the mass of each joint's drive (kg) and of the drive the URDF was drawn with: the difference is put on the joint's parent link (drive_mass.py)
    drive_mass: PerJoint | None = None
    urdf_drive_mass: PerJoint | None = None
    # each joint's motor by its id in actuator_library.yaml, joint order (a note: only the co-design metrics read it, for the price)
    motors: list[str] | None = None
    damping: PerJoint = 0.0  # N m s/rad
    friction: PerJoint = 0.0  # N m (Coulomb): the dynamic friction, what drags on a joint that turns
    # N m: the static friction, the torque at the joint that first turns it from rest (at least the dynamic one). None: as the dynamic one
    friction_static: PerJoint | None = None
    encoder_bias: PerJoint = 0.0  # rad
    bias_convention: Literal["released", "q_plus_bias"] = "released"  # released: encoder = q - bias
    # kind mit: the drive's command frame and loop (see MITDrive). A range None: the default above (speed and torque: the limits)
    mit_ranges: dict[str, PerJoint | None] = {}  # p (rad), v (rad/s), kp, kd, t (N m): the +- (kp, kd: the 0..max) range of each channel
    mit_bits: dict[str, int] = {"p": 16, "v": 12, "kp": 12, "kd": 12, "t": 12}  # bit width per channel; 0: not quantised
    cmd_delay_steps: int = 0  # steps from the command's issue to the drive using it
    loop_steps: int = 1  # the drive recomputes its torque every this many steps (its loop rate = 1 / (loop_steps dt))
    current_tau: float = 0.0  # s; the current loop's time constant (0: the torque is applied as computed)
    # kind stepper: the motor's full step and the driver's microsteps
    step_angle: float = 1.8  # deg, the motor's full step (1.8: 200 steps a turn, 50 pole pairs)
    microsteps: int = 16  # the driver's microsteps a full step
    backlash: PerJoint = 0.0  # rad at the joint: the gearing's play (measured, geometry_errors.py); 0: none
    microstep_error: float = 0.0  # kind stepper: a share of a full step (0.05: a good driver's floor); 0: exact microsteps
    sensor: dict = {}  # what the drives report (runner/sensor.py): delay, noise, encoder_bits...; runner.sensor overrides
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
    out["friction_stated"] = per_joint(a["friction_static"], joints, np.nan)   # NaN: the file says no static friction for this joint
    out["friction_static"] = np.where(np.isfinite(out["friction_stated"]), out["friction_stated"], out["friction"])
    if np.any(out["friction_static"] < out["friction"] - 1e-12):
        raise ValueError("friction_static is what first turns a joint from rest: at least its (dynamic) friction")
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
    if act.kind == "mit":
        r = {"p": 12.5, "v": None, "kp": 500.0, "kd": 5.0, "t": None, **{k: v for k, v in (a.get("mit_ranges") or {}).items()}}
        bad = set(r) - {"p", "v", "kp", "kd", "t"}
        if bad or set(a["mit_bits"]) - {"p", "v", "kp", "kd", "t"}:
            raise ValueError(f"mit_ranges / mit_bits channels are p, v, kp, kd, t (got {sorted(bad | set(a['mit_bits']))})")
        out["mit_ranges"] = {k: (per_joint(v, joints) if v is not None else None) for k, v in r.items()}
        out["mit_ranges"]["v"] = out["mit_ranges"]["v"] if out["mit_ranges"]["v"] is not None else out["velocity_limit"].copy()
        out["mit_ranges"]["t"] = out["mit_ranges"]["t"] if out["mit_ranges"]["t"] is not None else out["effort_limit"].copy()
        out["mit_bits"] = {k: int(a["mit_bits"].get(k, 0)) for k in ("p", "v", "kp", "kd", "t")}
        out["cmd_delay_steps"], out["loop_steps"] = int(a["cmd_delay_steps"]), max(int(a["loop_steps"]), 1)
        out["current_tau"] = float(a["current_tau"])
    if act.kind == "stepper":
        if ra is None or (mt is None and mp is None and a["effort_limit"] is None):
            raise ValueError("a stepper needs its ratio and its torque (motor_torque, or effort_limit at the joint)")
        if not (0 < act.step_angle <= 90) or act.microsteps < 1:
            raise ValueError("a stepper's step_angle is 0 to 90 deg and its microsteps 1 or more")
        if act.cmd_delay_steps or act.loop_steps != 1 or act.current_tau or out["delay_steps"]:
            raise ValueError("a stepper has no delay_steps, cmd_delay_steps, loop_steps or current_tau (its driver steps at once)")
        poles = 360.0 / (4.0 * act.step_angle)
        out["kp"] = out["effort_limit"] * poles * out["ratio"]            # the detent's stiffness at the joint, N m/rad
        out["step"] = 2 * np.pi / (360.0 / act.step_angle * act.microsteps * out["ratio"])   # a microstep at the joint, rad
        out["saturation"] = np.full(len(joints), np.inf)
        if not 0 <= act.microstep_error <= 0.5:
            raise ValueError("a stepper's microstep_error: 0 to 0.5 of a full step")
        out["poles"] = poles
        out["full_step"] = np.radians(act.step_angle) / out["ratio"]          # a full step at the joint, rad
        out["microstep_error"] = float(act.microstep_error)
        out["stepper_notes"] = [f"stepper: {act.microsteps} microsteps of {act.step_angle} deg; stiffness "
                                f"{', '.join(f'{k:.0f}' for k in out['kp'])} N m/rad at the joints"]
    elif act.microstep_error:
        raise ValueError("microstep_error belongs to kind stepper (its microsteps)")
    out["backlash"] = per_joint(a["backlash"], joints)
    if np.any(out["backlash"] < 0) or np.any(out["backlash"] > 0.1):
        raise ValueError("backlash: 0 to 0.1 rad at the joint (5 arcmin = 0.00145 rad)")
    from robotnode.runner.sensor import parse as _sensor

    out["sensor"] = _sensor(act.sensor, "actuator.sensor")
    out["bias_convention"] = a["bias_convention"]
    out["name"] = name
    out["kind"] = act.kind
    out["notes"] = out.pop("stepper_notes", [])
    if act.kind == "implicit":
        if act.cmd_delay_steps or act.loop_steps != 1 or act.current_tau:
            raise ValueError("cmd_delay_steps, loop_steps and current_tau belong to kind mit")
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
        top = self.vmax * (1 + self.effort / sat)
        v = np.minimum(np.maximum(dq, -top), top)   # (np.clip, without its checks: every step)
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


def quantise(x: np.ndarray, lo, hi, bits: int) -> np.ndarray:
    """x clipped to [lo, hi] and rounded to the nearest of 2^bits - 1 steps (the MIT protocol's float_to_uint, back to a float);
    bits 0: only clipped. Zero stays zero for the symmetric channels only when the range has a step on it, as on the drive."""
    x = np.minimum(np.maximum(np.asarray(x, float), lo), hi)   # (np.clip, without its checks: every step)
    if bits <= 0:
        return x
    span = np.asarray(hi, float) - np.asarray(lo, float)
    lsb = span / (2 ** bits - 1)
    return np.rint((x - lo) / lsb) * lsb + lo


class MITDrive(DCMotorPD):
    """The MIT-mode drive: DCMotorPD's torque law behind the command quantisation, the bus latency, the drive's own loop rate and
    current loop (see the module's docstring). Same call as DCMotorPD."""

    def __init__(self, kp, kd, effort_limit, saturation, velocity_limit, delay_steps: int = 0, enc_offset=0.0, *,
                 ranges: dict, bits: dict, cmd_delay_steps: int = 0, loop_steps: int = 1, current_tau: float = 0.0,
                 dt: float = 0.001):
        super().__init__(kp, kd, effort_limit, saturation, velocity_limit, delay_steps, enc_offset)
        self.ranges, self.bits = ranges, bits
        self.cmd_delay, self.loop = int(cmd_delay_steps), max(int(loop_steps), 1)
        self.alpha = 1.0 - np.exp(-dt / current_tau) if current_tau > 0 else 1.0
        self.reset()

    def reset(self) -> None:
        super().reset()
        self.cmds: list[tuple] = []
        self.count = 0
        self.tau_hold = None
        self.tau_i = None

    def _encode(self, target, dq_target, kp, kd, tau_ff):
        r, b = self.ranges, self.bits
        return (quantise(target, -r["p"], r["p"], b["p"]), quantise(dq_target, -r["v"], r["v"], b["v"]),
                quantise(kp, 0.0, r["kp"], b["kp"]), quantise(kd, 0.0, r["kd"], b["kd"]),
                quantise(tau_ff, -r["t"], r["t"], b["t"]))

    def __call__(self, target, q, dq, dq_target=None, tau_ff=None, kp=None, kd=None):
        n = len(q)
        kp = self.kp if kp is None else kp
        kd = self.kd if kd is None else kd
        cmd = self._encode(np.asarray(target, float), np.zeros(n) if dq_target is None else dq_target, kp, kd,
                           np.zeros(n) if tau_ff is None else tau_ff)
        if not self.cmds:  # the first command fills the bus history
            self.cmds = [cmd] * (self.cmd_delay + 1)
        else:
            self.cmds = self.cmds[1:] + [cmd]
        c_t, c_dq, c_kp, c_kd, c_ff = self.cmds[0]
        if self.tau_hold is None or self.count % self.loop == 0:
            self.tau_hold = c_kp * (c_t - (q + self.enc_offset)) + c_kd * (c_dq - dq) + c_ff
        self.count += 1
        tau_pd = self.tau_hold
        lo, hi = self.limits(dq)
        tau_clip = np.clip(tau_pd, lo, hi)
        self.tau_i = tau_clip.copy() if self.tau_i is None else self.tau_i + self.alpha * (tau_clip - self.tau_i)
        if not self.buf:
            self.buf = [self.tau_i.copy()] * (self.delay + 1)
        else:
            self.buf = self.buf[1:] + [self.tau_i.copy()]
        return tau_pd, tau_clip, self.buf[0]


class StepperTarget:
    """What a stepper drive (kind stepper) asks of the simulator's joint drive each step, the same in MuJoCo and Isaac: the commanded
    angle rounded to the microstep; the stiffness and the damping are the drive's own (actuator_arrays' kp, kd), no feed-forward
    torque. (The play and the microsteps' error are not here: robotnode/geometry_errors.py.)"""

    def __init__(self, a: dict, dt: float):
        self.kp, self.kd = np.asarray(a["kp"], float), np.asarray(a["kd"], float)
        self.step = np.asarray(a["step"], float)

    def __call__(self, q):
        """q: the commanded angles (NaN: none). The joint drive's target."""
        q = np.asarray(q, float)
        ok = np.isfinite(q)
        return np.where(ok, np.round(np.where(ok, q, 0.0) / self.step) * self.step, q)


def make_motor(a: dict, enc_offset, dt: float) -> DCMotorPD:
    """The explicit drive for an actuator_arrays dict: MITDrive for kind mit, else DCMotorPD."""
    if a["kind"] == "mit":
        return MITDrive(a["kp"], a["kd"], a["effort_limit"], a["saturation"], a["velocity_limit"], a["delay_steps"], enc_offset,
                        ranges=a["mit_ranges"], bits=a["mit_bits"], cmd_delay_steps=a["cmd_delay_steps"],
                        loop_steps=a["loop_steps"], current_tau=a["current_tau"], dt=dt)
    return DCMotorPD(a["kp"], a["kd"], a["effort_limit"], a["saturation"], a["velocity_limit"], a["delay_steps"], enc_offset)


# ---- what the drive can be commanded to do (the Control tab's modes) ----
MODE_NEEDS = {  # control mode -> the command it needs
    "position": "pd",            # the planner's q* (and dq*) with the drive's own gains
    "joint": "mit",              # kp, kd and a feed-forward torque per joint, each cycle
    "cartesian_impedance": "mit",  # kp 0, the torque J^T F + gravity as the feed-forward torque
    "force": "mit",
}
MODE_WHY = {
    "pd": "needs only a position setpoint: the drive's PD holds it with its own gains",
    "mit": "needs the command's kp, kd and feed-forward torque every cycle (an MIT-style, torque-capable drive); a PD servo takes a "
           "position setpoint only. Set command: mit in the actuator file if the real drive does.",
}


def command_kind(actuator) -> str:
    """"pd" or "mit": the command the drive takes (ActuatorSpec.command; else by kind). actuator: a spec or its dict (None: default)."""
    d = actuator if isinstance(actuator, dict) else (actuator.model_dump() if actuator is not None else {})
    c = d.get("command")
    return str(c) if c else ("mit" if d.get("kind") == "mit" else "pd")


def command_support(actuator, laws: dict | None = None) -> dict:
    """What control modes the drive supports: {"command": "pd"|"mit", "modes": {mode: {"ok": bool, "needs": "pd"|"mit", "why": str}}}.
    laws: {name: needs} of the config's own control laws (a class attribute `needs`, default "mit")."""
    have = command_kind(actuator)
    modes = {}
    for m, need in {**MODE_NEEDS, **{k: v for k, v in (laws or {}).items()}}.items():
        ok = need == "pd" or have == "mit"
        modes[m] = {"ok": ok, "needs": need, "why": MODE_WHY[need] if not ok else f"{m}: ok on a {have.upper()} drive"}
    return {"command": have, "modes": modes}


# ---- explicit PD stability: what the gains can be for the inertia (docs/explicit-pd-stability.md) ----
STABLE_RATIO = {0: 0.5, 1: 0.2}   # kd dt / J_eff: the target by torque delay (steps): none; one or more (the limit is about 0.3 to 0.4)


def stability_ratio(kd, dt: float, j_link, armature) -> np.ndarray:
    """kd dt / (link inertia + armature) per joint: stable while below the limit of the delay (STABLE_RATIO, about 0.3 with a delay)."""
    with np.errstate(divide="ignore", invalid="ignore"):
        return np.asarray(kd, float) * float(dt) / (np.asarray(j_link, float) + np.asarray(armature, float))


def suggest_gains(kp, kd, dt: float, delay_steps: int, j_link, armature, damping_ratio: float = 1.0) -> tuple[np.ndarray, np.ndarray]:
    """The gains the inertia allows: kd limited to target x J_eff / dt (the target by delay), kp to the stiffness that damps at
    damping_ratio with that kd: kp <= kd^2 / (4 z^2 J_eff) (and never above the present kp, never raised). (kp, kd)."""
    kp, kd = np.asarray(kp, float), np.asarray(kd, float)
    j = np.asarray(j_link, float) + np.asarray(armature, float)
    kd2 = np.minimum(kd, STABLE_RATIO[1 if delay_steps >= 1 else 0] * j / float(dt))
    kp2 = np.minimum(kp, kd2 ** 2 / (4.0 * damping_ratio ** 2 * j))
    return kp2, kd2

