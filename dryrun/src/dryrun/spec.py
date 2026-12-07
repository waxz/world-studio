"""The dry-run spec: one YAML file that says which robot, which joints, how they are driven (actuator), where they start
and which commands to try. Everything the seven steps need; nothing is read from elsewhere.

    robot:    {urdf: path, packages: [folders], base_height: 1.0}            # step 1: hung by a fixed base
    joints:   all | [names]                                                  # the order of every array
    dt: 0.0025
    actuator: {kp, kd, effort_limit, saturation, velocity_limit, delay_steps,
               armature, damping, friction, encoder_bias, bias_convention, from_file}   # step 4
    initial:  {pose: first_target | zero | urdf | {name: rad} | {file, key, row}, start: ramp | jump | placed,
               from: zero, ramp: 2.0, hold: 1.0, hold_target: pose | settle}                   # step 5
    commands: [{name, kind: wave | chirp | sine | hold | step | replay | pace_chirp, ..., initial: {...}}]  # step 2
    stop:     {time: 0.0, max_accel, hold: 0.5, release: 0.0}       # after the command: to rest, then hold
    finish:   {pose: none | initial | ..., time, hold}                  # then a move to a pose
    reference: {file, key, time_key}         # optional: a recording of the real robot ("beyond what it did")
    checks:   {stop_margin, contact_force, clearance_warn, shapes, stride, ...}

Per-joint values (armature, damping, offsets, amplitudes ...) are a number for every joint, a list in joint order, or a
mapping {name or glob pattern: value}; joints a mapping leaves out get the "*" entry or 0.
"""

from __future__ import annotations

import fnmatch
import json
from pathlib import Path
from typing import Any, Literal

import numpy as np
from pydantic import BaseModel, ConfigDict, Field, model_validator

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


class RobotSpec(_Strict):
    urdf: str
    packages: list[str] = Field(default_factory=list)  # folders with ROS packages (package://), besides the URDF's own
    base_height: float = 1.0  # the base is fixed this high above the ground (hanging): legs swing freely
    ground: bool = False  # add a ground plane (a hanging test usually has none)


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
    effort_limit: PerJoint | None = None  # N m; None: the URDF's effort limit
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


class PhysicsSpec(_Strict):
    """Simulator settings. MuJoCo: the integrator (Euler, implicitfast, implicit, RK4). Isaac (PhysX): the
    articulation's solver iterations (Isaac Lab's ANYmal: 4 position, 0 velocity) and the joints' velocity limit in
    PhysX (None: unlimited, as MuJoCo; PhysX would otherwise clamp at the URDF's velocity). Both: self_collisions
    false lets no pair of the robot's own bodies collide in the simulator (for shapes it gets wrong, a mesh's convex
    hull say); the analysis's Pinocchio + Coal check on the URDF's shapes then judges alone."""
    integrator: Literal["Euler", "implicitfast", "implicit", "RK4"] = "Euler"
    position_iterations: int = 4
    velocity_iterations: int = 0
    self_collisions: bool = True
    joint_velocity_limit: PerJoint | None = None


class PoseFile(_Strict):
    """A pose from a recording: one row of an array (e.g. the real robot's first measured angles)."""
    file: str
    key: str = "dof_pos"
    row: int = 0
    joint_names: str = "joints"  # the file's array of joint names, if it has one


Pose = Literal["zero", "urdf"] | PoseFile | dict[str, float]


class SettleSpec(_Strict):
    """When the joints count as still at the pose: within `position` rad of it and slower than `speed` rad/s, for
    `time` s in a row. Not within `timeout` s of holding: the run stops (on the robot) or says so (simulator).
    position: none for speed alone (hold_target: pose, where gravity sags the joints away from the pose)."""
    position: float | None = 0.02
    speed: float = 0.05
    time: float = 0.2
    timeout: float = 5.0


class InitialSpec(_Strict):
    """Step 5: where each joint is when the command starts, and how it gets there.

      pose         where the joints are held before the command: "first_target" (the command's own first target), zero,
                   urdf (0 clipped into the limits), {name or pattern: rad}, or {file, key, row}: a row of a recording,
                   e.g. the real robot's first angles. Recorded frame (what the encoder reports)
      start        placed: the simulation starts at the pose, at rest (a simulator-only shortcut); ramp: a cosine move
                   there from `from` over `ramp` s; jump: the targets step to the pose at once, from `from`
      from         where the simulation starts for ramp and jump: zero, urdf, {name: rad} or {file, key, row}
      hold         s still at the pose before the command starts
      hold_target  pose: the targets are the pose, and gravity sags the joints away from it (kp is finite); settle:
                   the targets hold the joints at the pose against gravity (pose + gravity torque / kp), like a robot
                   that has been standing still there
      max_speed    rad/s: the move takes at least the largest distance / max_speed (on the robot, from wherever it is)
      profile      the move's shape: cosine (default), minjerk, trapezoid, linear
      settle       wait after `hold` until the joints are still at the pose (SettleSpec); none: `hold` s, no more
      confirm      on the robot: wait at the pose for the operator before recording (simulator: ignored)

    The move starts from the joints' measured angles (the robot is where it is, not where the spec says).

    The command starts at time 0 with its own first target, which can differ from the pose: a step at t = 0, as in
    PACE's real recording (ANYmal's HAA starts 6-7 deg from its first target). A command can override any of these
    with its own `initial`. The old key `joints` is `from`."""
    pose: Literal["first_target"] | Pose = "first_target"
    start: Literal["ramp", "jump", "placed"] = "ramp"
    from_: Pose = Field("zero", alias="from")
    ramp: float = 2.0  # s
    hold: float = 1.0  # s
    hold_target: Literal["pose", "settle"] = "pose"
    max_speed: float | None = None  # rad/s
    profile: Literal["cosine", "minjerk", "trapezoid", "linear"] = "cosine"
    settle: SettleSpec | None = None
    confirm: bool = False
    model_config = ConfigDict(extra="forbid", populate_by_name=True)

    @model_validator(mode="before")
    @classmethod
    def _old_joints(cls, v):
        if isinstance(v, dict) and "joints" in v:
            v = dict(v)
            if "from" in v or "from_" in v:
                raise ValueError("initial: give `from`, not `joints` as well (joints is its old name)")
            v["from"] = v.pop("joints")
        return v

    def merged(self, override: dict | None) -> InitialSpec:
        """This start with a command's own `initial` settings over it."""
        if not override:
            return self
        return InitialSpec.model_validate({**self.model_dump(by_alias=True), **self._old_joints(override)})


class CommandSpec(BaseModel):
    """One command. kind and its fields:
      wave       shape, centre, amplitude, sign               target = centre + sign amplitude w(t): one normalized
                                                              shape w for every joint (waves.py), e.g.
                                                              PACE's real ANYmal command (`studio curve fit` makes one
                                                              from a recording)
      chirp      f0, f1, duration, offset, amplitude          target = offset + amplitude sin(2 pi (f0 t + k t^2))
      pace_chirp f0, f1, duration, bias, scale, directions    PACE's data_collection.py: (sin + bias) dir scale
      sine       frequency, duration, offset, amplitude
      hold       duration, offset
      step       duration, offset, to, at                     offset, then `to` from time `at`
      replay     file, key, time_key, joint_names             recorded targets (.pt, .npz, .npy, .csv)
    mode: what the command's values are (a low-level joint command carries q*, dq*, kp, kd, tau):
      position   targets q* (default); feedforward: true also sends their speed as dq*
      velocity   the values are speeds dq* (rad/s); q* is their integral from the pose held, so the PD follows both
                 (gains: {kp: 0} for a pure velocity loop, kd (dq* - dq))
      torque     the values are feed-forward torques (N m); kp = kd = 0 unless gains are given (careful on a robot)
    gains: {kp, kd} for this command (per joint), else the actuator's.
    A negative amplitude (or sign -1) runs a joint's wave the other way. compare_reference: true draws the reference
    recording's angles beside this command in the report (a replay of the reference's own file always has them). expect: the problems the checks must find
    (a positive control), [] for a run that must pass. initial: this command's own start settings, over the spec's."""
    model_config = ConfigDict(extra="allow")
    name: str
    kind: Literal["wave", "chirp", "pace_chirp", "sine", "hold", "step", "replay"]
    expect: list[str] | None = None
    note: str = ""
    initial: dict[str, Any] | None = None
    mode: Literal["position", "velocity", "torque"] = "position"
    feedforward: bool = False
    gains: dict[str, PerJoint] | None = None


class FinishSpec(_Strict):
    """After the stop: a move to `pose` and a hold there. initial (the default): back to the pose held before the
    command, so every run ends where it started its command, at rest; or zero, urdf, {name: rad}, a row of a file;
    none: no move, the run ends where the stop left the joints."""
    pose: Literal["none", "initial", "zero", "urdf"] | PoseFile | dict[str, float] = "initial"
    time: float = 2.0
    max_speed: float | None = None
    profile: Literal["cosine", "minjerk", "trapezoid", "linear"] = "cosine"
    hold: float = 0.5


class StopSpec(_Strict):
    """Right after the command, before the finish: the joints brought to rest from wherever the command left them.
    Each joint's speed at the command's last tick falls to 0 along a min-jerk curve, so the target goes on a little
    (speed x slow-down time / 2) and comes to rest with no jump in speed; the feed-forward torque fades out and the
    command's own gains go back to the actuator's alongside. Then `hold` s there. enabled: false goes from the
    command straight to the finish (or ends there).
      time       s at least for the slow-down (0: as max_accel allows)
      max_accel  rad/s^2 at most while slowing down (the slow-down takes at least 1.875 x speed / max_accel); none:
                 the command's own peak acceleration, so that stopping is no harder than the command itself
      hold       s held where it stopped
      release    s over which kp falls to 0 at the very end, kd kept (at least hardware.damping): the joints are let
                 go gently instead of being left holding. 0: no release, the last target is held (an arm under
                 gravity sinks when let go)
    The targets stay inside the joint limits (the safety monitor's margin)."""
    enabled: bool = True
    time: float = 0.0
    max_accel: float | None = None
    hold: float = 0.5
    release: float = 0.0


class SafetySpec(_Strict):
    """The monitor every tick goes through, on the robot and in the simulator. On the robot (enforce: hardware) a
    trip stops the run at once: the joints get kp = 0 and kd = hardware.damping. In the simulator it says where the
    robot would have stopped (enforce: always to stop there too).
      position_margin    rad: a measured angle this close to a real joint limit, or a target beyond limit - margin
      max_tracking_error rad: |target - angle| while the PD holds a position (kp > 0)
      max_speed          rad/s (none: the actuator's velocity limit x 1.2)
      max_torque         N m, the measured or applied torque (none: the effort limit x 1.2)
      max_target_step    rad between two ticks' targets (a jump in the command)
      watchdog           s without a new state from the robot
      collision_margin   m: two of the robot's own collision shapes (the URDF's, Pinocchio + Coal) closer than this,
                         at the measured angles or the targets; a pair already closer in the start pose gets half its
                         start distance. On the robot every tick (needs Pinocchio there); after a simulated run the
                         analysis applies it to every tick. none: off"""
    enforce: Literal["hardware", "always", "never"] = "hardware"
    position_margin: float = 0.02
    max_tracking_error: PerJoint | None = 0.8  # PACE's real ANYmal chirp lagged up to 0.53 rad
    max_speed: PerJoint | None = None
    max_torque: PerJoint | None = None
    max_target_step: PerJoint | None = 0.25
    watchdog: float = 0.05
    collision_margin: float | None = 0.003  # ANYmal: the PACE commands pass 6.5..8.8 mm close; contact is below 0


class HardwareSpec(_Strict):
    """The real robot (backends/). driver:
      tcp       a bridge on the robot speaking JSON lines over TCP (host, port; the protocol is in hardware.py)
      python    a Python class of yours around the robot's SDK (module: file.py, cls: its name, args: its settings)
      emulator  a simulated robot behind the TCP protocol, in real time (studio hardware emulate): to rehearse
    joint_map: the robot's name or index for each joint (default: the same names). robot = sign * model + offset for
    angles (speeds and torques: sign). send_gains: false if the robot uses its own kp and kd."""
    driver: Literal["tcp", "python", "emulator"] = "tcp"
    host: str = "127.0.0.1"
    port: int = 5555
    timeout: float = 0.5  # s for a reply
    module: str | None = None
    cls: str | None = None
    args: dict[str, Any] = Field(default_factory=dict)
    rate: float | None = None  # Hz; default 1 / dt
    joint_map: dict[str, str | int] | None = None
    sign: PerJoint = 1.0
    offset: PerJoint = 0.0
    send_gains: bool = True
    damping: PerJoint = 1.0  # N m s/rad: kd when the monitor stops the robot (kp = 0)
    require_dryrun: bool = True  # a simulator dry-run of the same commands must have passed (its folder: --after)
    emulator: dict[str, Any] = Field(default_factory=dict)  # simulator, noise (rad), latency_steps


class ReferenceSpec(_Strict):
    """A recording of the real robot doing a similar test: the dry-run says when a command goes beyond what it did."""
    file: str
    key: str = "dof_pos"
    time_key: str | None = "time"
    targets_key: str | None = "des_dof_pos"  # replayed in the simulator: its torque-limit time and peak speeds
    angle_margin: float = 0.10  # rad around the recorded range
    speed_factor: float = 1.10  # above the simulated replay's peak speed
    torque_window: float = 1.0  # s: time at the torque limit is compared in windows this long


class ChecksSpec(_Strict):
    stop_margin: float = 0.01  # rad: closer to a joint limit counts as at the stop
    contact_force: float = 1.0  # N: a contact in the simulator above this is a self-collision
    contact_agree: float = 0.005  # m: the URDF's shapes (Coal) within this of each other agree with a simulator contact
    shapes: Literal["collision", "visual"] = "collision"  # for the Pinocchio + Coal clearance
    clearance_warn: float = 0.02  # m
    clearance_stride: int = 4  # check every n-th step
    clearance_range: float | None = 0.05  # m: exact distances only for pairs closer than this (None: every pair)
    placeholder_limit: float = 6.2  # rad: a limit this wide is a placeholder, not a mechanical stop
    torque_burst_steps: int = 2  # this many steps at the torque limit count
    max_speed: PerJoint | None = None  # rad/s; None: the reference's peak x speed_factor, else the actuator's limit
    # risks: not findings (they do not fail a command), but what to watch on the robot (analysis/checks.py: risks)
    tracking_error: float = 0.2  # rad: the angle this far from its target in the command (lag or overshoot)
    drift: float = 0.05  # rad: the angle's slow offset from its target (the error's mean over drift_window)
    drift_window: float = 1.0  # s
    settle_error: float = 0.05  # rad: still this far from the last target at the end of the run
    margin: float = 0.8  # torque or speed above this fraction of its limit
    limit_margin: float = 0.05  # rad: closer to a real joint stop than this


class DryRunSpec(_Strict):
    name: str = "dry-run"
    robot: RobotSpec
    joints: Literal["all"] | list[str] = "all"
    dt: float = 0.0025
    gravity: list[float] = Field(default_factory=lambda: [0.0, 0.0, -9.81])
    simulator: Literal["mujoco", "isaac"] = "mujoco"
    physics: PhysicsSpec = Field(default_factory=PhysicsSpec)
    actuator: ActuatorSpec = Field(default_factory=ActuatorSpec)
    initial: InitialSpec = Field(default_factory=InitialSpec)
    commands: list[CommandSpec] = Field(default_factory=list)
    reference: ReferenceSpec | None = None
    checks: ChecksSpec = Field(default_factory=ChecksSpec)
    controls: bool = False  # also run the positive controls made from the model (commands.controls)
    stop: StopSpec = Field(default_factory=StopSpec)
    finish: FinishSpec = Field(default_factory=FinishSpec)
    safety: SafetySpec = Field(default_factory=SafetySpec)
    hardware: HardwareSpec | None = None
    folder: str = "."  # relative paths in the spec are relative to this (the spec file's folder)

    def path(self, p: str) -> Path:
        q = Path(p).expanduser()
        return q if q.is_absolute() else (Path(self.folder) / q).resolve()

    def command(self, name: str) -> CommandSpec:
        for c in self.commands:
            if c.name == name:
                return c
        raise KeyError(f"no command '{name}'")


def load(path: str | Path) -> DryRunSpec:
    import yaml

    path = Path(path).expanduser().resolve()
    data: dict[str, Any] = yaml.safe_load(path.read_text())
    data.setdefault("folder", str(path.parent))
    return DryRunSpec.model_validate(data)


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
    out["effort_limit"] = urdf_effort.copy() if a["effort_limit"] is None else per_joint(a["effort_limit"], joints)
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
