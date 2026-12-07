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
                   torque is computed every step (studio/dryrun/actuator.py), clipped by the DC motor's torque-speed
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
    articulation's solver iterations (Isaac Lab's ANYmal: 4 position, 0 velocity), self-collisions, and the joints'
    velocity limit in PhysX (None: unlimited, as MuJoCo; PhysX would otherwise clamp at the URDF's velocity)."""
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

    The command starts at time 0 with its own first target, which can differ from the pose: a step at t = 0, as in
    PACE's real recording (ANYmal's HAA starts 6-7 deg from its first target). A command can override any of these
    with its own `initial`. The old key `joints` is `from`."""
    pose: Literal["first_target"] | Pose = "first_target"
    start: Literal["ramp", "jump", "placed"] = "ramp"
    from_: Pose = Field("zero", alias="from")
    ramp: float = 2.0  # s
    hold: float = 1.0  # s
    hold_target: Literal["pose", "settle"] = "pose"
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
                                                              shape w for every joint (studio/dryrun/waves.py), e.g.
                                                              PACE's real ANYmal command (`studio curve fit` makes one
                                                              from a recording)
      chirp      f0, f1, duration, offset, amplitude          target = offset + amplitude sin(2 pi (f0 t + k t^2))
      pace_chirp f0, f1, duration, bias, scale, directions    PACE's data_collection.py: (sin + bias) dir scale
      sine       frequency, duration, offset, amplitude
      hold       duration, offset
      step       duration, offset, to, at                     offset, then `to` from time `at`
      replay     file, key, time_key, joint_names             recorded targets (.pt, .npz, .npy, .csv)
    A negative amplitude (or sign -1) runs a joint's wave the other way. compare_reference: true draws the reference
    recording's angles beside this command in the report (a replay of the reference's own file always has them). expect: the problems the checks must find
    (a positive control), [] for a run that must pass. initial: this command's own start settings, over the spec's."""
    model_config = ConfigDict(extra="allow")
    name: str
    kind: Literal["wave", "chirp", "pace_chirp", "sine", "hold", "step", "replay"]
    expect: list[str] | None = None
    note: str = ""
    initial: dict[str, Any] | None = None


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
    shapes: Literal["collision", "visual"] = "collision"  # for the Pinocchio + Coal clearance
    clearance_warn: float = 0.02  # m
    clearance_stride: int = 4  # check every n-th step
    placeholder_limit: float = 6.2  # rad: a limit this wide is a placeholder, not a mechanical stop
    torque_burst_steps: int = 2  # this many steps at the torque limit count
    max_speed: PerJoint | None = None  # rad/s; None: the reference's peak x speed_factor, else the actuator's limit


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
