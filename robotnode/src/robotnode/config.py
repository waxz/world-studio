"""The config file every part reads: the robot, the link's topics, the runner, the controller.

    robot:
      name: ur5e
      urdf: ../../examples/robots/ur5e/ur5e.urdf      # relative to this file (a config in examples/robots/: ur5e/ur5e.urdf)
      joints: [shoulder_pan_joint, ...]                # the order of every array
      tip: tool0                                       # the frame the controller moves
      initial: [0, -1.57, 1.57, -1.57, -1.57, 0]       # rad: where the runner starts it
    link:                                              # topics, {ns}_{name} (linkmsg), ns from STUDIO_LINK_NS
      state: ur5e_state
      command: ur5e_command
      status: ur5e_status
      target: ur5e_target                              # teleop: the end-effector's target pose (PoseTarget)
      joint_target: ur5e_joint_target                  # teleop: the joints' target (JointTarget: jogging a joint)
      forward: ur5e_forward                            # a forward task: joint commands of your own (JointCommand),
                                                       # checked and passed on to the runner (control/forward.py)
      task: ur5e_task                                  # replay tasks' waypoints (TrajectoryPoint)
      record: ur5e_record                              # what record and replay tasks collect (RecordSample)
      request: ur5e_request                            # tasks asked of the nodes (TaskRequest)
      tasks: ur5e_tasks                                # the nodes' task tables: ur5e_tasks_controller, _runner
      sensors: ur5e_sensors                            # the robot's sensors (Signals; sensors: below), from the runner
      state_copies: []                                 # the same states on more topics, one per other reader: only
                                                       # for a fastmq without broadcast mode (one reader a topic)
      joints: {}                                       # the robot's joint name -> the name on the link
    runner:
      kind: mujoco                                     # mujoco | isaac (Isaac Sim's Python) | hardware (the motors:
                                                       # runner.hardware, robotnode/runner/hardware.py)
      dt: 0.002                                        # s a step
      speed: 1.0                                       # 1: real time; 0: as fast as it goes
      publish_every: 2                                 # steps between states (250 Hz)
      actuator: ur5e_actuator.yaml                     # how the joints are driven: a file, or the keys inline
      command_timeout: 0.2                             # s without a new command: held where it is (actuator's kp, kd)
      sensor: {delay: 0.002, noise: 0.0001, encoder_bits: 14}   # optional: what the controller reads, as from a real drive: late
                                                       # (s), noisy (rad; noise_dq rad/s, noise_tau N m), rounded (2 pi / 2^bits); seed
                                                       # (runner/sensor.py); the physics and the recordings keep the true state
      joint_controller: plugins/pd_gravity.py:PDGravity  # optional, MuJoCo: your torque law each step (plugins.py)
      collision:
        simulator: false                               # the simulator's own self-contacts (MuJoCo: meshes as hulls)
        check: coal                                    # none | coal: Pinocchio + Coal on the URDF's shapes, any runner
        margin: 0.005                                  # m
        on_hit: hold                                   # log | hold (the robot held where it is, commands ignored)
    controller:
      kind: reach                                      # reach (the points in turn) | teleop (follow link.target)
      rate: 250                                        # Hz
      kp: [...]                                        # the gains sent with each command (none: the actuator's)
      kd: [...]
      feedforward: true                                # the torque the planned motion needs (Pinocchio, RNEA)
      path: joint                                      # joint (quintic in joint space) | line (straight tool path)
                                                       # teleop: the default planner (a target can name its own)
      max_speed: 1.0                                   # rad/s per joint (reach line: m/s of the tool)
      max_acc: 3.0
      max_jerk: 30.0                                   # teleop: rad/s^3 per joint (an S-curve)
      friction_comp: true                              # the actuator's friction and damping fed forward as the arm moves, and an
                                                       # integrator at rest (capped at the friction): no dead band of friction / kp
      ik: auto                                         # inverse kinematics: auto (closed form where the arm has one of its
                                                       # layouts, else numeric) | closed | numeric (control/ik_closed.py)
      max_lin_speed: 0.25                              # teleop line: m/s of the end-effector
      max_lin_acc: 1.0                                 # m/s^2
      max_lin_jerk: 5.0                                # m/s^3
      max_ang_speed: 1.0                               # rad/s
      max_ang_acc: 3.0                                 # rad/s^2
      max_ang_jerk: 15.0                               # rad/s^3
      planners: {quintic: plugins/quintic_planner.py:QuinticPlanner}  # teleop: your planners (plugins.py)
      compliance: {admittance: plugins/admittance.py:Admittance}      # teleop: your control laws, more modes (plugins.py)
      record_dir: recordings                           # teleop tasks: each recording saved here too (npz)
      points:                                          # in the robot's base frame
        - {pos: [0.45, 0.25, 0.30]}                    # orientation: rpy [r, p, y] (rad), or the start's
        - {pos: [0.45, -0.25, 0.30]}
      hold: 0.5                                        # s at each point
      cycles: 2
    world:                                             # what is around the robot: the simulators build it, the studio
      ground: true                                     # shows it. A plane at z = 0
      objects:                                         # fixed in the world; size in m (box: full lengths x y z;
        - {name: table, shape: box, size: [0.6, 1.0, 0.05], pos: [0.45, 0, 0.2], color: [0.6, 0.5, 0.4]}
        - {name: post, shape: cylinder, size: [0.03, 0.4], pos: [0.7, 0.4, 0.2]}   # cylinder: radius, length
      #   sphere: [radius]; rpy (rad), collision: true (false: seen, not touched)
      assets:                                          # the asset library's (robotnode/assets): conveyors, sensors...
        - {name: belt_1, asset: belt_conveyor, pos: [0.3, 0.6, 0], params: {length: 2.0}}
        - {name: eye_1, asset: ir_sensor, pos: [1.0, 0.6, 0]}   # its beam sent on link.sensors with the robot's
    sensors:                                           # on the robot's links; the runner (MuJoCo, Isaac) simulates
      - {name: wrist_ft, kind: force_torque, link: flange}     # them, sends them on link.sensors. force_torque: the
      - {name: tool_imu, kind: imu, link: tool0}       # force and torque the parent puts on the link (N, N m, the
                                                       # link's frame: a push on the tool reads opposite to it);
                                                       # imu: acceleration (m/s^2, gravity in) and turn rate (rad/s)
    replays:                                           # replay designs by name (the studio's Replay editor; robotnode
      chirp_j1:                                        # task --replay NAME): rad and s, as worldstudio/replay.py says
        duration: 6.0
        rate: 100
        initial: [0, -1.57, 1.57, -1.57, -1.57, 0]
        joints: {shoulder_pan_joint: {kind: chirp, amp: 0.2, f0: 0.1, f1: 1.0}}

The actuator (the runner's; a simulator's model of the drives, the hardware's own drives later) is
robotnode.actuator's ActuatorSpec (copied from dryrun), Isaac Lab's models: kind implicit (the simulator's joint drive, PD inside the solver) or pd_dc_motor
(explicit PD, DC motor torque-speed line, torque delay); kp, kd (the gains when a command has none), effort_limit,
rated_torque (the continuous torque: only the checks and plots read it), saturation, velocity_limit, delay_steps, armature, damping,
friction, friction_static, encoder_bias, from_file (a PACE model). Per-joint
values: a number, a list in joint order, or {joint name or pattern: value, "*": default}. Read by the runner only
(pydantic there), so the controller's process does not need them.
"""

from __future__ import annotations

from dataclasses import dataclass, field
from pathlib import Path

import numpy as np


def _vec(x, n: int, what: str, default=None) -> np.ndarray:
    if x is None:
        if default is None:
            raise ValueError(f"{what}: needed")
        x = default
    a = np.broadcast_to(np.asarray(x, float), (n,)).copy()
    return a


@dataclass
class RobotConfig:
    name: str
    urdf: Path
    joints: list[str]
    tip: str = ""
    initial: np.ndarray | None = None
    base_pos: list[float] = field(default_factory=lambda: [0.0, 0.0, 0.0])
    source_urdf: Path | None = None  # the model as written, when `urdf` is a derived one (the actuator's drive_mass differs from urdf_drive_mass)


@dataclass
class LinkConfig:
    state: str
    command: str
    status: str
    target: str = ""  # teleop: the end-effector's target pose (PoseTarget)
    joint_target: str = ""  # teleop: the joints' target (JointTarget)
    task: str = ""  # teleop: replay tasks (TrajectoryPoint, one a waypoint; the task in the layout's meta)
    record: str = ""  # teleop: what a task collects (RecordSample, a control step each)
    request: str = ""  # tasks asked of the nodes (TaskRequest; robotnode/tasks.py)
    tasks: str = ""  # the nodes' task tables: {tasks}_controller, {tasks}_runner (TaskStatus)
    sensors: str = ""  # the robot's sensors, from the runner (Signals)
    forward: str = ""  # a forward task's joint commands, from your program (JointCommand; control/forward.py)
    joints: dict[str, str] = field(default_factory=dict)  # robot's -> the link's
    state_copies: list[str] = field(default_factory=list)  # the state again, for other readers (old fastmq: queues)

    def link_names(self, joints: list[str]) -> list[str]:
        return [self.joints.get(j, j) for j in joints]


COLLISION_CHECKS = ("none", "coal")
SENSORS = {"force_torque": ("fx", "fy", "fz", "tx", "ty", "tz"), "imu": ("ax", "ay", "az", "gx", "gy", "gz")}
SENSOR_UNITS = {"force_torque": "N, N m", "imu": "m/s^2, rad/s"}


@dataclass
class SensorConfig:
    name: str
    kind: str  # force_torque | imu
    link: str

    def channels(self) -> list[str]:
        """Its values' names: <name>.<channel>."""
        return [f"{self.name}.{c}" for c in SENSORS[self.kind]]


@dataclass
class CollisionConfig:
    """The robot's own shapes. simulator: the simulator's self-contacts (off: none of the robot's bodies collide with
    each other; MuJoCo collides a mesh's convex hull, so concave links touch where the real ones do not). check: coal,
    Pinocchio + Coal on the URDF's own shapes (meshes as they are) at the measured angles, every published state, by
    any runner (simulator or hardware). on_hit: log, or hold (the robot held where it is, commands ignored)."""
    simulator: bool = False
    check: str = "none"
    margin: float = 0.005
    on_hit: str = "log"


@dataclass
class RunnerConfig:
    kind: str = "mujoco"
    dt: float = 0.002
    speed: float = 1.0
    publish_every: int = 2
    kp: np.ndarray | None = None  # overrides the actuator's kp
    kd: np.ndarray | None = None
    command_timeout: float = 0.2
    duration: float | None = None  # s; None: until stopped
    actuator: dict = field(default_factory=dict)  # ActuatorSpec's keys (robotnode.actuator) (a file's, read in)
    actuator_folder: Path | None = None  # where the actuator's relative paths (from_file) start
    actuator_file: Path | None = None  # the actuator's own file, when runner.actuator names one (the studio edits it)
    collision: CollisionConfig = field(default_factory=CollisionConfig)
    isaac: dict = field(default_factory=dict)  # Isaac only: position_iterations, velocity_iterations
    steel: dict = field(default_factory=dict)  # Steel only: device, substeps, iterations, options (robotnode/runner/steel.py)
    joint_controller: str = ""  # "file.py:Class": the torque each physics step, your own (plugins.py); MuJoCo
    hardware: dict = field(default_factory=dict)  # kind hardware: the motors (robotnode/runner/hardware.py)
    joint_loads: bool = False  # MuJoCo, Isaac: the 6-DOF reaction at every joint (robotnode/joint_loads.py); off: no extra sensors
    sensor: dict = field(default_factory=dict)  # what the controller reads, as a real drive: delay, noise, encoder_bits (runner/sensor.py)


@dataclass
class Point:
    pos: np.ndarray
    rpy: np.ndarray | None = None  # None: the start's orientation


@dataclass
class ControllerConfig:
    kind: str = "reach"
    rate: float = 250.0
    kp: np.ndarray | None = None  # NaN: none sent (the runner's actuator gains)
    kd: np.ndarray | None = None
    feedforward: bool = True
    path: str = "joint"
    max_speed: float = 1.0
    max_acc: float = 3.0
    max_jerk: float = 30.0  # teleop: rad/s^3 per joint
    ik: str = "auto"  # inverse kinematics: auto | closed | numeric
    friction_comp: bool = True  # the drives' friction and damping (the actuator's) fed forward, and an integrator at rest (control/teleop.py)
    max_lin_speed: float = 0.25  # teleop line: the end-effector, m/s
    max_lin_acc: float = 1.0
    max_lin_jerk: float = 5.0
    max_ang_speed: float = 1.0  # rad/s
    max_ang_acc: float = 3.0
    max_ang_jerk: float = 15.0
    planners: dict[str, str] = field(default_factory=dict)  # teleop: more planners, name -> "file.py:Class"
    compliance: dict[str, str] = field(default_factory=dict)  # teleop: your control laws (modes beside force, impedance), name -> "file.py:Class"
    record_dir: str = ""  # teleop tasks: each recording also saved here (npz), when set
    home: np.ndarray | None = None  # the home task's joints (default robot.initial)
    points: list[Point] = field(default_factory=list)
    hold: float = 0.5
    cycles: int = 1


SHAPES = {"box": 3, "cylinder": 2, "sphere": 1}
IK_METHODS = ("auto", "closed", "numeric")
CONTROLLERS = ("reach", "task", "teleop", "replay")  # task: the task controller; teleop, replay: the same, with a
# teleop task from the start (the older configs)


@dataclass
class WorldObject:
    name: str
    shape: str
    size: np.ndarray
    pos: np.ndarray
    rpy: np.ndarray
    color: list[float] = field(default_factory=lambda: [0.6, 0.6, 0.6])
    collision: bool = True


@dataclass
class WorldConfig:
    ground: bool = False
    objects: list[WorldObject] = field(default_factory=list)
    assets: list = field(default_factory=list)  # robotnode.assets.WorldAsset: the library's equipment and sensors


@dataclass
class Config:
    robot: RobotConfig
    link: LinkConfig
    runner: RunnerConfig
    controller: ControllerConfig
    path: Path | None = None
    world: WorldConfig = field(default_factory=WorldConfig)
    sensors: list[SensorConfig] = field(default_factory=list)
    replays: dict[str, dict] = field(default_factory=dict)  # replay designs by name (robotnode/replay.py)
    folder: Path | None = None  # where the file names in it start: its own folder, or the one's it extends
    bearings: dict[str, dict] = field(default_factory=dict)  # per joint (or default): span, offset, rated_radial, rated_axial, rated_moment

    def sensor_channels(self) -> list[str]:
        """The robot's sensors' values, then the world's (robotnode/assets: IR sensors, laser banners)."""
        from robotnode.assets import world_sensors

        return [c for s in self.sensors for c in s.channels()] + [c for w in world_sensors(self.world) for c in w["channels"]]


def _hardware(hw, base: Path) -> dict:
    """runner.hardware with its files' paths made absolute (the driver's config, motorlab's folder): relative to the
    config file."""
    if hw is None:
        return {}
    if not isinstance(hw, dict):
        raise ValueError("runner.hardware: a mapping (robotnode/runner/hardware.py)")
    hw = dict(hw)
    if isinstance(hw.get("driver"), str):
        hw["driver"] = str((base / Path(hw["driver"]).expanduser()).resolve())
    if hw.get("motorlab"):
        hw["motorlab"] = str((base / Path(str(hw["motorlab"])).expanduser()).resolve())
    return hw


def _sensor(d) -> dict:
    from robotnode.runner.sensor import parse

    return parse(d)


def load(path: str | Path) -> Config:
    import yaml

    path = Path(path).resolve()
    d, folder = read(path)
    return from_dict(d, folder, path)


def read(path: str | Path) -> tuple[dict, Path]:
    """A config's YAML and the folder its file names start at. `extends: OTHER.yaml` (at the top level): another robot like that one. The
    other's keys, with this file's on top; not its data link topics (they follow robot.name, so both can run at once; link.joints is
    kept). The file names in both start at the other's folder."""
    import yaml

    path = Path(path).resolve()
    d = yaml.safe_load(path.read_text()) or {}
    if not isinstance(d, dict) or "extends" not in d:
        return d, path.parent
    base = (path.parent / Path(str(d.pop("extends"))).expanduser()).resolve()
    under = yaml.safe_load(base.read_text()) or {}
    if "extends" in under:
        raise ValueError(f"{path.name}: extends {base.name}, which extends another file: name that one")
    if not (d.get("robot") or {}).get("name"):
        raise ValueError(f"{path.name}: extends needs a robot.name of its own")
    joints = (under.pop("link", None) or {}).get("joints")
    if joints:
        under["link"] = {"joints": joints}

    def onto(a: dict, b: dict) -> dict:
        return {**a, **{k: onto(a[k], v) if isinstance(v, dict) and isinstance(a.get(k), dict) else v for k, v in b.items()}}

    return onto(under, d), base.parent


def from_dict(d: dict, base: Path, path: Path | None = None) -> Config:
    r = d.get("robot") or {}
    joints = [str(j) for j in r.get("joints") or []]
    if not r.get("urdf") or not joints:
        raise ValueError("robot: needs urdf and joints")
    n = len(joints)
    robot = RobotConfig(name=str(r.get("name") or "robot"), urdf=(base / Path(r["urdf"]).expanduser()).resolve(),
                        joints=joints, tip=str(r.get("tip") or ""),
                        initial=_vec(r.get("initial"), n, "robot.initial", 0.0),
                        base_pos=[float(x) for x in r.get("base_pos", [0, 0, 0])])
    lk = d.get("link") or {}
    name = robot.name
    link = LinkConfig(state=str(lk.get("state") or f"{name}_state"), command=str(lk.get("command") or f"{name}_command"),
                      status=str(lk.get("status") or f"{name}_status"),
                      target=str(lk.get("target") or f"{name}_target"),
                      joint_target=str(lk.get("joint_target") or f"{name}_joint_target"),
                      task=str(lk.get("task") or f"{name}_task"), record=str(lk.get("record") or f"{name}_record"),
                      request=str(lk.get("request") or f"{name}_request"), tasks=str(lk.get("tasks") or f"{name}_tasks"),
                      sensors=str(lk.get("sensors") or f"{name}_sensors"),
                      forward=str(lk.get("forward") or f"{name}_forward"),
                      joints={str(a): str(b) for a, b in (lk.get("joints") or {}).items()},
                      state_copies=[str(t) for t in (lk.get("state_copies") or [])])
    taken = [link.state, link.command, link.status, link.target, link.joint_target, link.task, link.record,
             link.request, f"{link.tasks}_controller", f"{link.tasks}_runner", link.sensors, link.forward,
             *link.state_copies]
    if len(set(taken)) != len(taken):
        raise ValueError(f"link: a topic named twice ({', '.join(taken)})")
    rn = d.get("runner") or {}
    act, act_folder, act_file = rn.get("actuator") or {}, base, None
    if isinstance(act, str):  # a file of its own
        import yaml

        f = act_file = (base / Path(act).expanduser()).resolve()
        act, act_folder = yaml.safe_load(f.read_text()) or {}, f.parent
    if not isinstance(act, dict):
        raise ValueError("runner.actuator: a file name or the actuator's keys")
    from robotnode.drive_mass import derived_urdf, mass_delta

    delta = mass_delta(act, n)
    if delta is not None:   # the drives are not the ones the URDF was drawn with: the model every backend reads has their mass instead
        robot.source_urdf = robot.urdf
        robot.urdf = derived_urdf(robot.urdf, robot.joints, delta)
    co = rn.get("collision") or {}
    unknown = set(co) - {"simulator", "check", "margin", "on_hit"}
    if unknown:
        raise ValueError(f"runner.collision: unknown {', '.join(sorted(unknown))}")
    collision = CollisionConfig(simulator=bool(co.get("simulator", False)), check=str(co.get("check", "none")),
                                margin=float(co.get("margin", 0.005)), on_hit=str(co.get("on_hit", "log")))
    if collision.check not in COLLISION_CHECKS:
        raise ValueError(f"runner.collision.check is {collision.check}: {' or '.join(COLLISION_CHECKS)}")
    if collision.on_hit not in ("log", "hold"):
        raise ValueError(f"runner.collision.on_hit is {collision.on_hit}: log or hold")
    opt = lambda k: None if rn.get(k) is None else _vec(rn[k], n, f"runner.{k}")  # noqa: E731
    runner = RunnerConfig(kind=str(rn.get("kind", "mujoco")), dt=float(rn.get("dt", 0.002)),
                          speed=float(rn.get("speed", 1.0)), publish_every=max(1, int(rn.get("publish_every", 2))),
                          kp=opt("kp"), kd=opt("kd"), command_timeout=float(rn.get("command_timeout", 0.2)),
                          duration=None if rn.get("duration") is None else float(rn["duration"]),
                          actuator=dict(act), actuator_folder=act_folder, actuator_file=act_file, collision=collision,
                          isaac=dict(rn.get("isaac") or {}), steel=dict(rn.get("steel") or {}), joint_loads=bool(rn.get("joint_loads", False)), joint_controller=str(rn.get("joint_controller") or ""),
                          hardware=_hardware(rn.get("hardware"), base), sensor=_sensor(rn.get("sensor")))
    c = d.get("controller") or {}
    points = []
    for k, p in enumerate(c.get("points") or []):
        if "pos" not in p:
            raise ValueError(f"controller.points[{k}]: needs pos")
        points.append(Point(pos=_vec(p["pos"], 3, "pos"), rpy=None if p.get("rpy") is None else _vec(p["rpy"], 3, "rpy")))
    planners = {str(k): str(v) for k, v in (c.get("planners") or {}).items()}
    taken = {"joint", "line"} & set(planners)
    if taken:
        raise ValueError(f"controller.planners: {', '.join(taken)} is a built-in planner's name")
    laws = {str(k): str(v) for k, v in (c.get("compliance") or {}).items()}
    taken = {"position", "joint", "cartesian_impedance", "force"} & set(laws)
    if taken:
        raise ValueError(f"controller.compliance: {', '.join(taken)} is a built-in mode's name")
    path_kind = str(c.get("path", "joint"))
    if path_kind not in ("joint", "line", *planners):
        raise ValueError(f"controller.path is {path_kind}: joint, line{''.join(', ' + k for k in planners)}")
    ik = str(c.get("ik", "auto"))
    if ik not in IK_METHODS:
        raise ValueError(f"controller.ik is {ik}: {', '.join(IK_METHODS)}")
    if str(c.get("kind", "reach")) not in CONTROLLERS:
        raise ValueError(f"controller.kind is {c.get('kind')}: {' or '.join(CONTROLLERS)}")
    ctrl = ControllerConfig(kind=str(c.get("kind", "reach")), rate=float(c.get("rate", 250.0)),
                            kp=_vec(c.get("kp"), n, "controller.kp", np.nan),
                            kd=_vec(c.get("kd"), n, "controller.kd", np.nan),
                            feedforward=bool(c.get("feedforward", True)), path=path_kind,
                            max_speed=float(c.get("max_speed", 1.0)), max_acc=float(c.get("max_acc", 3.0)),
                            max_jerk=float(c.get("max_jerk", 30.0)), ik=ik, friction_comp=bool(c.get("friction_comp", True)),
                            max_lin_speed=float(c.get("max_lin_speed", 0.25)), max_lin_acc=float(c.get("max_lin_acc", 1.0)),
                            max_lin_jerk=float(c.get("max_lin_jerk", 5.0)),
                            max_ang_speed=float(c.get("max_ang_speed", 1.0)), max_ang_acc=float(c.get("max_ang_acc", 3.0)),
                            max_ang_jerk=float(c.get("max_ang_jerk", 15.0)),
                            planners=planners, compliance=laws, record_dir=str(c.get("record_dir") or ""),
                            home=None if c.get("home") is None else _vec(c["home"], n, "controller.home"),
                            points=points, hold=float(c.get("hold", 0.5)), cycles=max(1, int(c.get("cycles", 1))))
    sensors = []
    for k, sd in enumerate(d.get("sensors") or []):
        bad = set(sd) - {"name", "kind", "link"}
        if bad or not sd.get("link") or sd.get("kind") not in SENSORS:
            raise ValueError(f"sensors[{k}]: name, kind ({', '.join(SENSORS)}) and link")
        sensors.append(SensorConfig(str(sd.get("name") or f"{sd['kind']}_{k}"), str(sd["kind"]), str(sd["link"])))
    if len({x.name for x in sensors}) != len(sensors):
        raise ValueError("sensors: a name taken twice")
    replays = d.get("replays") or {}
    if not isinstance(replays, dict) or not all(isinstance(v, dict) for v in replays.values()):
        raise ValueError("replays: designs by name ({name: {duration, rate, initial, joints, ...}})")
    bearings = {}
    if "bearings" in d or runner.joint_loads:
        from robotnode.joint_loads import bearings_of, sensor_name, urdf_joints

        if d.get("bearings"):
            bearings_of(d["bearings"], robot.joints)   # said now if wrong
            bearings = {str(k): dict(v) for k, v in d["bearings"].items()}
        if runner.joint_loads:  # a force/torque sensor at each joint (the child link's frame is the joint's)
            info = urdf_joints(robot.urdf)
            missing = [j for j in robot.joints if j not in info]
            if missing:
                raise ValueError(f"runner.joint_loads: {', '.join(missing)} not in the URDF")
            sensors += [SensorConfig(sensor_name(j), "force_torque", info[j][0]) for j in robot.joints]
    return Config(robot, link, runner, ctrl, path, world_from_dict(d.get("world") or {}, base), sensors,
                  {str(k): dict(v) for k, v in replays.items()}, folder=base if path else None, bearings=bearings)


def world_from_dict(w: dict, base: Path | None = None) -> WorldConfig:
    """base: where the assets' relative URDF paths start (the file's folder)."""
    unknown = set(w) - {"ground", "objects", "assets"}
    if unknown:
        raise ValueError(f"world: unknown {', '.join(sorted(unknown))}")
    objects, names = [], set()
    for k, o in enumerate(w.get("objects") or []):
        where = f"world.objects[{k}]"
        bad = set(o) - {"name", "shape", "size", "pos", "rpy", "color", "collision"}
        if bad:
            raise ValueError(f"{where}: unknown {', '.join(sorted(bad))}")
        shape = str(o.get("shape", "box"))
        if shape not in SHAPES:
            raise ValueError(f"{where}.shape is {shape}: {', '.join(SHAPES)}")
        size = np.asarray(o.get("size", [0.1] * SHAPES[shape]), float).ravel()
        if size.shape != (SHAPES[shape],) or (size <= 0).any():
            raise ValueError(f"{where}.size: {SHAPES[shape]} positive numbers for a {shape}")
        name = str(o.get("name") or f"{shape}_{k}")
        if name in names:
            raise ValueError(f"{where}: the name {name} is taken")
        names.add(name)
        objects.append(WorldObject(name, shape, size, _vec(o.get("pos"), 3, f"{where}.pos", 0.0),
                                   _vec(o.get("rpy"), 3, f"{where}.rpy", 0.0),
                                   [float(c) for c in o.get("color", [0.6, 0.6, 0.6])][:4],
                                   bool(o.get("collision", True))))
    from robotnode.assets import asset_from_dict

    assets = [asset_from_dict(a, k, base) for k, a in enumerate(w.get("assets") or [])]
    taken = names & {a.name for a in assets}
    if taken or len({a.name for a in assets}) != len(assets):
        raise ValueError(f"world.assets: a name taken twice ({', '.join(sorted(taken)) or 'between the assets'})")
    return WorldConfig(bool(w.get("ground", False)), objects, assets)
