"""The config file every part reads: the robot, the link's topics, the runner, the controller.

    robot:
      name: ur5e
      urdf: ../../examples/robots/ur5e/ur5e.urdf      # relative to this file
      joints: [shoulder_pan_joint, ...]                # the order of every array
      tip: tool0                                       # the frame the controller moves
      initial: [0, -1.57, 1.57, -1.57, -1.57, 0]       # rad: where the runner starts it
    link:                                              # topics, {ns}_{name} (linkmsg), ns from STUDIO_LINK_NS
      state: ur5e_state
      command: ur5e_command
      status: ur5e_status
      joints: {}                                       # the robot's joint name -> the name on the link
    runner:
      kind: mujoco
      dt: 0.002                                        # s a step
      speed: 1.0                                       # 1: real time; 0: as fast as it goes
      publish_every: 2                                 # steps between states (250 Hz)
      kp: [...]                                        # the gains when a command has none (and before the first)
      kd: [...]
      command_timeout: 0.2                             # s without a new command: held where it is (kp, kd above)
    controller:
      kind: reach
      rate: 250                                        # Hz
      kp: [...]
      kd: [...]
      feedforward: true                                # the torque the planned motion needs (Pinocchio, RNEA)
      path: joint                                      # joint (quintic in joint space) | line (straight tool path)
      max_speed: 1.0                                   # rad/s per joint (joint) or m/s of the tool (line)
      max_acc: 3.0
      points:                                          # in the robot's base frame
        - {pos: [0.45, 0.25, 0.30]}                    # orientation: rpy [r, p, y] (rad), or the start's
        - {pos: [0.45, -0.25, 0.30]}
      hold: 0.5                                        # s at each point
      cycles: 2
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


@dataclass
class LinkConfig:
    state: str
    command: str
    status: str
    joints: dict[str, str] = field(default_factory=dict)  # robot's -> the link's

    def link_names(self, joints: list[str]) -> list[str]:
        return [self.joints.get(j, j) for j in joints]


@dataclass
class RunnerConfig:
    kind: str = "mujoco"
    dt: float = 0.002
    speed: float = 1.0
    publish_every: int = 2
    kp: np.ndarray | None = None
    kd: np.ndarray | None = None
    command_timeout: float = 0.2
    duration: float | None = None  # s; None: until stopped


@dataclass
class Point:
    pos: np.ndarray
    rpy: np.ndarray | None = None  # None: the start's orientation


@dataclass
class ControllerConfig:
    kind: str = "reach"
    rate: float = 250.0
    kp: np.ndarray | None = None
    kd: np.ndarray | None = None
    feedforward: bool = True
    path: str = "joint"
    max_speed: float = 1.0
    max_acc: float = 3.0
    points: list[Point] = field(default_factory=list)
    hold: float = 0.5
    cycles: int = 1


@dataclass
class Config:
    robot: RobotConfig
    link: LinkConfig
    runner: RunnerConfig
    controller: ControllerConfig
    path: Path | None = None


def load(path: str | Path) -> Config:
    import yaml

    path = Path(path).resolve()
    return from_dict(yaml.safe_load(path.read_text()) or {}, path.parent, path)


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
                      joints={str(a): str(b) for a, b in (lk.get("joints") or {}).items()})
    rn = d.get("runner") or {}
    runner = RunnerConfig(kind=str(rn.get("kind", "mujoco")), dt=float(rn.get("dt", 0.002)),
                          speed=float(rn.get("speed", 1.0)), publish_every=max(1, int(rn.get("publish_every", 2))),
                          kp=_vec(rn.get("kp"), n, "runner.kp", 100.0), kd=_vec(rn.get("kd"), n, "runner.kd", 10.0),
                          command_timeout=float(rn.get("command_timeout", 0.2)),
                          duration=None if rn.get("duration") is None else float(rn["duration"]))
    c = d.get("controller") or {}
    points = []
    for k, p in enumerate(c.get("points") or []):
        if "pos" not in p:
            raise ValueError(f"controller.points[{k}]: needs pos")
        points.append(Point(pos=_vec(p["pos"], 3, "pos"), rpy=None if p.get("rpy") is None else _vec(p["rpy"], 3, "rpy")))
    path_kind = str(c.get("path", "joint"))
    if path_kind not in ("joint", "line"):
        raise ValueError(f"controller.path is {path_kind}: joint or line")
    ctrl = ControllerConfig(kind=str(c.get("kind", "reach")), rate=float(c.get("rate", 250.0)),
                            kp=_vec(c.get("kp"), n, "controller.kp", runner.kp),
                            kd=_vec(c.get("kd"), n, "controller.kd", runner.kd),
                            feedforward=bool(c.get("feedforward", True)), path=path_kind,
                            max_speed=float(c.get("max_speed", 1.0)), max_acc=float(c.get("max_acc", 3.0)),
                            points=points, hold=float(c.get("hold", 0.5)), cycles=max(1, int(c.get("cycles", 1))))
    return Config(robot, link, runner, ctrl, path)
