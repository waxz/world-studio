"""What plays the robot: the loop (base.py) and the robots it drives.

  mujoco.py   MuJoCo (simulator), the URDF on a fixed base, joints as servos
  (the real hardware: a later step, a backend with the same calls)
"""

from __future__ import annotations

from robotnode.config import Config
from robotnode.runner.base import Runner


def make_robot(cfg: Config, log=print):
    if cfg.runner.kind == "mujoco":
        from robotnode.runner.mujoco import MujocoRobot

        return MujocoRobot(cfg, log)
    raise ValueError(f"runner.kind is {cfg.runner.kind}: mujoco (hardware comes later)")


__all__ = ["Runner", "make_robot"]
