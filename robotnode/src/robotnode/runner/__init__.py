"""What plays the robot: the loop (base.py) and the robots it drives.

  mujoco.py   MuJoCo (simulator), the URDF on a fixed base, joints driven by the configured actuator
  isaac.py    Isaac Sim (PhysX), the same; in Isaac Sim's Python
  steel.py    Steel (Skild AI's GPU solver in NVIDIA's Newton), the same; Newton and Warp in the nodes' Python
  hardware.py the real robot: motors driven by motorlab (the motor-driver repo), a safety guard a joint
"""

from __future__ import annotations

from robotnode.config import Config
from robotnode.runner.base import Runner


def make_robot(cfg: Config, log=print):
    if cfg.runner.kind == "mujoco":
        from robotnode.runner.mujoco import MujocoRobot

        return MujocoRobot(cfg, log)
    if cfg.runner.kind == "isaac":
        from robotnode.runner.isaac import IsaacRobot

        return IsaacRobot(cfg, log)
    if cfg.runner.kind == "steel":
        from robotnode.runner.steel import SteelRobot

        return SteelRobot(cfg, log)
    if cfg.runner.kind == "hardware":
        from robotnode.runner.hardware import HardwareRobot

        return HardwareRobot(cfg, log)
    raise ValueError(f"runner.kind is {cfg.runner.kind}: mujoco, isaac, steel or hardware")


__all__ = ["Runner", "make_robot"]
