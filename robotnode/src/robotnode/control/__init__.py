"""Controller algorithms and the loop that runs one on the link.

A controller has `commands` and `phases` (names for RunStatus), `step(t, q) -> (command, status)` at the robot's time
t with the measured angles q, and `done`. ControllerNode runs it on a ControllerSide: each new state, at most `rate`
times a second of the robot's time, one step, one command, one status. A state written more than `max_age` s ago (its
wall stamp) is skipped: a fastmq subscriber that attaches can be handed one old message first, and a plan started
from it begins in the past.

  kinematics.py  Pinocchio: tip pose, Jacobian, inverse kinematics, inverse dynamics
  planner.py     JointMove (quintic, joint space), LineMove (straight tool line)
  reach.py       Reach: the tool to each point in turn
  teleop.py      Teleop: an end-effector follows the target pose on link.target
"""

from __future__ import annotations

import time

from robotnode.config import Config


def make(cfg: Config, log=print, bus=None):
    if cfg.controller.kind == "reach":
        from robotnode.control.reach import Reach

        return Reach(cfg, log=log)
    if cfg.controller.kind in ("task", "teleop", "replay"):
        from robotnode.control.teleop import Teleop

        if not cfg.robot.tip:
            raise ValueError("controller task: robot.tip (the default end-effector) is needed")
        return Teleop(cfg, bus=bus, log=log)
    raise ValueError(f"controller.kind is {cfg.controller.kind}: reach, task or teleop")


class ControllerNode:
    max_age = 0.1  # s

    def __init__(self, cfg: Config, controller=None, bus=None, log=print):
        from robotnode.link import ControllerSide

        self.cfg, self.log = cfg, log
        self.ctrl = controller or make(cfg, log, bus)
        self.side = ControllerSide(cfg, bus, self.ctrl.commands, self.ctrl.phases)
        rec = getattr(self.ctrl, "rec", None)
        if rec is not None:  # the recordings' topics made now: fastmq's readers attach to a topic a moment after it
            rec.open()       # appears, and would miss a first recording's start
        self.period = 1.0 / cfg.controller.rate
        self.t_last = None
        self.steps = 0
        self._lost = False  # the runner started again under a controller that cannot go on (_runner_restarted)
        self.stale = 0

    def poll(self) -> bool:
        """One step if a new state is due. True when it stepped."""
        st = self.side.state()
        if self._lost:
            return False
        if st is not None and time.time() - st.wall > self.max_age:
            self.stale += 1
            return False
        if st is not None and self.t_last is not None and st.t < self.t_last - 1e-9 and not self._runner_restarted(st):
            return False
        if st is None or (self.t_last is not None and st.t < self.t_last + self.period - 1e-9):
            return False
        self.t_last = st.t
        if hasattr(self.ctrl, "observe"):  # the whole state (speed, torque), for a controller that wants it
            self.ctrl.observe(st)
        cmd, status = self.ctrl.step(st.t, st.q)
        self.side.command(st.t, **cmd)
        self.side.status(st.t, status["command"], status["phase"], status["state"], status.get("message"))
        self.steps += 1
        return True

    def _runner_restarted(self, st) -> bool:
        """The robot's clock went back: its runner started again, and the arm may stand elsewhere (it sank with its motors off, it was
        moved by hand). The controller goes on from where the arm is; one that cannot sends nothing more. Without this it waited
        until the new clock passed the old one, then commanded the old pose at once, at full gains."""
        if hasattr(self.ctrl, "restarted"):
            self.log("[control] the robot's runner started again: going on from where the arm is")
            self.ctrl.restarted(st)
            self.t_last = None
            return True
        if not self._lost:
            self._lost = True
            self.log("[control] the robot's runner started again: this controller cannot go on from there; start it again")
        return False

    def run(self, timeout: float = 5.0, linger: float = 1.0) -> int:
        """Until the controller is done (then `linger` s more, holding), or no state for `timeout` s. 0 when done."""
        last = time.monotonic()
        done_at = None
        while True:
            if self.poll():
                last = time.monotonic()
            else:
                time.sleep(0.0002)
            if self.ctrl.done and done_at is None:
                done_at = time.monotonic()
            if done_at is not None and time.monotonic() - done_at > linger:
                return 0
            if time.monotonic() - last > timeout:
                self.log(f"[control] no state from the robot for {timeout:g} s"
                         + (" (none yet: is the runner running?)" if self.steps == 0 else ""))
                return 1
