"""The reach controller: the tool to each point in turn, held there, `cycles` times.

At the first state it plans everything: from the measured angles, each point's joints by inverse kinematics (seeded
by the previous point's, so the arm keeps its configuration), a move to it (joint space or a straight tool line) and a
hold. Each step it samples the plan at the robot's time since the start and commands the joints there (q, dq), with
the torque the planned motion needs (RNEA) as feed-forward, and the config's gains. At the end of each hold it
measures how far the tool is from the point (forward kinematics of the measured angles): `reached`.

The robot's time (the state's t) drives it, so a simulator running faster or slower than real time is followed.
"""

from __future__ import annotations

import numpy as np

from robotnode.config import Config
from robotnode.control.kinematics import Kinematics, rotation_error, rpy_matrix
from robotnode.control.planner import JointMove, LineMove

PHASES = ["move", "hold"]


class Reach:
    def __init__(self, cfg: Config, kin: Kinematics | None = None, log=print):
        self.cfg, self.c = cfg, cfg.controller
        if not self.c.points:
            raise ValueError("controller.points: none")
        self.kin = kin or Kinematics(cfg.robot.urdf, cfg.robot.joints, cfg.robot.tip)
        self.kin.ik_method = cfg.controller.ik
        self.log = log
        self.commands = [f"point {k + 1}" for k in range(len(self.c.points))]
        self.phases = PHASES
        self.plan: list[dict] = []
        self.t0 = None
        self.reached: list[dict] = []
        self._checked = set()

    # ---- the plan --------------------------------------------------------------------------------------------------
    def start(self, t: float, q) -> None:
        self.t0 = float(t)
        q = np.asarray(q, float)
        _, R_start = self.kin.tip_pose(q)
        c, t_at, plan = self.c, 0.0, []
        for cycle in range(c.cycles):
            for k, p in enumerate(c.points):
                R = R_start if p.rpy is None else rpy_matrix(p.rpy)
                if c.path == "line":
                    move = LineMove(self.kin, q, p.pos, R, c.max_speed, c.max_acc)
                    q1 = move.q[-1]
                else:
                    q1, _, _ = self.kin.ik(p.pos, R, q)
                    move = JointMove(q, q1, c.max_speed, c.max_acc)
                plan.append({"phase": "move", "point": k, "cycle": cycle, "t0": t_at, "T": move.T, "move": move})
                t_at += move.T
                plan.append({"phase": "hold", "point": k, "cycle": cycle, "t0": t_at, "T": c.hold, "q": q1,
                             "pos": p.pos, "R": R})
                t_at += c.hold
                q = q1
        self.plan, self.total = plan, t_at
        self.log(f"[reach] {len(c.points)} points x {c.cycles}, {c.path} path: {t_at:.2f} s planned")

    # ---- each step -------------------------------------------------------------------------------------------------
    def step(self, t: float, q_measured) -> tuple[dict, dict]:
        """(command {q, dq, tau_ff, kp, kd}, status {command, phase, state}) at the robot's time t."""
        if self.t0 is None:
            self.start(t, q_measured)
        e = float(t) - self.t0
        seg = next((s for s in self.plan if e < s["t0"] + s["T"]), None)
        done = seg is None
        if done:
            seg = self.plan[-1]
        if seg["phase"] == "move":
            q, dq, ddq = seg["move"].sample(e - seg["t0"])
        else:
            q, dq, ddq = seg["q"], np.zeros_like(seg["q"]), np.zeros_like(seg["q"])
        # the end of a hold: how close the tool came
        for s in self.plan:
            key = (s["cycle"], s["point"])
            if s["phase"] == "hold" and key not in self._checked and e >= s["t0"] + s["T"]:
                self._checked.add(key)
                p, R = self.kin.tip_pose(q_measured)
                r = {"cycle": s["cycle"], "point": s["point"], "t": float(t),
                     "pos_error": float(np.linalg.norm(s["pos"] - p)),
                     "rot_error": float(np.linalg.norm(rotation_error(s["R"], R)))}
                self.reached.append(r)
                self.log(f"[reach] point {s['point'] + 1} (cycle {s['cycle'] + 1}): {r['pos_error'] * 1e3:.2f} mm, "
                         f"{np.degrees(r['rot_error']):.2f} deg off")
        tau = self.kin.inverse_dynamics(q, dq, ddq) if self.c.feedforward else None
        cmd = {"q": q, "dq": dq, "tau_ff": tau, "kp": self.c.kp, "kd": self.c.kd}
        status = {"command": seg["point"], "phase": seg["phase"], "state": "done" if done else "running"}
        return cmd, status

    @property
    def done(self) -> bool:
        return len(self._checked) == len(self.plan) // 2 and bool(self.plan)
