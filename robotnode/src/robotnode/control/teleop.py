"""The teleop controller: a frame of the robot (the end-effector) follows a target pose that another program sends
(link.target, PoseTarget: worldstudio's Teleop tab, or `python -m robotnode target`).

Each new target (one sent again is skipped): inverse kinematics for the target's frame (meta.frame, any frame of the URDF: the end-effector can
change at any time; default robot.tip), seeded by the joints commanded now, so the arm keeps its configuration;
meta.orientation "position" leaves the orientation free. An unreachable target is refused (said in RunStatus's
message) and the arm stays on its way to the last one it could reach.

Each step: the commanded joints move toward the IK solution under controller.max_speed (rad/s) and max_acc (rad/s²),
per joint, slowing down to stop on it (no overshoot): q, dq and the torque the motion needs (RNEA) as feed-forward,
with the config's gains. Before the first target it holds the joints where they were at its first state.

Phases (RunStatus): wait (no target yet), move (on its way), hold (there). It is never done: it runs until stopped.
"""

from __future__ import annotations

import numpy as np

from robotnode.config import Config
from robotnode.control.kinematics import Kinematics

PHASES = ["wait", "move", "hold"]


def quat_matrix(w: float, x: float, y: float, z: float) -> np.ndarray:
    n = np.sqrt(w * w + x * x + y * y + z * z)
    if not np.isfinite(n) or n < 1e-9:
        raise ValueError("the target's quaternion is not a rotation")
    w, x, y, z = w / n, x / n, y / n, z / n
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def track(q, v, goal, dt: float, vmax, amax):
    """One step of q toward goal: speed at most vmax, acceleration at most amax, per joint, stopping on the goal.
    (q, v, a) after it.

    The braking speed is the discrete one. Slowing by dv = amax dt a step from m dv + r down to r, then 0, covers
    dt (dv m (m + 1) / 2 + (m + 1) r): m whole steps (the most that fit in the distance left) and r < dv for the
    rest, so the speeds step down by dv exactly and the last one stops within the limit. (The continuous
    sqrt(2 amax e) brakes a step too late at the end: an overshoot, and an acceleration spike of 10x the limit.)"""
    q, v, goal = np.asarray(q, float), np.asarray(v, float), np.asarray(goal, float)
    if dt <= 0:
        return q.copy(), v.copy(), np.zeros_like(q)
    e = goal - q
    dv = amax * dt
    d = np.abs(e)
    m = np.floor(-0.5 + np.sqrt(0.25 + 2.0 * d / np.maximum(dv * dt, 1e-300)))
    r = (d - dt * dv * m * (m + 1) / 2.0) / ((m + 1) * dt)
    v_des = np.sign(e) * np.minimum(vmax, m * dv + np.maximum(r, 0.0))
    v_new = np.clip(v_des, v - dv, v + dv)
    # this step reaches the goal: on it, at rest next step. Only when that keeps the limit (a new goal nearer than the
    # joint can stop: it passes and comes back)
    land = (np.abs(v_new * dt) >= np.abs(e)) & (np.abs(e / dt - v) <= dv * (1 + 1e-9))
    v_new = np.where(land, e / dt, v_new)
    q_new = np.where(land, goal, q + v_new * dt)
    return q_new, v_new, (v_new - v) / dt


class Teleop:
    def __init__(self, cfg: Config, kin: Kinematics | None = None, bus=None, log=print, reader=None):
        self.cfg, self.c, self.log = cfg, cfg.controller, log
        self.commands = ["teleop"]
        self.phases = PHASES
        self._kins: dict[str, Kinematics] = {}
        if kin is not None:
            self._kins[kin.model.frames[kin.tip].name] = kin
        self.tip = cfg.robot.tip
        if reader is None:
            from linkmsg import PoseTarget

            from robotnode.link import _reader

            reader = _reader(cfg.link.target, PoseTarget, bus)
        self.target_r = reader
        self.q = self.v = None  # the joints commanded, their speed
        self.t = None
        self.goal = None  # the joints the newest reachable target needs
        self.target = None  # {"pos", "R" or None, "frame", "t"}
        self.targets = 0
        self.message = ""
        self.done = False
        self._last_key = None

    def kin(self, frame: str) -> Kinematics:
        if frame not in self._kins:
            self._kins[frame] = Kinematics(self.cfg.robot.urdf, list(self.cfg.robot.joints), frame)
        return self._kins[frame]

    # ---- the target -------------------------------------------------------------------------------------------------
    def _read_target(self) -> None:
        f = self.target_r.latest()
        if f is None:
            return
        meta = f.layout.meta or {}
        names = list(f.layout.names)
        vals = dict(zip(names, np.asarray(f["values"], float).ravel()))
        frame = str(meta.get("frame") or self.tip)
        key = (frame, meta.get("orientation"), tuple(np.round([vals.get(n, np.nan) for n in names], 9)))
        if key == self._last_key:  # the same target again (a sender repeats it for controllers that start later)
            return
        self._last_key = key
        try:
            pos = np.array([vals["x"], vals["y"], vals["z"]])
            R = None if meta.get("orientation") == "position" else quat_matrix(vals["qw"], vals["qx"], vals["qy"], vals["qz"])
            self.set_target(pos, R, frame)
        except (KeyError, ValueError) as e:
            self.message = f"target refused: {e}"
            self.log(f"[teleop] {self.message}")

    def set_target(self, pos, R=None, frame: str | None = None) -> bool:
        """A new target (the base frame). True when it is reachable; else refused, the goal kept."""
        frame = frame or self.tip
        seed = self.q if self.q is not None else np.asarray(self.cfg.robot.initial, float)
        try:
            kin = self.kin(frame)
            goal, ep, er = kin.ik(np.asarray(pos, float), R, q0=self.goal if self.goal is not None else seed)
        except ValueError as e:
            self.message = f"unreachable: {e}"
            return False
        self.goal = goal
        self.target = {"pos": np.asarray(pos, float), "R": R, "frame": frame}
        self.targets += 1
        self.message = ""
        return True

    # ---- each step --------------------------------------------------------------------------------------------------
    def step(self, t: float, q_measured) -> tuple[dict, dict]:
        """(command {q, dq, tau_ff, kp, kd}, status {command, phase, state, message}) at the robot's time t."""
        if self.q is None:
            self.q = np.asarray(q_measured, float).copy()
            self.v = np.zeros_like(self.q)
        self._read_target()
        dt = 0.0 if self.t is None else min(max(float(t) - self.t, 0.0), 0.05)
        self.t = float(t)
        a = np.zeros_like(self.q)
        if self.goal is not None:
            self.q, self.v, a = track(self.q, self.v, self.goal, dt, self.c.max_speed, self.c.max_acc)
        if self.goal is None:
            phase = "wait"
        elif np.max(np.abs(self.goal - self.q)) > 1e-6 or np.max(np.abs(self.v)) > 1e-6:
            phase = "move"
        else:
            phase = "hold"
        tau = self.kin(self.tip).inverse_dynamics(self.q, self.v, a) if self.c.feedforward else None
        cmd = {"q": self.q.copy(), "dq": self.v.copy(), "tau_ff": tau, "kp": self.c.kp, "kd": self.c.kd}
        return cmd, {"command": 0, "phase": phase, "state": "running", "message": self.message}
