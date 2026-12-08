"""The teleop controller: a frame of the robot (the end-effector) follows a target pose that another program sends
(link.target, PoseTarget: worldstudio's Teleop tab, or `python -m robotnode target`).

Each new target (one sent again is skipped): inverse kinematics for the target's frame (meta.frame, any frame of the
URDF that moves; default robot.tip), seeded by the last goal, so the arm keeps its configuration; meta.orientation
"position" leaves the orientation free. An unreachable target is refused (said in RunStatus's message) and the arm
keeps going to the last one it could reach.

Two planners; a target names its own (meta.path), else controller.path:

  joint  the joints move toward the IK solution under controller.max_speed and max_acc, per joint, braking to stop on
         it. Quick and always within the joints' limits, but the end-effector's path between is not a line, and a
         target that only turns the tool moves it too.
  line   the end-effector moves along the straight line to the target and turns about one axis (a geodesic) at the
         same time, under max_lin_speed / max_lin_acc and max_ang_speed / max_ang_acc, both finishing together: a
         target that only turns the tool turns it in place. A look-ahead along the line (IK at 12 poses) slows the
         whole move where the joints' max_speed and max_acc need it, braking included. Each step, differential inverse kinematics (damped least
         squares, two Newton steps from the joints commanded) follows this reference; when a joint would go over
         max_speed or max_acc, the whole step is shortened (the reference too), so the path stays the line, slower
         there. The joints' range limits stop it (said in the message).

Both: the same discrete braking rule (track, track_vec): no overshoot, never over the limits, also when the target
moves while it moves. A planner change mid-motion carries the velocity over. Each command: q, dq and the torque the
motion needs (RNEA) as feed-forward, with the config's gains. Before the first target it holds the joints where they
were at its first state.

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


def _braking_speed(d, dt: float, amax):
    """The speed to have with the distance d left (discrete braking, see track)."""
    dv = amax * dt
    m = np.floor(-0.5 + np.sqrt(0.25 + 2.0 * d / np.maximum(dv * dt, 1e-300)))
    r = (d - dt * dv * m * (m + 1) / 2.0) / ((m + 1) * dt)
    return m * dv + np.maximum(r, 0.0)


def track_vec(x, v, goal, dt: float, vmax: float, amax: float):
    """track for a vector as one: it heads straight for the goal (a straight line from rest), its speed at most vmax and
    the change of its velocity at most amax dt a step (in norm). (x, v, a) after it."""
    x, v, goal = np.asarray(x, float), np.asarray(v, float), np.asarray(goal, float)
    if dt <= 0:
        return x.copy(), v.copy(), np.zeros_like(x)
    e = goal - x
    d = float(np.linalg.norm(e))
    dv = amax * dt
    v_des = e / d * min(vmax, float(_braking_speed(d, dt, amax))) if d > 0 else np.zeros_like(x)
    dvv = v_des - v
    n = float(np.linalg.norm(dvv))
    if n > dv:
        dvv *= dv / n
    v_new = v + dvv
    if np.linalg.norm(v_new * dt) >= d and np.linalg.norm(e / dt - v) <= dv * (1 + 1e-9):  # on it
        return goal.copy(), e / dt, (e / dt - v) / dt
    return x + v_new * dt, v_new, (v_new - v) / dt


def move_time(d: float, vmax: float, amax: float) -> float:
    """The time of a rest-to-rest move of d under vmax and amax (a trapezoid, or a triangle)."""
    if d <= 0 or vmax <= 0 or amax <= 0:
        return 0.0
    return 2.0 * np.sqrt(d / amax) if d < vmax * vmax / amax else d / vmax + vmax / amax


def step_scale(v_q, v, dt: float, vmax, amax) -> float:
    """The largest s in [0, 1] for which the joints' speed s v_q stays within vmax and its change from v within
    amax dt, joint by joint. When no s keeps the acceleration (the joints cannot slow down as hard as the line asks),
    1: the line is kept and the limit passed (rare: the Cartesian limits are well inside)."""
    v_q, v = np.asarray(v_q, float), np.asarray(v, float)
    da = np.asarray(amax, float) * dt * np.ones_like(v_q)
    vm = np.asarray(vmax, float) * np.ones_like(v_q)
    hi, lo = 1.0, 0.0
    for vq, vi, a, m in zip(v_q, v, da, vm):
        if abs(vq) < 1e-12:
            continue
        hi = min(hi, m / abs(vq))
        b1, b2 = (vi - a) / vq, (vi + a) / vq
        lo, hi = max(lo, min(b1, b2)), min(hi, max(b1, b2))
    return hi if lo <= hi else 1.0


PATHS = ("joint", "line")


class Teleop:
    def __init__(self, cfg: Config, kin: Kinematics | None = None, bus=None, log=print, reader=None):
        self.cfg, self.c, self.log = cfg, cfg.controller, log
        self.commands = ["teleop"]
        self.phases = PHASES
        self._kins: dict[str, Kinematics] = {}
        if kin is not None:
            self._kins[kin.model.frames[kin.tip].name] = kin
        self.tip = cfg.robot.tip
        self.default_path = self.c.path if self.c.path in PATHS else "joint"
        if reader is None:
            from linkmsg import PoseTarget

            from robotnode.link import _reader

            reader = _reader(cfg.link.target, PoseTarget, bus)
        self.target_r = reader
        self.q = self.v = None  # the joints commanded, their speed
        self.t = None
        self.goal = None  # the joints the newest reachable target needs (its IK solution)
        self.target = None  # {"pos", "R" or None, "frame", "path"}
        self.cart = None  # line: the reference {"p", "R", "v", "w", "k_lin", "k_ang"} (base frame)
        self.targets = 0
        self.message = ""
        self.limited = ""  # line: what slowed or stopped the last step
        self.done = False
        self._last_key = None

    def kin(self, frame: str) -> Kinematics:
        if frame not in self._kins:
            self._kins[frame] = Kinematics(self.cfg.robot.urdf, list(self.cfg.robot.joints), frame)
        return self._kins[frame]

    @property
    def path(self) -> str:
        return self.target["path"] if self.target is not None else self.default_path

    # ---- the target -------------------------------------------------------------------------------------------------
    def _read_target(self) -> None:
        f = self.target_r.latest()
        if f is None:
            return
        meta = f.layout.meta or {}
        names = list(f.layout.names)
        vals = dict(zip(names, np.asarray(f["values"], float).ravel()))
        frame = str(meta.get("frame") or self.tip)
        key = (frame, meta.get("orientation"), meta.get("path"), tuple(np.round([vals.get(n, np.nan) for n in names], 9)))
        if key == self._last_key:  # the same target again (a sender repeats it for controllers that start later)
            return
        self._last_key = key
        try:
            pos = np.array([vals["x"], vals["y"], vals["z"]])
            R = None if meta.get("orientation") == "position" else quat_matrix(vals["qw"], vals["qx"], vals["qy"], vals["qz"])
            self.set_target(pos, R, frame, meta.get("path"))
        except (KeyError, ValueError) as e:
            self.message = f"target refused: {e}"
            self.log(f"[teleop] {self.message}")

    def set_target(self, pos, R=None, frame: str | None = None, path: str | None = None) -> bool:
        """A new target (the base frame), reached by `path` (joint or line; None: the config's). True when it is
        reachable; else refused, the goal kept."""
        frame = frame or self.tip
        path = path or self.default_path
        if path not in PATHS:
            self.message = f"target refused: path {path} ({' or '.join(PATHS)})"
            return False
        seed = self.q if self.q is not None else np.asarray(self.cfg.robot.initial, float)
        try:
            kin = self.kin(frame)
            goal, ep, er = kin.ik(np.asarray(pos, float), R, q0=self.goal if self.goal is not None else seed)
        except ValueError as e:
            self.message = f"unreachable: {e}"
            return False
        new_frame = self.target is None or self.target["frame"] != frame
        self.goal = goal
        self.target = {"pos": np.asarray(pos, float), "R": R, "frame": frame, "path": path}
        if path == "line":
            if new_frame or self.cart is None:
                self._start_line(kin)
            c = self.cart
            if R is None:  # the orientation free: no turn planned, the IK solves for the position only
                c["goal_R"] = c["R"].copy()
                c["w"] = np.zeros(3)
            else:
                c["goal_R"] = np.asarray(R, float)
            # translation and rotation in step: the quicker is slowed to finish with the other (time scaled by k:
            # its speed limit by k, its acceleration limit by k^2)
            d_lin = float(np.linalg.norm(pos - c["p"]))
            d_ang = float(np.linalg.norm(kin.pin.log3(c["goal_R"] @ c["R"].T)))
            d_lin, d_ang = (d_lin if d_lin > 1e-9 else 0.0), (d_ang if d_ang > 1e-9 else 0.0)  # log3(R R^T) ~ 1e-16
            t_lin = move_time(d_lin, self.c.max_lin_speed, self.c.max_lin_acc)
            t_ang = move_time(d_ang, self.c.max_ang_speed, self.c.max_ang_acc)
            T = max(t_lin, t_ang)
            c["k_lin"] = t_lin / T if T > 0 and t_lin > 0 else 1.0
            c["k_ang"] = t_ang / T if T > 0 and t_ang > 0 else 1.0
            k = self._line_time_scale(kin, c["p"], c["R"], np.asarray(pos, float), c["goal_R"], d_lin, d_ang)
            c["k_lin"] *= k
            c["k_ang"] *= k
            c["k"] = k
        else:
            self.cart = None
        self.targets += 1
        self.message = ""
        return True

    def _line_time_scale(self, kin: Kinematics, p0, R0, p1, R1, d_lin: float, d_ang: float, n: int = 12) -> float:
        """A look-ahead: the joints along the line (n poses, IK in a chain from the joints commanded), their first and
        second derivatives along it (s from 0 to 1), and the time scale k <= 1 that keeps every joint within max_speed
        and max_acc for the whole move, braking at the end included (a step can only shorten itself: it cannot brake
        less hard than the line asks). With the line's s-speed S and s-acceleration A at most: |q'| S k <= vmax and
        (|q'| A + |q''| S^2) k^2 <= amax."""
        c = self.c
        S, A = 0.0, 0.0
        for d, k_, vmax, amax in ((d_lin, self.cart["k_lin"], c.max_lin_speed, c.max_lin_acc),
                                  (d_ang, self.cart["k_ang"], c.max_ang_speed, c.max_ang_acc)):
            if d > 1e-9:  # the peak speed: the limit, or short of it on a short move (a triangle)
                S, A = max(S, k_ * min(vmax, float(np.sqrt(amax * d))) / d), max(A, amax * k_ * k_ / d)
        if S == 0.0:
            return 1.0
        pin = kin.pin
        rot = pin.log3(R1 @ R0.T)
        q, Q = self.q.copy(), []
        for si in np.linspace(0.0, 1.0, n):
            p, R = p0 + si * (p1 - p0), pin.exp3(si * rot) @ R0
            for _ in range(3):
                pc, Rc = kin.tip_pose(q)
                J = kin.jacobian(q)
                q = q + J.T @ np.linalg.solve(J @ J.T + 1e-6 * np.eye(6), np.concatenate([p - pc, pin.log3(R @ Rc.T)]))
            Q.append(q.copy())
        Q, ds = np.array(Q), 1.0 / (n - 1)
        d1 = np.max(np.abs(np.diff(Q, axis=0)), axis=0) / ds
        d2 = np.max(np.abs(np.diff(Q, 2, axis=0)), axis=0) / ds ** 2 if n > 2 else np.zeros_like(d1)
        k = 1.0
        with np.errstate(divide="ignore"):
            k = min(k, float(np.min(np.where(d1 > 0, c.max_speed / (d1 * S), np.inf))))
            k = min(k, float(np.min(np.sqrt(np.where(d1 * A + d2 * S * S > 0, c.max_acc / (d1 * A + d2 * S * S), np.inf)))))
        return max(k, 1e-3)

    def _start_line(self, kin: Kinematics) -> None:
        """The line's reference from where the joints are commanded now, moving as they move."""
        p, R = kin.tip_pose(self.q)
        tw = kin.jacobian(self.q) @ self.v
        self.cart = {"p": p, "R": R, "v": tw[:3].copy(), "w": tw[3:].copy(), "goal_R": R.copy(), "k_lin": 1.0,
                     "k_ang": 1.0, "k": 1.0}

    # ---- each step --------------------------------------------------------------------------------------------------
    def _step_joint(self, dt: float) -> np.ndarray:
        self.q, self.v, a = track(self.q, self.v, self.goal, dt, self.c.max_speed, self.c.max_acc)
        return a

    def _step_line(self, dt: float) -> np.ndarray:
        """The reference one step along the line (and the turn), then the joints after it."""
        kin, c, pin = self.kin(self.target["frame"]), self.cart, self._pin()
        if dt <= 0:
            return np.zeros_like(self.q)
        p, v, _ = track_vec(c["p"], c["v"], self.target["pos"], dt, self.c.max_lin_speed * c["k_lin"],
                            self.c.max_lin_acc * c["k_lin"] ** 2)
        e = pin.log3(c["goal_R"] @ c["R"].T)  # the turn left, in the base frame
        phi, w, _ = track_vec(np.zeros(3), c["w"], e, dt, self.c.max_ang_speed * c["k_ang"],
                              self.c.max_ang_acc * c["k_ang"] ** 2)
        R = c["goal_R"].copy() if np.allclose(phi, e, atol=0, rtol=0) else pin.exp3(phi) @ c["R"]
        # the joints for the reference: damped least squares, two Newton steps from the joints commanded; with the
        # orientation free, on the position alone (a frame with fewer than six joints above it can still follow)
        free = self.target["R"] is None
        q = self.q.copy()
        for _ in range(2):
            pc, Rc = kin.tip_pose(q)
            J = kin.jacobian(q)
            err = p - pc if free else np.concatenate([p - pc, pin.log3(R @ Rc.T)])
            J = J[:3] if free else J
            q = q + J.T @ np.linalg.solve(J @ J.T + 1e-6 * np.eye(len(err)), err)
        pc, Rc = kin.tip_pose(q)
        self.limited = ""
        if free:  # the orientation is whatever the joints give: the reference takes it, no turn to make
            R = Rc
            c["goal_R"] = Rc.copy()
            w = np.zeros(3)
        off_p = float(np.linalg.norm(p - pc))
        off_r = 0.0 if free else float(np.linalg.norm(pin.log3(R @ Rc.T)))
        if off_p > 5e-4 or off_r > 5e-3:  # the joints cannot follow: the reference back to where they are, said
            p, R = pc, Rc
            self.limited = (f"off the line: {self.target['frame']} cannot follow it here (a singularity, or out of its "
                            "reach); the joint planner can still get there")
        s = step_scale((q - self.q) / dt, self.v, dt, self.c.max_speed, self.c.max_acc)
        if s < 1.0:  # a joint too fast or too hard: the step shortened as a whole (the reference with it: the line)
            q = self.q + (q - self.q) * s
            p, R = kin.tip_pose(q)
            v, w = v * s, w * s
            self.limited = self.limited or "slowed: a joint at max_speed or max_acc"
        q_lim = np.clip(q, kin.lower, kin.upper)
        if np.any(q_lim != q):
            names = [n for n, x, y in zip(self.cfg.robot.joints, q_lim, q) if x != y]
            q = q_lim
            p, R = kin.tip_pose(q)
            self.limited = f"stopped at a joint limit ({', '.join(names)}): the line goes on beyond it"
            v, w = np.zeros(3), np.zeros(3)
        c.update(p=p, R=R, v=v, w=w)
        v_new = (q - self.q) / dt
        a = (v_new - self.v) / dt
        self.q, self.v = q, v_new
        return a

    def _pin(self):
        return self.kin(self.tip).pin

    def _switch_path(self) -> None:
        """The planner changed with the target: the new one starts from the motion as it is."""
        if self.target["path"] == "line" and self.cart is None:
            self._start_line(self.kin(self.target["frame"]))

    def _line_done(self, tol: float = 1e-9) -> bool:
        """The reference on the target and at rest (log3 of equal rotations is ~1e-16, not 0: tolerances)."""
        c, tg = self.cart, self.target
        turn = float(np.linalg.norm(self._pin().log3(c["goal_R"] @ c["R"].T)))
        return (float(np.linalg.norm(c["p"] - tg["pos"])) < tol and turn < tol and float(np.linalg.norm(c["v"])) < tol
                and float(np.linalg.norm(c["w"])) < tol)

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
            self._switch_path()
            a = self._step_line(dt) if self.target["path"] == "line" else self._step_joint(dt)
        if self.goal is None:
            phase = "wait"
        elif self.target["path"] == "line":
            phase = "hold" if self._line_done() and float(np.max(np.abs(self.v))) < 1e-6 else "move"
        elif np.max(np.abs(self.goal - self.q)) > 1e-6 or np.max(np.abs(self.v)) > 1e-6:
            phase = "move"
        else:
            phase = "hold"
        tau = self.kin(self.tip).inverse_dynamics(self.q, self.v, a) if self.c.feedforward else None
        cmd = {"q": self.q.copy(), "dq": self.v.copy(), "tau_ff": tau, "kp": self.c.kp, "kd": self.c.kd}
        msg = self.message or (self.limited if self.target is not None and self.target["path"] == "line" else "")
        return cmd, {"command": 0, "phase": phase, "state": "running", "message": msg}
