"""Teleoperation from the studio: the target pose of a robot's end-effector, sent on its link.target (PoseTarget) to
robotnode's teleop controller, which moves the arm there; and what the page shows of it: the tool's path in 3D, and
per joint the commanded and measured angle, speed and torque.

Robots: the studio's configs (the first one is the main robot of the other tabs; more are drawn at their own bases).
End-effector: any frame of the robot's URDF below its first moving joint (default robot.tip); the controller solves
for the frame named in the target. Targets are in the robot's base frame.

Actions (app.py routes POST /api/teleop_<name> here):
  select {robot?, frame?}               the robot and its end-effector (the 3D view's tool frame follows it)
  target {pos, rpy?: [r, p, y] | null}  a target; rpy null with orientation off: the position only
  jog {axis: x|y|z|roll|pitch|yaw, step}  the target moved from where it is (or from the tool), m or rad
  from_tool                             the target to the tool's pose now
  orientation {on}                      whether the orientation counts
  planner {path: joint|line}            how the controller gets there: joint space, or the end-effector on a straight
                                        line (turning in place when only the orientation changes); sent with each target
  joint_jog {joint, step}               one joint moved by step (rad, or m) from its target or where it is: a joint
                                        target (link.joint_target), in joint space; the pose target is over
  joint_set {values: {joint: value}}    joints to values (the others from their target, or where they are)
  gizmo {on}                            the target as a frame to drag in the 3D view
  trail {on}  clear                     the tool's path in 3D; clear it (and the plots' history)
  history {window}                      the plots' samples of the last `window` s (then the live events add to them)
"""

from __future__ import annotations

import threading
import time
from collections import deque

import numpy as np

from robotnode.config import Config

DECIMATE = 0.02  # s of the robot's time between plotted samples (50 Hz)
TRAIL = 3000  # points of the tool's path kept (a minute at 50 Hz)
RESEND = 0.2  # s: a target is sent again this often (a controller started later gets it)


def _r(a, d: int = 5):
    return [round(float(x), d) for x in np.asarray(a, float).ravel()]


def rpy_quat(rpy) -> tuple[float, float, float, float]:
    from robotnode.world import rpy_quat as f

    return tuple(float(x) for x in f(rpy))


def _cmd_at(live) -> np.ndarray | None:
    """The command that goes with the newest state (both carry the runner's time): the tool against its planned path is then the drives'
    error, not a late message. None: no command within 20 ms of it. Clocks a second or more apart are not one clock: the newest command."""
    cmds, now = live.cmds, live.states[-1][1] if live.states else None
    last = cmds[-1]
    if now is None or abs(last[1] - now) >= 1.0:
        return last[2]
    best = min((cmds[-i] for i in range(1, min(len(cmds), 300) + 1)), key=lambda c: abs(c[1] - now))
    return best[2] if abs(best[1] - now) <= 0.02 else None


class TeleopRobot:
    def __init__(self, cfg: Config, live, bus=None, main: bool = False):
        from worldstudio.app import urdf_tree

        self.cfg, self.live, self.bus, self.main = cfg, live, bus, main
        self.name = cfg.robot.name
        tree = urdf_tree(cfg.robot.urdf)
        # the end-effectors: the frames that move (below the first joint the config drives)
        moving = {j["child"] for j in tree["joints"].values() if j["name"] in cfg.robot.joints}
        below, kids = set(), {}
        for j in tree["joints"].values():
            kids.setdefault(j["parent"], []).append(j["child"])
        stack = list(moving)
        while stack:
            ln = stack.pop()
            if ln not in below:
                below.add(ln)
                stack.extend(kids.get(ln, []))
        self.frames = [ln for ln in tree["links"] if ln in below]
        if cfg.robot.tip and cfg.robot.tip not in self.frames:
            self.frames.append(cfg.robot.tip)
        # the page's groups: the config's tip, the links a driven joint moves, the other frames (fixed on those: tools, parts)
        self.frame_kinds = {ln: ("tip" if ln == cfg.robot.tip else "link" if ln in moving else "fixed") for ln in self.frames}
        self.frame = cfg.robot.tip or (self.frames[-1] if self.frames else "")
        self.paths = ["joint", "line", *cfg.controller.planners]  # the built-in planners, then the config's own
        self.laws = self._laws(cfg)  # the config's control laws (controller.compliance): the modes and settings the panel shows
        from robotnode.actuator import command_support

        # what the actuator can be commanded to do: the panel disables the modes it cannot (robotnode.actuator.command_support)
        self.drive = command_support(cfg.runner.actuator or {}, {x["name"]: x["needs"] for x in self.laws if "needs" in x})
        self.path = cfg.controller.path if cfg.controller.path in self.paths else "joint"
        self.prismatic = [tree["joints"][j]["type"] == "prismatic" for j in cfg.robot.joints]
        self._kins: dict[str, object] = {}
        self.writer = None
        self.joint_writer = None
        self.target: dict | None = None  # {"pos", "rpy" or None, "frame", "orientation"}
        self.joint_goal: np.ndarray | None = None  # a joint target (jogging a joint): sent instead of the pose
        self.lower = np.array([tree["joints"][j]["lower"] if tree["joints"][j]["lower"] is not None else -np.inf
                               for j in cfg.robot.joints], float)
        self.upper = np.array([tree["joints"][j]["upper"] if tree["joints"][j]["upper"] is not None else np.inf
                               for j in cfg.robot.joints], float)
        self.sent_at = 0.0
        self.sent = 0
        self.pending = False  # a dragged pose not sent yet (sends are at most every 20 ms): the next loop tick
        self.trail: deque = deque(maxlen=TRAIL)
        self.trail_cursor = 0
        self.trail_t = -np.inf
        self.ev_state = self.ev_cmd = 0  # the live events' cursors
        self.ev_t_state = self.ev_t_cmd = -np.inf

    @staticmethod
    def _laws(cfg) -> list[dict]:
        """controller.compliance's laws as the panel needs them: name, label, help, params {name: default, unit, help}; the class's
        attributes only (nothing is run here: the controller runs them)."""
        from robotnode.plugins import load

        out = []
        base = cfg.folder
        for name, spec in cfg.controller.compliance.items():
            try:
                cls = load(spec, base)
                out.append({"name": name, "label": str(getattr(cls, "label", name)), "help": str(getattr(cls, "help", "")),
                            "needs": str(getattr(cls, "needs", "mit")),
                            "params": {k: {"default": v.get("default", 0.0), "unit": str(v.get("unit", "")), "help": str(v.get("help", ""))}
                                       for k, v in dict(getattr(cls, "params", {})).items()}})
            except Exception as e:  # noqa: BLE001  (your file: said in the panel)
                out.append({"name": name, "label": name, "help": "", "params": {}, "error": f"{type(e).__name__}: {e}"})
        return out

    def kin(self, frame: str | None = None):
        frame = frame or self.frame
        if frame not in self._kins:
            from robotnode.control.kinematics import Kinematics

            self._kins[frame] = Kinematics(self.cfg.robot.urdf, list(self.cfg.robot.joints), frame)
        return self._kins[frame]

    def measured(self) -> np.ndarray | None:
        if self.live is None:
            return None
        q = self.live.snapshot()["q"]
        return None if q is None else np.asarray(q, float)

    def tool(self, q=None) -> dict | None:
        """The end-effector's pose at q (default: measured), the base frame: {"pos", "rpy", "wxyz"}."""
        import pinocchio as pin

        from worldstudio.scene import quat_rpy

        q = self.measured() if q is None else q
        if q is None:
            q = np.asarray(self.cfg.robot.initial, float)
        p, R = self.kin().tip_pose(q)
        quat = pin.Quaternion(R)
        wxyz = (quat.w, quat.x, quat.y, quat.z)
        return {"pos": np.asarray(p, float), "rpy": quat_rpy(wxyz), "wxyz": wxyz}

    # ---- sending ----
    def send(self, force: bool = False) -> bool:
        """The target on link.target, or the joint target on link.joint_target (again, when RESEND s went by)."""
        if self.target is None and self.joint_goal is None:
            return False
        now = time.monotonic()
        if not force and now - self.sent_at < RESEND:
            return False
        if self.joint_goal is not None:
            from linkmsg import JointTarget
            from robotnode.link import _writer

            if self.joint_writer is None:
                self.joint_writer = _writer(self.cfg.link.joint_target, JointTarget,
                                            self.cfg.link.link_names(self.cfg.robot.joints), {"units": "rad"}, self.bus)
            self.joint_writer.write(t=time.time(), q=self.joint_goal)
            self.pending = False
            self.sent_at = now
            self.sent += 1
            return True
        import pinocchio as pin

        from linkmsg import POSE_NAMES, PoseTarget
        from robotnode.control.kinematics import rpy_matrix
        from robotnode.link import _writer

        meta = {"frame": self.target["frame"], "orientation": "pose" if self.target["orientation"] else "position",
                "path": self.path, "units": "m"}
        if self.writer is None:
            self.writer = _writer(self.cfg.link.target, PoseTarget, list(POSE_NAMES), meta, self.bus)
        elif self.writer.enc.layout.meta != meta:
            self.writer.set_layout(meta=meta)
        rpy = self.target["rpy"] if self.target["rpy"] is not None else [0.0, 0.0, 0.0]
        q = pin.Quaternion(rpy_matrix(rpy))
        self.writer.write(t=time.time(), values=[*self.target["pos"], q.w, q.x, q.y, q.z])
        self.pending = False
        self.sent_at = now
        self.sent += 1
        return True

    def close(self) -> None:
        for name in ("writer", "joint_writer"):
            w = getattr(self, name)
            if w is not None:
                w.close()
                setattr(self, name, None)

    # ---- the tool's path, the plots ----
    def update_trail(self) -> bool:
        """The measured states since the last call: the tool's position every DECIMATE s. True when it grew."""
        if self.live is None:
            return False
        states, _ = self.live.history(self.trail_cursor, 0)
        if not states:
            return False
        self.trail_cursor = states[-1][0]
        grew = False
        kin = self.kin()
        for _, t, q, _, _ in states:
            if t < self.trail_t:  # the runner restarted: a new path
                self.trail.clear()
                self.trail_t = -np.inf
            if t - self.trail_t >= DECIMATE and np.all(np.isfinite(q)):
                self.trail.append(kin.tip_pose(q)[0])
                self.trail_t = t
                grew = True
        return grew

    def samples(self, since_state: int, since_cmd: int, t_state: float, t_cmd: float, window: float | None = None):
        """Plot rows since the cursors, one every DECIMATE s: states [t, q.., dq.., tau..], commands [t, q.., dq..,
        tau_ff..]; and the new cursors."""
        if self.live is None:
            return [], [], since_state, since_cmd, t_state, t_cmd
        states, cmds = self.live.history(since_state, since_cmd)
        if window is not None:
            t_end = max([x[1] for x in states[-1:]] + [x[1] for x in cmds[-1:]] + [-np.inf])
            states = [x for x in states if x[1] >= t_end - window]
            cmds = [x for x in cmds if x[1] >= t_end - window]

        def thin(rows, t_last):
            out = []
            for _, t, a, b, c in rows:
                if t < t_last:  # a restart: the plots start again from here
                    t_last = -np.inf
                if t - t_last >= DECIMATE:
                    out.append([round(t, 4), *_r(np.nan_to_num(a, nan=0.0)), *_r(np.nan_to_num(b, nan=0.0)),
                                *_r(np.nan_to_num(c, nan=0.0), 3)])
                    t_last = t
            return out, t_last

        s_rows, t_state = thin(states, t_state)
        c_rows, t_cmd = thin(cmds, t_cmd)
        return (s_rows, c_rows, states[-1][0] if states else since_state, cmds[-1][0] if cmds else since_cmd,
                t_state, t_cmd)


class Teleop:
    def __init__(self, robots: list[TeleopRobot], scene, log=print):
        self.robots = {r.name: r for r in robots}
        self.order = [r.name for r in robots]
        self.scene, self.log = scene, log
        self.selected = self.order[0] if self.order else None  # (a project without robots: none)
        self.gizmo = False
        self.paused = False  # the frame to drag not shown for now (Edit: the 3D view is for choosing and placing)
        self.show_trail = True
        self.show_arrows = True  # force arrows: a disturbance's and a compliance mode's wrench
        self.show_shadow = False  # a see-through copy of the robot at the commanded angles
        self.arrow_scale = 0.01  # m a newton
        self._shadow_at = 0.0
        self.orientation = True  # whether the orientation counts (the next targets)
        self.lock = threading.RLock()
        self._trail_at = 0.0
        scene.on_teleop = self._dragged

    @property
    def robot(self) -> TeleopRobot:
        return self.robots[self.selected]

    # ---- actions ----
    def action(self, name: str, data: dict) -> dict:
        f = getattr(self, f"_a_{name}", None)
        if f is None:
            raise ValueError(f"no teleop action {name}")
        with self.lock:
            return f(**data) or {}

    def _a_select(self, robot: str | None = None, frame: str | None = None) -> dict:
        if robot is not None and robot != self.selected:
            if robot not in self.robots:
                raise ValueError(f"no robot {robot} ({', '.join(self.order)})")
            if self.gizmo:
                self.scene.show_teleop_target(self.selected, False)
            self.scene.set_trail(self.selected, None)
            self.selected = robot
            r = self.robot
            r.ev_state, r.ev_cmd, r.ev_t_state, r.ev_t_cmd = r.live.n_states if r.live else 0, \
                r.live.n_cmds if r.live else 0, -np.inf, -np.inf
            if self.gizmo:
                self._place_gizmo()
        r = self.robot
        if frame is not None and frame != r.frame:
            if frame not in r.frames:
                raise ValueError(f"{r.name} has no frame {frame}")
            r.frame = frame
            self.scene.set_tip_kin(r.name, None if frame == r.cfg.robot.tip else r.kin(frame), frame)   # (the 3D tool frame: this one)
            r.trail.clear()
            r.trail_t = -np.inf
            r.target = None  # a target was for the other frame
            if self.gizmo:
                self._place_gizmo()
        return {}

    def _set_target(self, pos, rpy, orientation: bool | None = None) -> None:
        r = self.robot
        o = self.orientation if orientation is None else bool(orientation)
        if rpy is None:
            rpy = r.target["rpy"] if r.target is not None and r.target["rpy"] is not None else r.tool()["rpy"]
        pos = np.asarray(pos, float)
        if pos.shape != (3,) or not np.all(np.isfinite(pos)):
            raise ValueError("pos: x, y, z in m")
        r.target = {"pos": pos, "rpy": np.asarray(rpy, float), "frame": r.frame, "orientation": o}
        r.joint_goal = None  # a pose again: the joint target is over
        r.send(force=True)

    def _a_target(self, pos, rpy=None, orientation: bool | None = None) -> dict:
        self._set_target(pos, rpy, orientation)
        if self.gizmo:
            self._place_gizmo()
        return {}

    def _a_jog(self, axis: str, step: float) -> dict:
        r = self.robot
        base = r.target if r.target is not None else r.tool()
        pos, rpy = np.array(base["pos"], float), np.array(base["rpy"], float)
        axes = ["x", "y", "z", "roll", "pitch", "yaw"]
        if axis not in axes:
            raise ValueError(f"axis: {', '.join(axes)}")
        k = axes.index(axis)
        if k < 3:
            pos[k] += float(step)
        else:
            rpy[k - 3] += float(step)
        self._set_target(pos, rpy)
        if self.gizmo:
            self._place_gizmo()
        return {}

    def _a_from_tool(self) -> dict:
        t = self.robot.tool()
        self._set_target(t["pos"], t["rpy"])
        if self.gizmo:
            self._place_gizmo()
        return {}

    def _a_orientation(self, on: bool) -> dict:
        self.orientation = bool(on)
        r = self.robot
        if r.target is not None:
            r.target["orientation"] = self.orientation
            r.send(force=True)
        return {}

    def _a_planner(self, path: str) -> dict:
        r = self.robot
        if path not in r.paths:
            raise ValueError(f"planner: {', '.join(r.paths)}")
        r.path = path
        if r.target is not None:  # the target again, by the new planner (from the motion as it is)
            r.send(force=True)
        return {}

    def _a_joint_jog(self, joint: str, step: float) -> dict:
        """One joint moved by step (rad or m) from its target (or from where it is), the others where they are going:
        a joint target, in joint space."""
        r = self.robot
        names = list(r.cfg.robot.joints)
        if joint not in names:
            raise ValueError(f"{r.name} has no joint {joint}")
        base = r.joint_goal if r.joint_goal is not None else r.measured()
        if base is None:
            raise RuntimeError("no state from the robot: nothing to jog from")
        q = np.array(base, float)
        k = names.index(joint)
        q[k] = float(np.clip(q[k] + float(step), r.lower[k], r.upper[k]))
        return self._joint_goal(q)

    def _a_joint_set(self, values: dict) -> dict:
        """Joints to these values (rad or m; the others from their target, or where they are)."""
        r = self.robot
        names = list(r.cfg.robot.joints)
        base = r.joint_goal if r.joint_goal is not None else r.measured()
        if base is None:
            raise RuntimeError("no state from the robot")
        q = np.array(base, float)
        for n, v in values.items():
            if n not in names:
                raise ValueError(f"{r.name} has no joint {n}")
            q[names.index(n)] = float(v)
        return self._joint_goal(np.clip(q, r.lower, r.upper))

    def _joint_goal(self, q) -> dict:
        r = self.robot
        r.joint_goal = np.asarray(q, float)
        r.target = None  # the pose target is over: not sent again
        r.send(force=True)
        if self.gizmo:
            self.scene.show_teleop_target(r.name, False)
            self.gizmo = False
        return {}

    def _a_gizmo(self, on: bool) -> dict:
        self.gizmo = bool(on)
        if on:
            self._place_gizmo()
        else:
            self.scene.show_teleop_target(self.selected, False)
        return {}

    def pause(self, on: bool) -> None:
        """The frame to drag away while the view is in Edit, back in Play (at the target, or the tool)."""
        with self.lock:
            self.paused = bool(on)
            if not self.gizmo or not self.order:
                return
            if on:
                self.scene.show_teleop_target(self.selected, False)
            else:
                self._place_gizmo()

    def _place_gizmo(self) -> None:
        if self.paused:
            return
        r = self.robot
        if r.target is not None:
            pos, wxyz = r.target["pos"], rpy_quat(r.target["rpy"])
        else:
            t = r.tool()
            pos, wxyz = t["pos"], t["wxyz"]
        self.scene.show_teleop_target(r.name, True, pos, wxyz)

    def _dragged(self, name: str, pos, wxyz) -> None:
        """The target frame dragged in the 3D view: sent (at most every 20 ms)."""
        from worldstudio.scene import quat_rpy

        with self.lock:
            if name != self.selected:
                return
            r = self.robot
            r.target = {"pos": np.asarray(pos, float), "rpy": quat_rpy(wxyz), "frame": r.frame,
                        "orientation": self.orientation}
            r.joint_goal = None
            if time.monotonic() - r.sent_at > 0.02:
                r.send(force=True)
            else:
                r.pending = True

    def _a_trail(self, on: bool) -> dict:
        self.show_trail = bool(on)
        if not on:
            self.scene.set_trail(self.selected, None)
        return {}

    def _a_overlay(self, arrows: bool | None = None, shadow: bool | None = None, scale: float | None = None) -> dict:
        """The 3D view's overlays: force arrows, the shadow robot (the commanded pose), the arrows' length (m a newton)."""
        if arrows is not None:
            self.show_arrows = bool(arrows)
        if shadow is not None:
            self.show_shadow = bool(shadow)
            if not shadow:
                for r in self.robots.values():
                    self.scene.ghost(r.name, r.cfg, None, key="shadow")
        if scale is not None:
            if not (0.0005 <= float(scale) <= 0.1):
                raise ValueError("arrow scale: between 0.5 mm and 10 cm a newton")
            self.arrow_scale = float(scale)
        return {}

    def _a_clear(self) -> dict:
        for r in self.robots.values():   # every robot's: another one's old path would come back with it
            r.trail.clear()
            r.trail_t = -np.inf
            self.scene.set_trail(r.name, None)
        return {}

    # ---- the loop (app.py's, about 30 times a second) ----
    def step(self) -> None:
        with self.lock:
            for r in self.robots.values():  # (the robots are shown by app.py, each as it is followed)
                r.send(force=r.pending)  # a drag's last pose; else again, now and then
            if self.selected is None:
                return
            r = self.robot
            grew = r.update_trail()
            now = time.monotonic()
            if self.show_trail and grew and now - self._trail_at > 0.1:
                self._trail_at = now
                self.scene.set_trail(r.name, list(r.trail))
            if self.show_shadow and now - self._shadow_at > 0.1:
                self._shadow_at = now
                for rb in self.robots.values():
                    cmds = rb.live.cmds if rb.live is not None else None
                    q = cmds[-1][2] if cmds else None
                    self.scene.ghost(rb.name, rb.cfg, None if q is None or not np.all(np.isfinite(q)) else q, key="shadow")

    def event(self) -> dict:
        """The live event's teleop part: the selected robot's tool, target, errors, run (its plots: monitor.py)."""
        with self.lock:
            if self.selected is None:
                return {"robot": None}
            r = self.robot
            return {"robot": r.name, **self._now(r)}

    def _now(self, r: TeleopRobot) -> dict:
        q = r.measured()
        tool = r.tool(q) if q is not None else None
        err = None
        if tool is not None and r.target is not None:
            # the distance, and the angle between the tool's orientation and the target's (when it counts)
            err = {"pos_mm": round(float(np.linalg.norm(tool["pos"] - r.target["pos"])) * 1e3, 3), "rot_deg": None}
            if r.target["orientation"] and r.target["rpy"] is not None:
                from robotnode.control.kinematics import rpy_matrix

                kin = r.kin()
                Rt, Rn = rpy_matrix(r.target["rpy"]), rpy_matrix(tool["rpy"])
                err["rot_deg"] = round(float(np.degrees(np.linalg.norm(kin.pin.log3(Rt @ Rn.T)))), 4)
        elif q is not None and r.joint_goal is not None:  # a joint target: how far each joint is from it
            err = {"joint_max": round(float(np.max(np.abs(r.joint_goal - q))), 6)}
        snap = r.live.snapshot() if r.live is not None else None
        planned = None  # where the controller's command puts the tool now: the planned path's point (the plots)
        if r.live is not None and r.live.cmds:
            qc = _cmd_at(r.live)
            if qc is not None and np.all(np.isfinite(qc)):
                planned = _r(r.kin().tip_pose(np.asarray(qc, float))[0])
        return {"tool": None if tool is None else {"pos": _r(tool["pos"]), "rpy": _r(tool["rpy"])}, "tool_frame": r.frame, "planned": planned,
                "joints": None if q is None else _r(q, 6),
                "joint_goal": None if r.joint_goal is None else _r(r.joint_goal, 6),
                "target": None if r.target is None else {
                    "pos": _r(r.target["pos"]), "rpy": None if r.target["rpy"] is None else _r(r.target["rpy"]),
                    "frame": r.target["frame"], "orientation": r.target["orientation"]},
                "error": err, "sent": r.sent,
                "run": None if snap is None else snap["status"],
                "link": None if snap is None else {"connected": snap["connected"], "rate": snap["rate"], "t": snap["t"],
                                                   "commands": r.live.n_cmds}}

    def state(self) -> dict:
        with self.lock:
            r = self.robot if self.selected is not None else None
            return {"robots": [{"name": n, "joints": list(self.robots[n].cfg.robot.joints),
                                "prismatic": self.robots[n].prismatic,
                                "frames": self.robots[n].frames, "frame": self.robots[n].frame,
                                "frame_kinds": self.robots[n].frame_kinds,
                                "tip": self.robots[n].cfg.robot.tip, "main": self.robots[n].main,
                                "target_topic": self.robots[n].cfg.link.target,
                                "controller": self.robots[n].cfg.controller.kind,
                                "path": self.robots[n].path, "paths": self.robots[n].paths, "laws": self.robots[n].laws,
                                "drive": self.robots[n].drive,
                                "lin": [self.robots[n].cfg.controller.max_lin_speed,
                                        self.robots[n].cfg.controller.max_lin_acc,
                                        self.robots[n].cfg.controller.max_lin_jerk,
                                        self.robots[n].cfg.controller.max_ang_speed,
                                        self.robots[n].cfg.controller.max_ang_acc,
                                        self.robots[n].cfg.controller.max_ang_jerk],
                                "max_speed": self.robots[n].cfg.controller.max_speed,
                                "max_acc": self.robots[n].cfg.controller.max_acc,
                                "max_jerk": self.robots[n].cfg.controller.max_jerk,
                                "lower": [None if not np.isfinite(x) else float(x) for x in self.robots[n].lower],
                                "upper": [None if not np.isfinite(x) else float(x) for x in self.robots[n].upper]}
                               for n in self.order],
                    "selected": self.selected, "gizmo": self.gizmo, "trail": self.show_trail, "arrows": self.show_arrows,
                    "shadow": self.show_shadow, "arrow_scale": self.arrow_scale,
                    "orientation": self.orientation, **(self._now(r) if r is not None else {})}

    def close(self) -> None:
        for r in self.robots.values():
            r.close()
