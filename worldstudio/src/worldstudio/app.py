"""The studio's state and actions behind the web page (web.py): the robot and its world from a robotnode config, the
3D view (scene.py), the data link (live.py), verify (verify.py).

The panel's tabs and their actions (POST /api/<name>, a JSON body):

  Explore     select {kind: link|joint|object, name} | {}
              joint {name, value}      joints {values: {name: value}}      initial      from_robot
              mode {mode: follow|sliders}                                  view {view: top|front|side|iso}
              display {visual?, collision?, world?, points?, plan?, tip?}
  Project     reload (re-read the config file)     save (the world: block written back into the config file)
  Design      world_add {shape}    world_update {name, fields: {name?, shape?, size?, pos?, rpy?, color?, collision?}}
              world_remove {name}  world_duplicate {name}    ground {on}
  Kinematics  ik {pos, rpy?: [r, p, y] | null}     target {on, orientation?}
  Link        drive {on}
  Checks      verify
  Teleop      teleop_<action>: see teleop.py (the robot and end-effector, the target, jog, the gizmo, the history)

The pose shown: "follow" (the runner's measured state, as it comes) or "sliders" (the joint values set here). Driving
sends the sliders as JointCommand (live.Driver): only while no controller writes the command topic.
Events (GET /api/events): {"type": "live", ...} about 5 times a second (the pose, the link, the clearances, the tool),
{"type": "state"} after anything else changes (the page then reads /api/state).
"""

from __future__ import annotations

import copy
import queue
import re
import threading
import time
import xml.etree.ElementTree as ET
from pathlib import Path

import numpy as np

from robotnode.config import SHAPES, Config, WorldObject, load, world_from_dict

FOLLOW, SLIDERS = "follow", "sliders"


def _f(x, d: int = 6):
    return None if x is None else round(float(x), d)


def _v(a, d: int = 6):
    return None if a is None else [round(float(x), d) for x in np.asarray(a, float).ravel()]


def object_dict(o: WorldObject) -> dict:
    return {"name": o.name, "shape": o.shape, "size": _v(o.size), "pos": _v(o.pos), "rpy": _v(o.rpy),
            "color": [round(float(c), 3) for c in o.color], "collision": bool(o.collision)}


def urdf_tree(path: Path) -> dict:
    """The URDF's links (mass, centre of mass, inertia, shapes) and joints (type, parent, child, axis, limits)."""
    root = ET.parse(path).getroot()

    def floats(el, attr, n, default=0.0):
        if el is None or el.get(attr) is None:
            return [default] * n
        return [float(v) for v in el.get(attr).split()]

    links = {}
    for ln in root.findall("link"):
        inert = ln.find("inertial")
        mass = float(inert.find("mass").get("value")) if inert is not None and inert.find("mass") is not None else 0.0
        com = floats(inert.find("origin") if inert is not None else None, "xyz", 3)
        I = inert.find("inertia") if inert is not None else None
        inertia = [float(I.get(k, 0.0)) for k in ("ixx", "iyy", "izz", "ixy", "ixz", "iyz")] if I is not None else None
        links[ln.get("name")] = {"name": ln.get("name"), "mass": mass, "com": com, "inertia": inertia,
                                 "visuals": len(ln.findall("visual")), "collisions": len(ln.findall("collision"))}
    joints = {}
    for j in root.findall("joint"):
        lim = j.find("limit")
        joints[j.get("name")] = {
            "name": j.get("name"), "type": j.get("type"), "parent": j.find("parent").get("link"),
            "child": j.find("child").get("link"), "axis": floats(j.find("axis"), "xyz", 3, 0.0) if j.find("axis") is not None else [1.0, 0.0, 0.0],
            "xyz": floats(j.find("origin"), "xyz", 3), "rpy": floats(j.find("origin"), "rpy", 3),
            "lower": float(lim.get("lower", 0.0)) if lim is not None else None,
            "upper": float(lim.get("upper", 0.0)) if lim is not None else None,
            "effort": float(lim.get("effort", 0.0)) if lim is not None else None,
            "velocity": float(lim.get("velocity", 0.0)) if lim is not None else None}
    children = {c["child"] for c in joints.values()}
    roots = [n for n in links if n not in children]
    return {"links": links, "joints": joints, "root": roots[0] if roots else None}


# ---- the config file: the world: block written back, the rest as it is ---------------------------------------------
def _num(x: float) -> str:
    s = f"{float(x):.6g}"
    return s if s not in ("-0",) else "0"


def world_yaml(world) -> str:
    lines = ["world:                      # the simulators build it, the studio shows it (written by worldstudio)",
             f"  ground: {'true' if world.ground else 'false'}"]
    if world.objects:
        lines.append("  objects:")
    for o in world.objects:
        f = [f"name: {o.name}", f"shape: {o.shape}", "size: [" + ", ".join(_num(v) for v in o.size) + "]",
             "pos: [" + ", ".join(_num(v) for v in o.pos) + "]"]
        if np.any(np.asarray(o.rpy, float) != 0):
            f.append("rpy: [" + ", ".join(_num(v) for v in o.rpy) + "]")
        f.append("color: [" + ", ".join(_num(v) for v in o.color) + "]")
        if not o.collision:
            f.append("collision: false")
        lines.append("    - {" + ", ".join(f) + "}")
    return "\n".join(lines) + "\n"


def save_world(path: Path, world) -> None:
    """Replace the top-level world: block of a YAML config (to the next top-level key), or append one. The rest of the
    file (its comments too) stays as it is."""
    text = Path(path).read_text()
    lines = text.splitlines(keepends=True)
    start = next((k for k, ln in enumerate(lines) if re.match(r"^world\s*:", ln)), None)
    block = world_yaml(world)
    if start is None:
        out = text + ("" if text.endswith("\n") or not text else "\n") + "\n" + block
    else:
        end = next((k for k in range(start + 1, len(lines)) if re.match(r"^[A-Za-z_]", lines[k])), len(lines))
        while end > start + 1 and not lines[end - 1].strip():  # blank lines before the next key stay
            end -= 1
        out = "".join(lines[:start]) + block + "".join(lines[end:])
    load_check = __import__("yaml").safe_load(out)  # still YAML, and the world reads back
    world_from_dict(load_check.get("world") or {})
    Path(path).write_text(out)


class WorldApp:
    def __init__(self, cfg: Config, live=None, bus=None, log=print, host: str = "127.0.0.1", viser_port: int = 0,
                 extras: list | tuple = ()):
        """extras: more robots, [(config, Live or None)]: drawn at their own bases, for teleoperation."""
        from robotnode.model import RobotModel
        from worldstudio.scene import Scene

        self.cfg, self.live, self.bus, self.log = cfg, live, bus, log
        self.lock = threading.RLock()
        self.model = RobotModel.load(cfg.robot.urdf, "all")
        self.kin = self._kinematics()
        self.tree = urdf_tree(self.model.urdf)
        self.scene = Scene(cfg, self.kin, host="127.0.0.1", port=viser_port, log=log)
        self.viser_port = self.scene.port
        self.scene.on_gizmo = self._dragged_object
        self.scene.on_target = self._dragged_target
        from worldstudio.teleop import Teleop, TeleopRobot

        names = {cfg.robot.name}
        for c, _ in extras:
            if c.robot.name in names:
                raise ValueError(f"two robots named {c.robot.name}: robot.name must differ")
            names.add(c.robot.name)
            self.scene.add_robot(c)
        self.teleop = Teleop([TeleopRobot(cfg, live, bus, main=True)]
                             + [TeleopRobot(c, lv, bus) for c, lv in extras], self.scene, log)
        self.extra_lives = [lv for _, lv in extras if lv is not None]
        from worldstudio.monitor import Monitor, Recordings
        from worldstudio.tasks import TaskRobot, Tasks

        pairs = [(cfg, live), *extras]
        self.tasks = Tasks({c.robot.name: TaskRobot(c, lv, bus) for c, lv in pairs}, self.teleop, self.scene)
        self.monitor = Monitor(dict(self.teleop.robots), {c.robot.name: Recordings(c, bus) for c, _ in pairs})
        self.q0 = np.asarray(cfg.robot.initial, float)
        self.q_sliders = self.q0.copy()
        self.q_shown = self.q0.copy()
        self.mode = FOLLOW if live is not None else SLIDERS
        self.driver = None
        self.drive_note = ""
        self.selection: dict | None = None
        self.report = None
        self.verifying = False
        self.dirty = False
        self.message = ""
        self.target = {"on": False, "orientation": True, "error": None}
        self._shapes = None
        self._clearance = {"self": None, "world": None}
        self._clearance_at = 0.0
        self._shown_frames = None
        self._subs: list[queue.Queue] = []
        self._stop = threading.Event()
        self._thread = None
        self._plan()
        self.scene.show(self.q_shown)

    def _kinematics(self):
        if not self.cfg.robot.tip:
            return None
        from robotnode.control.kinematics import Kinematics

        return Kinematics(self.cfg.robot.urdf, list(self.cfg.robot.joints), self.cfg.robot.tip)

    def _plan(self) -> None:
        """The tool's path along the controller's plan (reach), drawn in the 3D view."""
        self.plan_error = None
        if self.kin is None or self.cfg.controller.kind != "reach" or not self.cfg.controller.points:
            self.scene.set_plan(None)
            return
        from worldstudio.verify import plan_poses

        try:
            _, Q, _ = plan_poses(self.cfg, 0.02)
            self.scene.set_plan(np.array([self.kin.tip_pose(q)[0] for q in Q]))
        except Exception as e:  # noqa: BLE001
            self.plan_error = str(e)
            self.scene.set_plan(None)

    def guard_viser(self, secret: str) -> bool:
        return self.scene.guard_viser(secret)

    # ---- events -----------------------------------------------------------------------------------------------------
    def subscribe(self) -> queue.Queue:
        q: queue.Queue = queue.Queue(maxsize=200)
        with self.lock:
            self._subs.append(q)
        return q

    def unsubscribe(self, q) -> None:
        with self.lock:
            if q in self._subs:
                self._subs.remove(q)

    def emit(self, event: dict) -> None:
        for q in list(self._subs):
            try:
                q.put_nowait(event)
            except queue.Full:  # a page that stopped reading: it re-reads the state when it comes back
                pass

    def changed(self) -> None:
        self.emit({"type": "state"})

    # ---- the state --------------------------------------------------------------------------------------------------
    def state(self) -> dict:
        cfg, m = self.cfg, self.model
        with self.lock:
            joints = []
            for k, name in enumerate(cfg.robot.joints):
                j = next(x for x in m.joints if x.name == name)
                joints.append({"name": name, "kind": j.kind, "lower": _f(j.lower) if np.isfinite(j.lower) else None,
                               "upper": _f(j.upper) if np.isfinite(j.upper) else None, "effort": _f(j.effort),
                               "velocity": _f(j.velocity), "placeholder": j.placeholder,
                               "initial": _f(self.q0[k]), "slider": _f(self.q_sliders[k])})
            act = cfg.runner.actuator or {}
            return {
                "robot": {"name": cfg.robot.name, "urdf": str(cfg.robot.urdf), "mass": _f(m.mass(), 3),
                          "joints": joints, "tip": cfg.robot.tip, "base_pos": _v(cfg.robot.base_pos),
                          "root": self.tree["root"], "links": list(self.tree["links"].values()),
                          "urdf_joints": list(self.tree["joints"].values()),
                          "collision_shapes": 0 if m.geom is None else len(m.geom.geometryObjects)},
                "config": {"path": str(cfg.path or ""), "dirty": self.dirty,
                           "text": Path(cfg.path).read_text() if cfg.path and Path(cfg.path).exists() else "",
                           "runner": {"kind": cfg.runner.kind, "dt": cfg.runner.dt, "speed": cfg.runner.speed,
                                      "publish_every": cfg.runner.publish_every,
                                      "command_timeout": cfg.runner.command_timeout,
                                      "actuator": {"name": act.get("name", ""), "kind": act.get("kind", "pd_dc_motor")},
                                      "collision": {"check": cfg.runner.collision.check,
                                                    "margin": cfg.runner.collision.margin,
                                                    "on_hit": cfg.runner.collision.on_hit,
                                                    "simulator": cfg.runner.collision.simulator}},
                           "controller": {"kind": cfg.controller.kind, "path": cfg.controller.path,
                                          "rate": cfg.controller.rate, "max_speed": cfg.controller.max_speed,
                                          "max_acc": cfg.controller.max_acc, "hold": cfg.controller.hold,
                                          "cycles": cfg.controller.cycles,
                                          "points": [{"pos": _v(p.pos), "rpy": _v(p.rpy)} for p in cfg.controller.points]},
                           "link": {"state": cfg.link.state, "command": cfg.link.command, "status": cfg.link.status,
                                    "joints": dict(cfg.link.joints), "state_copies": list(cfg.link.state_copies)}},
                "world": {"ground": cfg.world.ground, "objects": [object_dict(o) for o in cfg.world.objects],
                          "shapes": dict(SHAPES)},
                "mode": self.mode, "has_link": self.live is not None, "drive": self.driver is not None,
                "drive_note": self.drive_note, "selection": self.selection, "display": dict(self.scene.display),
                "report": None if self.report is None else {
                    "errors": self.report.errors, "warnings": self.report.warnings,
                    "findings": [{"level": f.level, "check": f.check, "message": f.message} for f in self.report.findings]},
                "verifying": self.verifying, "target": dict(self.target), "plan_error": self.plan_error,
                "message": self.message, "teleop": self.teleop.state(), "replay": self.replay_state(),
                "tasks": self.tasks.state(), "monitor": self.monitor.state(),
                **self.live_state(),
            }

    def live_state(self) -> dict:
        with self.lock:
            link = None
            if self.live is not None:
                s = self.live.snapshot()
                link = {"connected": s["connected"], "topic": s["topic"], "rate": s["rate"], "t": s["t"],
                        "frames": s["frames"], "missed": s["missed"], "note": s["note"], "status": s["status"],
                        "q": _v(s["q"]) if s["q"] is not None else None,
                        "broadcast": getattr(getattr(self.live.state_r, "sub", None), "broadcast", None)}
            tip = None
            if self.kin is not None:
                from worldstudio.scene import quat_rpy
                import pinocchio as pin

                p, R = self.kin.tip_pose(self.q_shown)
                q = pin.Quaternion(R)
                J = self.kin.jacobian(self.q_shown)
                sv = np.linalg.svd(J, compute_uv=False)
                tip = {"frame": self.cfg.robot.tip, "pos": _v(p), "rpy": _v(quat_rpy((q.w, q.x, q.y, q.z))),
                       "manipulability": _f(np.prod(sv)), "sv": _v(sv, 4),
                       "condition": _f(sv[0] / sv[-1], 2) if sv[-1] > 1e-9 else None}
            return {"q_shown": _v(self.q_shown), "mode": self.mode, "link": link, "clearance": dict(self._clearance),
                    "tip": tip, "drive": self.driver is not None, "margin": self.cfg.runner.collision.margin}

    # ---- the loop: follow, drive, the clearances, the live event ---------------------------------------------------
    def start(self) -> "WorldApp":
        self._thread = threading.Thread(target=self._run, name="worldstudio-app", daemon=True)
        self._thread.start()
        return self

    def _run(self, fps: float = 30.0) -> None:
        failed = None
        last_live = 0.0
        while not self._stop.is_set():
            t = time.monotonic()
            try:
                self.step()
                if t - last_live > 0.2:
                    last_live = t
                    self.emit({"type": "live", **self.live_state(), "teleop": self.teleop.event(),
                               "tasks": self.tasks.state(), "monitor": self.monitor.event(),
                               "recordings": self.monitor.state()["robots"]})
            except Exception as e:  # noqa: BLE001  (the page stays up: said once a kind)
                if repr(e) != failed:
                    failed = repr(e)
                    self.log(f"[worldstudio] step failed: {e!r}")
            self._stop.wait(max(0.0, 1.0 / fps - (time.monotonic() - t)))

    def step(self) -> None:
        with self.lock:
            if self.mode == FOLLOW and self.live is not None:
                s = self.live.snapshot()
                if s["q"] is not None and s["frames"] != self._shown_frames:
                    self._shown_frames = s["frames"]
                    self._show(s["q"])
            if self.driver is not None:
                self.driver.step(self.q_sliders, self.live)
            self.teleop.step()
            self.tasks.poll()
            self.monitor.poll()
            now = time.monotonic()
            if now - self._clearance_at > 0.2:
                self._clearance_at = now
                self._clearance = self.clearance(self.q_shown)

    def _show(self, q) -> None:
        self.q_shown = np.asarray(q, float).copy()
        self.scene.show(self.q_shown)

    def clearance(self, q) -> dict:
        from worldstudio.verify import WorldShapes, self_distances

        out = {"self": None, "world": None}
        if self.model.geom is None:
            return out
        d = self_distances(self.model, self.cfg, q)
        if d:
            out["self"] = [d[0][0], d[0][1], _f(d[0][2])]
        if self.cfg.world.objects or self.cfg.world.ground:
            if self._shapes is None:
                self._shapes = WorldShapes(self.cfg, self.model)
            w = sorted(self._shapes.distances(q), key=lambda x: x[2])
            if w:
                out["world"] = [w[0][0], w[0][1], _f(w[0][2])]
        return out

    def stop(self) -> None:
        self._stop.set()
        if self._thread is not None:
            self._thread.join(1.0)
        if self.driver is not None:
            self.driver.close()
            self.driver = None
        if self.live is not None:
            self.live.stop()
        for lv in self.extra_lives:
            lv.stop()
        self.teleop.close()
        self.tasks.close()
        self.scene.close()

    # ---- actions ----------------------------------------------------------------------------------------------------
    def action(self, name: str, data: dict) -> dict:
        if name.startswith("replay_"):  # the replay editor's helpers
            return self._replay_action(name[len("replay_"):], data)
        if name.startswith("tasks_"):
            out = self._tasks_action(name[len("tasks_"):], data)
            self.changed()
            return out
        if name.startswith("monitor_"):
            out = self.monitor.action(name[len("monitor_"):], data)
            if name not in ("monitor_data", "monitor_history"):
                self.changed()
            return out
        if name in ("teleop_target", "teleop_jog", "teleop_from_tool", "teleop_joint_jog", "teleop_joint_set"):
            c = self.tasks.control(self.teleop.selected)
            if c is None or c["kind"] != "teleop":
                raise RuntimeError(f"no teleop task running on {self.teleop.selected}: start one (Tasks, Control)")
        if name.startswith("teleop_"):
            with self.lock:
                if name in ("teleop_target", "teleop_jog", "teleop_from_tool", "teleop_joint_jog", "teleop_joint_set") \
                        and self.teleop.robot.main \
                        and self.live is not None and self.mode != FOLLOW:
                    self._a_mode(FOLLOW)  # the main robot is shown as it moves, not from the sliders
            out = self.teleop.action(name[len("teleop_"):], data)
            if name != "teleop_history":
                self.changed()
            return out
        f = getattr(self, f"_a_{name}", None)
        if f is None:
            raise ValueError(f"no action {name}")
        with self.lock:
            out = f(**data) or {}
        if name not in ("joint", "joints"):  # a slider sends many: the live event shows them
            self.changed()
        return out

    def _joint_index(self, name: str) -> int:
        try:
            return list(self.cfg.robot.joints).index(name)
        except ValueError:
            raise ValueError(f"no joint {name}") from None

    def _clip(self, q) -> np.ndarray:
        order =[next(i for i, j in enumerate(self.model.joints) if j.name == n) for n in self.cfg.robot.joints]
        lo = np.array([self.model.joints[i].lower for i in order])
        hi = np.array([self.model.joints[i].upper for i in order])
        return np.clip(np.asarray(q, float), lo, hi)

    def _set_sliders(self, q) -> None:
        self.q_sliders = self._clip(q)
        self.mode = SLIDERS
        self._show(self.q_sliders)

    # Explore
    def _a_select(self, kind: str | None = None, name: str | None = None) -> dict:
        self.selection = {"kind": kind, "name": name} if kind else None
        self.scene.select_object(name if kind == "object" else None)
        return {}

    def _a_joint(self, name: str, value: float) -> dict:
        q = self.q_sliders.copy() if self.mode == SLIDERS else self.q_shown.copy()
        q[self._joint_index(name)] = float(value)
        self._set_sliders(q)
        return {"value": _f(self.q_sliders[self._joint_index(name)])}

    def _a_joints(self, values: dict) -> dict:
        q = self.q_sliders.copy() if self.mode == SLIDERS else self.q_shown.copy()
        for n, v in values.items():
            q[self._joint_index(n)] = float(v)
        self._set_sliders(q)
        return {}

    def _a_initial(self) -> dict:
        self._set_sliders(self.q0)
        return {}

    def _a_from_robot(self) -> dict:
        s = self.live.snapshot() if self.live is not None else None
        if not s or s["q"] is None:
            raise RuntimeError("no state from the robot")
        self._set_sliders(s["q"])
        return {}

    def _a_mode(self, mode: str) -> dict:
        if mode not in (FOLLOW, SLIDERS):
            raise ValueError(f"mode: {FOLLOW} or {SLIDERS}")
        if mode == FOLLOW:
            if self.live is None:
                raise RuntimeError("no data link (started with --no-link)")
            self._drive_off()
            self._shown_frames = None
        else:
            self.q_sliders = self.q_shown.copy()  # from the pose shown: no jump
        self.mode = mode
        return {}

    def _a_view(self, view: str) -> dict:
        self.scene.set_view(view)
        return {}

    def _a_display(self, **kw) -> dict:
        return {"display": self.scene.set_display(**kw)}

    # Project
    def _a_reload(self) -> dict:
        if not self.cfg.path:
            raise RuntimeError("no config file")
        cfg = load(self.cfg.path)
        if cfg.robot.urdf != self.cfg.robot.urdf or list(cfg.robot.joints) != list(self.cfg.robot.joints):
            raise RuntimeError("the robot changed: restart worldstudio to load another robot")
        self.cfg.world, self.cfg.controller, self.cfg.runner, self.cfg.link = cfg.world, cfg.controller, cfg.runner, cfg.link
        self.cfg.robot.initial, self.cfg.robot.base_pos = cfg.robot.initial, cfg.robot.base_pos
        self.q0 = np.asarray(cfg.robot.initial, float)
        self._world_changed()
        self.scene.set_points()
        self._plan()
        self.dirty = False
        self.message = f"reloaded {Path(self.cfg.path).name}"
        return {}

    def _a_save(self) -> dict:
        if not self.cfg.path:
            raise RuntimeError("no config file")
        save_world(Path(self.cfg.path), self.cfg.world)
        self.dirty = False
        self.message = f"saved the world to {Path(self.cfg.path).name}"
        return {}

    # Design
    def _objects(self) -> list[dict]:
        return [object_dict(o) for o in self.cfg.world.objects]

    def _set_objects(self, objs: list[dict], ground: bool | None = None) -> None:
        w = world_from_dict({"ground": self.cfg.world.ground if ground is None else ground, "objects": objs})
        self.cfg.world = w
        self._world_changed()
        self.dirty = True

    def _world_changed(self) -> None:
        self._shapes = None
        self._clearance_at = 0.0
        self.scene.rebuild_world()
        if self.selection and self.selection.get("kind") == "object" and \
                not any(o.name == self.selection["name"] for o in self.cfg.world.objects):
            self.selection = None
            self.scene.select_object(None)

    def _new_name(self, stem: str) -> str:
        names = {o.name for o in self.cfg.world.objects}
        k = 1
        while f"{stem}_{k}" in names:
            k += 1
        return f"{stem}_{k}"

    def _a_world_add(self, shape: str = "box") -> dict:
        if shape not in SHAPES:
            raise ValueError(f"shape: {', '.join(SHAPES)}")
        size = {"box": [0.2, 0.2, 0.2], "cylinder": [0.05, 0.3], "sphere": [0.08]}[shape]
        base = np.asarray(self.cfg.robot.base_pos, float)
        pos = (base + [0.5, 0.4, size[-1] / 2 if shape != "sphere" else size[0]]).tolist()
        name = self._new_name(shape)
        self._set_objects(self._objects() + [{"name": name, "shape": shape, "size": size, "pos": pos,
                                              "color": [0.55, 0.6, 0.7]}])
        self._a_select("object", name)
        return {"name": name}

    def _a_world_update(self, name: str, fields: dict) -> dict:
        objs = self._objects()
        o = next((o for o in objs if o["name"] == name), None)
        if o is None:
            raise ValueError(f"no object {name}")
        bad = set(fields) - {"name", "shape", "size", "pos", "rpy", "color", "collision"}
        if bad:
            raise ValueError(f"unknown {', '.join(sorted(bad))}")
        if "shape" in fields and fields["shape"] != o["shape"] and "size" not in fields:  # a size that fits the shape
            n = SHAPES.get(fields["shape"], 0)
            fields = {**fields, "size": (o["size"] + [o["size"][-1]] * 3)[:n]}
        o.update(fields)
        selected = bool(self.selection and self.selection.get("kind") == "object" and self.selection["name"] == name)
        if selected:  # renamed: the selection (and the gizmo) go with it
            self.selection = {"kind": "object", "name": o["name"]}
            self.scene.select_object(None)
        try:
            self._set_objects(objs)
        except ValueError:
            if selected:
                self.selection = {"kind": "object", "name": name}
                self.scene.select_object(name)
            raise
        if selected:
            self.scene.select_object(o["name"])
        return {}

    def _a_world_remove(self, name: str) -> dict:
        objs = [o for o in self._objects() if o["name"] != name]
        if len(objs) == len(self.cfg.world.objects):
            raise ValueError(f"no object {name}")
        self._set_objects(objs)
        return {}

    def _a_world_duplicate(self, name: str) -> dict:
        o = next((copy.deepcopy(o) for o in self._objects() if o["name"] == name), None)
        if o is None:
            raise ValueError(f"no object {name}")
        o["name"] = self._new_name(re.sub(r"_\d+$", "", name))
        o["pos"] = [o["pos"][0] + 0.1, o["pos"][1] + 0.1, o["pos"][2]]
        self._set_objects(self._objects() + [o])
        self._a_select("object", o["name"])
        return {"name": o["name"]}

    def _a_ground(self, on: bool) -> dict:
        self._set_objects(self._objects(), ground=bool(on))
        return {}

    def _dragged_object(self, name: str, pos, rpy) -> None:
        """The selected object's gizmo moved (the 3D view): its pose in the world."""
        with self.lock:
            objs = self._objects()
            o = next((o for o in objs if o["name"] == name), None)
            if o is None:
                return
            o["pos"], o["rpy"] = _v(pos), _v(rpy)
            self.cfg.world = world_from_dict({"ground": self.cfg.world.ground, "objects": objs})
            self._shapes = None
            self._clearance_at = 0.0
            self.dirty = True
        self.changed()

    # Kinematics
    def _a_ik(self, pos, rpy=None) -> dict:
        if self.kin is None:
            raise RuntimeError("no tip frame (robot.tip) in the config")
        from robotnode.control.kinematics import rpy_matrix

        R = None if rpy is None else rpy_matrix(rpy)
        q0 = self.q_sliders if self.mode == SLIDERS else self.q_shown
        q, ep, er = self.kin.ik(np.asarray(pos, float), R, q0=q0)
        self._set_sliders(q)
        return {"q": _v(q), "error_mm": _f(ep * 1e3, 4), "error_rad": _f(er, 6)}

    def _a_target(self, on: bool, orientation: bool | None = None) -> dict:
        if self.kin is None:
            raise RuntimeError("no tip frame (robot.tip) in the config")
        import pinocchio as pin

        if orientation is not None:
            self.target["orientation"] = bool(orientation)
        self.target["on"] = bool(on)
        self.target["error"] = None
        p, R = self.kin.tip_pose(self.q_shown)
        quat = pin.Quaternion(R)
        self.scene.show_target(bool(on), p, (quat.w, quat.x, quat.y, quat.z))
        return {}

    def _dragged_target(self, pos, wxyz) -> None:
        """The IK target moved (the 3D view, in the base frame): the sliders to where the tool reaches it."""
        import pinocchio as pin

        with self.lock:
            R = pin.Quaternion(float(wxyz[0]), float(wxyz[1]), float(wxyz[2]), float(wxyz[3])).toRotationMatrix() \
                if self.target["orientation"] else None
            q0 = self.q_sliders if self.mode == SLIDERS else self.q_shown
            try:
                q, _, _ = self.kin.ik(pos, R, q0=q0)
                self._set_sliders(q)
                self.target["error"] = None
            except ValueError as e:
                self.target["error"] = str(e)
        self.changed()

    # Link
    def _drive_off(self) -> None:
        if self.driver is not None:
            self.driver.close()
            self.driver = None
            self.drive_note = "not driving"

    def _a_drive(self, on: bool) -> dict:
        if not on:
            self._drive_off()
            return {}
        from worldstudio.live import Driver, DriverRefused

        if self.live is None or self.live.snapshot()["q"] is None:
            raise RuntimeError("no state from the robot: nothing to drive")
        try:
            self.driver = Driver(self.cfg, self.bus)
        except DriverRefused as e:
            self.drive_note = str(e)
            raise RuntimeError(str(e)) from None
        if self.mode != SLIDERS:
            self.q_sliders = self.q_shown.copy()
            self.mode = SLIDERS
        self.drive_note = f"driving: commands on {self.cfg.link.command}"
        return {}

    # Checks
    def _a_verify(self) -> dict:
        if self.verifying:
            return {}
        self.verifying = True

        def work():
            from worldstudio.verify import verify

            try:
                rep = verify(self.cfg)
                with self.lock:
                    self.report = rep
                self.log("[verify]\n" + rep.text())
            except Exception as e:  # noqa: BLE001
                self.message = f"verify failed: {e}"
            finally:
                self.verifying = False
                self.changed()

        threading.Thread(target=work, daemon=True).start()
        return {}

    # ---- tasks (tasks.py), the replay editor (replay.py) ------------------------------------------------------------
    def replay_limits(self, name: str) -> dict:
        tr = self.teleop.robots[name]
        c = tr.cfg.controller
        return {"lower": [float(x) if np.isfinite(x) else -1e9 for x in tr.lower],
                "upper": [float(x) if np.isfinite(x) else 1e9 for x in tr.upper],
                "max_speed": c.max_speed, "max_acc": c.max_acc}

    def replay_state(self) -> dict:
        """What the editors need per robot: joints, limits, the angles now, home, links (disturb)."""
        out = {}
        for name, tr in self.teleop.robots.items():
            q = tr.measured()
            c = tr.cfg.controller
            home = c.home if c.home is not None else tr.cfg.robot.initial
            out[name] = {"joints": list(tr.cfg.robot.joints), "prismatic": tr.prismatic,
                         "limits": self.replay_limits(name), "q": None if q is None else [float(x) for x in q],
                         "home": [float(x) for x in home], "links": tr.frames, "tip": tr.cfg.robot.tip}
        return out

    def _robot(self, robot: str | None) -> str:
        name = robot or self.tasks.selected
        if name not in self.teleop.robots:
            raise ValueError(f"no robot {name}")
        return name

    def _replay_action(self, name: str, data: dict) -> dict:
        from worldstudio import replay as R

        robot = self._robot(data.get("robot"))
        tr = self.teleop.robots[robot]
        joints = list(tr.cfg.robot.joints)
        if name == "import":
            return {"imported": R.parse_csv(str(data["csv"]), joints, bool(data.get("degrees", False)))}
        if name == "preview":
            t, q, initial = R.generate(data["design"], joints, tr.measured())
            issues = R.check(t, q, initial, self.replay_limits(robot), joints)
            tp, qp = R.preview(t, q)
            return {"t": tp.tolist(), "q": qp.tolist(), "initial": initial.tolist(), "issues": issues, "count": len(t),
                    "duration": float(t[-1])}
        if name == "ghost":  # a designed pose, drawn as a see-through robot
            q = data.get("q")
            self.scene.ghost(robot, tr.cfg, None if q is None else np.asarray(q, float))
            return {}
        raise ValueError(f"no replay action {name}")

    def _tasks_action(self, name: str, data: dict) -> dict:
        """select {robot}; start {robot, kind, params} (replay: {design}); stop {robot, id}."""
        from robotnode.tasks import KINDS
        from worldstudio import replay as R

        robot = self._robot(data.get("robot"))
        tk = self.tasks.robots[robot]
        if name == "select":
            self.tasks.selected = robot
            self.teleop.action("select", {"robot": robot})
            return {}
        if name == "stop":
            tk.stop(int(data["id"]))
            return {}
        if name != "start":
            raise ValueError(f"no tasks action {name}")
        kind = str(data.get("kind", ""))
        if kind not in KINDS:
            raise ValueError(f"task kind {kind!r}: {', '.join(KINDS)}")
        tr = self.teleop.robots[robot]
        if KINDS[kind]["exclusive"]:
            with self.lock:
                if tr.main and self.live is not None and self.mode != FOLLOW:
                    self._a_mode(FOLLOW)  # the main robot shown as it moves
            self.scene.ghost(robot, tr.cfg, None)
            if tr.target is not None or tr.joint_goal is not None:  # the last teleop task's targets: not again
                tr.target, tr.joint_goal = None, None
        if kind == "replay":
            design = data["design"]
            joints = list(tr.cfg.robot.joints)
            t, q, initial = R.generate(design, joints, tr.measured())
            issues = R.check(t, q, initial, self.replay_limits(robot), joints)
            if any(i["level"] == "error" for i in issues) and not data.get("force"):
                raise ValueError("the trajectory has errors (see the checks): fix them first")
            tid = tk.start_replay(t, q, initial, dict(design.get("settle") or {}), bool(design.get("feedforward", True)))
            return {"id": tid, "count": len(t)}
        params = dict(data.get("params") or {})
        if kind == "teleop":
            params.setdefault("path", tr.path)
            params.setdefault("frame", tr.frame)
        return {"id": tk.start(kind, params)}

    def export(self, query: dict) -> tuple[bytes, str, str]:
        """GET /api/export?robot=&id=&format=csv|json|npz&all=1: a recording's slice (or all of it) as a file."""
        return self.monitor.export(query)
