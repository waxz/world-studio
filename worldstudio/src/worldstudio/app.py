"""The studio's state and actions behind the web page (web.py): a project (robotnode/project.py: its robots, where they
stand, the world they share), the 3D view (scene.py), the data links (live.py), verify (verify.py).

Every tab shows the selected robot (robot_select; the Tasks and Monitor tabs too). A robot's actions take
{robot?: name} (default: the selected one).

  Robots      robot_select {robot}     robot_base {robot?, pos} (where it stands in the project)
  Explore     select {kind: link|joint|object, name, robot?} | {}
              joint {name, value}      joints {values: {name: value}}      initial      from_robot
              preview {on}   preview_go (a home task to the preview)   view {view: top|front|side|iso, robot?: name | "*"}
              display {visual?, collision?, world?, points?, plan?, tip?}
  Project     reload (re-read the project and the configs)   save (the robots' places and the world: into the
              project file; with no project file, the world into the first config)
  Design      world_add {shape}    world_update {name, fields: {name?, shape?, size?, pos?, rpy?, color?, collision?}}
              world_remove {name}  world_duplicate {name}    ground {on}
              asset_add {asset, name?, pos?}   asset_update {name, fields: {name?, pos?, rpy?, params?}}
              asset_remove {name}  (the asset library: robotnode/assets)
  Kinematics  ik {pos, rpy?: [r, p, y] | null}     target {on, orientation?}
  Link        drive {on}
  Checks      verify
  Tasks       tasks_select|start|stop: see _tasks_action (tasks.py); the teleop commands (teleop_<action>: see
              teleop.py) start a teleop task first when the robot holds
  Monitor     monitor_<action>: see monitor.py

A robot in 3D is the robot as its runner says (its measured state). The sliders and IK set a preview, drawn as a
see-through copy beside it (Kinematics and the clearances are the preview's while it is on); *preview_go* sends the
robot there (a home task). With no state (no runner, --no-link) the robot itself shows the sliders. Driving sends the
preview as JointCommand (live.Driver): only while no controller writes the command topic.
Events (GET /api/events): {"type": "live", ...} about 5 times a second (the poses, the links, the clearances, the
tools), {"type": "state"} after anything else changes (the page then reads /api/state).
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

from worldstudio.debug import DEBUG
from robotnode.config import SHAPES, Config, WorldObject, load, world_from_dict
from robotnode.mechanism import per_joint_only, why_not_per_joint

FOLLOW, SLIDERS = "follow", "sliders"  # (the older names of the pose shown: the robot, the preview)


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
    assets = getattr(world, "assets", []) or []
    if assets:
        import yaml

        from robotnode.assets import asset_dict

        lines.append("  assets:                   # the asset library's (robotnode/assets): python -m robotnode.assets list")
        for a in assets:
            lines.append("    - " + yaml.safe_dump(asset_dict(a), default_flow_style=True, width=1000).strip())
    return "\n".join(lines) + "\n"


def save_world(path: Path, world) -> None:
    """Replace the top-level world: block of a YAML config (to the next top-level key), or append one. The rest of the
    file (its comments too) stays as it is."""
    from robotnode.project import replace_block

    out = replace_block(Path(path).read_text(), "world", world_yaml(world))
    load_check = __import__("yaml").safe_load(out)  # still YAML, and the world reads back
    world_from_dict(load_check.get("world") or {})
    Path(path).write_text(out)


SINGULAR = (5.0, 10.0)   # rad/s of a joint for a slow move of the tool (Kinematics.singularity): near a singular pose, at one


ESTOP_LATCHED = "E-stop is latched: reset it (E-stop button) before anything moves a robot"


class RobotView:
    """One of the project's robots in the studio: its model and kinematics, the robot's pose (measured), the preview
    (the sliders, IK), driving it from the preview, its verify report, its IK target, its clearances to itself and the
    world (at the preview while it is on)."""

    def __init__(self, cfg: Config, live=None):
        from robotnode.model import RobotModel

        self.cfg, self.live = cfg, live
        self.name = cfg.robot.name
        self.model = RobotModel.load(cfg.robot.urdf, "all")
        self.kin = None
        self.spring_kin = None   # the kinematics with the Springs card's numbers not saved yet (spring_try)
        if cfg.robot.tip:
            from robotnode.control.kinematics import Kinematics

            self.kin = Kinematics(cfg.robot.urdf, list(cfg.robot.joints), cfg.robot.tip)
        self.tree = urdf_tree(self.model.urdf)
        self.q0 = np.asarray(cfg.robot.initial, float)
        self.q_sliders = self.q0.copy()  # the preview's pose
        self.q_shown = self.q0.copy()  # the robot's pose (measured; with no state: the preview's)
        self._sing = None   # the singular warning's level shown
        self.preview = False
        self.driver = None
        self.drive_note = ""
        self.report = None
        self.verifying = False
        self.target = {"on": False, "orientation": True, "error": None}
        self.plan_error = None
        self.moved = False  # its base moved here: its runner takes it when it starts again
        self.shapes = None
        self.clearance = {"self": None, "world": None}
        self.clearance_at, self.clearance_every, self.clearance_q = 0.0, 0.2, None   # (when, how often, at which pose)
        self.shown_frames = None
        self.load, self.load_at, self._budget = None, (0.0, None), None   # each motor's torque over its rated one; (when, the states counted then)
        self.sensor_values: dict[str, float] = {}  # the newest link.sensors (the robot's and the world's sensors)
        self.sensor_r = None
        self.loads = None   # the joints' bearing loads (robotnode/joint_loads.py), when runner.joint_loads is on
        if cfg.runner.joint_loads:
            from robotnode.joint_loads import JointLoads

            self.loads = JointLoads(cfg)
        if live is not None:
            from linkmsg import Signals

            from robotnode.link import _reader

            self.sensor_r = _reader(cfg.link.sensors, Signals, getattr(live, "bus", None))
        order = [next(i for i, j in enumerate(self.model.joints) if j.name == n) for n in cfg.robot.joints]
        self.lower = np.array([self.model.joints[i].lower for i in order])
        self.upper = np.array([self.model.joints[i].upper for i in order])

    @property
    def offline(self) -> bool:
        """No state from the robot (yet): the robot in 3D is the preview."""
        return self.live is None or self.shown_frames is None

    @property
    def q_pose(self) -> np.ndarray:
        """The pose Kinematics and the clearances are for: the preview while it is on, else the robot's."""
        return self.q_sliders if (self.preview or self.offline) else self.q_shown

    @property
    def mode(self) -> str:
        return SLIDERS if (self.preview or self.offline) else FOLLOW

    def clip(self, q) -> np.ndarray:
        return np.clip(np.asarray(q, float), self.lower, self.upper)

    def joint_index(self, name: str) -> int:
        try:
            return list(self.cfg.robot.joints).index(name)
        except ValueError:
            raise ValueError(f"{self.name} has no joint {name}") from None

    def joints(self) -> list[dict]:
        out = []
        for k, name in enumerate(self.cfg.robot.joints):
            j = next(x for x in self.model.joints if x.name == name)
            out.append({"name": name, "kind": j.kind, "lower": _f(j.lower) if np.isfinite(j.lower) else None,
                        "upper": _f(j.upper) if np.isfinite(j.upper) else None, "effort": _f(j.effort),
                        "velocity": _f(j.velocity), "placeholder": j.placeholder,
                        "initial": _f(self.q0[k]), "slider": _f(self.q_sliders[k])})
        return out

    def tip(self) -> dict | None:
        if self.kin is None:
            return None
        import pinocchio as pin

        from worldstudio.scene import quat_rpy

        p, R = self.kin.tip_pose(self.q_pose)
        q = pin.Quaternion(R)
        sv = np.linalg.svd(self.kin.jacobian(self.q_pose), compute_uv=False)
        return {"frame": self.cfg.robot.tip, "pos": _v(p), "rpy": _v(quat_rpy((q.w, q.x, q.y, q.z))),
                "manipulability": _f(np.prod(sv)), "sv": _v(sv, 4),
                "condition": _f(sv[0] / sv[-1], 2) if sv[-1] > 1e-9 else None}

    def link(self) -> dict | None:
        if self.live is None:
            return None
        s = self.live.snapshot()
        return {"connected": s["connected"], "topic": s["topic"], "rate": s["rate"], "t": s["t"],
                "frames": s["frames"], "missed": s["missed"], "note": s["note"], "status": s["status"],
                "q": _v(s["q"]) if s["q"] is not None else None,
                "broadcast": getattr(getattr(self.live.state_r, "sub", None), "broadcast", None)}

    def budget(self) -> np.ndarray:
        """What each motor may give all day: its rated torque, its peak where the config has no rated one (N m)."""
        if self._budget is None:
            j = self.actuator_state().get("joints")
            if j:
                self._budget = np.array([x["rated_torque"] or x["effort_limit"] or np.nan for x in j], float)
            else:
                e = [next(m.effort for m in self.model.joints if m.name == n) for n in self.cfg.robot.joints]
                self._budget = np.array([x if x and np.isfinite(x) else np.nan for x in e], float)
        return self._budget

    def update_load(self, now: float) -> None:
        """The motors' load for the 3D rings: the RMS torque of the last half second over the rated torque. With no runner: what holding the
        shown pose takes, by the model. A runner that stopped sending: not known."""
        tau = None
        if self.offline:
            if self.kin is not None:
                z = np.zeros(len(self.q_sliders))
                tau = self.kin.inverse_dynamics(self.q_sliders, z, z)[None]
        else:
            at, seen = self.load_at
            n = self.live.n_states
            if n == seen:
                if now - at > 2.0:
                    self.load = None
                return
            self.load_at = (now, n)
            with self.live.lock:
                last = self.live.states[-1][1]
                tau = np.array([s[4] for s in list(self.live.states)[-600:] if last - 0.5 <= s[1] <= last], float)
        if tau is None or not np.all(np.isfinite(tau)):
            self.load = None
            return
        G = None if self.kin is None else self.kin.mech.motor_matrix(self.cfg.robot.joints)
        if G is not None:   # a linkage or belt over two joints: the motors' own torques, tau = G^T u
            tau = np.linalg.solve(G.T, tau.T).T
        x = np.sqrt(np.mean(tau ** 2, axis=0)) / self.budget()
        self.load = [float(v) if np.isfinite(v) else None for v in x]

    def update_clearance(self) -> None:
        from worldstudio.verify import WorldShapes, self_distances

        out = {"self": None, "world": None}
        if self.model.geom is not None:
            d = self_distances(self.model, self.cfg, self.q_pose)
            if d:
                out["self"] = [d[0][0], d[0][1], _f(d[0][2])]
            if self.cfg.world.objects or self.cfg.world.ground or self.cfg.world.assets:
                if self.shapes is None:
                    self.shapes = WorldShapes(self.cfg, self.model)
                w = self.shapes.closest(self.q_pose)
                if w is not None:
                    out["world"] = [w[0], w[1], _f(w[2])]
        self.clearance = out

    def config_state(self) -> dict:
        cfg = self.cfg
        act = cfg.runner.actuator or {}
        return {"path": str(cfg.path or ""),
                "text": Path(cfg.path).read_text() if cfg.path and Path(cfg.path).exists() else "",
                "runner": {"kind": cfg.runner.kind, "dt": cfg.runner.dt, "speed": cfg.runner.speed,
                           "publish_every": cfg.runner.publish_every, "command_timeout": cfg.runner.command_timeout,
                           "actuator": {"name": act.get("name", ""), "kind": act.get("kind", "pd_dc_motor")},
                           "collision": {"check": cfg.runner.collision.check, "margin": cfg.runner.collision.margin,
                                         "on_hit": cfg.runner.collision.on_hit,
                                         "simulator": cfg.runner.collision.simulator}},
                "controller": {"kind": cfg.controller.kind, "path": cfg.controller.path, "rate": cfg.controller.rate,
                               "max_speed": cfg.controller.max_speed, "max_acc": cfg.controller.max_acc,
                               "hold": cfg.controller.hold, "cycles": cfg.controller.cycles,
                               "points": [{"pos": _v(p.pos), "rpy": _v(p.rpy)} for p in cfg.controller.points]},
                "link": {"state": cfg.link.state, "command": cfg.link.command, "status": cfg.link.status,
                         "target": cfg.link.target, "request": cfg.link.request, "tasks": cfg.link.tasks,
                         "joints": dict(cfg.link.joints), "state_copies": list(cfg.link.state_copies)}}

    def actuator_state(self) -> dict:
        """The runner's actuator as it runs (robotnode.actuator's actuator_arrays: a model file read in, the URDF's limits
        where the config has none, runner.kp / kd over the gains), per joint, for the Control tab's Model card."""
        cfg = self.cfg
        try:
            from robotnode.actuator import ActuatorSpec, actuator_arrays

            spec = ActuatorSpec(**{"kind": "implicit", **(cfg.runner.actuator or {})})
            js = [next(x for x in self.model.joints if x.name == n) for n in cfg.robot.joints]
            fin = lambda x: float(x) if x is not None and np.isfinite(x) else np.inf  # noqa: E731
            a = actuator_arrays(spec, list(cfg.robot.joints), np.array([fin(j.effort) for j in js]),
                                np.array([fin(j.velocity) for j in js]), cfg.runner.actuator_folder or Path("."))
            from robotnode.actuator import STABLE_RATIO, command_support, stability_ratio

            sup = command_support(spec, {})
            over = [k for k in ("kp", "kd") if getattr(cfg.runner, k) is not None]
            for k in over:
                a[k] = np.asarray(getattr(cfg.runner, k), float)
            notes = list(a["notes"])
            jl = self.link_inertia()
            lim = STABLE_RATIO[1 if a["delay_steps"] >= 1 else 0]
            ratio = stability_ratio(a["kd"], cfg.runner.dt, jl if jl is not None else 0.0, a["armature"])
            if a["kind"] != "implicit":   # an explicit PD computes its torque each step: kd dt / J_eff above the limit shakes (docs/explicit-pd-stability.md)
                bad = [cfg.robot.joints[i] for i in range(len(ratio)) if np.isfinite(ratio[i]) and ratio[i] > lim * 1.05]
                if bad:
                    notes.append(f"stability: kd x dt / (link inertia + armature) is above {lim} for {', '.join(bad)}"
                                 f"{'' if jl is not None else ' (armature alone: the link inertia is not known)'}: an explicit PD with so little "
                                 f"inertia shakes, even holding. Lower kd (Suggest), raise the armature, or use a smaller dt (docs/explicit-pd-stability.md).")
            a["notes"] = notes
        except Exception as e:  # a bad spec: the card says why (the runner would refuse it too)
            return {"error": f"{type(e).__name__}: {e}"}
        num = lambda x: None if not np.isfinite(x) else _f(x, 5)  # noqa: E731
        n_j = len(cfg.robot.joints)
        pj = lambda v: None if v is None else [float(x) for x in np.broadcast_to(np.asarray(v, float), (n_j,))]  # noqa: E731
        return {"name": a["name"], "kind": a["kind"], "drive_mass": pj(spec.drive_mass), "urdf_drive_mass": pj(spec.urdf_drive_mass),
                "source_urdf": None if cfg.robot.source_urdf is None else str(cfg.robot.source_urdf), "delay_steps": a["delay_steps"], "bias_convention": a["bias_convention"],
                "from_file": spec.from_file, "gains_from_runner": over, "notes": list(a["notes"]),
                "command": sup["command"], "modes": sup["modes"],
                "file": None if cfg.runner.actuator_file is None else str(cfg.runner.actuator_file), "dt": cfg.runner.dt,
                "limit": lim, "explicit": a["kind"] != "implicit",
                "controller_gains": cfg.controller.kp is not None and bool(np.any(np.isfinite(cfg.controller.kp))),
                "joints": [{"name": n, **{k: num(a[k][i]) for k in ("kp", "kd", "effort_limit", "rated_torque", "motor_torque", "motor_peak", "motor_rated", "current", "hold", "ratio", "efficiency", "velocity_limit", "saturation",
                                                                     "armature", "damping", "friction", "encoder_bias")}, "friction_static": num(a["friction_stated"][i]), "stick": num(a["friction_static"][i]),
                           "j_link": None if jl is None else num(jl[i]), "stab": num(ratio[i])}   # (not "ratio": that is the gearing)
                           for i, n in enumerate(cfg.robot.joints)]}

    def link_inertia(self):
        """The lightest M_ii of each driven joint over the poses (kg m^2, the links' own): what an explicit PD must be stable against."""
        if getattr(self, "_jlink", None) is None and self.kin is not None:
            try:
                self._jlink = self.kin.lightest_inertia(np.asarray(self.cfg.robot.initial, float))
            except Exception:  # noqa: BLE001  (no pinocchio model of it: the card goes on with the armature alone)
                return None
        return getattr(self, "_jlink", None)

    def whatif_kin(self, data: dict):
        """The kinematics of the arm with the drive masses of the request (`drive_mass`, `urdf_drive_mass`, kg per joint): the model as written
        plus their difference on the parent links; no masses in the request: the model as loaded. Cached by the difference."""
        from robotnode.control.kinematics import Kinematics
        from robotnode.drive_mass import derived_urdf, mass_delta

        if data.get("drive_mass") is None or data.get("urdf_drive_mass") is None or self.cfg.robot.tip == "":
            return self.kin
        n = len(self.cfg.robot.joints)
        delta = mass_delta({"drive_mass": data["drive_mass"], "urdf_drive_mass": data["urdf_drive_mass"]}, n)
        key = None if delta is None else tuple(round(float(x), 6) for x in delta)
        cache = self.__dict__.setdefault("_wkin", {})
        if key not in cache:
            src = self.cfg.robot.source_urdf or self.cfg.robot.urdf
            urdf = src if delta is None else derived_urdf(src, list(self.cfg.robot.joints), delta)
            cache[key] = Kinematics(urdf, list(self.cfg.robot.joints), self.cfg.robot.tip)
            if len(cache) > 8:
                cache.pop(next(iter(cache)))
        return cache[key]

    def reload_model(self) -> None:
        """The actuator file read again: the model every backend uses has the drives' mass (a derived URDF when drive_mass differs from
        urdf_drive_mass), and this view's model, kinematics and inertia follow without a restart of the studio."""
        from robotnode.config import load
        from robotnode.control.kinematics import Kinematics
        from robotnode.model import RobotModel

        if not self.cfg.path:
            return
        c2 = load(self.cfg.path)
        self.cfg.robot.urdf, self.cfg.robot.source_urdf = c2.robot.urdf, c2.robot.source_urdf
        self.cfg.runner.actuator = c2.runner.actuator
        self.model = RobotModel.load(self.cfg.robot.urdf, "all")
        if self.cfg.robot.tip:
            self.kin = Kinematics(self.cfg.robot.urdf, list(self.cfg.robot.joints), self.cfg.robot.tip)
        self.spring_kin = None
        self.tree = urdf_tree(self.model.urdf)
        self._jlink = None
        self._wkin = {}

    def drive_sweep(self, data: dict, Q) -> dict:
        """drive_sweep: the tip disturbance over the poses Q and the directions: apparent mass, give, breakaway force and the push the arm holds
        (robotnode.drive_arch.sweep) with the request's jref / stiffness / friction / limits (default: the actuator's) and drive masses."""
        from robotnode.drive_arch import sweep

        n = len(self.cfg.robot.joints)
        st = self.actuator_state()
        rows = st.get("joints") or []
        col = lambda k, d=0.0: [float(r.get(k) if r.get(k) is not None else d) for r in rows] if len(rows) == n else [d] * n  # noqa: E731
        pick = lambda k, dflt: dflt if data.get(k) is None else [float(x) for x in data[k]]  # noqa: E731
        lim = lambda k: [float("inf") if (v is None or not np.isfinite(v) or v <= 0) else float(v) for v in pick(k, col(k, float("inf")))]  # noqa: E731
        dirs = data.get("dirs") or ["x", "y", "z"]
        out = sweep(self.whatif_kin(data), Q, dirs, pick("jref", col("armature")), pick("stiffness", col("kp")), pick("friction", col("friction")),
                    lim("rated"), lim("peak"), [float(f) for f in (data.get("forces") or [])], [float(a) for a in (data.get("accels") or [])])
        out["joints"] = list(self.cfg.robot.joints)
        return out

    def drive_backdrive(self, data: dict, Q=None) -> dict:
        """drive_backdrive: what moves the tip, by direction (robotnode.drive_arch.backdrive_map), at the arm's pose (or `q`), with the request's jref /
        friction / drive masses (default: the actuator's); with poses Q also the spread over them (easiest, hardest, how lopsided: per pose)."""
        from robotnode.drive_arch import _pcts, backdrive_map

        n = len(self.cfg.robot.joints)
        st = self.actuator_state()
        rows = st.get("joints") or []
        col = lambda k: [float(r.get(k) or 0.0) for r in rows] if len(rows) == n else [0.0] * n  # noqa: E731
        jref = [float(x) for x in data["jref"]] if data.get("jref") is not None else col("armature")
        fr = [float(x) for x in data["friction"]] if data.get("friction") is not None else col("friction")
        kin = self.whatif_kin(data)
        names = [x.replace("_joint", "") for x in self.cfg.robot.joints]
        q = np.asarray(data["q"], float) if data.get("q") is not None else np.asarray(self.q_pose, float)
        if q.size != n:
            raise ValueError(f"q: {n} joint values")
        gear = {"ratio": data.get("ratio"), "efficiency": data.get("efficiency"), "rotor_drag": float(data.get("rotor_drag") or 0.0)}
        if data.get("detect") is not None:    # the torque monitor: noise N m at the rotor, sigma, unc (drive_arch.detect_torque); and, with a speed, the contact force at that speed
            d = data["detect"]
            gear["detect"] = {"noise": float(d.get("noise", 0.01)), "sigma": float(d.get("sigma", 3.0)), "unc": float(d.get("unc", 0.3))}
            if data.get("speed") is not None:     # the transient contact force at that tip speed (ISO/TS 15066: the arm's apparent mass against a body region)
                gear["speed"] = float(data["speed"])
                if data.get("contact"):
                    gear["contact"] = {k: float(v) for k, v in data["contact"].items() if k in ("k", "m")}
            if data.get("clamp") is not None:     # a body trapped under the tool, the monitor stopping the drives (drive_arch.clamp_event)
                c = data["clamp"]
                pk = [float(x) for x in data["peak"]] if data.get("peak") is not None else [float(r.get("peak") or r.get("rated") or 1e6) for r in rows] if len(rows) == n else [1e6] * n
                gear["clamp"] = {"peak": pk, "speed": float(c.get("speed", 0.25)), "reaction": float(c.get("reaction", 0.01)), "dir": str(c.get("dir", "-z"))}
        out = backdrive_map(kin, q, jref, fr, n=int(np.clip(data.get("n", 500), 50, 4000)), names=names, **gear)
        out["q"] = [float(v) for v in q]
        if Q is not None and len(Q):
            ps = [backdrive_map(kin, qq, jref, fr, n=150, names=names, planes=8, **gear) for qq in Q]
            g = lambda side, key: [p[side][key] for p in ps if p[side].get("finite")]  # noqa: E731
            out["poses"] = {"n": len(ps), "reach": [float(np.hypot(*p["pos"][:2])) for p in ps], "z": [float(p["pos"][2]) for p in ps],
                            "force": {"easiest": _pcts([x["value"] for x in g("force", "easiest")]), "hardest": _pcts([x["value"] for x in g("force", "hardest")]),
                                      "anisotropy": _pcts([x for x in g("force", "anisotropy") if x is not None])},
                            "moment": {"easiest": _pcts([x["value"] for x in g("moment", "easiest")]), "hardest": _pcts([x["value"] for x in g("moment", "hardest")]),
                                       "anisotropy": _pcts([x for x in g("moment", "anisotropy") if x is not None])}}
            if "detect" in gear:
                dg = lambda side, key: [p["detect"][side][key]["value"] for p in ps if p["detect"][side].get("finite")]  # noqa: E731
                out["poses"]["detect"] = {"force": {"easiest": _pcts(dg("force", "easiest")), "hardest": _pcts(dg("force", "hardest"))},
                                          "moment": {"easiest": _pcts(dg("moment", "easiest")), "hardest": _pcts(dg("moment", "hardest"))}}
            if "speed" in gear:
                out["poses"]["impact"] = {"median": _pcts([p["impact"]["median"] for p in ps if "impact" in p]), "max": _pcts([p["impact"]["max"] for p in ps if "impact" in p])}
            if "clamp" in gear:
                cs = [p["clamp"] for p in ps if p.get("clamp")]
                out["poses"]["clamp"] = {k: _pcts([c[k] for c in cs]) for k in ("peak", "residual", "f_drive", "f_detect", "mass")}
                out["poses"]["clamp"]["before_stop"] = float(np.mean([c["before_stop"] for c in cs])) if cs else None
                out["poses"]["clamp"]["undetected"] = float(np.mean([not c.get("detected", True) for c in cs])) if cs else None
        return out

    def drive_ratio_sweep(self, data: dict, Q) -> dict:
        """drive_ratio_sweep: one motor behind different gear ratios on some joints, the output rating held: what the ratio does to the reflected rotor
        inertia (J_m N^2), the friction (the library's rule at that ratio), the back-drive push and moment, the push a torque monitor can see, and the dynamic
        payload. data: motor (library id), ratios, joints (indices; default the last three), the rest of the request as drive_backdrive / drive_sweep (jref,
        friction, ratio, efficiency, rated, peak, masses), accel (m/s^2, default 2)."""
        from robotnode.actuator_library import preset
        from robotnode.drive_arch import _pcts, sweep

        n = len(self.cfg.robot.joints)
        st = self.actuator_state()
        rows = st.get("joints") or []
        col = lambda k, d=0.0: [float(r.get(k) if r.get(k) is not None else d) for r in rows] if len(rows) == n else [d] * n  # noqa: E731
        pick = lambda k, dflt: [float(x) for x in data[k]] if data.get(k) is not None else dflt  # noqa: E731
        inf = lambda v: float("inf") if (v is None or not np.isfinite(v) or v <= 0) else float(v)  # noqa: E731
        base = {"jref": pick("jref", col("armature")), "friction": pick("friction", col("friction")), "ratio": pick("ratio", [1.0] * n), "efficiency": pick("efficiency", [1.0] * n)}
        rated, peak = [inf(v) for v in pick("rated", col("rated_torque", float("inf")))], [inf(v) for v in pick("peak", col("effort_limit", float("inf")))]
        joints = [int(j) for j in (data.get("joints") or range(max(0, n - 3), n))]
        accel = float(data.get("accel", 2.0))
        kin = self.whatif_kin(data)
        names = [x.replace("_joint", "") for x in self.cfg.robot.joints]
        det = {"noise": float(data.get("noise", 0.01)), "sigma": float(data.get("sigma", 3.0)), "unc": float(data.get("unc", 0.3))}
        out = []
        for N in [float(r) for r in data["ratios"]]:
            p = preset(data["motor"], ratio=N)
            b = {k: list(v) for k, v in base.items()}
            for j in joints:
                b["jref"][j], b["friction"][j], b["ratio"][j], b["efficiency"][j] = p["armature"], p["friction"], p["ratio"], p["efficiency"]
            bd = [self._backdrive_at(kin, qq, b, float(data.get("rotor_drag") or 0.0), det, names) for qq in Q]
            sw = sweep(kin, Q, ["z"], b["jref"], None, b["friction"], rated, peak, None, [accel])
            fp = lambda key: _pcts([x[key] for x in bd if x[key] is not None])  # noqa: E731
            out.append({"ratio": N, "armature": p["armature"], "friction": p["friction"], "efficiency": p["efficiency"], "rated_motor": p["motor_rated"],
                        "breakaway_torque": float(((b["friction"][joints[0]] + N * float(data.get("rotor_drag") or 0.0)) / max(0.05, p["efficiency"]))),
                        "rotor_share": sw["summary"][0]["rotor_share"], "tip_mass": sw["summary"][0]["mass"],
                        "dyn_rated": sw["summary"][0]["dyn"][f"{accel:g}"]["rated"], "dyn_peak": sw["summary"][0]["dyn"][f"{accel:g}"]["peak"], "hold_rated": sw["summary"][0]["cap_rated"],
                        "push_easiest": fp("fe"), "moment_hardest": fp("mh"), "detect_push": fp("de"), "detect_moment": fp("dm")})
        return {"motor": data["motor"], "joints": [names[j] for j in joints], "accel": accel, "poses": len(Q), "rows": out, "detect": det}

    @staticmethod
    def _backdrive_at(kin, q, b, drag, det, names) -> dict:
        from robotnode.drive_arch import backdrive_map

        m = backdrive_map(kin, q, b["jref"], b["friction"], n=120, names=names, planes=4, ratio=b["ratio"], efficiency=b["efficiency"], rotor_drag=drag, detect=det)
        g = lambda side, key, src=m: src[side][key]["value"] if src[side].get("finite") else None  # noqa: E731
        return {"fe": g("force", "easiest"), "mh": g("moment", "hardest"), "de": g("force", "easiest", m["detect"]), "dm": g("moment", "easiest", m["detect"])}

    def drive_arch(self, data: dict) -> dict:
        """drive_arch {jref?, stiffness?, u?, q?, force?}: the apparent mass at the tip and its give for a push, at the pose (default: the arm's
        now), from the links' inertia plus the reflected rotor inertia per joint (default: the actuator's armature) and the joint stiffness
        (default: the actuator's kp; 0 = rigid). robotnode/drive_arch.py, docs/hybrid-drive-analysis.md."""
        from robotnode.drive_arch import analyse

        if self.kin is None:
            raise ValueError("the robot has no tip frame in its config (robot.tip): the arm's Jacobian needs it")
        n = len(self.cfg.robot.joints)
        st = self.actuator_state()
        rows = st.get("joints") or []
        arm = [float(r.get("armature") or 0.0) for r in rows] if len(rows) == n else [0.0] * n
        kp = [float(r.get("kp") or 0.0) for r in rows] if len(rows) == n else [0.0] * n
        jref = data.get("jref")
        stiff = data.get("stiffness")
        q = np.asarray(data["q"], float) if data.get("q") is not None else np.asarray(self.q_pose, float)
        if q.size != n:
            raise ValueError(f"q: {n} joint values")
        kin = self.whatif_kin(data)
        out = analyse(kin, q, arm if jref is None else jref, kp if stiff is None else stiff, data.get("u", "z"))
        if data.get("force") is not None:   # the real deflection under the Disturb card's push (N and N m, base frame) at its link and point
            from robotnode.drive_arch import deflection

            try:
                out["deflection"] = deflection(kin, q, kp if stiff is None else stiff, data["force"], data.get("torque"), data.get("link") or None, data.get("point"),
                                               frame=data.get("frame") or "world")
            except ValueError as e:
                out["deflection"] = {"error": str(e)}
        out.update(joints_names=list(self.cfg.robot.joints), q=[float(v) for v in q], tip=self.cfg.robot.tip,
                   defaults={"armature": arm, "kp": kp, "drive_mass": st.get("drive_mass"), "urdf_drive_mass": st.get("urdf_drive_mass"), "limits_lo": [float(v) for v in self.kin.lower], "limits_hi": [float(v) for v in self.kin.upper]})
        for j, name in zip(out["joints"], self.cfg.robot.joints):
            j["name"] = name
        return out

    def actuator_edit(self, name: str, data: dict) -> dict:
        """actuator_suggest: the gains the inertia allows. actuator_save: kp, kd, armature, delay_steps into the actuator file."""
        from robotnode.actuator import suggest_gains

        st = self.actuator_state()
        if "error" in st:
            raise ValueError(st["error"])
        js = st["joints"]
        col = lambda k: np.array([j[k] if j[k] is not None else 0.0 for j in js], float)  # noqa: E731
        if name == "actuator_suggest":
            jl = self.link_inertia()
            if jl is None:
                raise ValueError("the links' inertia is not known (no kinematic model): cannot suggest")
            arm = np.array(data["armature"], float) if data.get("armature") is not None else col("armature")
            delay = int(data.get("delay_steps", st["delay_steps"]))
            kp, kd = suggest_gains(np.array(data.get("kp") or col("kp"), float), np.array(data.get("kd") or col("kd"), float),
                                   self.cfg.runner.dt, delay, jl, arm)
            return {"kp": [float(f"{x:.4g}") for x in kp], "kd": [float(f"{x:.4g}") for x in kd]}
        path = self.cfg.runner.actuator_file
        if path is None:
            raise ValueError("this robot's actuator is written in its config, not in a file of its own: edit the config (Config tab)")
        n = len(self.cfg.robot.joints)
        vals = {}
        for k in ("kp", "kd", "armature", "damping", "friction", "friction_static", "drive_mass", "urdf_drive_mass"):
            if data.get(k) is not None:
                v = [float(x) for x in data[k]]
                if len(v) != n or not all(np.isfinite(v)) or min(v) < 0 or (k in ("kp", "kd") and min(v) <= 0):
                    raise ValueError(f"{k}: {n} positive numbers (one per joint)")
                vals[k] = "[" + ", ".join(f"{x:.4g}" for x in v) + "]"
        if data.get("delay_steps") is not None:
            vals["delay_steps"] = str(max(0, int(data["delay_steps"])))
        drop = []
        if any(data.get(k) is not None for k in ("motor_peak", "motor_rated", "ratio", "current", "efficiency")):
            # the drive's limits: the motor's two ratings, the reduction, the moving current and the efficiency; the joint's own limits follow from
            # them (peak = motor peak x current x ratio x efficiency, rated = motor rated x ratio x efficiency)
            if data.get("motor_peak") is None or data.get("ratio") is None:
                raise ValueError("motor_peak and ratio go together: the joint's torque limit is worked out from both")
            col = {}
            for k, lo in (("motor_peak", 0.0), ("motor_rated", 0.0), ("ratio", 0.0), ("current", 0.0), ("efficiency", 0.0)):
                src = data.get(k)
                if src is None:
                    if k == "motor_rated":
                        continue
                    src = [1.0] * n
                v = np.array([float(x) for x in src], float)
                if v.size != n or not np.all(np.isfinite(v)) or np.any(v <= lo) or (k == "efficiency" and np.any(v > 1.0001)):
                    raise ValueError(f"{k}: {n} positive numbers (one per joint){', efficiency at most 1' if k == 'efficiency' else ''}")
                col[k] = v
                vals[k] = "[" + ", ".join(f"{x:.6g}" for x in v) + "]"
            peak = col["motor_peak"] * col["current"] * col["ratio"] * col["efficiency"]
            vals["effort_limit"] = "[" + ", ".join(f"{x:.6g}" for x in peak) + "]"
            if "motor_rated" in col:
                vals["rated_torque"] = "[" + ", ".join(f"{x:.6g}" for x in col["motor_rated"] * col["ratio"] * col["efficiency"]) + "]"
            drop = ["motor_torque"]   # the one-rating form does not go with two ratings
        if not vals:
            raise ValueError("nothing to save")
        text = Path(path).read_text(encoding="utf-8")
        old_text = text
        for k in drop:
            text = re.sub(rf"^{k}:[^\n]*\n?", "", text, flags=re.M)
        for k, v in vals.items():
            m = re.search(rf"^{k}:[ \t]*(\[[^\n]*\]|[^\s#][^\n#]*?)?[ \t]*(#[^\n]*)?$", text, re.M)
            if m and m.group(1) is None:
                raise ValueError(f"{k} in {Path(path).name} is written over several lines: edit the file")
            text = text[:m.start()] + f"{k}: {v}" + (f"   {m.group(2)}" if m.group(2) else "") + text[m.end():] if m else text.rstrip("\n") + f"\n{k}: {v}\n"
        Path(path).write_text(text, encoding="utf-8")
        reloaded = None
        try:
            self.reload_model()
            bad = self.actuator_state().get("error")
            if bad:   # the file does not read as an actuator: put it back
                Path(path).write_text(old_text, encoding="utf-8")
                self.reload_model()
                raise ValueError(f"not saved: {bad}")   # a changed drive mass is a changed model: this view has it now (the runner takes it when it restarts)
            reloaded = True
        except ValueError:
            raise
        except Exception as e:  # noqa: BLE001  (the file is written; say what the reload could not do)
            reloaded = f"{type(e).__name__}: {e}"
        return {"saved": str(path), "keys": sorted(vals), "reloaded": reloaded,
                "model": None if self.cfg.robot.source_urdf is None else str(self.cfg.robot.urdf)}

    def robot_state(self) -> dict:
        """The robot's card: what the tabs show of it (Explore's tree too)."""
        cfg, m = self.cfg, self.model
        rep = self.report
        return {"name": self.name, "urdf": str(cfg.robot.urdf), "no_study": why_not_per_joint(cfg.robot.urdf, cfg.robot.joints), "mass": _f(m.mass(), 3), "joints": self.joints(),
                "tip": cfg.robot.tip, "base_pos": _v(cfg.robot.base_pos), "root": self.tree["root"],
                "links": list(self.tree["links"].values()), "urdf_joints": list(self.tree["joints"].values()),
                "collision_shapes": 0 if m.geom is None else len(m.geom.geometryObjects),
                "config": self.config_state(), "actuator": self.actuator_state(), "has_link": self.live is not None, "mode": self.mode,
                "preview": self.preview, "offline": self.offline, "replays": dict(self.cfg.replays),
                "sensors": [{"name": x.name, "kind": x.kind, "link": x.link} for x in self.cfg.sensors if not x.name.startswith("jl_")],
                "joint_loads": self.cfg.runner.joint_loads,
                "drive": self.driver is not None, "drive_note": self.drive_note, "moved": self.moved,
                "target": dict(self.target), "plan_error": self.plan_error, "verifying": self.verifying,
                "report": None if rep is None else {
                    "errors": rep.errors, "warnings": rep.warnings,
                    "findings": [{"level": f.level, "check": f.check, "message": f.message} for f in rep.findings]}}

    def live_state_load(self) -> list | None:
        return None if self.load is None else [None if x is None else round(x, 4) for x in self.load]

    def live_state(self) -> dict:
        return {"q": _v(self.q_pose), "robot_q": _v(self.q_shown), "mode": self.mode, "preview": self.preview,
                "sensors": {k: round(v, 4) for k, v in self.sensor_values.items() if not k.startswith("jl_")},
                "loads": None if self.loads is None else self.loads.state(),
                "offline": self.offline, "link": self.link(), "clearance": dict(self.clearance),
                "tip": self.tip(), "drive": self.driver is not None, "motor_load": self.live_state_load(),
                "singular": self.singular(), "springs": self.springs_now()}

    def singular(self) -> dict | None:
        """The singular pose the arm (the preview while it is on) is near, for the page's warning: level near | at, by the joint speed a slow move
        of the tool would take there (Kinematics.singularity). None: far from one."""
        s = None if self.kin is None else self.kin.singularity(self.q_pose)
        if s is None:
            return None
        ease = {None: 1.0, "near": 0.9, "at": 0.9}   # leaves a level a little later than it enters it: no flicker at the edge
        near, at = SINGULAR
        self._sing = "at" if s["speed"] > at * (ease["at"] if self._sing == "at" else 1.0) else \
            "near" if s["speed"] > near * (ease["near"] if self._sing else 1.0) else None
        if self._sing is None:
            return None
        return {"level": self._sing, "speed": round(min(s["speed"], 9999.0), 1), "turn": s["turn"], "axis": [round(float(x), 2) + 0.0 for x in s["axis"]],
                "joints": s["joints"], "preview": self.preview}

    def springs_now(self) -> dict | None:
        """The model's springs at the pose shown, for the Drives card: each one's pull and torque, and what the joints' motors hold."""
        if self.kin is None or not (self.kin.mech.balancers or self.kin.mech.springs):
            return None
        q, z = np.asarray(self.q_pose, float), np.zeros(len(self.q_pose))
        names, out = list(self.cfg.robot.joints), []
        new = self.spring_kin
        tried = [None] * len(self.kin.mech.balancers) if new is None else list(zip(new.mech.balancers, new.spring_loads(q)))
        for spec, x, t in zip(self.kin.mech.balancers, self.kin.spring_loads(q), tried):
            i = x["joint"]
            lever = None if x["length"] < 1e-9 else self.kin.spring_lever(q, spec["name"], i)
            if t is not None:   # the card's numbers not saved yet: at this pose, on the same joint
                t = {"k": t[0]["k"], "s0": t[0]["s0"], "pa": t[0]["pa"], "pb": t[0]["pb"], "length": t[1]["length"],
                     "lever": None if t[1]["length"] < 1e-9 else new.spring_lever(q, spec["name"], i)}
            out.append({"name": spec["name"], "a": spec["a"], "b": spec["b"], "pa": spec["pa"], "pb": spec["pb"], "try": t, "k": spec["k"], "s0": spec["s0"], "length": x["length"], "pull": x["pull"],
                        "joint": i, "tau": x["tau"], "lever": lever})
        for j, (k, q0) in self.kin.mech.springs.items():
            if j in names:
                i = names.index(j)
                out.append({"at": j, "k": k, "q0": q0, "q": float(q[i]), "joint": i, "tau": -k * (float(q[i]) - q0)})
        hold = self.kin.inverse_dynamics(q, z, z)
        src = self.cfg.robot.source_urdf or self.cfg.robot.urdf
        return {"rows": out, "hold": [round(float(x), 4) for x in hold], "rated": [None if not np.isfinite(x) else float(x) for x in self.budget()],
                "file": Path(src).name}

    def spring_try(self, rows: list[dict]) -> None:
        """Balancer springs with other numbers or mount points, tried without writing them: the card and the 3D view show them; [] drops them."""
        import copy

        if self.kin is None or not rows:
            self.spring_kin = None
            return
        new = {b["name"]: dict(b) for b in self.kin.mech.balancers}
        for r in rows:
            b = new.get(r.get("name"))
            if b is None:
                raise ValueError(f"no spring {r.get('name')} between two links")
            for key in ("k", "s0", "pa", "pb"):
                if r.get(key) is not None:
                    b[key] = [float(v) for v in r[key]] if key in ("pa", "pb") else float(r[key])
            if not np.all(np.isfinite([b["k"], b["s0"], *b["pa"], *b["pb"]])) or b["k"] <= 0 or b["s0"] < 0 or len(b["pa"]) != 3 or len(b["pb"]) != 3:
                raise ValueError(f"spring {b['name']}: a stiffness above 0, a free length of 0 or more, three numbers a mount point")
        kin = copy.copy(self.kin)   # the same model, its springs others
        kin.mech, kin._bal_data = copy.copy(self.kin.mech), None
        kin.mech.balancers = list(new.values())
        self.spring_kin = kin

    def spring_edit(self, rows: list[dict]) -> Path:
        """The springs' numbers into the model's own URDF (mechanism.edit_springs); the file goes back if the model does not read."""
        from robotnode.mechanism import edit_springs

        src = Path(self.cfg.robot.source_urdf or self.cfg.robot.urdf)
        if src.suffix.lower() != ".urdf":
            raise ValueError(f"{src.name} is not a plain URDF: edit the springs in the file")
        old = src.read_bytes()
        eol = "\r\n" if b"\r\n" in old else "\n"
        new = edit_springs(old.decode("utf-8").replace("\r\n", "\n"), rows)
        src.write_bytes(new.replace("\n", eol).encode("utf-8"))
        try:
            self.reload_model()
        except Exception:
            src.write_bytes(old)
            self.reload_model()
            raise
        return src

    def close(self) -> None:
        if self.driver is not None:
            self.driver.close()
            self.driver = None
        if self.live is not None:
            self.live.stop()


ROBOT_ACTIONS = {"joint", "joints", "initial", "from_robot", "mode", "preview", "preview_go", "ik", "target", "drive",
                 "verify", "robot_base"}
MAX_PAGES = 32   # pages (event streams) at once
TELEOP_COMMANDS = ("teleop_target", "teleop_jog", "teleop_from_tool", "teleop_joint_jog", "teleop_joint_set")


class WorldApp:
    def __init__(self, cfg: Config | None, live=None, bus=None, log=print, host: str = "127.0.0.1",
                 viser_port: int = 0, extras: list | tuple = (), project=None):
        """cfg, live: the first robot; extras: more, [(config, Live or None)]. project (robotnode/project.py): the
        project they come from (its world already in their configs); None: the first config's world, saved there.
        cfg None (a project given): a project without robots (its world, its line: parcels and belts)."""
        from robotnode.project import from_configs
        from worldstudio.scene import Scene

        if cfg is None and project is None:
            raise ValueError("a robot config or a project")
        pairs = ([] if cfg is None else [(cfg, live)]) + list(extras)
        names = [c.robot.name for c, _ in pairs]
        dup = {n for n in names if names.count(n) > 1}
        if dup:
            raise ValueError(f"two robots named {', '.join(sorted(dup))}: robot.name must differ")
        self.project = project if project is not None else from_configs([c for c, _ in pairs])
        for c, _ in pairs:
            c.world = self.project.world  # one world, shared
        self.bus, self.log = bus, log
        self.lock = threading.RLock()
        self._handle_lock = threading.Lock()  # the arrows at a base (innermost: nothing else is locked inside)
        self.robots: dict[str, RobotView] = {c.robot.name: RobotView(c, lv) for c, lv in pairs}
        self.selected = names[0] if names else None  # None: no robots (the robot tabs say so)
        self.scene = Scene(self.project.world, host="127.0.0.1", port=viser_port, log=log,
                           label=f"worldstudio: {self.project.name}")
        for rv in self.robots.values():
            self.scene.add_robot(rv.cfg, rv.kin)
        self.viser_port = self.scene.port
        self.scene.on_gizmo = self._dragged_object
        self.scene.on_base = self._dragged_base
        self.scene.on_pick = self._picked
        self.scene.on_pick_robot = self._picked_robot
        self.scene.on_press = self._pressed
        self.scene.rebuild_world()  # (built before: now with the clicks that choose)
        self.scene.on_target = self._dragged_target
        from worldstudio.monitor import Monitor, Recordings
        from worldstudio.tasks import TaskRobot, Tasks
        from worldstudio.teleop import Teleop, TeleopRobot

        self.teleop = Teleop([TeleopRobot(c, lv, bus, main=k == 0) for k, (c, lv) in enumerate(pairs)], self.scene, log)
        dragged = self.scene.on_teleop  # the teleop target dragged: a teleop task first (as the commands)
        self.scene.on_teleop = lambda name, pos, wxyz: self._teleop_dragged(dragged, name, pos, wxyz)
        self.tasks = Tasks({c.robot.name: TaskRobot(c, lv, bus) for c, lv in pairs}, self.teleop, self.scene)
        from worldstudio.loadtest import LoadTest
        from worldstudio.mirror import Mirror
        from worldstudio.pushlive import PushLive

        self.mirror = Mirror(self)
        self.loadtest = LoadTest(self)
        self.pushlive = PushLive(self)
        self.monitor = Monitor(dict(self.teleop.robots), {c.robot.name: Recordings(c, bus) for c, _ in pairs})
        self.line = None  # robotnode line (the conveyors moving parcels): its topics, when the project has a line
        if self.project.line and (bus is not None or any(lv is not None for _, lv in pairs) or not pairs):
            from worldstudio.line import LineClient

            self.line = LineClient(self.project.line, bus)
        self._line_sig = None
        self._loads_at = 0.0
        self._last_drag = (None, 0.0)  # what was last dragged in the 3D view, and when
        self._undo: list = []  # the world and the layout before each edit (undo, redo)
        self._redo: list = []
        from worldstudio.fieldbus import Fieldbus
        from worldstudio.layout import Layout

        self.layout = Layout(self)
        self.fieldbus = Fieldbus(self)
        if not self.robots and self._extent() is not None:  # no robots: the camera over the floor plan, the line
            self.scene.frame_extent(self._extent())
        self.selection: dict | None = None
        self.ui_mode = "play"  # "play" (the default): a click in the 3D view works the device (a panel's button), it chooses nothing; "edit": it chooses
        self.studio = None  # the studio on a workspace (studio.py), when started on one
        self.dirty = False
        self.message = ""
        self._subs: list[queue.Queue] = []
        self._assets_seen: tuple | None = None   # assets_state: (what it was made from, its answer)
        self.estop = False   # latched: nothing moves a robot (drive, tasks, teleop, previews) until it is reset
        self._stop = threading.Event()
        self._thread = None
        for rv in self.robots.values():
            self._plan(rv)
            self.scene.show_robot(rv.name, rv.q_shown)

    # ---- the selected robot (the tabs' robot) ----
    @property
    def cur(self) -> RobotView:
        return self.robots[self.selected]

    # (the selected robot's, for the callers that knew one robot)
    cfg = property(lambda self: self.cur.cfg)
    live = property(lambda self: self.cur.live)
    model = property(lambda self: self.cur.model)
    kin = property(lambda self: self.cur.kin)
    mode = property(lambda self: self.cur.mode)
    q_shown = property(lambda self: self.cur.q_pose)
    q_sliders = property(lambda self: self.cur.q_sliders)
    world = property(lambda self: self.project.world)

    def _base(self) -> np.ndarray:
        """Where new objects go near: the selected robot's base, else the world's origin."""
        return np.asarray(self.cur.cfg.robot.base_pos, float) if self.selected else np.zeros(3)

    def _rv(self, robot: str | None) -> RobotView:
        name = robot or self.selected
        if name not in self.robots:
            raise ValueError(f"no robot {name} ({', '.join(self.robots)})")
        return self.robots[name]

    def _plan(self, rv: RobotView) -> None:
        """The tool's path along the robot's controller plan (reach), drawn in the 3D view."""
        rv.plan_error = None
        if rv.kin is None or rv.cfg.controller.kind != "reach" or not rv.cfg.controller.points:
            self.scene.set_plan(rv.name, None)
            return
        from worldstudio.verify import plan_poses

        try:
            _, Q, _ = plan_poses(rv.cfg, 0.02)
            self.scene.set_plan(rv.name, np.array([rv.kin.tip_pose(q)[0] for q in Q]))
        except Exception as e:  # noqa: BLE001
            rv.plan_error = str(e)
            self.scene.set_plan(rv.name, None)

    def guard_viser(self, secret: str) -> bool:
        return self.scene.guard_viser(secret)

    # ---- events -----------------------------------------------------------------------------------------------------
    def subscribe(self) -> queue.Queue:
        q: queue.Queue = queue.Queue(maxsize=200)
        with self.lock:
            if len(self._subs) >= MAX_PAGES:
                raise RuntimeError(f"{MAX_PAGES} pages are already open")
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
        self._sync_base_handle()
        self.emit({"type": "state"})

    def _sync_base_handle(self) -> None:
        """Edit: arrows at the chosen robot's base, to drag it to its place; not with a device chosen (it has its own) nor a layout tool on."""
        with self._handle_lock:
            L, sel = getattr(self, "layout", None), self.selection or {}
            on = self.ui_mode == "edit" and self.selected in self.robots and sel.get("kind") not in ("object", "asset") and (L is None or L.tool is None)
            self.scene.show_base_handle(self.selected if on else None)

    def _drag_on_grid(self, at: list, was: list) -> list:
        """A place dragged to in the 3D view: with GRID on (F9), x and y by its steps (an axis not dragged stays)."""
        L = getattr(self, "layout", None)
        if L is None or "grid" not in L.snaps:
            return at
        return [was[i] if abs(at[i] - was[i]) < 1e-4 else round(round(at[i] / L.grid) * L.grid, 6) for i in (0, 1)] + at[2:]

    def _drag_step(self, key: tuple) -> None:
        """A drag in the 3D view sends many places: one undo step for all of them."""
        now = time.monotonic()
        if self._last_drag[0] != key or now - self._last_drag[1] > 1.0:
            self._snapshot()
        self._last_drag = (key, now)

    def _dragged_base(self, name: str, pos) -> None:
        with self.lock:
            if name not in self.robots:
                return
            rv = self.robots[name]
            was = [float(v) for v in rv.cfg.robot.base_pos]
            at = [round(float(v), 4) for v in pos]
            at = self._drag_on_grid(at, was)
            self._drag_step(("robot", name))
            with self._handle_lock:
                self.scene.base_at = tuple(at)
                self._move_base(rv, at)
        self.changed()

    # ---- the state --------------------------------------------------------------------------------------------------
    def project_state(self) -> dict:
        p = self.project
        path = str(p.path or "")
        return {"name": p.name, "description": p.description, "path": path, "file": bool(p.path), "cad": dict(getattr(p, "cad", {}) or {}),
                "dirty": self.dirty, "text": Path(p.path).read_text() if p.path and Path(p.path).exists() else "",
                "robots": [{"name": n, "config": str(rv.cfg.path or ""),
                            "placed": bool((e := p.entry(rv.cfg)) and e.base_pos is not None)}
                           for n, rv in self.robots.items()]}

    def _studio_state(self) -> dict | None:
        return None if self.studio is None else self.studio.state()

    def _no_robot_state(self) -> dict:
        """The robot fields of the state for a project without robots (the robot tabs say there is none)."""
        return {"robots": [], "selected": None, "robot": None, "config": {"dirty": self.dirty},
                "mode": None, "preview": False, "offline": True, "has_link": False, "drive": False, "drive_note": "",
                "report": None, "verifying": False, "target": {}, "plan_error": None}

    def state(self) -> dict:
        return {**self._state(), "estop": self.estop, "mode": self.ui_mode}

    def _state(self) -> dict:
        with self.lock:
            if self.selected is None:
                return {"project": self.project_state(), **self._no_robot_state(),
                        "world": {"ground": self.world.ground, "objects": [object_dict(o) for o in self.world.objects],
                                  "assets": self.assets_state(), "library": self.library_state(), "shapes": dict(SHAPES)},
                        "selection": self.selection, "display": dict(self.scene.display), "message": self.message,
                        "teleop": self.teleop.state(), "replay": self.replay_state(), "mirror": self.mirror.state(), "tasks": self.tasks.state(),
                        "monitor": self.monitor.state(), "line": None if self.line is None else self.line.snapshot(),
                        "layout": self.layout.state(), "undo": len(self._undo), "redo": len(self._redo),
                        "fieldbus": self.fieldbus.state(), "studio": self._studio_state(), **self.live_state()}
            rv = self.cur
            card = rv.robot_state()
            return {
                "project": self.project_state(),
                "robots": [x.robot_state() if x is not rv else card for x in self.robots.values()],
                "selected": self.selected,
                "robot": card, "config": {**card["config"], "dirty": self.dirty},
                "world": {"ground": self.world.ground, "objects": [object_dict(o) for o in self.world.objects],
                          "assets": self.assets_state(), "library": self.library_state(),
                          "shapes": dict(SHAPES)},
                "mode": rv.mode, "preview": rv.preview, "offline": rv.offline, "has_link": rv.live is not None,
                "drive": rv.driver is not None,
                "drive_note": rv.drive_note, "selection": self.selection, "display": dict(self.scene.display),
                "report": card["report"], "verifying": rv.verifying, "target": dict(rv.target),
                "plan_error": rv.plan_error, "message": self.message, "teleop": self.teleop.state(),
                "replay": self.replay_state(), "mirror": self.mirror.state(), "tasks": self.tasks.state(), "loadtest": self.loadtest.state(), "monitor": self.monitor.state(),
                "line": None if self.line is None else self.line.snapshot(),
                "layout": self.layout.state(), "undo": len(self._undo), "redo": len(self._redo),
                "fieldbus": self.fieldbus.state(), "studio": self._studio_state(),
                **self.live_state(),
            }

    def settle_tol(self, robot: str) -> float:
        """How near its start a replayed arm must stand (rad): the controller's 2 mrad, or more where the drives' dry friction can stop a joint
        short of its target (friction / kp, with a quarter to spare). A replay that waited for less would wait for ever."""
        try:
            rows = self.robots[robot].actuator_state().get("joints") or []
            band = max((float(r.get("stick") or 0.0) / float(r["kp"]) for r in rows if r.get("kp")), default=0.0)
        except Exception:  # noqa: BLE001
            band = 0.0
        return max(0.002, 1.25 * band)

    def _model_tau(self) -> dict | None:
        """The Load check's model column: what the joints must give to hold the measured pose, by the arm's model: gravity, less a running push's
        wrench at its link and point (as the runner applies it). The measured torque agrees with it when the arm is still; moving, the arm's
        own acceleration and the drives' damping add to the measured one."""
        try:
            name = self.teleop.selected
            tr = self.teleop.robots.get(name) if name is not None else None
            if tr is None or tr.live is None or not tr.live.states:
                return None
            s = tr.live.states[-1]
            q, dq, tau = (np.asarray(x, float) for x in s[2:5])
            kin = tr.kin()
            n = q.size
            model = kin.inverse_dynamics(q, np.zeros(n), np.zeros(n))
            push = None
            tk = self.tasks.robots.get(name)
            run = None if tk is None else next((x for x in tk.tables["runner"].values() if x["kind"] == "disturb" and x["state"] == "running"), None)
            if run is not None:
                from robotnode.drive_arch import push_jacobian

                p = run.get("params") or {}
                Jv, Jw, _ = push_jacobian(kin, q, p.get("link") or None, p.get("point"))
                push = Jv.T @ np.asarray(p.get("force") or [0, 0, 0], float) + Jw.T @ np.asarray(p.get("torque") or [0, 0, 0], float)
                model = model - push
            fr = [0.0] * n
            try:
                rows = self.robots[name].actuator_state().get("joints") or []
                if len(rows) == n:
                    fr = [float(r.get("stick") or 0.0) for r in rows]   # (standing, the static friction)
            except Exception:  # noqa: BLE001
                pass
            return {"robot": name, "tau": np.round(model, 4).tolist(), "measured": np.round(tau, 4).tolist(), "friction": fr,
                    "still": bool(np.max(np.abs(dq)) < 0.02), "push": push is not None}
        except Exception:  # noqa: BLE001  (a model Pinocchio cannot read, a link it does not have: no column)
            return None

    def live_state(self) -> dict:
        with self.lock:
            if self.selected is None:
                return {"selected": None, "q_shown": [], "mode": None, "preview": False, "link": None, "clearance": {},
                        "tip": None, "drive": False, "margin": 0.005, "robots_live": {}}
            rv = self.cur
            each = {n: x.live_state() for n, x in self.robots.items()}
            me = each[rv.name]
            return {"selected": rv.name, "q_shown": me["q"], "mode": rv.mode, "preview": rv.preview, "link": me["link"],
                    "clearance": me["clearance"], "tip": me["tip"], "drive": me["drive"],
                    "margin": rv.cfg.runner.collision.margin, "robots_live": each}

    # ---- the loop: follow, drive, the clearances, the live event ---------------------------------------------------
    def start(self) -> "WorldApp":
        self._thread = threading.Thread(target=self._run, name="worldstudio-app", daemon=True)
        self._thread.start()
        return self

    def _run(self, fps: float = 30.0) -> None:
        failed = None
        last_live = 0.0
        view = [0, 0.0, time.monotonic()]  # the studio's own frames: count, their time, the window's start
        self.view_perf = None
        while not self._stop.is_set():
            t = time.monotonic()
            try:
                self.step()
                view[0] += 1
                view[1] += time.monotonic() - t
                if t - view[2] >= 1.0:  # the 3D view's frames: what the studio's own drawing costs
                    self.view_perf = {"fps": round(view[0] / (t - view[2]), 1), "frame_ms": round(1e3 * view[1] / view[0], 2),
                                      "budget": round(view[1] / view[0] * fps, 3)}
                    view[:] = [0, 0.0, t]
                if t - last_live > 0.2 and self._subs:   # nobody watching: nothing is built
                    last_live = t
                    self.emit({"type": "live", "estop": self.estop, "problems": DEBUG.count, **self.live_state(), "teleop": self.teleop.event(), "view": self.view_perf,
                               "nodes": None if self.studio is None else self.studio.nodes.state(),
                               "line": None if self.line is None else self.line.snapshot(),
                               "tasks": self.tasks.state(), "push_live": self.pushlive.state(), "mirror": self.mirror.event(), "monitor": self.monitor.event(self.mirror.group), "model": self._model_tau(),
                               "recordings": self.monitor.state()["robots"]})
            except Exception as e:  # noqa: BLE001  (the page stays up: said once a kind)
                if repr(e) != failed:
                    failed = repr(e)
                    self.log(f"[worldstudio] step failed: {e!r}")
                    DEBUG.add("studio step", repr(e))
            self._stop.wait(max(0.0, 1.0 / fps - (time.monotonic() - t)))

    def step(self) -> None:
        with self.lock:
            now = time.monotonic()
            for rv in self.robots.values():
                if rv.live is not None:  # the robot as it is
                    s = rv.live.snapshot()
                    if s["q"] is not None and s["frames"] != rv.shown_frames:
                        first = rv.shown_frames is None
                        rv.shown_frames = s["frames"]
                        self._show(rv, s["q"])
                        if first and rv.preview:  # the robot came: the preview beside it
                            self._show_preview(rv)
                if rv.driver is not None and not self.estop:
                    rv.driver.step(rv.q_sliders, rv.live)
                if now - rv.clearance_at > rv.clearance_every:   # again when the arm or its world changed (clearance_at 0), five times a second at most
                    q, fresh = np.array(rv.q_pose, float), rv.clearance_at == 0.0 or rv.shapes is None
                    rv.clearance_at = now
                    if fresh or rv.clearance_q is None or np.max(np.abs(q - rv.clearance_q)) > 1e-4:
                        t = time.perf_counter()
                        rv.update_clearance()
                        rv.clearance_q = q
                        # fine meshes take 0.2 s a pose: at most a fifth of the time goes here, or the page waits for its answers
                        rv.clearance_every = max(0.2, 5.0 * len(self.robots) * (time.perf_counter() - t))
            if (self.scene.display["torque"] or self.scene.display["budget"]) and now - self._loads_at > 0.2:
                self._loads_at = now
                for rv in self.robots.values():
                    rv.update_load(now)
                    self.scene.set_loads(rv.name, rv.load)
            beams = False
            for rv in self.robots.values():
                frames = rv.sensor_r.read() if rv.sensor_r is not None else []
                if frames:
                    if rv.loads is not None:   # every frame, so that the peaks are not missed between two page updates
                        for fr in frames:
                            rv.loads.update(dict(zip(fr.layout.names, (float(x) for x in np.asarray(fr["values"]).ravel()))))
                    f = frames[-1]
                    rv.sensor_values = dict(zip(f.layout.names, (float(x) for x in np.asarray(f["values"]).ravel())))
                    beams = True
            if self.line is not None:
                moved = self.line.poll()
                scene = (self.line.state or {}).get("scene")
                sig = None if scene is None else (len(scene.get("parcels", [])), len(scene.get("moving", [])),
                                                  tuple(scene.get("elements", [])))
                if sig != self._line_sig and scene is not None:
                    self._line_sig = sig
                    self.scene.set_line_scene(scene)
                if moved:
                    self.scene.set_line_bodies(self.line.bodies)
                if self.line.sensor_values:
                    beams = True
                self.scene.set_led_states((self.line.state or {}).get("units") or {})
            if beams:
                units = ((self.line.state or {}).get("units") or {}) if self.line is not None else {}
                stale = {k for k, u in units.items() if u.get("mount") is not None and k in self.scene.beam_sensors
                         and u["mount"] != ("top" if abs(self.scene.beam_sensors[k]["beams"][0][0][2] - self.scene.beam_sensors[k]["beams"][0][1][2]) > 1e-6 else "side")}  # a line started with another mounting
                self.scene.set_beam_states(self.sensor_values(), stale)
            self.teleop.step()
            self.tasks.poll()
            self.pushlive.step()
            self.monitor.poll()

    def _show(self, rv: RobotView, q) -> None:
        rv.q_shown = np.asarray(q, float).copy()
        self.scene.show_robot(rv.name, rv.q_shown)

    def clearance(self, q) -> dict:
        """The selected robot's clearances at q."""
        rv = self.cur
        keep = rv.q_sliders, rv.preview
        rv.q_sliders, rv.preview = np.asarray(q, float), True
        try:
            rv.update_clearance()
            return dict(rv.clearance)
        finally:
            rv.q_sliders, rv.preview = keep

    def stop(self) -> None:
        self._stop.set()
        if self._thread is not None:
            self._thread.join(1.0)
        for rv in self.robots.values():
            rv.close()
        self.teleop.close()
        self.tasks.close()
        if self.line is not None:
            self.line.close()
        self.scene.close()

    # ---- actions ----------------------------------------------------------------------------------------------------
    # ---- the benchmark (robotnode/benchmark.py): a design is a robot config of the workspace; its runs are its report, JSON lines in
    # <workspace>/reports/benchmark/<config name>.jsonl, loaded back to compare designs side by side ----
    def _bench_dir(self) -> Path:
        return self._sketch_lib_dir().parent / "reports" / "benchmark"

    def _bench_designs(self) -> list[Path]:
        """The robot configs of the workspace (a folder's *.yaml with robot: and controller: at the top): the designs a bench can run."""
        root = self._sketch_lib_dir().parent
        out = [f.resolve() for f in sorted(root.glob("*/*.yaml")) if self._bench_is_design(f)]
        cur = self.cur.cfg.path
        if cur is not None and Path(cur).resolve() not in out:
            out.insert(0, Path(cur).resolve())
        return out

    def _bench_is_design(self, f: Path) -> bool:
        """One file: a robot's config? (Read again only when it changed: reading them all takes seconds over a Windows drive from WSL.)"""
        if f.suffix != ".yaml" or f.name == "project.yaml" or f.name.endswith((".design.yaml", "_actuator.yaml")):
            return False
        cache = self.__dict__.setdefault("_bench_known", {})
        try:
            st = f.stat()
            key = (st.st_mtime_ns, st.st_size)
            if cache.get(str(f), (None,))[0] != key:
                head = f.read_text(encoding="utf-8", errors="replace")[:20000].splitlines()
                cache[str(f)] = (key, "robot:" in head and "controller:" in head)
        except OSError:
            return False
        return cache[str(f)][1]

    def _bench_design(self, data: dict) -> Path:
        """data's config (a design's path as bench_list gives it; none: the robot the studio shows), one of the designs."""
        want = data.get("config")
        if not want:
            if self.cur.cfg.path is None:
                raise ValueError("the robot's config is not a file: save it first")
            return Path(self.cur.cfg.path).resolve()
        p = Path(str(want)).resolve()
        cur = Path(self.cur.cfg.path).resolve() if self.cur.cfg.path is not None else None
        root = self._sketch_lib_dir().parent.resolve()   # (this one file checked, not the whole workspace)
        if p != cur and not (p.parent.parent == root and self._bench_is_design(p)):
            raise ValueError(f"{want}: not a robot config of the workspace")
        return p

    def _bench_file(self, cfg: Path) -> Path:
        return self._bench_dir() / f"{cfg.stem}.jsonl"

    def _bench_read(self, cfg: Path) -> list[dict]:
        import json

        f = self._bench_file(cfg)
        if not f.exists():
            return []
        out = []
        for line in f.read_text(encoding="utf-8").splitlines():
            try:
                out.append(json.loads(line))
            except ValueError:
                continue
        return out

    def _bench_write(self, cfg: Path, runs: list[dict]) -> None:
        import json

        f = self._bench_file(cfg)
        f.parent.mkdir(parents=True, exist_ok=True)
        tmp = f.with_suffix(".tmp")
        tmp.write_text("".join(json.dumps(r) + "\n" for r in runs), encoding="utf-8")
        tmp.replace(f)

    def _bench_commit(self, cfg: Path, batch: str = "") -> dict:
        """The commit the design is at, and whether files are changed since: once a batch (git status takes seconds from WSL)."""
        import subprocess

        cwd = cfg.parent
        seen = self.__dict__.get("_bench_git")
        if batch and seen and seen[0] == (batch, str(cwd)):
            return seen[1]
        out = {"commit": None, "dirty": None}
        try:
            out["commit"] = subprocess.run(["git", "rev-parse", "--short", "HEAD"], cwd=cwd, capture_output=True, text=True, timeout=10).stdout.strip() or None
            # (git status over a Windows drive from WSL is slow: given its own time, and the commit kept if it runs out)
            out["dirty"] = bool(subprocess.run(["git", "status", "--porcelain", "--untracked-files=no"], cwd=cwd, capture_output=True, text=True, timeout=60).stdout.strip())
        except (OSError, subprocess.SubprocessError):
            pass
        self._bench_git = ((batch, str(cwd)), out)
        return out

    def _bench(self, op: str, data: dict) -> dict:
        """list: the benches, the designs (with how many runs each report holds) and the one the studio shows; load {config}: a design's
        report; run {bench, config, batch, label, conditions, job}: one bench on a design in a process of its own, added to its report; movie, ghost: a simulated pose in the
        3D view; delete {config, batch}:
        a batch out of the report; label {config, batch, label}: a batch's name."""
        import datetime
        import json
        import os
        import subprocess
        import sys

        from robotnode.benchmark import BENCHES, CONDITIONS, LIMITS, MARK, conditions
        from robotnode.benchmark import SIMS
        from robotnode.codesign import JOB, JOB_LIMITS, PARTS, SAMPLING, SAMPLING_LIMITS, job, sampling

        def process(req: dict) -> dict:
            env = {**os.environ, "PYTHONPATH": os.pathsep.join(p for p in sys.path if p)}
            run = subprocess.run([sys.executable, "-m", "robotnode.benchmark"], input=json.dumps(req), capture_output=True, text=True, timeout=900, env=env)
            if run.returncode != 0:
                raise ValueError(f"{Path(req['config']).stem}: " + (run.stderr.strip().splitlines() or ["the bench failed"])[-1])
            return json.loads(run.stdout.rsplit(MARK, 1)[-1])

        if op == "movie":   # one simulated pose of a co-design module as frames (robotnode/codesign_sim.py), for op ghost
            f, bench, q = self._bench_design(data), str(data.get("bench") or ""), [float(x) for x in data.get("q") or []]
            if bench not in SIMS:
                raise ValueError(f"no simulation {bench}")
            if len(q) != len(load(f).robot.joints):
                raise ValueError("movie: q needs a value for every joint")
            return {"movie": process({"config": str(f), "bench": bench, "job": job(data.get("job")), "movie": {"q": q, "k": int(data.get("k") or 0), "value": data.get("value"), "metric": str(data.get("metric") or "")}})}
        if op == "pose":   # what a push on the tool does at one pose, by the equations: codesign.feel_at in a push map's direction
            f, q = self._bench_design(data), np.asarray(data.get("q") or [], float)
            kin = self.pushlive._design(f)[0]
            if q.shape != kin.lower.shape or not np.all(np.isfinite(q)):
                raise ValueError("pose: q needs a value for every joint")
            return {"feel": self.pushlive._load(kin, f, q) if data.get("kind") == "load" else self.pushlive.feel(f, q, str(data.get("which") or ""))}
        if op == "ghost":   # a moment of it in the 3D view: the design's arm see-through where the robot shown stands, the force on its tool; no q: hidden
            q, pos, force = data.get("q"), data.get("tool"), data.get("force")
            cfg = None
            if q is not None:
                f = self._bench_design(data)
                if getattr(self, "_bench_ghost", (None,))[0] != f:
                    self._bench_ghost = (f, load(f))
                cfg = self._bench_ghost[1]
            here = next((n for n, rv in self.robots.items() if cfg is not None and rv.cfg.path is not None and Path(rv.cfg.path).resolve() == self._bench_ghost[0]), self.cur.name)
            was = getattr(self, "_bench_ghost_at", None)
            if was is not None and was in self.robots and (q is None or was != here):
                self.scene.ghost(was, None, None, key="bench")
                self.scene.set_arrow(was, "bench", None, None)
            self._bench_ghost_at = None if q is None else here
            if q is not None:
                self.scene.ghost(here, cfg, np.asarray(q, float), key="bench")
                self.scene.set_arrow(here, "bench", None if pos is None else np.asarray(pos, float), None if force is None else np.asarray(force, float),
                                     color=(234, 88, 12), scale=float(np.clip(float(data.get("scale") or 0.01), 0.001, 0.2)), label=str(data.get("label") or "")[:80])
            return {}
        if op == "list":
            root = self._sketch_lib_dir().parent
            cur = Path(self.cur.cfg.path).resolve() if self.cur.cfg.path is not None else None
            designs = []
            for f in self._bench_designs():
                runs = self._bench_read(f)
                try:
                    rel = str(f.relative_to(root.resolve()))
                except ValueError:
                    rel = str(f)
                designs.append({"config": str(f), "name": f.stem, "rel": rel, "runs": len(runs), "last": max((r.get("time", "") for r in runs), default=None),
                                "current": f == cur})
            return {"benches": BENCHES, "designs": designs, "folder": str(self._bench_dir()), "conditions": CONDITIONS, "limits": LIMITS, "job": JOB, "job_limits": JOB_LIMITS,
                    "modules": {f"cd_{k}": p for k, p in PARTS.items()}, "sims": list(SIMS), "sampling": SAMPLING, "sampling_limits": SAMPLING_LIMITS}
        if op == "load":
            f = self._bench_design(data)
            return {"config": str(f), "name": f.stem, "runs": self._bench_read(f)}
        if op == "run":
            bench = str(data.get("bench") or "")
            if bench not in BENCHES:
                raise ValueError(f"no bench {bench}")
            f = self._bench_design(data)
            cond = conditions(data.get("conditions"))   # (checked here: a wrong value is said at once, not by the process)
            work, dense = job(data.get("job")), sampling(data.get("sampling"))
            c = load(f)
            per_joint_only(c.robot.urdf, c.robot.joints)
            res = process({"config": str(f), "bench": bench, "conditions": cond, "job": work, "sampling": dense})
            res.update(design=f.stem, config=str(f), batch=str(data.get("batch") or datetime.datetime.now().strftime("%Y%m%d-%H%M%S")),
                       label=str(data.get("label") or ""), time=datetime.datetime.now().isoformat(timespec="seconds"), **self._bench_commit(f, str(data.get("batch") or "")))
            runs = self._bench_read(f)
            runs.append(res)
            self._bench_write(f, runs)
            return {"run": res}
        if op == "delete":
            f, b = self._bench_design(data), str(data.get("batch") or "")
            runs = self._bench_read(f)
            keep = [r for r in runs if r.get("batch") != b]
            self._bench_write(f, keep)
            return {"removed": len(runs) - len(keep)}
        if op == "label":
            f, b, lab = self._bench_design(data), str(data.get("batch") or ""), str(data.get("label") or "")[:80]
            runs = self._bench_read(f)
            for r in runs:
                if r.get("batch") == b:
                    r["label"] = lab
            self._bench_write(f, runs)
            return {}
        raise ValueError(f"no bench action {op}")

    def action(self, name: str, data: dict) -> dict:
        data = dict(data or {})
        if name == "layout_upload_cancel":   # {id}: that upload stops. No lock: the upload holds it while it reads (web.py UNLOCKED)
            from worldstudio.cad import dxf

            dxf.cancel(str(data.get("id") or ""))
            return {}
        if name == "mirror":
            out = self.mirror.set(self._robot(data.get("robot")), data.get("to"))
            self.changed()
            return out
        out = self._action(name, data)
        self.mirror.after(name, data, out)
        return out

    def _action(self, name: str, data: dict) -> dict:
        data = dict(data)
        if name == "estop":
            return self._estop(True)
        if name == "estop_reset":
            return self._estop(False)
        if name == "view_camera":   # where one page's own 3D view looks from (it lets the view go in the background, and comes back to it)
            return {"camera": self.scene.camera_of(str(data.get("view") or ""))}
        if name == "set_mode":
            mode = str(data.get("mode"))
            if mode not in ("edit", "play"):
                raise ValueError("mode: edit or play")
            self.ui_mode = mode
            self.teleop.pause(mode == "edit")
            self.changed()
            return {"mode": mode}
        if self.estop and self._moves(name, data):
            raise RuntimeError(ESTOP_LATCHED)
        if name in ("actuator_library", "actuator_preset", "actuator_library_save", "actuator_library_delete", "actuator_library_entry"):
            from robotnode import actuator_library as lib

            user = self._sketch_lib_dir().parent / "actuators" / "library.yaml"   # the workspace's own motors
            try:
                if name == "actuator_library":  # the Drives card's presets: robotnode/actuator_library.yaml, then the workspace's own
                    return {"motors": lib.catalog(user), "gearboxes": [{"id": k, **v} for k, v in lib.gearboxes().items()], "user_file": str(user)}
                if name == "actuator_preset":  # one motor's joint values (armature, friction, damping, gains, torque limits)
                    return lib.preset(str(data.get("motor")), data.get("ratio") or None, data.get("gearbox") or None, user)
                if name == "actuator_library_entry":  # the entry as written, to copy or edit
                    return {"id": str(data.get("id")), "entry": lib.entry_of(str(data.get("id")), user)}
                if name == "actuator_library_save":
                    mid = lib.save_user(user, str(data.get("id") or data.get("entry", {}).get("name") or ""), data.get("entry") or {})
                    return {"id": mid, "file": str(user)}
                lib.delete_user(user, str(data.get("id")))
                return {}
            except (KeyError, ValueError) as e:
                raise ValueError(str(e).strip("'\"")) from None
        if name in ("drive_arch", "push_predict", "agreement", "drive_compare", "drive_sweep", "drive_backdrive", "drive_ratio_sweep", "loadtest_start", "loadtest_scan"):
            c = self.robots.get(data.get("robot") or "", self.cur).cfg
            per_joint_only(c.robot.urdf, c.robot.joints)
        if name == "drive_arch":  # the Drive architecture card (Control tab): the tip's apparent mass and give
            return self.cur.drive_arch(data)
        if name == "push_predict":   # the Disturb card's push by the model: the balance of the drives' springs (the actuator's kp), gravity and the push
            from robotnode.drive_arch import deflection

            v = self.cur
            if v.kin is None:
                raise ValueError("the robot has no tip frame in its config (robot.tip)")
            rows = v.actuator_state().get("joints") or []
            kp = [float(r.get("kp") or 0.0) for r in rows]
            ref = data.get("q_ref") or data["q"]   # the springs pull to the drives' target (the command), else the pose given
            out = deflection(v.kin, ref, kp, data.get("force") or [0, 0, 0], data.get("torque"), data.get("link") or None, data.get("point"), ff=data.get("ff"),
                             frame=data.get("frame") or "world")
            out["change"] = (np.asarray(out["x"]) - np.asarray(data["q"], float)).tolist()   # from the pose the arm stood in
            fr = [float(r.get("stick") or 0.0) for r in rows]
            out["band"] = [f / k if k > 0 else 0.0 for f, k in zip(fr, kp)]   # rad: dry friction stops a joint up to f/kp short of the balance
            return out
        if name == "agreement":   # the Agreement card: every analysis that shares a number with another, at the arm's pose now (agree.py)
            from worldstudio.agree import agreement

            return agreement(self, data)
        if name == "drive_compare":  # any designs side by side on this robot, run as a study runs them (worldstudio/study.py), with the physics checks if asked
            from worldstudio import study

            try:
                return study.compare_designs(self, data)
            except (KeyError, ValueError) as e:
                raise ValueError(str(e).strip("'\"")) from None
        if name == "drive_sweep":  # the same over sampled poses (the Load test's sampler) and directions
            poses = self.loadtest.scan(self.cur.name, int(data.get("samples", 300)), int(data.get("seed", 0)), data.get("ranges"), bool(data.get("even", True)))
            out = self.cur.drive_sweep(data, poses["q"])
            out.update(ranges=poses["ranges"], colliding=poses["colliding"], below_base=poses["below_base"], q=poses["q"])
            return out
        if name == "push_test":  # the arm pushed and let go in a fresh simulator, per control mode (robotnode/push_test.py)
            from robotnode.push_test import MODES, push_test

            modes = [m for m in (data.get("modes") or MODES) if m in MODES] or list(MODES)
            u = data.get("direction") or [0.0, 0.0, -1.0]
            args = dict(force=float(np.clip(float(data.get("force", 10.0)), 0.1, 200.0)), direction=[float(v) for v in u], modes=modes,
                        push=float(np.clip(float(data.get("push", 2.0)), 0.2, 6.0)), after=float(np.clip(float(data.get("after", 2.0)), 0.2, 6.0)),
                        stiffness=data.get("stiffness"), damping=data.get("damping"), profile=str(data.get("profile") or "step"),
                        freq=float(np.clip(float(data.get("freq") or 1.0), 0.1, 50.0)), ramp=float(np.clip(float(data.get("ramp", 0.05) or 0.0), 0.0, 3.0)))
            if self.cur.cfg.path is not None:   # a process of its own: the studio's threads would starve it (8x slower in here)
                import json
                import os
                import subprocess
                import sys

                env = {**os.environ, "PYTHONPATH": os.pathsep.join(p for p in sys.path if p)}
                run = subprocess.run([sys.executable, "-m", "robotnode.push_test"], input=json.dumps({"config": str(self.cur.cfg.path), "args": args}),
                                     capture_output=True, text=True, timeout=600, env=env)
                if run.returncode != 0:
                    raise ValueError((run.stderr.strip().splitlines() or ["the push test failed"])[-1])
                from robotnode.push_test import MARK

                return json.loads(run.stdout.rsplit(MARK, 1)[-1])
            return push_test(self.cur.cfg, force=float(np.clip(float(data.get("force", 10.0)), 0.1, 200.0)), direction=u, modes=modes,
                             push=float(np.clip(float(data.get("push", 2.0)), 0.2, 6.0)), after=float(np.clip(float(data.get("after", 2.0)), 0.2, 6.0)),
                             stiffness=data.get("stiffness"), damping=data.get("damping"), profile=str(data.get("profile") or "step"),
                             freq=float(np.clip(float(data.get("freq") or 1.0), 0.1, 50.0)),
                             ramp=float(np.clip(float(data.get("ramp", 0.05) or 0.0), 0.0, 3.0)))
        if name.startswith("bench_"):  # the benchmark (robotnode/benchmark.py): one test in one click, every run kept to compare
            return self._bench(name[len("bench_"):], data)
        if name == "push_ghost":  # the push test's arm at one moment, see-through in the 3D view, and the push as an arrow; no q: hidden
            q, robot = data.get("q"), self.cur.name
            self.scene.ghost(robot, self.cur.cfg, None if q is None else np.asarray(q, float), key="pushtest")
            pos, f = data.get("pos"), data.get("force")
            self.scene.set_arrow(robot, "pushtest", None if q is None or pos is None else np.asarray(pos, float),
                                 None if f is None else np.asarray(f, float), color=(234, 88, 12))
            return {}
        if name == "drive_backdrive":  # what moves the tip, by direction, at the pose and over sampled poses
            Q = None
            if int(data.get("samples", 0)) > 1:
                Q = self.loadtest.scan(self.cur.name, int(data["samples"]), int(data.get("seed", 0)), data.get("ranges"), bool(data.get("even", True)))["q"]
            return self.cur.drive_backdrive(data, Q)
        if name == "drive_ratio_sweep":  # one motor behind different ratios: inertia, friction, back-drive, detection, dynamic payload
            poses = self.loadtest.scan(self.cur.name, int(data.get("samples", 80)), int(data.get("seed", 0)), data.get("ranges"), bool(data.get("even", True)))
            return self.cur.drive_ratio_sweep(data, poses["q"])
        if name.startswith("study_"):  # saved runs of the drive study: <workspace>/reports/drive_study/<name>.json (+ .md)
            return self._study(name, data)
        if name == "spring_try":   # the Springs card's numbers before they are saved: drawn in the 3D view
            me = self._rv(data.get("robot"))
            me.spring_try([dict(x) for x in data.get("springs") or []])
            self.scene.set_kin(me.name, me.spring_kin or me.kin, draft=me.spring_kin is not None)
            return {"tried": me.spring_kin is not None}
        if name == "spring_save":   # the Drives card's springs, into the URDF; every robot on that file follows
            from robotnode.mechanism import read

            me = self._rv(data.get("robot"))
            src = me.spring_edit([dict(x) for x in data.get("springs") or []])
            same = [rv for rv in self.robots.values() if Path(rv.cfg.robot.source_urdf or rv.cfg.robot.urdf) == src]
            for rv in same:
                if rv is not me:
                    rv.reload_model()
                tr = self.teleop.robots.get(rv.name)
                if tr is not None:
                    tr.cfg.robot.urdf, tr.cfg.robot.source_urdf = rv.cfg.robot.urdf, rv.cfg.robot.source_urdf
                    tr._kins.clear()
                self.scene.set_kin(rv.name, rv.kin)
            self.changed()
            return {"saved": str(src), "robots": [rv.name for rv in same], "notes": read(src).notes()}
        if name in ("actuator_suggest", "actuator_save"):  # the Model card's gains, armature and delay (the actuator file)
            out = self.cur.actuator_edit(name, data)
            if name == "actuator_save":
                tr = self.teleop.robots.get(self.cur.name)   # the controller side's kinematics and the load test's follow the new model
                if tr is not None:
                    tr.cfg.robot.urdf, tr.cfg.robot.source_urdf = self.cur.cfg.robot.urdf, self.cur.cfg.robot.source_urdf
                    tr._kins.clear()
                self.changed()
            return out
        if name == "loads_reset":   # the bearing loads' peaks, forgotten
            if self.cur is not None and self.cur.loads is not None:
                self.cur.loads.reset()
            return {}
        if name.startswith("debug_"):  # the debug panel: what went wrong (debug.py)
            from worldstudio.debug import DEBUG

            if name == "debug_list":
                tails = {} if self.studio is None else {n.name: list(n.lines)[-25:] for n in self.studio.nodes.nodes}
                return {"problems": DEBUG.list(int(data.get("since") or 0)), "tails": tails}
            if name == "debug_clear":
                DEBUG.clear()
                return {}
            if name == "debug_report":   # the page's own script errors
                DEBUG.add("page", str(data.get("text") or "")[:400], "error", str(data.get("detail") or "")[:2000])
                return {}
            raise ValueError(f"no debug action {name}")
        if name.startswith(("workspace_", "nodes_")):  # the studio's (studio.py): projects, their nodes
            if self.studio is None:
                raise RuntimeError("the studio was started on robot configs, not a workspace: no projects to open")
            out = self.studio.action(name, data)
            if name.startswith("nodes_") and name not in ("nodes_log", "nodes_stats"):
                self.changed()
            return out
        if name.startswith("model_"):  # the Model tab: the project's designs (solidcraft.py)
            return self._model(name, data)
        if name.startswith("bom_"):  # the Design tab's BOM check: an assembly against its bill of materials, exploded (bom_web.py)
            from worldstudio import bom_web

            return bom_web.handle(self, name, data)
        if name.startswith("design_"):  # the Design tab: strength and torque checks of a robot (design_web.py)
            from worldstudio import design_web

            return design_web.handle(self, name, data)
        if name == "robot_select":
            with self.lock:
                self._select_robot(str(data["robot"]))
                if self.ui_mode == "edit" and (self.selection or {}).get("kind") in ("object", "asset"):
                    self._a_select()   # one thing to move at a time: the robot now
            self.changed()
            return {}
        if name == "line_steps":  # the physics steps a simulated second: the line's timestep, written into the project; the line reads it at its start
            rate = int(data.get("rate", 0))
            if rate not in (125, 250, 500, 1000, 2000):
                raise ValueError("steps: 125, 250, 500, 1000 or 2000 a second")
            if not self.project.path:
                raise RuntimeError("the project has no file to write the step into")
            import re as _re
            from robotnode.project import project_file
            f = project_file(self.project.path)
            text = f.read_text(encoding="utf-8")
            lines = text.splitlines(keepends=True)
            i0 = next((k for k, ln in enumerate(lines) if _re.match(r"^line\s*:", ln)), None)
            if i0 is None:
                raise RuntimeError("the project has no line: block")
            end = next((k for k in range(i0 + 1, len(lines)) if _re.match(r"^[A-Za-z_]", lines[k])), len(lines))
            dt = f"{1.0 / rate:.6g}"
            for k in range(i0 + 1, end):
                m = _re.match(r"^(\s+timestep\s*:\s*)[0-9.eE+-]+", lines[k])
                if m:
                    lines[k] = m.group(1) + dt + lines[k][m.end():]
                    break
            else:
                lines.insert(i0 + 1, f"  timestep: {dt}\n")
            f.write_text("".join(lines), encoding="utf-8")
            self.project.line["timestep"] = 1.0 / rate
            return {"rate": rate, "timestep": 1.0 / rate}
        if name in ("line_command", "line_reset", "line_speed"):  # robotnode line: the conveyors, sources, chutes
            if self.line is None:
                raise RuntimeError("no line: the project has no line: block (robotnode line)")
            if name == "line_reset":
                self.line.send("reset", {})
            elif name == "line_speed":
                speed = float(data.get("speed", 1.0))
                if not 0 <= speed <= 100:
                    raise ValueError("speed: 0 (as fast as it goes) to 100")
                self.line.send("speed", {"speed": speed})
            else:
                self.line.send("command", dict(data.get("params") or {}))
            return {}
        if name == "mirror_match":
            out = self.mirror.match(self._robot(data.get("robot")))
            self.changed()
            return out
        if name.startswith("replay_"):  # the replay editor's helpers
            return self._replay_action(name[len("replay_"):], data)
        if name.startswith("push_live_"):   # a push on the robot itself, at a pose of the Touch module's maps (pushlive.py)
            with self.lock:
                return self.pushlive.action(name[len("push_live_"):], data)
        if name.startswith("loadtest_"):
            out = self.loadtest.action(name[len("loadtest_"):], data)
            self.changed()
            return out
        if name.startswith("tasks_"):
            out = self._tasks_action(name[len("tasks_"):], data)
            self.changed()
            return out
        if name.startswith("monitor_"):
            if name == "monitor_select":
                with self.lock:
                    self._select_robot(self._rv(data.get("robot")).name)
                self.changed()
                return {}
            out = self.monitor.action(name[len("monitor_"):], data)
            if name not in ("monitor_data", "monitor_history"):
                self.changed()
            return out
        if name.startswith("teleop_"):
            if name == "teleop_select" and data.get("robot"):
                with self.lock:
                    self._select_robot(self._rv(data["robot"]).name)
            if name in TELEOP_COMMANDS:
                started = self._ensure_teleop(self.teleop.selected)
            out = self.teleop.action(name[len("teleop_"):], data)
            if name in TELEOP_COMMANDS and started:
                out = {**out, "started": started}
            if name != "teleop_history":
                self.changed()
            return out
        if name.startswith("fieldbus_"):
            with self.lock:
                out = self.fieldbus.action(name[len("fieldbus_"):], data)
            if name in ("fieldbus_write_config", "fieldbus_save"):
                self.changed()
            return out
        if name.startswith("layout_"):
            with self.lock:
                out = self._layout_action(name[len("layout_"):], data)
            self.changed()
            return out
        f = getattr(self, f"_a_{name}", None)
        if f is None:
            raise ValueError(f"no action {name}")
        with self.lock:
            if name in ROBOT_ACTIONS:
                rv = self._rv(data.pop("robot", None))
                out = f(rv, **data) or {}
            else:
                out = f(**data) or {}
        if name not in ("joint", "joints"):  # a slider sends many: the live event shows them
            self.changed()
        return out

    @staticmethod
    def _moves(name: str, data: dict) -> bool:
        """Does this action command a robot (or the line)? An e-stop refuses those."""
        return (name in ("preview_go", "line_command", "mirror_match", "push_live_go") or (name == "drive" and bool(data.get("on")))
                or (name == "tasks_start") or name in TELEOP_COMMANDS)

    def _estop(self, on: bool) -> dict:
        """E-stop: every drive off, every running task stopped, the latch set (the PLC's own stop stays the PLC's);
        reset clears the latch: nothing restarts by itself."""
        self.estop = on   # first, and without the lock: a long action (an upload, a run) may hold it. From here on nothing new starts
        if on:
            def off():
                for rv in list(self.robots.values()):
                    self._drive_off(rv)
            if self.lock.acquire(timeout=0.2):
                try:
                    off()
                finally:
                    self.lock.release()
            else:   # step() waits for the same lock, so no drive command goes out meanwhile; and the latch stops them after it
                threading.Thread(target=lambda: self._locked(off), daemon=True).start()
            for name, tk in self.tasks.robots.items():
                for row in tk.table():
                    if row.get("state") in ("pending", "running") and row.get("id") is not None:
                        try:
                            tk.stop(int(row["id"]))
                        except Exception as e:  # noqa: BLE001  (the rest still stop)
                            self.log(f"[worldstudio] e-stop: stopping task {row['id']} on {name}: {e!r}")
        self.log(f"[worldstudio] E-STOP {'latched' if on else 'reset'}")
        self.changed()
        return {"estop": self.estop}

    def _locked(self, f) -> None:
        with self.lock:
            if self.estop:
                f()

    def _select_robot(self, name: str) -> None:
        """The robot every tab shows (Explore's details, Kinematics, Link, Checks, Tasks, Monitor)."""
        rv = self._rv(name)
        if name == self.selected and self.tasks.selected == name:
            return
        old = self.cur
        if old.target["on"]:  # the IK target is the selected robot's
            old.target["on"] = False
            self.scene.show_target(None, False)
        self.selected = name
        self.tasks.selected = name
        self.teleop.action("select", {"robot": name})
        self.monitor.action("select", {"robot": name})
        if self.selection and self.selection.get("robot") not in (None, name) and self.selection.get("kind") != "object":
            self.selection = None
        del rv

    # Explore
    def _a_select(self, kind: str | None = None, name: str | None = None, robot: str | None = None) -> dict:
        """(kind: robot, link, joint, object, asset)"""
        if kind == "robot":
            rv = self._rv(name)
            self._select_robot(rv.name)
            self.selection = {"kind": kind, "name": rv.name, "robot": rv.name}
        elif kind in ("link", "joint"):
            rv = self._rv(robot)
            self._select_robot(rv.name)
            self.selection = {"kind": kind, "name": name, "robot": rv.name}
        else:
            self.selection = {"kind": kind, "name": name} if kind else None
        self.scene.select_object(name if kind in ("object", "asset") else None)
        return {}

    def _set_sliders(self, rv: RobotView, q) -> None:
        """The preview to q (the sliders, IK)."""
        rv.q_sliders = rv.clip(q)
        rv.preview = True
        self._show_preview(rv)

    def _show_preview(self, rv: RobotView) -> None:
        if rv.offline:  # no robot to show: the robot is the preview
            self.scene.ghost(rv.name, rv.cfg, None, key="preview")
            self._show(rv, rv.q_sliders)
        else:
            self.scene.ghost(rv.name, rv.cfg, rv.q_sliders if rv.preview else None, key="preview")

    def _a_joint(self, rv: RobotView, name: str, value: float) -> dict:
        q = rv.q_pose.copy()
        q[rv.joint_index(name)] = float(value)
        self._set_sliders(rv, q)
        return {"value": _f(rv.q_sliders[rv.joint_index(name)])}

    def _a_joints(self, rv: RobotView, values: dict) -> dict:
        q = rv.q_pose.copy()
        for n, v in values.items():
            q[rv.joint_index(n)] = float(v)
        self._set_sliders(rv, q)
        return {}

    def _a_initial(self, rv: RobotView) -> dict:
        self._set_sliders(rv, rv.q0)
        return {}

    def _a_from_robot(self, rv: RobotView) -> dict:
        """The preview to where the robot is (and off)."""
        s = rv.live.snapshot() if rv.live is not None else None
        if not s or s["q"] is None:
            raise RuntimeError(f"no state from {rv.name}")
        rv.q_sliders = rv.clip(s["q"])
        return self._a_preview(rv, False)

    def _a_preview(self, rv: RobotView, on: bool) -> dict:
        """The preview on (from where the robot is, when it was off) or off (driving stops too)."""
        if on and not rv.preview:
            rv.q_sliders = rv.q_shown.copy()
        if not on:
            self._drive_off(rv)
        rv.preview = bool(on)
        self._show_preview(rv)
        return {}

    def _a_preview_go(self, rv: RobotView) -> dict:
        """The robot to the preview: a home task to its joints; the preview off."""
        if rv.offline:
            raise RuntimeError(f"no state from {rv.name}: is its runner running?")
        q = rv.q_sliders.copy()
        out = self._tasks_action("start", {"robot": rv.name, "kind": "home", "params": {"q": [float(x) for x in q]}})
        self._a_preview(rv, False)
        self.message = f"{rv.name}: home task {out['id']} to the preview"
        return out

    def _a_mode(self, rv: RobotView, mode: str) -> dict:
        """(the older switch) follow: the preview off; sliders: on."""
        if mode not in (FOLLOW, SLIDERS):
            raise ValueError(f"mode: {FOLLOW} or {SLIDERS}")
        return self._a_preview(rv, mode == SLIDERS)

    def _a_view(self, view: str, robot: str | None = None) -> dict:
        """The camera around a robot (robot "*": the whole cell, its floor plan, its equipment; no robots: that)."""
        if robot == "*" or not self.robots:
            self.scene.set_view(view, None, extent=self._extent())
        else:
            self.scene.set_view(view, self._rv(robot).name)
        return {}

    def _extent(self):
        """The world's extent on the floor: the robots' bases, the floor plan and the equipment (layout.py), the
        objects. (lo, hi) in x, y, or None."""
        pts = [np.asarray(rv.cfg.robot.base_pos, float)[:2] for rv in self.robots.values()]
        pts += [np.asarray(o.pos, float)[:2] for o in self.world.objects]
        e = self.layout.extent() if getattr(self, "layout", None) is not None else None
        if e is not None:
            pts += [e[0], e[1]]
        if not pts:
            return None
        P = np.array(pts, float)
        return P.min(axis=0), P.max(axis=0)

    def _a_display(self, **kw) -> dict:
        return {"display": self.scene.set_display(**kw)}

    # Project
    def _a_reload(self) -> dict:
        from robotnode.project import apply, load_project

        p = self.project
        project = load_project(p.path) if p.path else None
        if project is not None and [r.config for r in project.robots] != [r.config for r in p.robots]:
            raise RuntimeError("the project's robots changed: restart worldstudio to load them")
        for rv in self.robots.values():
            if not rv.cfg.path:
                continue
            cfg = load(rv.cfg.path)
            if cfg.robot.urdf != rv.cfg.robot.urdf or list(cfg.robot.joints) != list(rv.cfg.robot.joints):
                raise RuntimeError(f"{rv.name} changed its robot: restart worldstudio to load another robot")
            world = project.world if project is not None else (cfg.world if rv.name == next(iter(self.robots)) else None)
            if project is not None:
                apply(cfg, project)
            rv.cfg.controller, rv.cfg.runner, rv.cfg.link = cfg.controller, cfg.runner, cfg.link
            rv.cfg.robot.initial, rv.cfg.robot.base_pos = cfg.robot.initial, cfg.robot.base_pos
            rv.q0 = np.asarray(cfg.robot.initial, float)
            rv.moved = False
            self.scene.set_base(rv.name, rv.cfg.robot.base_pos)
            self.scene.set_points(rv.name)
            self._plan(rv)
            if world is not None:
                self._set_world(world)
        if project is not None:
            self.project.robots, self.project.name, self.project.description = \
                project.robots, project.name, project.description
        self.dirty = False
        self.message = f"reloaded {Path(p.path).name if p.path else 'the configs'}"
        return {}

    def _a_save(self) -> dict:
        from robotnode.project import save_project

        p = self.project
        if p.path:
            save_project(p, world_yaml(self.world))
            for rv in self.robots.values():
                rv.moved = False   # (nodes that run with the old file: "restart needed")
            self.message = f"saved {Path(p.path).name}: the robots' places and the world"
        else:
            first = next(iter(self.robots.values()))
            if not first.cfg.path:
                raise RuntimeError("no config file")
            save_world(Path(first.cfg.path), self.world)
            moved = [rv.name for rv in self.robots.values() if rv.moved]
            self.message = f"saved the world to {Path(first.cfg.path).name}" + (
                f" ({', '.join(moved)}: their places need a project file)" if moved else "")
        self.dirty = False
        return {}

    def _a_robot_base(self, rv: RobotView, pos) -> dict:
        """Where the robot stands in the project (the world frame). Its runner takes it when it starts again."""
        pos = [float(x) for x in pos]
        if len(pos) != 3 or not np.all(np.isfinite(pos)):
            raise ValueError("pos: x, y, z in m")
        self._snapshot()
        self._move_base(rv, pos)
        return {}

    def _move_base(self, rv: RobotView, pos: list) -> None:
        rv.cfg.robot.base_pos = pos
        e = self.project.entry(rv.cfg)
        if e is not None:
            e.base_pos = list(pos)
        rv.moved = True
        rv.shapes = None
        rv.clearance_at = 0.0
        self.scene.set_base(rv.name, pos)
        self.dirty = True

    # Design
    def _objects(self) -> list[dict]:
        return [object_dict(o) for o in self.world.objects]

    def _assets(self) -> list[dict]:
        from robotnode.assets import asset_dict

        return [asset_dict(a) for a in self.world.assets]

    def _world_base(self):
        """Where the world's relative asset paths start: the project file's folder (or the first config's)."""
        if self.project.path:
            return Path(self.project.path).parent
        first = next(iter(self.robots.values())).cfg
        return Path(first.path).parent if first.path else None

    def assets_state(self) -> list[dict]:
        """The world's assets for the page. Kept while they are the same ones (their shapes are built to count them, tens of ms on a
        long line); an asset from a file is read again each time."""
        from robotnode.assets.library import CATALOG

        key = repr(self.world.assets) if all(a.asset in CATALOG for a in self.world.assets) else None
        if key is None or self._assets_seen is None or self._assets_seen[0] != key:
            self._assets_seen = key, self._assets_now()
        return copy.deepcopy(self._assets_seen[1])

    def _assets_now(self) -> list[dict]:
        from robotnode.assets import placed, world_sensors
        from robotnode.assets.library import CATALOG

        sensors = world_sensors(self.world)
        out = []
        for a, pa in zip(self.world.assets, placed(self.world)):
            out.append({"name": a.name, "asset": a.asset, "kind": pa["kind"], "category": pa["category"],
                        "pos": _v(a.pos), "rpy": _v(a.rpy), "params": dict(a.params), "group": a.group, "parts": len(pa["parts"]),
                        "machine": None if a.asset in CATALOG else "model" in pa["own"],   # from files: it moves or carries
                        "sensors": [{"name": w["name"], "kind": w["kind"], "beams": len(w["beams"]),
                                     "channels": w["channels"]} for w in sensors
                                    if w["asset"] == a.name]})
        return out

    @staticmethod
    def library_state() -> list[dict]:
        from robotnode.assets.library import CATALOG, found, params_of

        from robotnode.assets.shapes import GENERATOR_CHOICES

        return [{"name": n, "kind": e["kind"], "category": e["category"], "description": e["description"],
                 "params": params_of(n)[1],
                 # words chosen from a list (open_side, mount, mode, ...) and the banner's beam counts: a drop-down each
                 "choices": {k: v for k, v in GENERATOR_CHOICES.get(e["kind"], {}).items() if v is not None}}
                for n, e in CATALOG.items()] + [
                {"name": n, "kind": e["kind"], "category": e["category"], "description": e["description"], "params": {}, "choices": {}}
                for n, e in found().items()]   # (library/'s own folders: made from files, no numbers to change)

    def sensor_values(self) -> dict:
        """The newest sensor values the robots' runners sent (link.sensors): {name: value}. Each runner simulates its
        own robot in the world: a world sensor is blocked when any runner sees it blocked (the largest count and flag,
        the shortest distance to what blocks it)."""
        out = {}
        sources = [rv.sensor_values for rv in self.robots.values()]
        if self.line is not None:
            sources.append(self.line.sensor_values)  # the line's: what parcels block
        for values in sources:
            for k, v in values.items():
                if k not in out or not np.isfinite(out[k]):
                    out[k] = v
                elif np.isfinite(v):
                    out[k] = min(out[k], v) if k.endswith(".distance") else max(out[k], v)
        return out

    def _set_world(self, w) -> None:
        """A new world for the project (every robot's config shares it)."""
        self.project.world = w
        for rv in self.robots.values():
            rv.cfg.world = w
            rv.shapes = None
            rv.clearance_at = 0.0
        self.scene.set_world(w)
        if self.selection and self.selection.get("kind") in ("object", "asset") and \
                not any(o.name == self.selection["name"] for o in [*w.objects, *w.assets]):
            self.selection = None
            self.scene.select_object(None)

    # ---- undo, redo: the world (objects, assets, the ground) and the layout, before each edit ----
    def _snapshot(self) -> None:
        self._undo.append(self._capture())
        del self._undo[:-100]
        self._redo.clear()

    def _capture(self) -> dict:
        return copy.deepcopy({"objects": self._objects(), "assets": self._assets(), "ground": self.world.ground,
                              "layout": self.project.layout,
                              "bases": {n: [float(v) for v in rv.cfg.robot.base_pos] for n, rv in self.robots.items()}})

    def _restore(self, snap: dict) -> None:
        self._set_world(world_from_dict({"ground": snap["ground"], "objects": snap["objects"], "assets": snap["assets"]},
                                        self._world_base()))
        self.project.layout.clear()
        self.project.layout.update(copy.deepcopy(snap["layout"]))
        self.layout.data = self.project.layout
        self.layout.read_drawings()
        self.layout.draw()
        for n, pos in snap["bases"].items():
            if n in self.robots and pos != [float(v) for v in self.robots[n].cfg.robot.base_pos]:
                self._move_base(self.robots[n], list(pos))
        self.dirty = True

    def _a_undo(self) -> dict:
        if not self._undo:
            raise RuntimeError("nothing to undo")
        self._redo.append(self._capture())
        self._restore(self._undo.pop())
        return {"undo": len(self._undo), "redo": len(self._redo)}

    def _a_redo(self) -> dict:
        if not self._redo:
            raise RuntimeError("nothing to redo")
        self._undo.append(self._capture())
        self._restore(self._redo.pop())
        return {"undo": len(self._undo), "redo": len(self._redo)}

    def _set_objects(self, objs: list[dict], ground: bool | None = None, assets: list[dict] | None = None) -> None:
        self._snapshot()
        self._set_world(world_from_dict({"ground": self.world.ground if ground is None else ground, "objects": objs,
                                         "assets": self._assets() if assets is None else assets}, self._world_base()))
        self.dirty = True

    def _new_name(self, stem: str) -> str:
        names = {o.name for o in [*self.world.objects, *self.world.assets]}
        k = 1
        while f"{stem}_{k}" in names:
            k += 1
        return f"{stem}_{k}"

    def _a_world_add(self, shape: str = "box") -> dict:
        if shape not in SHAPES:
            raise ValueError(f"shape: {', '.join(SHAPES)}")
        size = {"box": [0.2, 0.2, 0.2], "cylinder": [0.05, 0.3], "sphere": [0.08]}[shape]
        base = self._base()
        pos = [float(base[0] + 0.5), float(base[1] + 0.4), size[-1] / 2 if shape != "sphere" else size[0]]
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
        if len(objs) == len(self.world.objects):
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

    # Layout (layout.py): drawings, the sketch, placing the library's assets by clicks
    def _study_dir(self) -> Path:
        return self._sketch_lib_dir().parent / "reports" / "drive_study"

    def _study(self, name: str, data: dict) -> dict:
        import json
        import re as _re
        import time as _time

        d = self._study_dir()
        slug = lambda t: _re.sub(r"[^a-z0-9_.-]+", "_", str(t).strip().lower()).strip("._-")[:80]  # noqa: E731
        if name == "study_list":
            out = []
            for f in sorted(d.glob("*.json")) if d.is_dir() else []:
                try:
                    r = json.loads(f.read_text(encoding="utf-8"))
                except (OSError, ValueError):
                    continue
                out.append({"id": f.stem, "name": r.get("name", f.stem), "robot": r.get("robot"), "time": r.get("time"), "note": r.get("note", ""), "head": r.get("head", {})})
            return {"runs": sorted(out, key=lambda r: r.get("time") or ""), "folder": str(d)}
        sid = slug(data.get("id") or data.get("name") or "")
        if not sid:
            raise ValueError("a name for the run")
        f = d / f"{sid}.json"
        if name == "study_load":
            if not f.is_file():
                raise ValueError(f"no run {sid}")
            return {"run": json.loads(f.read_text(encoding="utf-8")), "id": sid}
        if name == "study_delete":
            for e in (".json", ".md"):
                (d / f"{sid}{e}").unlink(missing_ok=True)
            return {}
        if name != "study_save":
            raise ValueError(f"no study action {name}")
        run = data.get("run")
        if not isinstance(run, dict):
            raise ValueError("run: the study's numbers")
        run = {**run, "name": str(data.get("name") or sid), "time": _time.strftime("%Y-%m-%d %H:%M:%S"), "robot": self.cur.name}
        if len(json.dumps(run)) > 8_000_000:
            raise ValueError("the run is too big to keep: fewer samples")
        d.mkdir(parents=True, exist_ok=True)
        f.write_text(json.dumps(run, separators=(",", ":")), encoding="utf-8")
        if data.get("markdown"):
            (d / f"{sid}.md").write_text(str(data["markdown"]), encoding="utf-8")
        return {"id": sid, "file": str(f), "folder": str(d)}

    def _sketch_lib_dir(self) -> Path:
        """The sketch library: a sketches/ folder of the workspace (shared by its projects), else beside the project."""
        studio = getattr(self, "studio", None)
        base = studio.workspaces[0] if studio is not None and getattr(studio, "workspaces", None) else Path(self.project.path or ".").parent
        return Path(base) / "sketches"

    def _model(self, name: str, data: dict) -> dict:
        """model_list / model_load / model_save / model_delete: the editor's designs (JSON texts) as files of the
        models/ folder beside the sketches/ one."""
        from worldstudio import solidcraft as sc

        d = self._sketch_lib_dir().parent / "models"
        if name == "model_list":
            return {"available": sc.installed(), "version": sc.VERSION, "dir": str(d), "designs": sc.list_designs(d)}
        if name == "model_save":
            text = data.get("text")
            if not isinstance(text, str) or not text.strip():
                raise ValueError("model_save: the design's text")
            if len(text.encode("utf-8")) > sc.MAX_DESIGN:
                raise ValueError("the design is over 16 MiB")
            import json

            json.loads(text)  # a design is JSON: nothing else is kept
            d.mkdir(parents=True, exist_ok=True)
            f = sc.design_file(d, data.get("name"))
            f.write_text(text, encoding="utf-8")
            return {"name": f.name[: -len(".sc.json")], "size": f.stat().st_size}
        if name == "model_robot_import":  # a robot designed in the editor: its URDF and meshes into the workspace (a project of its own)
            workspace = d.parent
            if not workspace.is_dir():
                raise RuntimeError("no workspace folder to write the robot into")
            return sc.import_robot(workspace, str(data.get("name") or "robot"), list(data.get("files") or []))
        f = sc.design_file(d, data.get("name"))
        if name == "model_load":
            if not f.is_file():
                raise ValueError(f"no design {data.get('name')}")
            return {"name": f.name[: -len(".sc.json")], "text": f.read_text(encoding="utf-8")}
        if name == "model_delete":
            if f.is_file():
                f.unlink()
            return {}
        raise ValueError(f"unknown model action {name}")

    def _sketch_lib(self, name: str, data: dict) -> dict:
        import json

        d = self._sketch_lib_dir()
        safe = lambda n: re.sub(r"[^\w\-. ]", "_", str(n)).strip().strip(".") or "sketch"  # noqa: E731
        if name == "list":
            items = []
            for f in sorted(d.glob("*.json")) if d.is_dir() else []:
                try:
                    x = json.loads(f.read_text(encoding="utf-8"))
                    items.append({"name": f.stem, "lines": len(x.get("lines", [])), "arcs": len(x.get("arcs", [])), "z": x.get("z", 0.0)})
                except (OSError, ValueError):
                    continue
            return {"items": items, "dir": str(d)}
        if name == "get":
            x = json.loads((d / f"{safe(data['name'])}.json").read_text(encoding="utf-8"))
            return {"sketch": x}
        if name == "save":
            sk = data["sketch"]
            out = {"name": safe(data["name"]), "z": float(sk.get("z", 0.0)),
                   "lines": [[float(v) for v in ln] for ln in sk.get("lines", [])],
                   "arcs": [[float(v) for v in a] for a in sk.get("arcs", [])]}
            if not out["lines"] and not out["arcs"]:
                raise ValueError("the sketch is empty: nothing to keep")
            d.mkdir(parents=True, exist_ok=True)
            (d / f"{out['name']}.json").write_text(json.dumps(out, indent=1), encoding="utf-8")
            return {"name": out["name"]}
        if name == "delete":
            f = d / f"{safe(data['name'])}.json"
            if f.is_file():
                f.unlink()
            return {}
        raise ValueError(f"no sketch library action {name}")

    def _layout_action(self, name: str, data: dict) -> dict:
        L = self.layout
        if name.startswith("lib_"):
            return self._sketch_lib(name[4:], data)
        if name == "footprint":  # a library part's outline on the floor at the origin, for the placement preview
            from robotnode.assets import WorldAsset, resolve
            from worldstudio.layout import _footprint

            try:
                wa = WorldAsset(name="_preview", asset=str(data["asset"]), pos=np.zeros(3), rpy=np.zeros(3))
                outlines = [np.round(h, 4).tolist() for h in (_footprint(p) for p in resolve(wa)["parts"]) if h is not None]
            except Exception:  # a part without a shape of its own: no preview outline
                outlines = []
            return {"outlines": outlines}
        if name == "tool":
            return {"tool": L.start(str(data["mode"]), data.get("asset"), float(data.get("yaw_deg") or 0.0),
                                    data.get("index"))}
        if name == "plan":  # the plan editor's geometry (web/plan.js): {parts: [drawings, sketches, assets]}
            return L.plan(parts=data.get("parts"))
        if name == "sketches":  # the plan editor's sketches, all at once (edited in the browser)
            return L.set_sketches(list(data.get("sketches") or []), int(data.get("active", 0)), data.get("base"),
                                  str(data.get("id") or ""), data.get("after") or [])
        if name == "point":  # a point from the plan editor, snapped there
            return {"tool": L.point_at(float(data["x"]), float(data["y"]), str(data.get("snap", "plan")),
                                       float(data.get("radius", 0.05)))}
        if name == "cancel":  # Esc: the piece in progress dropped; with none, the tool stopped
            if not L.cancel():
                L.stop()
            return {"tool": L.state_tool()}
        if name == "undo_point":
            L.undo_point()
            return {"tool": L.state_tool()}
        if name == "close":
            L.close_chain()
            return {"tool": L.state_tool()}
        if name == "repeat":
            return {"tool": L.repeat()}
        if name == "drawing_preview":
            return L.preview(int(data["index"]), data.get("units"))
        if name == "stop":
            L.stop()
            return {}
        if name == "finish":
            L.finish()
            return {}
        if name == "input":
            return {"tool": L.type_point(str(data["text"]), data.get("toward"))}
        if name == "snaps":
            if "snaps" in data:
                from worldstudio.layout import SNAPS

                L.snaps = [x for x in data["snaps"] if x in SNAPS]
            if data.get("grid"):
                L.grid = max(0.001, float(data["grid"]))
            if "ortho" in data:
                L.ortho = bool(data["ortho"])
            if "on" in data:
                L.on = bool(data["on"])
            return {"snaps": L.snaps, "grid": L.grid, "ortho": L.ortho, "on": L.on}
        if name == "upload":  # a DXF: {name, data (base64)}
            import base64

            return L.add_drawing(str(data["name"]), base64.b64decode(data["data"]), str(data.get("units", "auto")),
                                 str(data.get("id") or "") or None)
        if name == "drawing":
            L.update_drawing(int(data["index"]), dict(data.get("fields") or {}))
            return {}
        if name == "drawing_remove":
            L.remove_drawing(int(data["index"]))
            return {}
        if name == "sketch_clear":  # the active sketch
            L._sketch_set(lines=[], arcs=[])
            return {}
        raise ValueError(f"no layout action {name}")

    def _picked(self, kind: str, name: str) -> None:
        """An asset or object clicked in the 3D view: chosen (not while a layout tool takes the clicks)."""
        if self.ui_mode == "play" or (getattr(self, "layout", None) is not None and self.layout.tool is not None):
            return
        with self.lock:
            self._a_select(kind, name)
        self.changed()

    def _pressed(self, asset: str, button: str) -> None:
        """A panel's button clicked in the 3D view: the first click chooses the panel, the next ones press the button
        (a stray click on a running line's e-stop must not stop it)."""
        sel = self.selection
        if self.ui_mode == "play":   # play: a click presses the button at once, nothing is chosen
            if self.line is not None:
                self.line.send("command", {"element": asset, "press": button})
        elif sel and sel.get("kind") == "asset" and sel.get("name") == asset and self.line is not None:
            self.line.send("command", {"element": asset, "press": button})
        else:
            self._picked("asset", asset)

    def _picked_robot(self, robot: str, path: str) -> None:
        """A robot clicked in the 3D view. Edit: the link under the click (the scene node's path names it), else the robot. Play: the robot
        the tabs and the teleop frame are for, nothing else."""
        if getattr(self, "layout", None) is not None and self.layout.tool is not None:
            return
        if self.ui_mode == "play":
            if robot in self.robots and robot != self.selected:
                with self.lock:
                    self._select_robot(robot)
                self.changed()
            return
        rv = self.robots.get(robot)
        if rv is None:
            return
        parts = path.split("/")
        links = [p for p in reversed(parts) if p in rv.tree["links"]][:1]  # the deepest link on the path: the one hit
        with self.lock:
            if links:
                self._a_select("link", links[0], robot)
            else:
                self._a_select("robot", robot)
        self.changed()

    def _a_asset_duplicate(self, name: str) -> dict:
        """A copy of an asset 0.3 m along x and y, chosen."""
        a = next((copy.deepcopy(x) for x in self._assets() if x["name"] == name), None)
        if a is None:
            raise ValueError(f"no asset {name}")
        a["name"] = self._new_name(re.sub(r"_\d+$", "", name))
        a["pos"] = [a["pos"][0] + 0.3, a["pos"][1] + 0.3, a["pos"][2]]
        self._set_objects(self._objects(), assets=self._assets() + [a])
        self._a_select("asset", a["name"])
        return {"name": a["name"]}

    def _a_walls_from_sketch(self, height: float = 1.0, thickness: float = 0.1, index: int | None = None) -> dict:
        """A wall (a box object) on every line of a sketch (the active one), standing at its height; one undo step."""
        sk = self.layout.sk if index is None else self.layout.data["sketches"][int(index)]
        lines, z0 = sk.get("lines") or [], float(sk.get("z", 0.0))
        if not lines:
            raise ValueError("no sketch lines: draw them in the Layout tab")
        objs = self._objects()
        for x0, y0, x1, y1 in lines:
            L = float(np.hypot(x1 - x0, y1 - y0))
            if L < 1e-3:
                continue
            name = self._new_name("wall")
            while any(o["name"] == name for o in objs):
                name = f"{name}x"
            objs.append({"name": name, "shape": "box", "size": [L, float(thickness), float(height)],
                         "pos": [(x0 + x1) / 2, (y0 + y1) / 2, z0 + float(height) / 2],
                         "rpy": [0.0, 0.0, float(np.arctan2(y1 - y0, x1 - x0))], "color": [0.8, 0.8, 0.82]})
        added = len(objs) - len(self.world.objects)
        self._set_objects(objs)
        return {"walls": added}

    # the asset library's equipment and sensors
    def _a_asset_add(self, asset: str, name: str | None = None, pos=None) -> dict:
        from robotnode.assets.library import names

        lib = names()
        if asset not in lib and not Path(asset).suffix == ".urdf":
            raise ValueError(f"asset: a library name ({', '.join(lib)}) or a URDF file")
        base = self._base()
        name = name or self._new_name(asset if asset in lib else Path(asset).stem)
        pos = [float(v) for v in pos] if pos is not None else [float(base[0] + 0.8), float(base[1]), 0.0]
        new = {"name": name, "asset": asset, "pos": pos}
        from robotnode.assets import asset_from_dict, resolve

        resolve(asset_from_dict(new, 0, self._world_base()))   # (a file that cannot be read is refused before it is in the world)
        self._set_objects(self._objects(), assets=self._assets() + [new])
        self._a_select("asset", name)
        return {"name": name}

    def _a_asset_update(self, name: str, fields: dict) -> dict:
        assets = self._assets()
        a = next((a for a in assets if a["name"] == name), None)
        if a is None:
            raise ValueError(f"no asset {name}")
        bad = set(fields) - {"name", "pos", "rpy", "params", "group"}
        if bad:
            raise ValueError(f"unknown {', '.join(sorted(bad))}")
        if "params" in fields:  # only the numbers that differ from the library's stay
            from robotnode.assets.library import CATALOG, params_of

            given = {k: v for k, v in (fields["params"] or {}).items() if v is not None and v != ""}
            if a["asset"] in CATALOG:
                defaults = params_of(a["asset"])[1]
                params_of(a["asset"], given)  # checked
                given = {k: v for k, v in given.items() if defaults.get(k) != v}
            elif given:   # (refused here: once in the world it could not be drawn)
                raise ValueError(f"{name}: {a['asset']} is made from files: it has no numbers to change")
            fields = {**fields, "params": given}
        a.update(fields)
        if not a.get("params"):
            a.pop("params", None)
        if not a.get("group"):
            a.pop("group", None)
        self._set_objects(self._objects(), assets=assets)
        if self.selection and self.selection.get("kind") == "asset" and self.selection["name"] == name:
            self.selection = {"kind": "asset", "name": a["name"]}
            self.scene.select_object(a["name"])
        return {}

    def _a_asset_remove(self, name: str) -> dict:
        assets = [a for a in self._assets() if a["name"] != name]
        if len(assets) == len(self.world.assets):
            raise ValueError(f"no asset {name}")
        self._set_objects(self._objects(), assets=assets)
        return {}

    def _dragged_object(self, name: str, pos, rpy) -> list | None:
        """The selected object's (or asset's) gizmo moved (the 3D view): its pose in the world; where it now is (by the grid)."""
        with self.lock:
            objs, assets = self._objects(), self._assets()
            o = next((o for o in [*objs, *assets] if o["name"] == name), None)
            if o is None:
                return None
            self._drag_step(("object", name))
            o["pos"], o["rpy"] = self._drag_on_grid(_v(pos), o["pos"]), _v(rpy)
            w = world_from_dict({"ground": self.world.ground, "objects": objs, "assets": assets}, self._world_base())
            self.project.world = w
            for rv in self.robots.values():  # the shapes only: the scene's object already moved with the gizmo
                rv.cfg.world = w
                rv.shapes = None
                rv.clearance_at = 0.0
            self.scene.world = w
            if any(a["name"] == name for a in assets):  # an asset: its parts and beams drawn again where it is
                self.scene.rebuild_assets()
            self.dirty = True
        self.changed()
        return o["pos"]

    # Kinematics
    def _a_ik(self, rv: RobotView, pos, rpy=None) -> dict:
        if rv.kin is None:
            raise RuntimeError(f"{rv.name}: no tip frame (robot.tip) in its config")
        from robotnode.control.kinematics import rpy_matrix

        R = None if rpy is None else rpy_matrix(rpy)
        q0 = rv.q_pose
        q, ep, er = rv.kin.ik(np.asarray(pos, float), R, q0=q0)
        self._set_sliders(rv, q)
        return {"q": _v(q), "error_mm": _f(ep * 1e3, 4), "error_rad": _f(er, 6)}

    def _a_target(self, rv: RobotView, on: bool, orientation: bool | None = None) -> dict:
        if rv.kin is None:
            raise RuntimeError(f"{rv.name}: no tip frame (robot.tip) in its config")
        import pinocchio as pin

        if rv.name != self.selected:
            self._select_robot(rv.name)
        if orientation is not None:
            rv.target["orientation"] = bool(orientation)
        rv.target["on"] = bool(on)
        rv.target["error"] = None
        p, R = rv.kin.tip_pose(rv.q_pose)
        quat = pin.Quaternion(R)
        self.scene.show_target(rv.name, bool(on), p, (quat.w, quat.x, quat.y, quat.z))
        return {}

    def _dragged_target(self, name, pos, wxyz=None) -> None:
        """The IK target moved (the 3D view, in its robot's base frame): the sliders to where the tool reaches it."""
        import pinocchio as pin

        if wxyz is None:  # (pos, wxyz): the selected robot's
            name, pos, wxyz = self.selected, name, pos
        with self.lock:
            rv = self.robots[name]
            R = pin.Quaternion(float(wxyz[0]), float(wxyz[1]), float(wxyz[2]), float(wxyz[3])).toRotationMatrix() \
                if rv.target["orientation"] else None
            q0 = rv.q_pose
            try:
                q, _, _ = rv.kin.ik(pos, R, q0=q0)
                self._set_sliders(rv, q)
                rv.target["error"] = None
            except ValueError as e:
                rv.target["error"] = str(e)
        self.changed()

    # Link
    def _drive_off(self, rv: RobotView) -> None:
        if rv.driver is not None:
            rv.driver.close()
            rv.driver = None
            rv.drive_note = "not driving"

    def _a_drive(self, rv: RobotView, on: bool) -> dict:
        if not on:
            self._drive_off(rv)
            return {}
        from worldstudio.live import Driver, DriverRefused

        if rv.live is None or rv.live.snapshot()["q"] is None:
            raise RuntimeError(f"no state from {rv.name}: nothing to drive")
        try:
            rv.driver = Driver(rv.cfg, self.bus)
        except DriverRefused as e:
            rv.drive_note = str(e)
            raise RuntimeError(str(e)) from None
        if not rv.preview:
            rv.q_sliders = rv.q_shown.copy()
            rv.preview = True
            self._show_preview(rv)
        rv.drive_note = f"driving: commands on {rv.cfg.link.command}"
        return {}

    # Checks
    def _a_verify(self, rv: RobotView) -> dict:
        if rv.verifying:
            return {}
        rv.verifying = True

        def work():
            from worldstudio.verify import verify

            try:
                rep = verify(rv.cfg)
                with self.lock:
                    rv.report = rep
                self.log(f"[verify] {rv.name}\n" + rep.text())
            except Exception as e:  # noqa: BLE001
                self.message = f"verify {rv.name} failed: {e}"
            finally:
                rv.verifying = False
                self.changed()

        threading.Thread(target=work, daemon=True).start()
        return {}

    # ---- teleop commands: a teleop task first ------------------------------------------------------------------------
    def _ensure_teleop(self, robot: str) -> int | None:
        """A teleop command needs a teleop task on the robot: started here when the robot holds (or runs nothing);
        refused while it homes or replays. The task's id when one was started."""
        c = self.tasks.control(robot)
        if c is not None and c["kind"] == "teleop":
            return None
        if c is not None and c["kind"] not in ("hold",):
            raise RuntimeError(f"{robot} runs a {c['kind']} task ({c['id']}): stop it first, or start a teleop task")
        tid = self._tasks_action("start", {"robot": robot, "kind": "teleop", "params": {}})["id"]
        self.message = f"teleop task {tid} started on {robot}"
        return tid

    def _teleop_dragged(self, dragged, name, pos, wxyz) -> None:
        if self.estop:   # (a drag comes from the 3D view, not through action(): the latch is checked here)
            if self.message != ESTOP_LATCHED:
                self.message = ESTOP_LATCHED
                self.changed()
            return
        try:
            self._ensure_teleop(name)
        except RuntimeError as e:
            if self.message != str(e):
                self.message = str(e)
                self.changed()
            return
        dragged(name, pos, wxyz)
        self.mirror.targets(name)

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
        if name == "save":  # the design into the robot's config (replays:), by name
            from robotnode.replay import save_design

            if not tr.cfg.path:
                raise RuntimeError(f"{robot} has no config file")
            d = {k: v for k, v in dict(data["design"]).items() if k != "robot"}
            tr.cfg.replays = save_design(Path(tr.cfg.path), str(data["name"]), d)
            self.message = f"replay {data['name']} saved in {Path(tr.cfg.path).name}"
            self.changed()
            return {"replays": tr.cfg.replays}
        if name == "delete":
            from robotnode.replay import save_design

            tr.cfg.replays = save_design(Path(tr.cfg.path), str(data["name"]), None)
            self.changed()
            return {"replays": tr.cfg.replays}
        if name == "load":  # a config's design for the editor (a CSV file it names: read here)
            from robotnode.replay import design_from, parse_csv

            d = design_from(tr.cfg, str(data["name"]))
            if d.get("csv") and not d.get("imported"):
                f = Path(d["csv"]).expanduser()
                f = f if f.is_absolute() or not tr.cfg.folder else tr.cfg.folder / f
                d["imported"] = parse_csv(f.read_text(), joints, bool(d.get("degrees", False)))
            return {"design": d}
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
            with self.lock:
                self._select_robot(robot)
            return {}
        if name == "stop":
            tk.stop(int(data["id"]))
            return {}
        if name == "point":   # where the Disturb card's force would act: a marker in the 3D view ({link, point} m in the link's frame; link None: none)
            link = data.get("link")
            self.tasks.set_mark(robot, None if not link else (str(link), [float(x) for x in (data.get("point") or [0, 0, 0])]))
            return {}
        if name != "start":
            raise ValueError(f"no tasks action {name}")
        kind = str(data.get("kind", ""))
        if self.estop and kind != "hold":   # every way in: the page's, a drag in the 3D view, the mirror, the preview (to stand still is no motion)
            raise RuntimeError(ESTOP_LATCHED)
        if kind not in KINDS:
            raise ValueError(f"task kind {kind!r}: {', '.join(KINDS)}")
        tr = self.teleop.robots[robot]
        if KINDS[kind]["exclusive"]:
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
            from robotnode.replay import clean

            kept = clean({k: v for k, v in design.items() if k != "imported"})  # what made it (not the waypoints)
            if design.get("imported"):
                kept["imported"] = f"{len(design['imported']['t'])} waypoints (a CSV)"
            g = design.get("gains") or {}
            gains = {}
            for k in ("kp", "kd"):  # the replay's command: the config's gains times the design's scale (None: the controller's own)
                base = getattr(tr.cfg.controller, k)
                scale = float(g.get(k, 1.0))
                if abs(scale - 1.0) > 1e-9:
                    if not np.all(np.isfinite(base)):
                        raise ValueError(f"gains: the config has no controller.{k} to scale")
                    gains[k] = (np.asarray(base, float) * scale).tolist()
            se = dict(design.get("settle") or {})
            se["tol_q"] = max(float(se.get("tol_q", 0.002)), self.settle_tol(robot))
            tid = tk.start_replay(t, q, initial, se, bool(design.get("feedforward", True)),
                                  name=data.get("name") or None, design=kept, **gains)
            return {"id": tid, "count": len(t)}
        params = dict(data.get("params") or {})
        if kind == "teleop":
            params.setdefault("path", tr.path)
            params.setdefault("frame", tr.frame)
        return {"id": tk.start(kind, params)}

    def export(self, query: dict) -> tuple[bytes, str, str]:
        """GET /api/export?robot=&id=&format=csv|json|npz&all=1: a recording's slice (or all of it) as a file."""
        return self.monitor.export(query)
