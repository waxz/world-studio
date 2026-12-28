"""The teleop controller: a frame of the robot (the end-effector) follows a target pose that another program sends
(link.target, PoseTarget: worldstudio's Teleop tab, or `python -m robotnode target`), or the joints follow a joint
target (link.joint_target, JointTarget: jogging a joint).

Each new pose target (one sent again is skipped): inverse kinematics for the target's frame (meta.frame, any frame of
the URDF that moves; default robot.tip), seeded by the last goal, so the arm keeps its configuration; meta.orientation
"position" leaves the orientation free. An unreachable target is refused (said in RunStatus's message) and the arm
keeps going to the last one it could reach. A joint target is clipped to the joints' ranges and taken in joint space.
The newer of the two wins.

Two planners for a pose; a target names its own (meta.path), else controller.path:

  joint  every joint moves toward the IK solution on its own S-curve: max_speed, max_acc and max_jerk per joint.
         Quick and always within the joints' limits, but the end-effector's path between is not a line, and a target
         that only turns the tool moves it too.
  line   the end-effector moves along the straight line to the target and turns about one axis (a geodesic) at the
         same time, both finishing together: x, y, z and the rotation vector each on an S-curve, their limits
         (max_lin_speed / _acc / _jerk, max_ang_speed / _acc / _jerk) shared out by each axis's part of the move, so
         from rest they keep in step and the path is the line. A target that only turns the tool turns it in place. A
         look-ahead along the line (IK at 12 poses) slows the whole move where the joints' max_speed, max_acc and
         max_jerk need it, braking included. Each step, differential inverse kinematics (damped least squares, two
         Newton steps from the joints commanded) follows the reference; a step that would still take a joint over its
         limits is shortened (the reference too: still the line, slower there). When the joints cannot follow (a
         singularity, out of the frame's reach) the reference goes back to them, said; a joint at its range stops it.

The S-curve (scurve.py) is online: the target may move while the robot moves, it never goes over the limits and
lands on the goal. A planner change mid-motion carries the speed and acceleration over. Each command: q, dq and the
torque the motion needs (RNEA, with the planned acceleration) as feed-forward, with the config's gains. Before the
first target it holds the joints where they were at its first state.

Phases (RunStatus): wait (no target yet), move (on its way), hold (there). It is never done: it runs until stopped.
"""

from __future__ import annotations

import time

import numpy as np

from robotnode.config import Config
from robotnode.control.kinematics import Kinematics
from robotnode.control.scurve import move_peaks, move_time_jerk, track_jerk
from robotnode.control.task import sample

PHASES = ["wait", "move", "hold", "approach", "settle", "replay", "done", "stopped", "pending"]
COMMANDS = ("idle", "hold", "home", "teleop", "replay", "forward")  # RunStatus.command: the exclusive task running
PATHS = ("joint", "line")  # built in; controller.planners adds yours


def quat_matrix(w: float, x: float, y: float, z: float) -> np.ndarray:
    n = np.sqrt(w * w + x * x + y * y + z * z)
    if not np.isfinite(n) or n < 1e-9:
        raise ValueError("the target's quaternion is not a rotation")
    w, x, y, z = w / n, x / n, y / n, z / n
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def track(q, v, goal, dt: float, vmax, amax):
    """The trapezoid law the planners used before the jerk limit (scurve.track_jerk now): one step of q toward goal,
    speed at most vmax, acceleration at most amax, per joint, stopping on the goal. (q, v, a) after it.

    The braking speed is the discrete one. Slowing by dv = amax dt a step from m dv + r down to r, then 0, covers
    dt (dv m (m + 1) / 2 + (m + 1) r): m whole steps (the most that fit in the distance left) and r < dv for the
    rest, so the speeds step down by dv exactly and the last one stops within the limit."""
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
    land = (np.abs(v_new * dt) >= np.abs(e)) & (np.abs(e / dt - v) <= dv * (1 + 1e-9))
    v_new = np.where(land, e / dt, v_new)
    q_new = np.where(land, goal, q + v_new * dt)
    return q_new, v_new, (v_new - v) / dt


def step_scale(v_q, v, a, dt: float, vmax, amax, jmax) -> float:
    """The largest s in [0, 1] for which the joints' speed s v_q stays within vmax, its change from v within amax dt,
    and the change of the acceleration that makes from a within jmax dt, joint by joint. When none keeps them all (the
    joints cannot slow down as hard as the line asks; the look-ahead makes it rare), 1: the line is kept."""
    v_q, v, a = np.asarray(v_q, float), np.asarray(v, float), np.asarray(a, float)
    n = len(v_q)
    vm, am, jm = (np.broadcast_to(np.asarray(x, float), (n,)) for x in (vmax, amax, jmax))
    hi, lo = 1.0, 0.0
    for vq, vi, ai, m, aa, jj in zip(v_q, v, a, vm, am, jm):
        if abs(vq) < 1e-12:
            continue
        hi = min(hi, m / abs(vq))
        for b1, b2 in (((vi - aa * dt) / vq, (vi + aa * dt) / vq),
                       ((vi + (ai - jj * dt) * dt) / vq, (vi + (ai + jj * dt) * dt) / vq)):
            lo, hi = max(lo, min(b1, b2)), min(hi, max(b1, b2))
    return hi if lo <= hi else 1.0


def _axis_limits(d: np.ndarray, moving: np.ndarray, V: float, A: float, J: float, k: float):
    """Per-axis S-curve limits for a move d (a vector): V, A and J shared out by each axis's part |d_i| / |d| (from rest
    the axes then keep in step: a straight line), time-scaled by k (speed k, acceleration k^2, jerk k^3). An axis still
    moving from before keeps at least a quarter, to come to rest."""
    L = float(np.linalg.norm(d))
    f = np.abs(d) / L if L > 0 else np.zeros_like(d)
    f = np.where(f < 1e-9, 0.0, f)  # an axis the move does not use: still (not limits of 1e-20 it can never land with)
    f = np.where(moving, np.maximum(f, 0.25), f)
    return V * k * f, A * k * k * f, J * k ** 3 * f


class Teleop:
    def __init__(self, cfg: Config, kin: Kinematics | None = None, bus=None, log=print, reader=None,
                 joint_reader=None, task_reader=None, request_reader=None, board_writer=None):
        self.cfg, self.c, self.log, self.bus = cfg, cfg.controller, log, bus
        self.commands = list(COMMANDS)
        self.phases = PHASES
        self._kins: dict[str, Kinematics] = {}
        if kin is not None:
            self._kins[kin.model.frames[kin.tip].name] = kin
        self.tip = cfg.robot.tip
        # your planners (controller.planners, plugins.py): name -> an instance
        from robotnode.plugins import load

        base = cfg.folder
        self.plugins = {name: load(spec, base)(cfg, self.kin) for name, spec in self.c.planners.items()}
        for name, spec in self.c.planners.items():
            log(f"[teleop] planner {name}: {spec}")
        self.paths = (*PATHS, *self.plugins)
        self.default_path = self.c.path if self.c.path in self.paths else "joint"
        from linkmsg import JointTarget, PoseTarget

        from robotnode.link import _Order, _reader

        self.target_r = reader if reader is not None else _reader(cfg.link.target, PoseTarget, bus)
        self.joint_r = joint_reader if joint_reader is not None else _reader(cfg.link.joint_target, JointTarget, bus)
        from linkmsg import JointCommand

        self.forward_r = _reader(cfg.link.forward, JointCommand, bus)  # a forward task's frames (control/forward.py)
        self.forward = None
        self._order = _Order(cfg.link.link_names(cfg.robot.joints))
        self.q = self.v = self.a = None  # the joints commanded: angle, speed, acceleration
        self.t = None
        self.goal = None  # the joints the newest reachable target needs
        self.target = None  # {"pos", "R" or None, "frame", "path"} or {"joints", "path": "joint", "frame", "R": None}
        self.cart = None  # line: the reference (base frame)
        self.targets = 0
        self.message = ""
        self.limited = ""  # line: what slowed or stopped the last step
        self.done = False
        self._last_key = None
        self._last_jkey = None
        self._plugin_pending = False  # a plugin's target before the first state: started at the first step
        from robotnode.control.task import Recorder, TaskInbox
        from robotnode.tasks import RequestInbox, TaskBoard

        self.tasks = TaskInbox(cfg, bus, task_reader)  # replays' waypoints, by task id
        self.rec = Recorder(cfg, bus)
        self.requests = RequestInbox(cfg, bus, request_reader)
        self.board = TaskBoard(cfg, "controller", bus, board_writer)
        from robotnode.control.compliance import Compliance

        self.laws = {name: load(spec, base)(cfg, self.kin) for name, spec in self.c.compliance.items()}  # your control laws
        for name, spec in self.c.compliance.items():
            log(f"[teleop] control law {name}: {spec}")
        self.comp = Compliance(len(cfg.robot.joints), self.laws)  # the control mode (the compliance task, beside the exclusive one)
        # the drives' friction and damping (the actuator's: the simulator's model, the real drives' identified values): compensated
        from robotnode.actuator import per_joint

        act = cfg.runner.actuator or {}
        joints = list(cfg.robot.joints)
        try:
            self._fric = np.abs(per_joint(act.get("friction"), joints, 0.0))
            self._stick = np.maximum(self._fric, np.nan_to_num(per_joint(act.get("friction_static"), joints, np.nan)))   # (at rest)
            self._damp = np.abs(per_joint(act.get("damping"), joints, 0.0))
            arm = act.get("armature")
            self._arm = np.zeros(len(joints)) if isinstance(arm, str) else np.abs(per_joint(arm, joints, 0.0))   # a file name: the model's own
        except (ValueError, TypeError):
            self._fric = self._stick = self._damp = self._arm = np.zeros(len(joints))
        self._fi = np.zeros(len(joints))   # the integrator at rest (N m per joint)
        self.comp.guard = self._stability_guard()
        self.comp_task: int | None = None
        self._comp_sent = 0.0
        self.control = None  # the exclusive task driving the arm {"id", "kind", "params"}; None: holding
        self.task = None  # the replay run (control/task.py) of a replay task, or the last one
        self.loaded: dict[int, dict] = {}  # replays' waypoints that came, by task id
        self.pending: dict[int, tuple] = {}  # replay requests waiting for their waypoints: (request, since)
        self.records: dict[int, dict] = {}  # record tasks running
        self._sensor_names = cfg.sensor_channels()  # the robot's sensors, then the world's (once: assets resolved)
        self._sensors = None  # their newest values
        self.sensor_r = None  # link.sensors (Signals), read while a recording keeps the sensors (attached now: the
        if self._sensor_names:  # layout comes before the frames)
            from linkmsg import Signals

            from robotnode.link import _reader

            self.sensor_r = _reader(cfg.link.sensors, Signals, bus)
        self.meas = None  # the newest state, whole (observe)
        if self.c.kind in ("teleop", "replay"):  # the older configs: a teleop task from the start
            req = {"id": 0, "kind": "teleop", "params": {}}
            self.board.add(req, 0.0, "running", "a teleop task from the start (controller.kind teleop)")
            self.control = req

    def observe(self, state) -> None:
        """The state the next step is for: its speed and torque too (a task settles on them and records them)."""
        self.meas = state

    def restarted(self, state) -> None:
        """The runner started again (its clock from 0): from where the arm is now, at rest; what ran is over (a teleop task goes on,
        waiting for a new target)."""
        why = "the robot's runner started again"
        self.meas = state
        self._end_compliance("stopped", why)
        for tid in list(self.records):
            self._end_record(tid, "stopped")
        if self.control is not None and self.control["kind"] != "teleop":
            self._end_control("stopped", why)
        self.q = np.asarray(state.q, float).copy()
        self.v, self.a, self._fi = np.zeros_like(self.q), np.zeros_like(self.q), np.zeros_like(self.q)
        self.t = self.goal = self.target = self.cart = None
        self._plugin_pending = False
        self.message = why + ": held where it is"

    def kin(self, frame: str) -> Kinematics:
        if frame not in self._kins:
            self._kins[frame] = Kinematics(self.cfg.robot.urdf, list(self.cfg.robot.joints), frame)
            self._kins[frame].ik_method = self.cfg.controller.ik
        return self._kins[frame]

    @property
    def path(self) -> str:
        return self.target["path"] if self.target is not None else self.default_path

    def _pin(self):
        return self.kin(self.tip).pin

    # ---- the targets ------------------------------------------------------------------------------------------------
    def _read_targets(self) -> None:
        """The requests, the replays' waypoints, then the targets (taken by a teleop task; the newer wins)."""
        for req in self.requests.poll():
            self._request(req)
        try:
            got = self.tasks.poll()
        except (ValueError, KeyError, TypeError) as e:   # a task that is not one: said, the controller goes on
            self.message = str(e)
            self.log(f"[task] {e}")
            got = None
        if self.tasks.note:
            self.message, self.tasks.note = self.tasks.note, ""
            self.log(f"[task] {self.message}")
        if got is not None:
            self.loaded[got[0]["id"]] = got[0]
        f, g = self.target_r.latest(), self.joint_r.latest()
        for _, kind, x in sorted([(x.wall, kind, x) for x, kind in ((f, "pose"), (g, "joints")) if x is not None],
                                 key=lambda y: y[0]):
            if kind == "pose":
                self._take_pose(x)
            else:
                self._take_joints(x)

    # ---- tasks (robotnode/tasks.py) ---------------------------------------------------------------------------------
    def start_task(self, kind: str, tid: int | None = None, **params) -> int:
        """A task in this process (as a request would): its id."""
        from robotnode.tasks import new_id

        tid = new_id() if tid is None else int(tid)
        self._request({"id": tid, "action": "start", "kind": kind, "params": params, "wall": time.time()})
        return tid

    def stop_task(self, tid: int) -> None:
        self._request({"id": int(tid), "action": "stop", "kind": "", "params": {}, "wall": time.time()})

    def _now(self) -> float:
        return float(self.t) if self.t is not None else 0.0

    def _request(self, req: dict) -> None:
        from robotnode.tasks import KINDS

        t = self._now()
        if req["action"] == "stop":
            if req["id"] == self.comp_task:
                self._end_compliance("stopped", "back to position control")
            elif self.control is not None and self.control["id"] == req["id"]:
                self._end_control("stopped", "stopped")
            elif req["id"] in self.records:
                self._end_record(req["id"], "stopped")
            elif req["id"] in self.pending:
                self.pending.pop(req["id"])
                self.board.end(req["id"], t, "stopped", "stopped before its waypoints came")
            return
        k = KINDS.get(req["kind"])
        if k is None:
            self.board.refuse(req, t, f"no task kind {req['kind']!r} ({', '.join(KINDS)})")
            return
        if k["node"] != "controller":
            return  # another node's
        try:
            if req["kind"] == "compliance":
                self._start_compliance(req)
            elif req["kind"] == "record":
                self._start_record(req)
            else:
                self._start_control(req)
        except (ValueError, KeyError, TypeError) as e:
            self.board.refuse(req, t, f"refused: {e}")
            self.log(f"[task] {req['id']} {req['kind']} refused: {e}")

    def _start_compliance(self, req: dict) -> None:
        """The control mode set (control/compliance.py). params.update: the running task's settings changed in place (no new row);
        else a new compliance task, which replaces the one running."""
        t, params = self._now(), dict(req["params"])
        update = bool(params.pop("update", False))
        self._check_drive(str(params.get("mode", self.comp.mode)))
        if update and self.comp_task is not None:
            self.comp.set(params, t)
            self._comp_status()
            return
        old, gave_way = (self.comp.mode, self.comp.p, self.comp.t0, self.comp.info), self._compliant()
        self.comp.reset()
        try:
            self.comp.set(params, t)
        except Exception:
            self.comp.mode, self.comp.p, self.comp.t0, self.comp.info = old  # refused: the running mode goes on
            raise
        if gave_way:
            self._from_here()
        if self.comp_task is not None:  # (its row only: _end_compliance would reset the new mode just set)
            self.board.end(self.comp_task, self._now(), "done", f"replaced by task {req['id']}")
        self.comp_task = req["id"]
        self.board.add(req, t, "running")
        self._comp_status()
        self.log(f"[task] {req['id']} compliance: {self.comp.mode}")

    def _check_drive(self, mode: str) -> None:
        """A control mode the drive cannot be commanded to do (a PD servo takes a position setpoint, not kp, kd and torque per cycle):
        refused, with what it needs (robotnode.actuator.command_support)."""
        from robotnode.actuator import command_support

        laws = {n: str(getattr(law, "needs", "mit")) for n, law in self.laws.items()}
        sup = command_support(self.cfg.runner.actuator or {}, laws)["modes"].get(mode)
        if sup is not None and not sup["ok"]:
            raise ValueError(f"control mode {mode}: this robot's actuator is a {command_support(self.cfg.runner.actuator or {})['command'].upper()} drive; {sup['why']}")

    def _end_compliance(self, state: str, message: str) -> None:
        if self.comp_task is None:
            return
        self.board.end(self.comp_task, self._now(), state, message)
        self.comp_task = None
        gave_way = self._compliant()
        self.comp.reset()
        if gave_way:
            self._from_here()

    def _compliant(self) -> bool:
        """A compliance mode drives the arm now (it is set, and the exclusive task is one it goes with)."""
        return self.comp.active and self.meas is not None and self.q is not None and (
            self.control is None or self.control["kind"] in ("teleop", "hold"))

    FROM_HERE = 0.005   # rad: nearer than this to its reference the arm keeps it (no creep from one mode change to the next)

    def _from_here(self) -> None:
        """A compliant arm has been moved off its reference: the reference to where the arm is, at rest there. Otherwise position control's
        gains pull it back over the whole way at once, with all the torque the motors have."""
        q = np.asarray(self.meas.q, float)
        if np.max(np.abs(q - self.q)) <= self.FROM_HERE:
            return
        self.q, self.v, self.a = q.copy(), np.zeros_like(q), np.zeros_like(q)
        self._hold_here()

    def _comp_status(self) -> None:
        if self.comp_task is not None:
            self.board.update(self.comp_task, phase=self.comp.mode, message=self._comp_message(),
                              params={"mode": self.comp.mode, **{k: v.tolist() if hasattr(v, "tolist") else v
                                                                  for k, v in self.comp.p.items()}})

    def _base_gains(self):
        """The gains the compliance modes start from: the config's controller.kp, kd, else the actuator's own (one place for them)."""
        from robotnode.actuator import ActuatorSpec

        n = len(self.cfg.robot.joints)
        out = []
        for ctl, key in ((self.c.kp, "kp"), (self.c.kd, "kd")):
            if ctl is not None and np.all(np.isfinite(np.asarray(ctl, float))):
                out.append(ctl)
                continue
            spec = ActuatorSpec(**{"kind": "implicit", **(self.cfg.runner.actuator or {})})
            v = self.cfg.runner.kp if key == "kp" and self.cfg.runner.kp is not None else self.cfg.runner.kd if key == "kd" and self.cfg.runner.kd is not None else getattr(spec, key)
            out.append(np.broadcast_to(np.asarray(v, float), (n,)).copy())
        return out[0], out[1]

    def _stability_guard(self):
        """For an explicit drive (the torque computed every step, a step or more late): guard(q) -> (kd_max, kp_max) per joint, so that
        kd dt / (link inertia + armature) stays below the limit (docs/explicit-pd-stability.md). None for an implicit drive (the solver does the PD)."""
        from robotnode.actuator import STABLE_RATIO, ActuatorSpec

        act = self.cfg.runner.actuator or {}
        spec = ActuatorSpec(**{"kind": "implicit", **act})
        if spec.kind in ("implicit", "stepper"):
            return None
        n, dt = len(self.cfg.robot.joints), float(self.cfg.runner.dt)
        arm = np.broadcast_to(np.asarray(spec.armature, float), (n,)).copy()
        lag = int(spec.delay_steps) + int(spec.cmd_delay_steps) + int(round(spec.current_tau / dt))   # steps between the torque computed and applied
        ratio = STABLE_RATIO[0] if lag == 0 else STABLE_RATIO[1] if lag < 4 else 0.5 * STABLE_RATIO[1]

        def guard(q):
            try:
                j = self.kin(self.tip).inertia_diag(q) + arm
            except Exception:  # noqa: BLE001  (no inertia model: no bound)
                return np.full(n, np.inf), np.full(n, np.inf)
            return ratio * j / dt, 0.1 * j / dt ** 2
        return guard

    def _comp_message(self) -> str:
        i = self.comp.info
        if i.get("limited"):
            return f"{self.comp.mode} · gains limited for stability: {', '.join(i['limited'])}"
        if "force" in i:
            f = i["force"]
            return f"F {f[0]:.1f} {f[1]:.1f} {f[2]:.1f} N, M {f[3]:.2f} {f[4]:.2f} {f[5]:.2f} N m" + (
                f" (ramp {i['ramp']:.0%})" if i.get("ramp", 1) < 1 else "") + (f" · {i['note']}" if i.get("note") else "")
        return self.comp.mode

    def _hold_here(self) -> None:
        """The arm to rest as quickly as the limits allow, held there."""
        from robotnode.tasks import stop_point

        if self.q is None:
            return
        kin = self.kin(self.tip)
        goal = stop_point(self.q, self.v, self.a, self.c.max_jerk, self.c.max_acc)
        self.goal = np.clip(goal, kin.lower, kin.upper)
        self.target = {"joints": self.goal.copy(), "path": "joint", "frame": self.tip, "R": None}
        self.cart = None

    def _start_control(self, req: dict) -> None:
        kind, params, t = req["kind"], req["params"], self._now()
        kin = self.kin(self.tip)
        if kind == "home":
            q = params.get("q", self.c.home if self.c.home is not None else self.cfg.robot.initial)
            q = np.asarray(q, float)
            if q.shape != (len(self.cfg.robot.joints),) or not np.all(np.isfinite(q)):
                raise ValueError(f"home: q needs {len(self.cfg.robot.joints)} angles")
            home = np.clip(q, kin.lower, kin.upper)
        if kind == "forward":  # its params checked before the task running is stopped
            from robotnode.control.forward import Forward

            forward = Forward(self.cfg, kin, self.forward_r, self._order, params, self.log)
        if kind == "replay" and req["id"] not in self.loaded:  # its waypoints first
            self._end_control("stopped", f"preempted by task {req['id']} (replay)")
            self.pending[req["id"]] = (req, time.monotonic())
            self.board.add(req, t, "pending", "waiting for its waypoints")
            self._hold_here()
            return
        if self._compliant() and kind not in ("teleop", "hold"):   # a task of position control: from where the arm is
            self._from_here()
        if kind == "replay":
            try:
                self._check_replay(self.loaded[req["id"]], kin)
            except ValueError:
                self.loaded.pop(req["id"])
                raise
        self._end_control("stopped", f"preempted by task {req['id']} ({kind})")
        self.control = req
        self.board.add(req, t, "running")
        self._last_key = self._last_jkey = None
        if kind == "hold":
            if params.get("here") and self.meas is not None:   # from where the arm is (a reset moved it), not from where it was commanded
                self.q, init = np.asarray(self.meas.q, float).copy(), np.asarray(self.cfg.robot.initial, float)
                if params["here"] == "initial" and np.max(np.abs(self.q - init)) < 0.2:
                    self.q = init.copy()   # put back there: without the little it sagged since, held with no gravity compensation
                self.v, self.a = np.zeros_like(self.q), np.zeros_like(self.q)
            self._hold_here()
            self.board.update(req["id"], phase="hold", message="held")
        elif kind == "home":
            self.goal = home
            self.target = {"joints": home.copy(), "path": "joint", "frame": self.tip, "R": None}
            self.cart = None
            self.board.update(req["id"], phase="move", message="to the home pose")
        elif kind == "teleop":
            self._hold_here()
            if params.get("path") in self.paths:
                self.default_path = params["path"]
            self.board.update(req["id"], phase="wait", message="following targets")
        elif kind == "replay":
            self._start_replay(req)
        elif kind == "forward":
            self.forward = forward
            self.goal = self.target = self.cart = None
            self.board.update(req["id"], phase="wait", message=f"joint commands from {self.forward_r.topic}")
        self.log(f"[task] {req['id']} {kind}: started")

    def _end_control(self, state: str, message: str) -> None:
        """The exclusive task ends (done, stopped, preempted, error): its recording saved; stopped: the arm to rest."""
        if self.control is None:
            return
        c, t = self.control, self._now()
        if c["kind"] == "replay" and self._task_running():
            self.task["phase"], self.task["why"] = "stopped", message
        if c["kind"] == "replay" and self.task is not None and self.task["id"] == c["id"]:
            path = self.rec.save(c["id"], self.c.record_dir, self.cfg.path.parent if self.cfg.path else None, self.log)
            self.board.update(c["id"], result={**self.board.tasks.get(c["id"], {}).get("result", {}),
                                               "samples": self.task["samples"], "file": None if path is None else str(path)})
        self.board.end(c["id"], t, state, message)
        self.control = None
        if state != "done":
            self._hold_here()
        self.log(f"[task] {c['id']} {c['kind']}: {state} ({message})")

    REPLAY_JUMP = 0.1   # rad (m): the farthest a replay's first waypoint may be from its initial state

    def _check_replay(self, task: dict, kin: Kinematics) -> None:
        """A replay's waypoints are commanded as they are: inside the joints' ranges, within the speed the URDF gives each joint, no jump
        at the start. (max_speed is the planners' own; the page warns about it.)"""
        q, t, names = task["q"], task["t"], self.cfg.robot.joints
        lo, hi = q.min(axis=0), q.max(axis=0)
        speed = np.max(np.abs(np.diff(q, axis=0) / np.diff(t)[:, None]), axis=0)
        jump = np.abs(q[0] - task["initial"])
        most = np.where(np.isfinite(kin.velocity) & (kin.velocity > 0), kin.velocity, np.inf)
        for k, j in enumerate(names):
            if lo[k] < kin.lower[k] - 0.01 or hi[k] > kin.upper[k] + 0.01:
                raise ValueError(f"{j}: waypoints from {lo[k]:.3f} to {hi[k]:.3f}, its range is {kin.lower[k]:.3f} to {kin.upper[k]:.3f}")
            if speed[k] > 1.05 * most[k]:
                raise ValueError(f"{j}: {speed[k]:.2f} rad/s between two waypoints, its limit is {most[k]:.2f}")
            if jump[k] > self.REPLAY_JUMP:
                raise ValueError(f"{j}: the first waypoint is {jump[k]:.3f} rad from the initial state: a jump")

    def _start_replay(self, req: dict) -> None:
        task = self.loaded.pop(req["id"])
        p = req["params"]
        if p.get("settle"):
            task["settle"] = {**task["settle"], **{k: float(v) for k, v in p["settle"].items() if k in task["settle"]}}
        for key in ("feedforward",):
            if key in p:
                task[key] = bool(p[key])
        self.task = task
        self.rec.start(task["id"], p.get("channels") or ("position", "velocity", "torque", "command", "target", "gains"),
                       design=p.get("design"), name=p.get("name"))
        kin = self.kin(self.tip)
        self.goal = np.clip(task["initial"], kin.lower, kin.upper)
        self.target = {"joints": self.goal.copy(), "path": "joint", "frame": self.tip, "R": None, "task": task["id"]}
        self.cart = None
        self.message = f"task {task['id']}: loaded, {len(task['t'])} points, {task['t'][-1]:.2f} s"
        self.board.update(req["id"], phase="approach", message=self.message, progress=0.0)
        self.log(f"[task] {self.message}")

    def _check_pending(self) -> None:
        now = time.monotonic()
        for tid, (req, since) in list(self.pending.items()):
            if tid in self.loaded:
                self.pending.pop(tid)
                self.board.tasks.pop(tid, None)
                self._start_control(req)
            elif now - since > 5.0:
                self.pending.pop(tid)
                self.board.end(tid, self._now(), "error", "its waypoints did not come (link.task) within 5 s")

    def _start_record(self, req: dict) -> None:
        from robotnode.control.task import channels_from

        dur = req["params"].get("duration")
        dur = None if dur in (None, "", 0) else float(dur)
        if dur is not None and dur <= 0:
            raise ValueError("duration: more than 0 s, or none (until stopped)")
        ch = channels_from(req["params"].get("channels"))
        if "sensors" in ch and not self._sensor_names:
            ch = tuple(c for c in ch if c != "sensors")  # none configured: nothing to keep
        self.rec.start(req["id"], ch)
        self.records[req["id"]] = {"id": req["id"], "t0": None, "duration": dur}
        self.board.add(req, self._now(), "running", "recording " + ", ".join(ch)
                       + (f" for {dur:g} s" if dur else " until stopped"))
        self.log(f"[task] {req['id']} record: started")

    def _end_record(self, tid: int, state: str) -> None:
        r = self.records.pop(tid, None)
        if r is None:
            return
        n = self.rec.count(tid)
        path = self.rec.save(tid, self.c.record_dir, self.cfg.path.parent if self.cfg.path else None, self.log)
        self.board.end(tid, self._now(), state, f"{n} samples" + (f", saved in {path}" if path else ""),
                       samples=n, file=None if path is None else str(path))

    def _extra(self, tid: int) -> dict | None:
        """What a recording keeps besides the joints (its channels): the pose target (x y z, quaternion w x y z, the
        base frame), the joints the controller goes to, the sensors' newest values."""
        ch = self.rec.channels(tid)
        out = {}
        if "target" in ch:
            tg = self.target
            if tg is not None and "pos" in tg:
                quat = np.full(4, np.nan)  # a position-only target: no orientation
                if tg["R"] is not None:
                    qq = self.kin(self.tip).pin.Quaternion(tg["R"])
                    quat = np.array([qq.w, qq.x, qq.y, qq.z])
                out["target"] = np.r_[np.asarray(tg["pos"], float), quat]
            out["goal"] = None if self.goal is None else np.asarray(self.goal, float)
        if "sensors" in ch and self.sensor_r is not None:
            f = self.sensor_r.latest()
            if f is not None:
                names = list(f.layout.names)
                vals = np.asarray(f["values"], float).ravel()
                self._sensors = np.array([vals[names.index(c)] if c in names else np.nan
                                          for c in self._sensor_names])
            out["sensors"] = self._sensors
        if "gains" in ch and self.comp.active and "force" in self.comp.info:
            out["wrench"] = np.asarray(self.comp.info["force"], float)
        return out

    def _step_records(self, t: float, cmd: dict) -> None:
        for tid, r in list(self.records.items()):
            if r["t0"] is None:
                r["t0"] = t
            tr = t - r["t0"]
            self.rec.write(tid, t, tr, "record", self.meas, cmd, self._extra(tid))
            if r["duration"] is not None:
                self.board.update(tid, progress=round(min(tr / r["duration"], 1.0), 3))
                if tr >= r["duration"]:
                    self._end_record(tid, "done")

    # ---- a replay task (control/task.py) ----------------------------------------------------------------------------
    def _task_running(self) -> bool:
        return self.task is not None and self.task["phase"] in ("approach", "settle", "replay")

    def _step_task(self, t: float, dt: float):
        """One step of the task: (command, phase). Records it."""
        task = self.task
        a = np.zeros_like(self.q)
        kp, kd = self.c.kp, self.c.kd
        tau = None
        if task["phase"] == "approach":
            a = self._step_joint(dt)
            if np.array_equal(self.goal, self.q) and not np.any(self.v) and not np.any(self.a):
                task["phase"], task["since"] = "settle", t
        if task["phase"] == "settle":
            a = self._step_joint(dt)
            st, se = self.meas, task["settle"]
            if st is not None:
                err = float(np.max(np.abs(st.q - task["initial"])))
                speed = float(np.max(np.abs(st.dq))) if np.all(np.isfinite(st.dq)) else float("inf")
                if err < se["tol_q"] and speed < se["tol_dq"]:
                    task["steady"] = t if task["steady"] is None else task["steady"]
                    if t - task["steady"] >= se["hold"]:
                        task["phase"], task["t0"] = "replay", t
                        self.message = f"task {task['id']}: steady (within {err * 1e3:.2f} mrad, {speed:.4f} rad/s): replay"
                        self.log(f"[task] {self.message}")
                else:
                    task["steady"] = None
                if task["phase"] == "settle" and t - task["since"] > se["timeout"]:
                    task["error"] = True
                    task["phase"] = "stopped"
                    self.message = (f"task {task['id']}: not steady after {se['timeout']:g} s (within "
                                    f"{err * 1e3:.2f} mrad of the initial state, {speed:.4f} rad/s): stopped")
        if task["phase"] == "replay":
            tr = t - task["t0"]
            q, dq, ddq, ff_task = sample(task, tr)
            self.q, self.v, self.a = q, dq, ddq
            a = ddq
            if tr >= task["t"][-1]:  # the last waypoint: held there, the teleop controller goes on from it
                self.q, self.v, self.a = task["q"][-1].copy(), np.zeros_like(q), np.zeros_like(q)
                a = self.a
                self.goal = self.q.copy()
                self.target = {"joints": self.goal.copy(), "path": "joint", "frame": self.tip, "R": None}
                task["phase"] = "done"
            if task["feedforward"]:
                tau = self.kin(self.tip).inverse_dynamics(self.q, self.v, a)
            if ff_task is not None:
                tau = ff_task if tau is None else tau + ff_task
            kp = task["kp"] if task["kp"] is not None else kp
            kd = task["kd"] if task["kd"] is not None else kd
        if tau is None and self.c.feedforward:
            tau = self.kin(self.tip).inverse_dynamics(self.q, self.v, a)
        cmd = {"q": self.q.copy(), "dq": self.v.copy(), "tau_ff": tau, "kp": kp, "kd": kd}
        phase = task["phase"]
        if phase in ("approach", "settle", "replay") or (phase == "done" and task["t0"] is not None):
            tr = float(t - task["t0"]) if task["t0"] is not None else float("nan")
            self.rec.write(task["id"], t, tr, "replay" if phase == "done" else phase, self.meas, cmd,
                           self._extra(task["id"]))
            task["samples"] += 1
        tid = task["id"]
        if phase in ("approach", "settle", "replay"):
            prog = 0.0 if task["t0"] is None else min((t - task["t0"]) / max(float(task["t"][-1]), 1e-9), 1.0)
            self.board.update(tid, phase=phase, progress=round(prog, 3), message=self.message)
        elif phase == "done":
            self.message = f"task {tid}: done, {task['samples']} samples"
            self.board.update(tid, phase="done", progress=1.0)
            self._end_control("done", self.message)
        elif phase == "stopped" and task.get("error"):
            self._end_control("error", self.message)
        return cmd, phase

    def _teleop(self) -> bool:
        return self.control is not None and self.control["kind"] == "teleop"

    def _take_pose(self, f) -> None:
        meta = f.layout.meta or {}
        names = list(f.layout.names)
        vals = dict(zip(names, np.asarray(f["values"], float).ravel()))
        frame = str(meta.get("frame") or self.tip)
        key = (frame, meta.get("orientation"), meta.get("path"),
               tuple(np.round([vals.get(n, np.nan) for n in names], 9)))
        if key == self._last_key:  # the same target again (a sender repeats it for controllers that start later)
            return
        self._last_key = key
        if not self._teleop():
            self.message = "pose target ignored: no teleop task running (start one)"
            return
        try:
            pos = np.array([vals["x"], vals["y"], vals["z"]])
            R = None if meta.get("orientation") == "position" else quat_matrix(vals["qw"], vals["qx"], vals["qy"],
                                                                              vals["qz"])
            if self.set_target(pos, R, frame, meta.get("path")):
                self._last_jkey = None  # the same joint target again is a new one now
        except (KeyError, ValueError) as e:
            self.message = f"target refused: {e}"
            self.log(f"[teleop] {self.message}")

    def _take_joints(self, f) -> None:
        q = self._order.take(f, "q")
        key = tuple(np.round(q, 9))
        if key == self._last_jkey:
            return
        self._last_jkey = key
        if not self._teleop():
            self.message = "joint target ignored: no teleop task running (start one)"
            return
        if self.set_joint_target(q):
            self._last_key = None

    def set_joint_target(self, q) -> bool:
        """The joints to q (clipped to their ranges), in joint space."""
        q = np.asarray(q, float)
        if q.shape != (len(self.cfg.robot.joints),) or not np.all(np.isfinite(q)):
            self.message = "joint target refused: one finite angle per joint"
            return False
        kin = self.kin(self.tip)
        self.goal = np.clip(q, kin.lower, kin.upper)
        self.target = {"joints": self.goal.copy(), "path": "joint", "frame": self.tip, "R": None}
        self.cart = None
        self.targets += 1
        self.message = "" if np.array_equal(self.goal, q) else "joint target clipped to the joints' ranges"
        return True

    def set_target(self, pos, R=None, frame: str | None = None, path: str | None = None) -> bool:
        """A new pose target (the base frame), reached by `path` (joint or line; None: the config's). True when it is
        reachable; else refused, the goal kept."""
        frame = frame or self.tip
        path = path or self.default_path
        if path not in self.paths:
            self.message = f"target refused: path {path} ({', '.join(self.paths)})"
            return False
        seed = self.q if self.q is not None else np.asarray(self.cfg.robot.initial, float)
        try:
            kin = self.kin(frame)
            goal, _, _ = kin.ik(np.asarray(pos, float), R, q0=self.goal if self.goal is not None else seed)
        except ValueError as e:
            self.message = f"unreachable: {e}"
            if R is not None:  # the position alone? then it is the orientation the joints cannot turn to: say so
                try:
                    kin.ik(np.asarray(pos, float), None, q0=self.goal if self.goal is not None else seed)
                    self.message += ("; the position alone is reachable: the tool cannot point that way there "
                                     "(turn the target, or follow the position only)")
                except ValueError:
                    pass
            return False
        new_frame = self.target is None or self.target["frame"] != frame or "joints" in self.target
        self.goal = goal
        self.target = {"pos": np.asarray(pos, float), "R": R, "frame": frame, "path": path}
        self.message = ""
        if path == "line" and self.q is not None:
            if new_frame or self.cart is None:
                self._start_line(kin)
            self._plan_line(kin)
        else:
            self.cart = None
        if path in self.plugins:
            self._plugin_pending = self.q is None
            if self.q is not None and not self._start_plugin():
                return False
        self.targets += 1
        return True

    def _start_plugin(self) -> bool:
        tg = self.target
        try:
            self.plugins[tg["path"]].start(self.q.copy(), self.v.copy(), self.a.copy(),
                                           {"pos": tg["pos"], "R": tg["R"], "frame": tg["frame"]})
        except Exception as e:  # noqa: BLE001  (your code: said, the arm held)
            self.message = f"planner {tg['path']}: {type(e).__name__}: {e}"
            self.log(f"[teleop] {self.message}")
            self.goal = self.q.copy()
            self.target = {"joints": self.goal.copy(), "path": "joint", "frame": self.tip, "R": None}
            return False
        return True

    def _step_plugin(self, dt: float) -> np.ndarray:
        pl = self.plugins[self.target["path"]]
        try:
            q, v, a = (np.asarray(x, float) for x in pl.step(dt))
            if q.shape != self.q.shape or v.shape != self.q.shape or a.shape != self.q.shape \
                    or not (np.all(np.isfinite(q)) and np.all(np.isfinite(v)) and np.all(np.isfinite(a))):
                raise ValueError(f"step returned shapes {q.shape}, {v.shape}, {a.shape} or not finite values")
        except Exception as e:  # noqa: BLE001
            self.message = f"planner {self.target['path']}: {type(e).__name__}: {e}"
            self.log(f"[teleop] {self.message}")
            self.goal = self.q.copy()
            self.target = {"joints": self.goal.copy(), "path": "joint", "frame": self.tip, "R": None}
            self.v, self.a = np.zeros_like(self.q), np.zeros_like(self.q)
            return self.a
        kin = self.kin(self.tip)
        self.q, self.v, self.a = np.clip(q, kin.lower, kin.upper), v, a
        return a

    # ---- the line ---------------------------------------------------------------------------------------------------
    def _start_line(self, kin: Kinematics) -> None:
        """The line's reference from where the joints are commanded now, moving as they move."""
        p, R = kin.tip_pose(self.q)
        Jm = kin.jacobian(self.q)
        tw, ta = Jm @ self.v, Jm @ self.a  # (the J-dot v part of the acceleration left out: a step's worth)
        self.cart = {"p": p, "vp": tw[:3].copy(), "ap": ta[:3].copy(), "R": R, "R0": R.copy(), "r": np.zeros(3),
                     "vr": tw[3:].copy(), "ar": ta[3:].copy(), "rg": np.zeros(3), "goal_R": R.copy(), "k": 1.0,
                     "w_est": tw[3:].copy(), "al_est": ta[3:].copy()}

    def _plan_line(self, kin: Kinematics) -> None:
        """The limits of each axis for the target: the rotation re-anchored where the reference is now (its speed and
        acceleration carried over), translation and rotation finishing together, the look-ahead's time scale."""
        c, tg, pin, cc = self.cart, self.target, self._pin(), self.c
        free = tg["R"] is None
        c["R0"], c["r"] = c["R"].copy(), np.zeros(3)
        c["vr"], c["ar"] = (np.zeros(3), np.zeros(3)) if free else (c["w_est"].copy(), c["al_est"].copy())
        c["goal_R"] = c["R"].copy() if free else np.asarray(tg["R"], float)
        rg = np.zeros(3) if free else pin.log3(c["goal_R"] @ c["R0"].T)
        c["rg"] = np.where(np.abs(rg) < 1e-12, 0.0, rg)  # log3's noise (1e-20) on the axes the turn does not use
        d_lin, d_ang = tg["pos"] - c["p"], c["rg"]
        L, th = float(np.linalg.norm(d_lin)), float(np.linalg.norm(d_ang))
        L, th = (L if L > 1e-9 else 0.0), (th if th > 1e-9 else 0.0)
        t_lin = move_time_jerk(L, cc.max_lin_speed, cc.max_lin_acc, cc.max_lin_jerk)
        t_ang = move_time_jerk(th, cc.max_ang_speed, cc.max_ang_acc, cc.max_ang_jerk)
        T = max(t_lin, t_ang)
        k_lin = t_lin / T if T > 0 and t_lin > 0 else 1.0
        k_ang = t_ang / T if T > 0 and t_ang > 0 else 1.0
        k = self._line_time_scale(kin, c["p"], c["R0"], tg["pos"], c["goal_R"], L, th, k_lin, k_ang)
        c["k"] = k

        def moving(v, a):
            return (np.abs(v) > 1e-9) | (np.abs(a) > 1e-9)

        c["lim_p"] = _axis_limits(d_lin, moving(c["vp"], c["ap"]), cc.max_lin_speed, cc.max_lin_acc, cc.max_lin_jerk,
                                  k * k_lin)
        c["lim_r"] = _axis_limits(d_ang, moving(c["vr"], c["ar"]), cc.max_ang_speed, cc.max_ang_acc, cc.max_ang_jerk,
                                  k * k_ang)

    def _line_time_scale(self, kin: Kinematics, p0, R0, p1, R1, L: float, th: float, k_lin: float, k_ang: float,
                         n: int = 12) -> float:
        """A look-ahead: the joints along the line (n poses, IK in a chain from the joints commanded), their first,
        second and third derivatives along it (q1, q2, q3, by s from 0 to 1), and the time scale k <= 1 that keeps
        every joint within max_speed, max_acc and max_jerk for the whole move, braking at the end included. With the
        line's s-speed S, s-acceleration Sa and s-jerk Sj at most: |q1| S k <= V, (|q1| Sa + |q2| S^2) k^2 <= A and
        (|q1| Sj + 3 |q2| S Sa + |q3| S^3) k^3 <= J."""
        c = self.c
        S = Sa = Sj = 0.0
        for d, k_, V, A, J in ((L, k_lin, c.max_lin_speed, c.max_lin_acc, c.max_lin_jerk),
                               (th, k_ang, c.max_ang_speed, c.max_ang_acc, c.max_ang_jerk)):
            if d > 0:
                vp, ap = move_peaks(d, V * k_, A * k_ * k_, J * k_ ** 3)
                S, Sa, Sj = max(S, vp / d), max(Sa, ap / d), max(Sj, J * k_ ** 3 / d)
        if S == 0.0:
            return 1.0
        pin = kin.pin
        rot = pin.log3(R1 @ R0.T)
        free = self.target["R"] is None
        q, Q = self.q.copy(), []
        for si in np.linspace(0.0, 1.0, n):
            p, R = p0 + si * (p1 - p0), pin.exp3(si * rot) @ R0
            for _ in range(3):
                pc, Rc = kin.tip_pose(q)
                Jm = kin.jacobian(q)
                err = p - pc if free else np.concatenate([p - pc, pin.log3(R @ Rc.T)])
                Jm = Jm[:3] if free else Jm
                q = q + Jm.T @ np.linalg.solve(Jm @ Jm.T + 1e-6 * np.eye(len(err)), err)
            Q.append(q.copy())
        Q, ds = np.array(Q), 1.0 / (n - 1)
        q1 = np.max(np.abs(np.diff(Q, axis=0)), axis=0) / ds
        q2 = np.max(np.abs(np.diff(Q, 2, axis=0)), axis=0) / ds ** 2
        q3 = np.max(np.abs(np.diff(Q, 3, axis=0)), axis=0) / ds ** 3
        k = 1.0
        with np.errstate(divide="ignore", invalid="ignore"):
            for need, lim, power in ((q1 * S, c.max_speed, 1.0), (q1 * Sa + q2 * S * S, c.max_acc, 2.0),
                                     (q1 * Sj + 3 * q2 * S * Sa + q3 * S ** 3, c.max_jerk, 3.0)):
                ks = np.where(need > 0, (lim / np.where(need > 0, need, 1.0)) ** (1.0 / power), np.inf)
                k = min(k, float(np.min(ks)))
        return max(k, 1e-3)

    def _step_line(self, dt: float) -> np.ndarray:
        """The reference one step along the line (and the turn), then the joints after it."""
        kin, c, pin = self.kin(self.target["frame"]), self.cart, self._pin()
        if dt <= 0:
            return np.zeros_like(self.q)
        free = self.target["R"] is None
        p, vp, ap = track_jerk(c["p"], c["vp"], c["ap"], self.target["pos"], dt, *c["lim_p"])
        if free:
            r, vr, ar = c["r"], c["vr"], c["ar"]
        else:
            r, vr, ar = track_jerk(c["r"], c["vr"], c["ar"], c["rg"], dt, *c["lim_r"])
        R = c["goal_R"].copy() if (not free and np.array_equal(r, c["rg"])) else pin.exp3(r) @ c["R0"]
        # the joints for the reference: damped least squares, two Newton steps from the joints commanded; with the
        # orientation free, on the position alone (a frame with fewer than six joints above it can still follow)
        q = self.q.copy()
        for _ in range(2):
            pc, Rc = kin.tip_pose(q)
            Jm = kin.jacobian(q)
            err = p - pc if free else np.concatenate([p - pc, pin.log3(R @ Rc.T)])
            Jm = Jm[:3] if free else Jm
            q = q + Jm.T @ np.linalg.solve(Jm @ Jm.T + 1e-6 * np.eye(len(err)), err)
        pc, Rc = kin.tip_pose(q)
        self.limited = ""
        reset = False
        if free:  # the orientation is whatever the joints give: the reference takes it, no turn to make
            R = Rc
            c["goal_R"], c["R0"] = Rc.copy(), Rc.copy()
        off_p = float(np.linalg.norm(p - pc))
        off_r = 0.0 if free else float(np.linalg.norm(pin.log3(R @ Rc.T)))
        if off_p > 5e-4 or off_r > 5e-3:  # the joints cannot follow: the reference back to where they are, said
            reset = True
            self.limited = (f"off the line: {self.target['frame']} cannot follow it here (a singularity, or out of its "
                            "reach); the joint planner can still get there")
        s = step_scale((q - self.q) / dt, self.v, self.a, dt, self.c.max_speed, self.c.max_acc, self.c.max_jerk)
        if s < 1.0:  # a joint too fast or too hard: the step shortened as a whole (the reference with it: the line)
            q = self.q + (q - self.q) * s
            vp, ap, vr, ar = vp * s, ap * s, vr * s, ar * s
            reset = True
            self.limited = self.limited or "slowed: a joint at max_speed, max_acc or max_jerk"
        q_lim = np.clip(q, kin.lower, kin.upper)
        if np.any(q_lim != q):
            names = [n for n, x, y in zip(self.cfg.robot.joints, q_lim, q) if x != y]
            q = q_lim
            vp, ap, vr, ar = np.zeros(3), np.zeros(3), np.zeros(3), np.zeros(3)
            reset = True
            self.limited = f"stopped at a joint limit ({', '.join(names)}): the line goes on beyond it"
        if reset:  # the reference where the joints are
            p, R = kin.tip_pose(q)
            r = np.zeros(3) if free else pin.log3(R @ c["R0"].T)
        w_est = pin.log3(R @ c["R"].T) / dt
        c.update(p=p, vp=vp, ap=ap, r=r, vr=vr, ar=ar, R=R, al_est=(w_est - c["w_est"]) / dt, w_est=w_est)
        v_new = (q - self.q) / dt
        a = (v_new - self.v) / dt
        self.q, self.v, self.a = q, v_new, a
        return a

    def _line_done(self, tol: float = 1e-9) -> bool:
        c, tg = self.cart, self.target
        free = tg["R"] is None
        at_r = free or float(np.max(np.abs(c["r"] - c["rg"]))) < 1e-12
        rest = all(float(np.max(np.abs(c[x]))) < tol for x in ("vp", "ap")) and (
            free or all(float(np.max(np.abs(c[x]))) < tol for x in ("vr", "ar")))
        return bool(np.array_equal(c["p"], tg["pos"]) and at_r and rest)

    # ---- each step --------------------------------------------------------------------------------------------------
    def _step_joint(self, dt: float) -> np.ndarray:
        self.q, self.v, self.a = track_jerk(self.q, self.v, self.a, self.goal, dt, self.c.max_speed, self.c.max_acc,
                                            self.c.max_jerk)
        return self.a

    def step(self, t: float, q_measured) -> tuple[dict, dict]:
        """(command {q, dq, tau_ff, kp, kd}, status {command, phase, state, message}) at the robot's time t."""
        if self.q is None:
            self.q = np.asarray(q_measured, float).copy()
            self.v = np.zeros_like(self.q)
            self.a = np.zeros_like(self.q)
        self.t = float(t) if self.t is None else self.t
        dt = min(max(float(t) - self.t, 0.0), 0.05)
        self.t = float(t)
        self._read_targets()
        self._check_pending()
        kind = None if self.control is None else self.control["kind"]
        if kind == "replay" and self._task_running():
            cmd, phase = self._step_task(float(t), dt)
            out = {"command": COMMANDS.index("replay"), "phase": phase,
                   "state": "error" if self.task.get("error") else "running", "message": self.message}
        elif kind == "teleop":
            cmd, out = self._step_teleop(dt)
            out["command"] = COMMANDS.index("teleop")
        elif kind == "forward":
            cmd, out = self._step_forward(dt)
        else:  # hold, home, or no task: the joints to the goal (where the arm was, or home)
            if self.goal is None:
                self._hold_here()
            a = self._step_joint(dt)
            at = np.array_equal(self.goal, self.q) and not np.any(self.v) and not np.any(self.a)
            if kind == "home" and at:
                self._end_control("done", "at the home pose")
                kind = None
            tau = self.kin(self.tip).inverse_dynamics(self.q, self.v, a) if self.c.feedforward else None
            cmd = {"q": self.q.copy(), "dq": self.v.copy(), "tau_ff": tau, "kp": self.c.kp, "kd": self.c.kd}
            out = {"command": COMMANDS.index(kind or "idle"), "phase": "hold" if at else "move", "state": "running",
                   "message": self.message}
            if kind is not None:
                self.board.update(self.control["id"], phase=out["phase"])
        if self.comp.active and kind in ("teleop", "hold", None) and self.meas is not None:
            try:
                kp0, kd0 = self._base_gains()
                cmd = self.comp.apply(cmd, float(t), self.meas.q, self.meas.dq, self.kin(self.tip), kp0, kd0,
                                      tau=self.meas.tau, dt=dt)
            except Exception as e:  # noqa: BLE001  (your law's mistake: said, position control again)
                self.message = f"control law {self.comp.mode}: {type(e).__name__}: {e}"
                self.log(f"[teleop] {self.message}")
                self._end_compliance("error", self.message)
                cmd = {**cmd, "q": self.q.copy(), "dq": self.v.copy()}
                if cmd.get("tau_ff") is not None:
                    cmd["tau_ff"] = self.kin(self.tip).inverse_dynamics(self.q, self.v, np.zeros_like(self.q))
            if self.comp_task is not None and time.monotonic() - self._comp_sent > 0.1:
                self._comp_sent = time.monotonic()
                self.board.update(self.comp_task, message=self._comp_message(), result={**self.comp.info})
        cmd = self._friction_comp(cmd, dt, self.comp.active and kind in ("teleop", "hold", None))
        self._step_records(float(t), cmd)
        if self.control is not None and self.control["kind"] == "teleop":
            self.board.update(self.control["id"], phase=out["phase"], message=out["message"] or "following targets")
        self.board.publish(float(t))
        return cmd, out

    FRICTION_V = 0.01   # rad/s: the friction feed-forward's smooth sign (tanh(v / FRICTION_V)), no chatter about zero
    FRICTION_KI = 5.0   # 1/s: the integrator's gain at rest, a multiple of kp (N m per rad per s)

    def _friction_comp(self, cmd: dict, dt: float, compliant: bool) -> dict:
        """The drives' dry friction and viscous damping (the actuator's) compensated, so the arm meets its target instead of stopping
        anywhere within friction / kp of it, and follows its plan instead of lagging it:
          moving (the plan's speed): friction sign(dq*) + damping dq* fed forward, and the rotors' inertia (armature ddq*: the
                   reflected rotor inertia the URDF, and so the RNEA feed-forward, does not have)
          at rest: an integrator on the joint's error, capped at the joint's static friction (it cannot push harder than the friction it
                   overcomes: no hunting), reset as the next move starts
          a compliance mode (impedance, force, your law): friction sign(dq) from the measured speed only, so a pushed tool moves as
                   if there were none; no integrator, which would stiffen the arm against the give the mode is for
        controller.friction_comp false, no friction in the actuator or no state yet: the command as it is."""
        f, b = self._fric, self._damp
        if not self.c.friction_comp or self.meas is None or not (np.any(self._stick > 0) or np.any(b > 0) or np.any(self._arm > 0)):
            return cmd
        tau = np.zeros_like(self._fi) if cmd.get("tau_ff") is None else np.asarray(cmd["tau_ff"], float).copy()
        if compliant:
            dq = np.asarray(self.meas.dq, float)
            if np.all(np.isfinite(dq)):
                tau = tau + f * np.tanh(dq / self.FRICTION_V)
            self._fi[:] = 0.0
        else:
            vd = np.asarray(cmd["dq"], float)
            moving = np.abs(vd) > 1e-4
            tau = tau + f * np.tanh(vd / self.FRICTION_V) + b * vd
            if self.a is not None and np.all(np.isfinite(self.a)) and cmd.get("tau_ff") is not None:
                tau = tau + self._arm * np.asarray(self.a, float)   # (with the RNEA feed-forward: its inertia, the rotors' added)
            e = np.asarray(cmd["q"], float) - np.asarray(self.meas.q, float)
            kp = np.asarray(cmd.get("kp") if cmd.get("kp") is not None and np.all(np.isfinite(cmd["kp"])) else self._base_gains()[0], float)
            if np.all(np.isfinite(e)):
                self._fi = np.where(moving, 0.0, np.clip(self._fi + self.FRICTION_KI * kp * e * dt, -self._stick, self._stick))
            tau = tau + self._fi
        return {**cmd, "tau_ff": tau}

    def _step_forward(self, dt: float):
        """A forward task's step: the frame through the guard (control/forward.py); the command kept as the arm's
        (another task then starts from it)."""
        q, dq, tau, kp, kd, phase = self.forward.step(self.q, dt)
        h = max(dt, 1.0 / self.c.rate)
        self.a = (dq - self.v) / h
        self.q, self.v = q, dq
        if not np.all(np.isfinite(tau)):
            ff = self.kin(self.tip).inverse_dynamics(q, dq, np.zeros_like(q)) if self.c.feedforward else np.zeros_like(q)
            tau = np.where(np.isfinite(tau), tau, ff)
        fill = lambda a, d: np.where(np.isfinite(a), a, d) if d is not None else a  # noqa: E731
        cmd = {"q": q.copy(), "dq": dq.copy(), "tau_ff": tau, "kp": fill(kp, self.c.kp), "kd": fill(kd, self.c.kd)}
        msg = self.forward.message()
        self.board.update(self.control["id"], phase=phase, message=msg)
        return cmd, {"command": COMMANDS.index("forward"), "phase": phase, "state": "running", "message": msg}

    def _step_teleop(self, dt: float):
        if self._plugin_pending and self.target is not None and self.target["path"] in self.plugins:
            self._plugin_pending = False
            self._start_plugin()
        a = np.zeros_like(self.q)
        line = self.target is not None and self.target["path"] == "line"
        if line and self.cart is None:  # a line target before the first state
            kin = self.kin(self.target["frame"])
            self._start_line(kin)
            self._plan_line(kin)
        plugin = self.target is not None and self.target["path"] in self.plugins
        if self.goal is not None:
            a = self._step_line(dt) if line else self._step_plugin(dt) if plugin else self._step_joint(dt)
        plugin = self.target is not None and self.target["path"] in self.plugins  # (a failure falls back to joint)
        if self.goal is None:
            phase = "wait"
        elif plugin:
            phase = "hold" if self.plugins[self.target["path"]].done else "move"
        elif line:
            phase = "hold" if self._line_done() and float(np.max(np.abs(self.v))) < 1e-6 else "move"
        elif np.array_equal(self.goal, self.q) and not np.any(self.v) and not np.any(self.a):
            phase = "hold"
        else:
            phase = "move"
        tau = self.kin(self.tip).inverse_dynamics(self.q, self.v, a) if self.c.feedforward else None
        cmd = {"q": self.q.copy(), "dq": self.v.copy(), "tau_ff": tau, "kp": self.c.kp, "kd": self.c.kd}
        msg = self.message or (self.limited if line else "")
        if plugin and not msg:
            msg = getattr(self.plugins[self.target["path"]], "message", "") or ""
        return cmd, {"phase": phase, "state": "running", "message": msg}
