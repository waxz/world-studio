"""Tasks: what a robot's nodes are asked to do, and what they say back.

A request (linkmsg TaskRequest, on link.request) starts or stops a task: its id, its kind, its params. Every node reads
the request topic and serves the kinds it knows; each node publishes its task table (TaskStatus, on
{link.tasks}_{node}): every task's state, phase, message, progress and result.

    kind      node        exclusive  params
    hold      controller  yes        -                       the arm to rest, held there (also: no exclusive task)
    home      controller  yes        q (default controller.home, else robot.initial)    the joints there, then done
    teleop    controller  yes        frame, path             pose and joint targets followed, until stopped
    replay    controller  yes        settle, feedforward, kp, kd; the waypoints on link.task (TrajectoryPoint)
    forward   controller  yes        timeout, max_speed, margin; joint commands of your own on link.forward
                                     (JointCommand), checked and passed on (control/forward.py), until stopped
    record    controller  no         duration (s; none: until stopped)    RecordSample every control step
    compliance controller no         mode (position, joint, cartesian_impedance, force), update, stiffness, damping, wrench, axes, ...
                                     the end-effector's control mode (control/compliance.py); stopping it: position control
    disturb   runner      no         link, force [N], torque [N m] (profile: step, smooth, sine, sine_pos with freq [Hz]; frame: world, the default, a fixed direction like a weight;
                                     or link, the link's own axes, turning with it), at the link's centre of mass,
                                     duration (s; none: until stopped), ramp (s);
                                     contact {k, m, loss, press, speed, gap}: not a planned push but a soft body touching the arm, its force from the
                                     depth at every step; force is then only its direction (robotnode/contact.py);
                                     rate (N/s): a push steered while it runs: the force goes to `force` at this rate, and to the force of each
                                     later request {update: its id, force, rate}; release (rad): it ends when a joint turned this far (moved: this far
                                     counts as let go, 0.001); float: the drives off meanwhile, the arm's weight carried; known: the controller carries
                                     the push, as a load it was told of, within the drives' torque (both MuJoCo); friction
                                     (N m per joint, MuJoCo): the drives' dry friction while it runs, for a design that states none

Exclusive tasks drive the arm: one at a time; a new one stops the one running (preempted). The others run beside
them. Stopping an exclusive task brings the arm to rest as quickly as its limits allow, and holds it there.

States: pending (waiting for something: a replay's waypoints), running, done, stopped, error.

    client = TaskClient(cfg)                         # (bus=... in one process)
    tid = client.start("home")
    tid = client.start("disturb", link="tool0", force=[0, 0, -20], duration=1.0)
    tid = client.start_replay(t, q, settle={"hold": 0.5})
    client.stop(tid)
"""

from __future__ import annotations

import itertools
import time

import numpy as np

KINDS = {
    "hold": {"node": "controller", "exclusive": True},
    "home": {"node": "controller", "exclusive": True},
    "teleop": {"node": "controller", "exclusive": True},
    "replay": {"node": "controller", "exclusive": True},
    "forward": {"node": "controller", "exclusive": True},
    "record": {"node": "controller", "exclusive": False},
    # compliance (the controller): the end-effector's control mode beside the teleop or hold task: mode position | joint |
    # cartesian_impedance | force and its settings (control/compliance.py); update: change the running one in place
    "compliance": {"node": "controller", "exclusive": False},
    "disturb": {"node": "runner", "exclusive": False},
    # reset (the runner): the joints put back (q: radians in the encoder's angles, joints: which; none: the config's initial
    # pose, all of them), the speeds zero, a collision hold cleared. A simulation only: a real arm cannot be put anywhere.
    "reset": {"node": "runner", "exclusive": False},
}
STATES = ("pending", "running", "done", "stopped", "error")
START, STOP = 1, 2
TABLE = 30  # tasks a node's table keeps (the newest)


class RequestInbox:
    """The request topic: the requests that came, oldest first."""

    def __init__(self, cfg, bus=None, reader=None):
        from linkmsg import TaskRequest

        from robotnode.link import _reader

        self.reader = reader if reader is not None else _reader(cfg.link.request, TaskRequest, bus)

    def poll(self) -> list[dict]:
        out = []
        for f in self.reader.read():
            meta = f.layout.meta or {}
            out.append({"id": int(np.asarray(f["task"]).ravel()[0]),
                        "action": "start" if int(np.asarray(f["action"]).ravel()[0]) == START else "stop",
                        "kind": str(meta.get("kind") or ""), "params": dict(p) if isinstance(p := meta.get("params"), dict) else {},
                        "wall": f.wall})
        return out


class TaskBoard:
    """A node's task table, published on {link.tasks}_{node}: at once when a task starts or ends, at most ten times a
    second for progress and phases, and every second anyway."""

    def __init__(self, cfg, node: str, bus=None, writer=None):
        from linkmsg import TaskStatus

        from robotnode.link import _writer

        self.node = node
        self.tasks: dict[int, dict] = {}
        self.w = writer if writer is not None else _writer(f"{cfg.link.tasks}_{node}", TaskStatus, [],
                                                           {"node": node, "tasks": []}, bus)
        self._dirty = True
        self._urgent = True
        self._sent = 0.0
        self.perf: dict | None = None  # the node's loop's pace (robotnode/perf.py), when it has one: in the meta

    def set_perf(self, perf: dict | None) -> None:
        self.perf = perf
        self._dirty = True

    def add(self, req: dict, t: float, state: str = "running", message: str = "") -> dict:
        k = KINDS.get(req["kind"], {})
        task = {"id": req["id"], "kind": req["kind"], "exclusive": bool(k.get("exclusive", False)), "state": state,
                "phase": "", "message": message, "progress": None, "started": float(t), "ended": None,
                "result": {}, "params": req.get("params", {})}
        self.tasks[req["id"]] = task
        while len(self.tasks) > TABLE:
            self.tasks.pop(next(iter(self.tasks)))
        self._dirty = self._urgent = True
        return task

    def update(self, tid: int, **kw) -> None:
        task = self.tasks.get(tid)
        if task is None:
            return
        for k, v in kw.items():
            if task.get(k) != v:
                task[k] = v
                self._dirty = True

    def end(self, tid: int, t: float, state: str, message: str | None = None, **result) -> None:
        task = self.tasks.get(tid)
        if task is None or task["state"] in ("done", "stopped", "error"):
            return
        task.update(state=state, ended=float(t))
        if message is not None:
            task["message"] = message
        task["result"].update(result)
        self._dirty = self._urgent = True

    def refuse(self, req: dict, t: float, message: str) -> None:
        self.add(req, t, "error", message)
        self.tasks[req["id"]]["ended"] = float(t)

    def running(self, kind: str | None = None) -> list[dict]:
        return [x for x in self.tasks.values() if x["state"] in ("pending", "running") and (kind is None or
                                                                                           x["kind"] == kind)]

    def publish(self, t: float) -> None:
        now = time.monotonic()
        due = self._urgent or (self._dirty and now - self._sent >= 0.1) or now - self._sent >= 1.0
        if not due:
            return
        if self._dirty:
            table = [{k: v for k, v in x.items() if k != "params"} | {"params": _small(x["params"])}
                     for x in self.tasks.values()]
            self.w.set_layout(meta={"node": self.node, "tasks": table, **({"perf": self.perf} if self.perf else {})})
            self._dirty = self._urgent = False
        self.w.write(t=float(t), running=len(self.running()))
        self._sent = now


def _small(params: dict) -> dict:
    """A task's params for the table: long lists cut (a home pose stays; waypoints never come here)."""
    return {k: (v if not isinstance(v, list) or len(v) <= 12 else f"[{len(v)} values]") for k, v in params.items()}


_ids = itertools.count(int(time.time() * 10) % 10_000_000)


def new_id() -> int:
    return next(_ids) % 4_000_000_000


class TaskClient:
    """Asks a robot's nodes for tasks: start(kind, **params) -> id, stop(id); start_replay sends the waypoints first.
    One writer a topic: one client (the studio, or the CLI) at a time."""

    def __init__(self, cfg, bus=None):
        from linkmsg import TaskRequest

        from robotnode.link import _writer

        self.cfg, self.bus = cfg, bus
        self.w = _writer(cfg.link.request, TaskRequest, [], {"kind": "", "params": {}}, bus)
        self.task_w = None

    def _send(self, tid: int, action: int, kind: str, params: dict) -> None:
        self.w.set_layout(meta={"kind": kind, "params": params})
        self.w.write(t=time.time(), task=int(tid), action=action)

    def start(self, kind: str, tid: int | None = None, **params) -> int:
        if kind not in KINDS:
            raise ValueError(f"task kind {kind}: {', '.join(KINDS)}")
        tid = new_id() if tid is None else int(tid)
        self._send(tid, START, kind, {k: (v.tolist() if isinstance(v, np.ndarray) else v) for k, v in params.items()})
        return tid

    def stop(self, tid: int) -> None:
        self._send(int(tid), STOP, "", {})

    def start_replay(self, t, q, tid: int | None = None, initial=None, settle: dict | None = None,
                     feedforward: bool = True, kp=None, kd=None, dq=None, tau_ff=None, **params) -> int:
        """The waypoints, then the request; params go with it (name, design: what made the waypoints, kept with the
        recording; channels: what it records)."""
        from robotnode.control.task import send_task, task_writer

        tid = new_id() if tid is None else int(tid)
        if self.task_w is None:
            self.task_w = task_writer(self.cfg, self.bus)
        send_task(self.task_w, tid, t, q, dq=dq, tau_ff=tau_ff, initial=initial, settle=settle,
                  feedforward=feedforward, kp=kp, kd=kd)
        return self.start("replay", tid, settle=dict(settle or {}), feedforward=bool(feedforward), **params)

    def close(self) -> None:
        for w in (self.w, self.task_w):
            if w is not None:
                w.close()


def stop_point(q, v, a, J: float, A: float):
    """Where each joint comes to rest braking as hard as J and A allow from (q, v, a)."""
    from robotnode.control.scurve import stop_offset

    q, v, a = (np.asarray(x, float) for x in (q, v, a))
    d = np.array([stop_offset(vi, ai, J, A) if vi >= 0 else -stop_offset(-vi, -ai, J, A) for vi, ai in zip(v, a)])
    return q + d
