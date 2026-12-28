"""Replay tasks for the teleop controller: a joint trajectory with timestamps that another program sends (link.task,
TrajectoryPoint: one waypoint a message, the task's header in the layout's meta; worldstudio's Replay tab), run as:

  approach  the joints to the task's initial state on the joint S-curve (controller.max_speed / _acc / _jerk)
  settle    held there until steady: every joint within settle.tol_q of it and slower than settle.tol_dq for
            settle.hold s (measured); not steady after settle.timeout s: the task stops (an error, said)
  replay    the waypoints commanded at the robot's time since the replay began: q and dq interpolated (dq from the
            angles where the task has none), the feed-forward torque the motion needs (RNEA, when feedforward) plus the
            task's own; the task's kp, kd (else the controller's)
  done      held at the last waypoint; the teleop controller goes on from there

Every control step of a task (all phases) goes out on link.record (RecordSample): the measured angle, speed and torque
(NaN where the robot has no torque sensor) beside the command; and, as the task's channels say, on the same topic's
`_signals` twin (RecordSignals) the target (the teleop pose target, the joints the controller goes to) and the robot's
sensors (link.sensors). With controller.record_dir set the recording is also saved there (npz, with the design of a
replay and the channels). A pose or joint target that comes after the task stops it (the newer wins).

The task arrives once: every waypoint, index of count, on a topic that keeps TASK_CAPACITY messages. RunStatus's
message says "task N: loaded" when all came (the sender resends until it sees it) or "task N: incomplete" otherwise.
"""

from __future__ import annotations

import time
from pathlib import Path

import numpy as np

TASK_PHASES = ["approach", "settle", "replay", "done", "stopped", "record"]
# what a recording can keep: the joints' feedback (position, velocity, torque), the command sent, the target the
# controller follows (pose target and the joints it needs), the robot's sensors
# gains: the command's other half (kp, kd per joint: with q*, dq*, tau_ff the whole MIT-style command, which a PD drive reads the
# same way) and the end-effector wrench of a compliance mode
CHANNELS = ("position", "velocity", "torque", "command", "target", "sensors", "gains")
FIELDS = {"position": ("q",), "velocity": ("dq",), "torque": ("tau",), "command": ("q_cmd", "dq_cmd", "tau_ff")}


def channels_from(x) -> tuple[str, ...]:
    """A task's channels (a list, or None: all), checked."""
    if x is None:
        return CHANNELS
    x = tuple(str(c) for c in x)
    bad = [c for c in x if c not in CHANNELS]
    if bad or not x:
        raise ValueError(f"channels: some of {', '.join(CHANNELS)} (not {', '.join(bad) or 'none'})")
    return x
SETTLE = {"tol_q": 0.002, "tol_dq": 0.01, "hold": 0.5, "timeout": 10.0}  # rad, rad/s, s, s


class TaskInbox:
    """The task topic: waypoints gathered by task id; a whole task handed over once."""

    def __init__(self, cfg, bus=None, reader=None):
        from linkmsg import TASK_CAPACITY, TrajectoryPoint

        from robotnode.link import _Order, _reader

        self.cfg = cfg
        self.reader = reader if reader is not None else _reader(cfg.link.task, TrajectoryPoint, bus,
                                                                **({} if bus is not None else {"capacity": TASK_CAPACITY}))
        self._order = _Order(cfg.link.link_names(cfg.robot.joints))
        self.parts: dict[int, dict] = {}
        self.done_ids: set[int] = set()
        self.note = ""  # "task N: incomplete": waypoints stopped coming (the sender resends it)

    def poll(self):
        """(task, wall) when a whole task came, else None."""
        frames = self.reader.read()
        whole = None
        for f in frames:
            tid = int(np.asarray(f["task"]).ravel()[0])
            if tid in self.done_ids:
                continue  # sent again: already taken
            n = int(np.asarray(f["count"]).ravel()[0])
            k = int(np.asarray(f["index"]).ravel()[0])
            if n < 2 or not 0 <= k < n:
                self.note = f"task {tid}: waypoint {k} of {n}: not one"
                continue
            o = self._order
            part = self.parts.setdefault(tid, {"meta": dict(f.layout.meta or {}), "count": n, "pts": {}, "wall": f.wall})
            part["pts"][k] = (float(f.t), o.take(f, "q"), o.take(f, "dq"), o.take(f, "tau_ff"))
            part["wall"], part["seen"] = f.wall, time.monotonic()
            if len(part["pts"]) == part["count"]:
                whole = (tid, part)
        now = time.monotonic()
        for tid in [k for k, p in self.parts.items() if now - p.get("seen", now) > 1.0]:
            p = self.parts.pop(tid)
            self.note = f"task {tid}: incomplete, {len(p['pts'])} of {p['count']} waypoints (send it again)"
        if whole is None:
            return None
        tid, part = whole
        del self.parts[tid]
        self.done_ids.add(tid)
        pts = [part["pts"][k] for k in range(part["count"])]
        return task_from(tid, part["meta"], pts, len(self.cfg.robot.joints)), part["wall"]


def task_from(tid: int, meta: dict, pts: list, n: int) -> dict:
    """A task from its header and waypoints [(t, q, dq, tau_ff)], checked."""
    t = np.array([p[0] for p in pts], float)
    q = np.array([p[1] for p in pts], float)
    if len(t) < 2 or np.any(np.diff(t) <= 0) or not np.all(np.isfinite(q)) or q.shape[1] != n:
        raise ValueError(f"task {tid}: at least two waypoints, times increasing, every angle finite")
    dq = np.array([p[2] for p in pts], float)
    if not np.all(np.isfinite(dq)):
        dq = np.gradient(q, t, axis=0)
    ff = np.array([p[3] for p in pts], float)
    ff = ff if np.all(np.isfinite(ff)) else None
    initial = np.asarray(meta.get("initial", q[0]), float)
    if initial.shape != (n,) or not np.all(np.isfinite(initial)):
        raise ValueError(f"task {tid}: initial needs {n} angles")
    if not np.all(np.isfinite(t)):
        raise ValueError(f"task {tid}: a time that is not a number")
    settle = {**SETTLE, **{k: float(v) for k, v in (meta.get("settle") or {}).items() if k in SETTLE}}
    vec = lambda x: None if x is None else np.broadcast_to(np.asarray(x, float), (n,)).copy()  # noqa: E731
    for key in ("kp", "kd"):
        g = vec(meta.get(key))
        if g is not None and not (np.all(np.isfinite(g)) and np.all(g >= 0)):
            raise ValueError(f"task {tid}: {key}: numbers of 0 or more")
    return {"id": tid, "t": t - t[0], "q": q, "dq": dq, "tau_ff": ff, "initial": initial, "settle": settle,
            "feedforward": bool(meta.get("feedforward", True)), "kp": vec(meta.get("kp")), "kd": vec(meta.get("kd")),
            "phase": "approach", "since": None, "steady": None, "t0": None, "samples": 0}


def sample(task: dict, tr: float):
    """q, dq, ddq at tr s into the replay (linear in q and dq; ddq the slope of dq)."""
    t, Q, DQ = task["t"], task["q"], task["dq"]
    tr = min(max(tr, 0.0), float(t[-1]))
    k = int(np.clip(np.searchsorted(t, tr, side="right") - 1, 0, len(t) - 2))
    h = t[k + 1] - t[k]
    s = (tr - t[k]) / h
    q = Q[k] + s * (Q[k + 1] - Q[k])
    dq = DQ[k] + s * (DQ[k + 1] - DQ[k])
    ddq = (DQ[k + 1] - DQ[k]) / h
    ff = None if task["tau_ff"] is None else task["tau_ff"][k] + s * (task["tau_ff"][k + 1] - task["tau_ff"][k])
    return q, dq, ddq, ff


def signal_names(cfg) -> list[str]:
    """RecordSignals' names: the pose target, the joints' goal, the sensors, then the command's gains (kp, kd per joint) and the wrench
    a compliance mode commands at the end-effector."""
    from linkmsg import POSE_NAMES

    return ([f"target.{x}" for x in POSE_NAMES] + [f"goal.{j}" for j in cfg.robot.joints] + cfg.sensor_channels()
            + [f"kp.{j}" for j in cfg.robot.joints] + [f"kd.{j}" for j in cfg.robot.joints]
            + [f"wrench.{a}" for a in ("x", "y", "z", "rx", "ry", "rz")])


class Recorder:
    """link.record: a RecordSample a control step of each recording task (replay, record), and RecordSignals on
    link.record + "_signals" when the task keeps the target or the sensors; their samples kept by task id for
    record_dir."""

    def __init__(self, cfg, bus=None):
        self.cfg, self.bus = cfg, bus
        self.names = signal_names(cfg)
        self.w = self.sw = None  # made when the first recording starts (a controller made claims no topic)
        self._fast_until = 0.0
        self.rows: dict[int, list] = {}   # kept for record_dir only (about 1.6 kB a step)
        self.counts: dict[int, int] = {}
        self.meta: dict[int, dict] = {}  # by task: channels, a replay's design

    def open(self) -> None:
        """The topics made now (the controller node does it when it starts)."""
        self._writers()

    def _writers(self) -> None:
        """Both topics, made at open() or at the first recording. A reader skips frames until a layout comes: for
        their first 2 s the writers send it every 50 ms (then once a second)."""
        if self.w is not None:
            return
        from linkmsg import RecordSample, RecordSignals

        from robotnode.link import _writer

        self.w = _writer(self.cfg.link.record, RecordSample, self.cfg.link.link_names(self.cfg.robot.joints),
                         {"phases": TASK_PHASES, "units": "rad"}, self.bus)
        self.sw = _writer(self.cfg.link.record + "_signals", RecordSignals, self.names,
                          {"units": "m, quaternion, rad; sensors: their own"}, self.bus)
        for w in (self.w, self.sw):
            w.layout_every = 0.05
        self._fast_until = time.monotonic() + 2.0

    def start(self, tid: int, channels=None, **meta) -> None:
        self.meta[int(tid)] = {"channels": list(channels_from(channels)), **meta}
        self._writers()

    def channels(self, tid: int) -> tuple[str, ...]:
        return tuple(self.meta.get(int(tid), {}).get("channels") or CHANNELS)

    def write(self, tid: int, t: float, tr: float, phase: str, meas, cmd, extra: dict | None = None) -> None:
        """A step: meas (the state), cmd (the command sent), extra {"target": 7 or None, "goal": n or None,
        "sensors": the sensors' values or None}; what the task's channels leave out is NaN."""
        self._writers()
        if self._fast_until and time.monotonic() > self._fast_until:
            from linkmsg.topic import LAYOUT_EVERY

            self.w.layout_every = self.sw.layout_every = LAYOUT_EVERY
            self._fast_until = 0.0
        ch = self.channels(tid)
        n = len(self.cfg.robot.joints)
        nan = np.full(n, np.nan)
        q, dq, tau = (nan, nan, nan) if meas is None else (meas.q, meas.dq, meas.tau)
        ff = cmd["tau_ff"] if cmd["tau_ff"] is not None else nan
        v = {"q": q, "dq": dq, "tau": tau, "q_cmd": cmd["q"], "dq_cmd": cmd["dq"], "tau_ff": ff}
        for c, fields in FIELDS.items():
            if c not in ch:
                for f in fields:
                    v[f] = nan
        self.w.write(t=t, tr=tr, task=int(tid), phase=TASK_PHASES.index(phase), **v)
        sig = None
        if "target" in ch or "sensors" in ch or "gains" in ch:
            extra = extra or {}
            sig = np.full(len(self.names), np.nan)
            if "target" in ch:
                if extra.get("target") is not None:
                    sig[:7] = extra["target"]
                if extra.get("goal") is not None:
                    sig[7:7 + n] = extra["goal"]
            ns = len(self.cfg.sensor_channels())
            if "sensors" in ch and extra.get("sensors") is not None:
                sig[7 + n:7 + n + ns] = extra["sensors"]
            if "gains" in ch:
                g = 7 + n + ns
                sig[g:g + n] = np.broadcast_to(np.asarray(cmd["kp"], float), (n,))
                sig[g + n:g + 2 * n] = np.broadcast_to(np.asarray(cmd["kd"], float), (n,))
                if extra.get("wrench") is not None:
                    sig[g + 2 * n:g + 2 * n + 6] = extra["wrench"]
            self.sw.write(t=t, task=int(tid), values=sig)
        self.counts[int(tid)] = self.counts.get(int(tid), 0) + 1
        if not self.cfg.controller.record_dir:   # nothing will be saved: a recording "until stopped" must not fill the memory
            return
        self.rows.setdefault(int(tid), []).append((t, tr, TASK_PHASES.index(phase), np.array(v["q"]), np.array(v["dq"]),
                                                   np.array(v["tau"]), np.array(v["q_cmd"]), np.array(v["dq_cmd"]),
                                                   np.array(v["tau_ff"]), sig))

    def count(self, tid: int) -> int:
        return self.counts.get(int(tid), 0)

    def save(self, tid: int, folder: str, base: Path | None, log=print) -> Path | None:
        import json

        rows = self.rows.pop(int(tid), [])
        self.counts.pop(int(tid), None)
        meta = self.meta.pop(int(tid), {})
        if not folder or not rows:
            return None
        d = Path(folder).expanduser()
        if not d.is_absolute() and base is not None:
            d = base / d
        d.mkdir(parents=True, exist_ok=True)
        path = d / f"{self.cfg.robot.name}_task{tid}_{time.strftime('%Y%m%d_%H%M%S')}.npz"
        cols = list(zip(*rows))
        extra = {}
        if any(x is not None for x in cols[9]):
            extra = {"signal_names": np.array(self.names),
                     "signals": np.array([x if x is not None else np.full(len(self.names), np.nan) for x in cols[9]])}
        np.savez(path, joints=np.array(self.cfg.robot.joints), phases=np.array(TASK_PHASES), t=np.array(cols[0]),
                 tr=np.array(cols[1]), phase=np.array(cols[2]), q=np.array(cols[3]), dq=np.array(cols[4]),
                 tau=np.array(cols[5]), q_cmd=np.array(cols[6]), dq_cmd=np.array(cols[7]), tau_ff=np.array(cols[8]),
                 meta=np.array(json.dumps(meta)), **extra)
        log(f"[task] {tid}: {len(rows)} samples saved in {path}")
        return path


def task_writer(cfg, bus=None):
    """A writer on link.task (the task topic's capacity)."""
    from linkmsg import TASK_CAPACITY, TrajectoryPoint

    from robotnode.link import _writer

    return _writer(cfg.link.task, TrajectoryPoint, cfg.link.link_names(cfg.robot.joints), {"task": 0}, bus,
                   **({} if bus is not None else {"capacity": TASK_CAPACITY}))


def send_task(w, tid: int, t, q, dq=None, tau_ff=None, initial=None, settle: dict | None = None,
              feedforward: bool = True, kp=None, kd=None, chunk: int = 500, pause: float = 0.02) -> int:
    """A task's waypoints on the task writer w, the header in the layout's meta; the number sent. The topic keeps
    TASK_CAPACITY messages and the controller reads it every control step (4 ms at 250 Hz): a long task goes in chunks
    of `chunk` with `pause` s between, so the ring never fills (the controller says "incomplete" if it still did)."""
    import time as _time

    t, q = np.asarray(t, float), np.asarray(q, float)
    n = len(t)
    nan = np.full(q.shape, np.nan)
    dq = nan if dq is None else np.asarray(dq, float)
    ff = nan if tau_ff is None else np.asarray(tau_ff, float)
    tolist = lambda x: None if x is None else np.asarray(x, float).tolist()  # noqa: E731
    meta = {"task": int(tid), "initial": tolist(q[0] if initial is None else initial), "settle": dict(settle or {}),
            "feedforward": bool(feedforward), "kp": tolist(kp), "kd": tolist(kd), "units": "rad"}
    w.set_layout(meta=meta)
    for k in range(n):
        if k and k % chunk == 0 and pause > 0:
            _time.sleep(pause)
        w.write(t=float(t[k]), index=k, count=n, task=int(tid), q=q[k], dq=dq[k], tau_ff=ff[k])
    return n
