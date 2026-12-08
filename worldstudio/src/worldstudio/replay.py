"""Replay tasks from the studio: design a joint trajectory (an initial state and, per joint, a generator or imported
waypoints), check it, send it to the robot's teleop controller (robotnode/control/task.py: to the initial state,
steady, replay, record), gather what it records and export it.

A design (JSON, from the Replay tab):

    {"robot": name, "duration": s, "rate": Hz (the waypoints sent; the controller interpolates between them),
     "taper": s (each generator faded in and out: the motion starts and ends at rest),
     "initial": [rad per joint],
     "joints": {name: {"kind": "hold" | "sine" | "chirp" | "square" | "triangle" | "keyframes",
                       "amp": rad, "freq": Hz, "f0": Hz, "f1": Hz, "phase": rad, "offset": rad, "rise": s,
                       "keys": [[t, rad], ...]}},
     "imported": {"t": [...], "q": [[rad per joint], ...]} or null (a CSV's waypoints, used instead of the generators),
     "settle": {"tol_q", "tol_dq", "hold", "timeout"}, "feedforward": bool}

Each joint: initial + offset + the generator (times the taper); keyframes are absolute angles, joined by smooth steps
(at rest at each key) from the initial state.
"""

from __future__ import annotations

import io
import json
import threading
import time

import numpy as np

KINDS = ("hold", "sine", "chirp", "square", "triangle", "keyframes")
MAX_WAYPOINTS = 200_000


def _smoothstep(x):
    x = np.clip(x, 0.0, 1.0)
    return x * x * x * (10 - 15 * x + 6 * x * x)  # quintic: zero speed and acceleration at both ends


def _taper(t, T, taper):
    if taper <= 0:
        return np.ones_like(t)
    return _smoothstep(t / taper) * _smoothstep((T - t) / taper)


def joint_signal(g: dict, t: np.ndarray, T: float, q0: float) -> np.ndarray:
    """One joint's angle over t from its generator g, starting from q0."""
    kind = g.get("kind", "hold")
    if kind not in KINDS:
        raise ValueError(f"generator {kind}: {', '.join(KINDS)}")
    amp, off, ph = float(g.get("amp", 0.0)), float(g.get("offset", 0.0)), float(g.get("phase", 0.0))
    if kind == "hold":
        return np.full_like(t, q0 + off)
    if kind == "keyframes":
        keys = sorted((float(a), float(b)) for a, b in (g.get("keys") or []))
        if not keys or keys[0][0] > 0:
            keys = [(0.0, q0)] + keys
        out = np.full_like(t, keys[-1][1])
        for (ta, va), (tb, vb) in zip(keys[:-1], keys[1:]):
            m = (t >= ta) & (t <= tb)
            out[m] = va + (vb - va) * _smoothstep((t[m] - ta) / max(tb - ta, 1e-9))
        out[t < keys[0][0]] = keys[0][1]
        return out
    if kind == "sine":
        s = np.sin(2 * np.pi * float(g.get("freq", 0.5)) * t + ph)
    elif kind == "chirp":  # the frequency from f0 to f1, linearly over the duration
        f0, f1 = float(g.get("f0", 0.1)), float(g.get("f1", 2.0))
        s = np.sin(2 * np.pi * (f0 * t + (f1 - f0) * t * t / (2 * max(T, 1e-9))) + ph)
    elif kind == "square":  # smoothed edges: `rise` s each
        f, rise = float(g.get("freq", 0.25)), max(float(g.get("rise", 0.2)), 1e-3)
        period = 1.0 / max(f, 1e-6)
        x = np.mod(t + ph / (2 * np.pi) * period, period)
        half = period / 2
        up = _smoothstep(x / rise) - _smoothstep((x - half) / rise)
        s = 2 * up - 1
    else:  # triangle
        f = float(g.get("freq", 0.25))
        s = 2 / np.pi * np.arcsin(np.sin(2 * np.pi * f * t + ph))
    return q0 + off + amp * s  # (faded in and out by generate)


def generate(design: dict, joints: list[str], q_now=None):
    """(t, q (n, joints), initial) from a design: generators, or its imported waypoints."""
    n = len(joints)
    initial = np.asarray(design.get("initial") if design.get("initial") is not None
                         else (q_now if q_now is not None else np.zeros(n)), float)
    if initial.shape != (n,):
        raise ValueError(f"initial: {n} angles")
    imp = design.get("imported")
    if imp:
        t = np.asarray(imp["t"], float)
        q = np.asarray(imp["q"], float)
        if q.shape != (len(t), n) or len(t) < 2:
            raise ValueError(f"imported: {len(t)} times and {q.shape} angles; {n} joints")
        if np.any(np.diff(t) <= 0):
            raise ValueError("imported: the times must increase")
        return t - t[0], q, initial
    T = float(design.get("duration", 5.0))
    rate = float(design.get("rate", 100.0))
    if not (0 < T <= 3600 and 1 <= rate <= 1000):
        raise ValueError("duration: 0 to 3600 s; rate: 1 to 1000 Hz")
    if T * rate > MAX_WAYPOINTS:
        raise ValueError(f"{T * rate:.0f} waypoints: at most {MAX_WAYPOINTS} (a lower rate: the controller "
                         "interpolates)")
    t = np.linspace(0.0, T, int(round(T * rate)) + 1)
    taper = float(design.get("taper", 0.5))
    gens = design.get("joints") or {}
    q = np.empty((len(t), n))
    for k, name in enumerate(joints):
        g = dict(gens.get(name) or {"kind": "hold"})
        s = joint_signal(g, t, T, initial[k])
        if g.get("kind", "hold") not in ("hold", "keyframes") and taper > 0:  # the motion part faded in and out
            base = initial[k] + float(g.get("offset", 0.0))
            s = base + (s - base) * _taper(t, T, taper)
        q[:, k] = s
    return t, q, initial


def check(t, q, initial, limits: dict, joints: list[str]) -> list[dict]:
    """What would go wrong: outside a joint's range, over its speed or acceleration limit, a jump from the initial
    state. [{"level": "error" | "warn", "joint", "message"}]."""
    out = []
    dq = np.gradient(q, t, axis=0)
    ddq = np.gradient(dq, t, axis=0)
    lo, hi = np.asarray(limits["lower"], float), np.asarray(limits["upper"], float)
    for k, name in enumerate(joints):
        if q[:, k].min() < lo[k] - 1e-9 or q[:, k].max() > hi[k] + 1e-9:
            out.append({"level": "error", "joint": name, "message": f"outside its range: {np.degrees(q[:, k].min()):.1f}"
                        f" … {np.degrees(q[:, k].max()):.1f}° (range {np.degrees(lo[k]):.1f} … {np.degrees(hi[k]):.1f}°)"})
        v = float(np.max(np.abs(dq[:, k])))
        if v > limits["max_speed"] * 1.0001:
            out.append({"level": "warn", "joint": name, "message": f"speed up to {v:.2f} rad/s: over max_speed "
                        f"{limits['max_speed']:g} (the robot is commanded so: the drives may not follow)"})
        acc = float(np.max(np.abs(ddq[:, k])))
        if acc > limits["max_acc"] * 1.0001:
            out.append({"level": "warn", "joint": name, "message": f"acceleration up to {acc:.1f} rad/s²: over max_acc "
                        f"{limits['max_acc']:g}"})
    jump = np.abs(q[0] - initial)
    for k in np.where(jump > 1e-6)[0]:
        out.append({"level": "warn", "joint": joints[k], "message": f"starts {np.degrees(jump[k]):.2f}° away from the "
                    "initial state: a jump when the replay begins"})
    return out


def preview(t, q, limit: int = 600):
    """At most `limit` samples, for the plots."""
    k = max(1, int(np.ceil(len(t) / limit)))
    idx = np.r_[np.arange(0, len(t), k), len(t) - 1] if (len(t) - 1) % k else np.arange(0, len(t), k)
    return t[idx], q[idx]


def parse_csv(text: str, joints: list[str], degrees: bool) -> dict:
    """A CSV's waypoints: a header t, then the joints' names (the robot's order taken from the names)."""
    import csv

    rows = [r for r in csv.reader(io.StringIO(text)) if r and any(x.strip() for x in r)]
    if len(rows) < 3:
        raise ValueError("a header and at least two rows")
    head = [h.strip() for h in rows[0]]
    missing = [n for n in ["t", *joints] if n not in head]
    if missing:
        raise ValueError(f"no column {', '.join(missing)} (header: t, then {', '.join(joints)})")
    cols = [head.index(c) for c in ["t", *joints]]
    data = np.array([[float(r[c]) for c in cols] for r in rows[1:]], float)
    q = data[:, 1:] * (np.pi / 180 if degrees else 1.0)
    return {"t": data[:, 0].tolist(), "q": q.tolist()}


# ---- a robot's tasks: sending, the recordings ------------------------------------------------------------------------
class ReplayRobot:
    """One robot's replay: the task topic (sent until its controller has it), the record topic (read when it is a
    broadcast topic, or on the in-process bus), the recordings by task id."""

    def __init__(self, cfg, live, bus=None):
        from linkmsg import RecordSample

        from robotnode.link import _reader

        self.cfg, self.live, self.bus = cfg, live, bus
        self.writer = None
        self.rec_r = _reader(cfg.link.record, RecordSample, bus)
        self._rec_ok = bus is not None
        from robotnode.link import _Order

        self._order = _Order(cfg.link.link_names(cfg.robot.joints))
        self.recordings: dict[int, dict] = {}
        self.sending: dict | None = None  # {"id", "state": sending | taken | failed, "message", "attempt"}
        self.lock = threading.RLock()
        self.next_id = int(time.time()) % 100000 * 10

    def send(self, t, q, initial, settle: dict, feedforward: bool) -> int:
        """The task in a thread: sent, then sent again (slower) until the status says the controller has it."""
        from robotnode.control.task import send_task, task_writer

        with self.lock:
            if self.writer is None:
                self.writer = task_writer(self.cfg, self.bus)
            self.next_id += 1
            tid = self.next_id
            self.sending = {"id": tid, "state": "sending", "message": "", "attempt": 0, "count": len(t)}
            self.recordings[tid] = {"id": tid, "rows": [], "started": time.time(), "count": len(t),
                                    "duration": float(t[-1] - t[0]), "t_plan": np.asarray(t, float).tolist(),
                                    "q_plan": np.asarray(q, float).tolist()}

        def work():
            pause = 0.02
            for attempt in range(1, 4):
                with self.lock:
                    self.sending["attempt"] = attempt
                send_task(self.writer, tid, t, q, initial=initial, settle=settle, feedforward=feedforward,
                          pause=pause)
                until = time.monotonic() + 3.0
                while time.monotonic() < until:
                    st = self.live.snapshot()["status"] if self.live is not None else None
                    msg = (st or {}).get("message", "")
                    if f"task {tid}:" in msg and "incomplete" not in msg:
                        with self.lock:
                            self.sending.update(state="taken", message=msg)
                        return
                    if f"task {tid}:" in msg and "incomplete" in msg:
                        break
                    time.sleep(0.05)
                pause *= 3  # slower next time
            with self.lock:
                self.sending.update(state="failed", message="the controller did not take it: is `robotnode control` "
                                    "running with controller.kind teleop, and fastmq in broadcast mode?")

        threading.Thread(target=work, daemon=True).start()
        return tid

    def poll(self) -> int:
        """The recorded samples waiting; the number."""
        if not self._rec_ok:
            sub = self.rec_r.sub
            if not getattr(sub, "attached", True) or not getattr(sub, "broadcast", False):
                return 0
            self._rec_ok = True
        frames = self.rec_r.read()
        o = self._order
        with self.lock:
            for f in frames:
                tid = int(np.asarray(f["task"]).ravel()[0])
                rec = self.recordings.setdefault(tid, {"id": tid, "rows": [], "started": time.time(), "count": None,
                                                       "duration": None, "t_plan": None, "q_plan": None})
                phases = (f.layout.meta or {}).get("phases") or []
                ph = int(np.asarray(f["phase"]).ravel()[0])
                rec["rows"].append((float(f.t), float(np.asarray(f["tr"]).ravel()[0]),
                                    phases[ph] if ph < len(phases) else str(ph),
                                    *(o.take(f, x) for x in ("q", "dq", "tau", "q_cmd", "dq_cmd", "tau_ff"))))
        return len(frames)

    def summary(self) -> list[dict]:
        with self.lock:
            out = []
            for tid, r in sorted(self.recordings.items(), reverse=True):
                rows = r["rows"]
                replay = [x for x in rows if x[2] == "replay"]
                tau_ok = bool(replay) and bool(np.all(np.isfinite(np.array([x[5] for x in replay]))))
                out.append({"id": tid, "samples": len(rows), "replay": len(replay), "started": r["started"],
                            "duration": r["duration"], "count": r["count"], "torque": tau_ok,
                            "phase": rows[-1][2] if rows else None,
                            "tr": round(replay[-1][1], 3) if replay else None})
            return out

    def data(self, tid: int, phases: str = "replay") -> dict:
        """A recording as arrays: t, tr, phase, q, dq, tau, q_cmd, dq_cmd, tau_ff (rad, rad/s, N m)."""
        with self.lock:
            rec = self.recordings.get(int(tid))
            if rec is None:
                raise ValueError(f"no recording {tid}")
            rows = [x for x in rec["rows"] if phases == "all" or x[2] == "replay"]
        if not rows:
            raise ValueError(f"recording {tid}: no samples{' in the replay yet' if phases == 'replay' else ''}")
        cols = list(zip(*rows))
        names = ("q", "dq", "tau", "q_cmd", "dq_cmd", "tau_ff")
        out = {"joints": list(self.cfg.robot.joints), "robot": self.cfg.robot.name, "task": int(tid),
               "t": np.array(cols[0]), "tr": np.array(cols[1]), "phase": list(cols[2])}
        for k, n in enumerate(names):
            out[n] = np.array(cols[3 + k])
        return out


def export(d: dict, fmt: str) -> tuple[bytes, str, str]:
    """(bytes, content type, file name) of a recording: csv, json or npz."""
    stem = f"{d['robot']}_task{d['task']}"
    names = ("q", "dq", "tau", "q_cmd", "dq_cmd", "tau_ff")
    if fmt == "csv":
        head = ["t", "tr", "phase"] + [f"{n}.{j}" for n in names for j in d["joints"]]
        buf = io.StringIO()
        buf.write(",".join(head) + "\n")
        for i in range(len(d["t"])):
            row = [f"{d['t'][i]:.6f}", f"{d['tr'][i]:.6f}", d["phase"][i]]
            row += [f"{x:.9g}" for n in names for x in d[n][i]]
            buf.write(",".join(row) + "\n")
        return buf.getvalue().encode(), "text/csv", stem + ".csv"
    if fmt == "json":
        doc = {k: (v.tolist() if isinstance(v, np.ndarray) else v) for k, v in d.items()}
        doc["units"] = {"t": "s", "q": "rad (m)", "dq": "rad/s", "tau": "N m (N); NaN: no torque sensor"}
        return json.dumps(doc, allow_nan=True).encode(), "application/json", stem + ".json"
    if fmt == "npz":
        buf = io.BytesIO()
        np.savez(buf, **{k: (np.asarray(v) if not isinstance(v, str) else np.array(v)) for k, v in d.items()})
        return buf.getvalue(), "application/octet-stream", stem + ".npz"
    raise ValueError("format: csv, json or npz")
