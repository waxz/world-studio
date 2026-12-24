"""The Monitor tab: a robot's joints live (commanded and measured angle, speed, torque), and the recordings: what the
robot's record and replay tasks collected (link.record, RecordSample, every control step; and, as the task's channels
say, the target and the sensors: RecordSignals on link.record + "_signals"), each with a slice to keep (edited by hand
or dragged on the plots), saved as a recording of its own, exported (CSV, JSON, NPZ).

A recording's time: s from its first sample. Its slice: [t0, t1] in that time (None: all of it).
"""

from __future__ import annotations

import threading
import time

import numpy as np

NAMES = ("q", "dq", "tau", "q_cmd", "dq_cmd", "tau_ff")
MAX_ROWS = 150_000   # steps a recording keeps: about ten minutes at 250 a second
MAX_RECS = 60        # recordings a robot keeps


class Recordings:
    """One robot's recordings: read from link.record (when it is a broadcast topic, or on the in-process bus)."""

    def __init__(self, cfg, bus=None):
        from linkmsg import RecordSample, RecordSignals

        from robotnode.link import _Order, _reader

        self.cfg = cfg
        self.reader = _reader(cfg.link.record, RecordSample, bus)
        self.sig_reader = _reader(cfg.link.record + "_signals", RecordSignals, bus)
        self._ok = bus is not None
        self._order = _Order(cfg.link.link_names(cfg.robot.joints))
        self.recs: dict[str, dict] = {}
        self.lock = threading.RLock()

    def poll(self) -> int:
        if not self._ok:
            sub = self.reader.sub
            if not getattr(sub, "attached", True) or not getattr(sub, "broadcast", False):
                return 0
            self._ok = True
        frames = self.reader.read()
        sigs = self.sig_reader.read()
        o = self._order
        with self.lock:
            for f in sigs:  # a step's target and sensors: by task and time (its RecordSample has the same t)
                tid = int(np.asarray(f["task"]).ravel()[0])
                rec = self.recs.get(str(tid))
                if rec is None:
                    rec = self.recs[str(tid)] = self._new(tid)
                rec["signal_names"] = list(f.layout.names)
                rec["signals"][round(float(f.t), 6)] = np.asarray(f["values"], float).ravel().copy()
            for f in frames:
                tid = int(np.asarray(f["task"]).ravel()[0])
                rec = self.recs.get(str(tid))
                if rec is None:
                    rec = self.recs[str(tid)] = self._new(tid)
                phases = (f.layout.meta or {}).get("phases") or []
                ph = int(np.asarray(f["phase"]).ravel()[0])
                name = phases[ph] if ph < len(phases) else str(ph)
                rec["rows"].append((float(f.t), float(np.asarray(f["tr"]).ravel()[0]), name, *(o.take(f, x) for x in NAMES)))
                rec["phase_set"].add(name)
                if len(rec["rows"]) > MAX_ROWS + MAX_ROWS // 10:  # a long recording keeps its latest MAX_ROWS steps
                    del rec["rows"][: len(rec["rows"]) - MAX_ROWS]
                    rec["truncated"] = True
            if len(self.recs) > MAX_RECS:  # the oldest recordings go
                for k in sorted(self.recs, key=lambda k: self.recs[k]["started"])[: len(self.recs) - MAX_RECS]:
                    del self.recs[k]
        return len(frames)

    @staticmethod
    def _new(tid: int) -> dict:
        return {"id": str(tid), "task": tid, "name": f"task {tid}", "rows": [], "started": time.time(), "slice": None,
                "source": "task", "signals": {}, "signal_names": [], "phase_set": set(), "truncated": False}

    def _get(self, rid: str) -> dict:
        rec = self.recs.get(str(rid))
        if rec is None:
            raise ValueError(f"no recording {rid}")
        return rec

    def summary(self) -> list[dict]:
        with self.lock:
            out = []
            for rec in sorted(self.recs.values(), key=lambda r: -r["started"]):
                rows = rec["rows"]
                phases = sorted(rec["phase_set"]) if "phase_set" in rec else sorted({x[2] for x in rows})
                kind = "record" if "record" in phases else "replay" if rows else ""
                tau_ok = bool(rows) and bool(np.all(np.isfinite(np.array([x[5] for x in rows[-50:]]))))
                last = rows[-1] if rows else None
                kept = [] if last is None else [c for c, k in (("position", 3), ("velocity", 4), ("torque", 5),
                                                               ("command", 6)) if np.any(np.isfinite(last[k]))]
                if rec["signals"]:
                    v = next(reversed(rec["signals"].values()))
                    names = rec["signal_names"]
                    if any(np.isfinite(v[i]) for i, n in enumerate(names) if n.startswith(("target.", "goal."))):
                        kept.append("target")
                    own = ("target.", "goal.", "kp.", "kd.", "wrench.")
                    if any(np.isfinite(v[i]) for i, n in enumerate(names) if not n.startswith(own)):
                        kept.append("sensors")
                    if any(np.isfinite(v[i]) for i, n in enumerate(names) if n.startswith(own[2:])):
                        kept.append("gains")
                out.append({"id": rec["id"], "name": rec["name"], "task": rec["task"], "kind": kind,
                            "source": rec["source"], "samples": len(rows), "started": rec["started"],
                            "duration": round(rows[-1][0] - rows[0][0], 4) if rows else 0.0, "torque": tau_ok,
                            "slice": rec["slice"], "phases": phases, "channels": kept})
            return out

    def data(self, rid: str, sliced: bool = True) -> dict:
        """A recording as arrays (its slice, or all): x (s from its start), t, tr, phase, q, dq, tau, q_cmd, dq_cmd,
        tau_ff."""
        with self.lock:
            rec = self._get(rid)
            rows = list(rec["rows"])
            sl = rec["slice"]
            sigs, snames = dict(rec["signals"]), list(rec["signal_names"])
        if not rows:
            raise ValueError(f"recording {rid}: no samples yet")
        cols = list(zip(*rows))
        t = np.array(cols[0])
        x = t - t[0]
        keep = np.ones(len(t), bool) if (not sliced or sl is None) else (x >= sl[0] - 1e-9) & (x <= sl[1] + 1e-9)
        if not np.any(keep):
            raise ValueError(f"recording {rid}: its slice holds no sample")
        out = {"joints": list(self.cfg.robot.joints), "robot": self.cfg.robot.name, "task": rec["task"],
               "recording": rec["id"], "name": rec["name"], "x": x[keep], "t": t[keep], "tr": np.array(cols[1])[keep],
               "phase": [p for p, k in zip(cols[2], keep) if k]}
        for k, n in enumerate(NAMES):
            out[n] = np.array(cols[3 + k])[keep]
        if snames:  # the target and the sensors, at each sample's time (NaN where none came)
            S = np.array([sigs.get(round(float(x), 6), np.full(len(snames), np.nan)) for x in t[keep]])
            have = np.any(np.isfinite(S), axis=0)
            out["signal_names"] = [n for n, h in zip(snames, have) if h]
            out["signals"] = S[:, have]
        return out

    def set_slice(self, rid: str, t0, t1) -> list | None:
        with self.lock:
            rec = self._get(rid)
            if t0 is None and t1 is None:
                rec["slice"] = None
                return None
            dur = rec["rows"][-1][0] - rec["rows"][0][0] if rec["rows"] else 0.0
            a = 0.0 if t0 is None else max(0.0, float(t0))
            b = dur if t1 is None else min(dur, float(t1))
            if b <= a:
                raise ValueError(f"slice: from {a:.3f} to {b:.3f} s is empty")
            rec["slice"] = [round(a, 6), round(b, 6)]
            return rec["slice"]

    def save_slice(self, rid: str) -> str:
        """The slice as a recording of its own (its time from 0 again)."""
        with self.lock:
            rec = self._get(rid)
            if rec["slice"] is None:
                raise ValueError("no slice: drag over a plot, or type from and to")
            t_first = rec["rows"][0][0]
            a, b = rec["slice"]
            rows = [r for r in rec["rows"] if a - 1e-9 <= r[0] - t_first <= b + 1e-9]
            k = 1
            while f"{rec['id']}-{k}" in self.recs:
                k += 1
            nid = f"{rec['id']}-{k}"
            self.recs[nid] = {"id": nid, "task": rec["task"], "name": f"{rec['name']} [{a:.2f} … {b:.2f} s]",
                              "rows": rows, "started": time.time(), "slice": None, "source": "slice",
                              "signals": dict(rec["signals"]), "signal_names": list(rec["signal_names"])}
            return nid

    def delete(self, rid: str) -> None:
        with self.lock:
            self._get(rid)
            del self.recs[str(rid)]

    def rename(self, rid: str, name: str) -> None:
        with self.lock:
            self._get(rid)["name"] = str(name).strip() or self._get(rid)["name"]


class Monitor:
    """The live plots' robot and its samples (the live events), and every robot's recordings."""

    def __init__(self, robots: dict, recordings: dict):
        self.robots = robots  # name -> TeleopRobot (its Live, its plot samples)
        self.recordings = recordings  # name -> Recordings
        self.selected = next(iter(robots), None)  # (a project without robots: none)
        self.lock = threading.RLock()

    def poll(self) -> None:
        for r in self.recordings.values():
            r.poll()

    def action(self, name: str, data: dict) -> dict:
        robot = data.get("robot") or self.selected
        if robot not in self.robots:
            raise ValueError(f"no robot {robot}")
        recs = self.recordings[robot]
        if name == "select":
            with self.lock:
                self.selected = robot
                r = self.robots[robot]
                r.ev_state = r.live.n_states if r.live else 0
                r.ev_cmd = r.live.n_cmds if r.live else 0
                r.ev_t_state = r.ev_t_cmd = -np.inf
            return {}
        if name == "history":
            r = self.robots[robot]
            s, c, *_ = r.samples(0, 0, -np.inf, -np.inf, window=float(data.get("window", 60.0)))
            return {"robot": robot, "states": s, "cmds": c}
        if name == "data":
            d = recs.data(str(data["id"]), sliced=False)
            k = max(1, int(np.ceil(len(d["x"]) / max(1, int(data.get("limit", 2000))))))
            sl = slice(None, None, k)
            clean = lambda a: np.where(np.isfinite(a[sl]), a[sl], None).tolist()  # noqa: E731
            sig = {} if "signals" not in d else {n: clean(d["signals"][:, k]) for k, n in enumerate(d["signal_names"])}
            return {"robot": robot, "id": d["recording"], "joints": d["joints"], "x": d["x"][sl].tolist(),
                    "phase": d["phase"][sl], **{n: clean(d[n]) for n in NAMES}, "samples": len(d["x"]),
                    "signals": sig}
        if name == "slice":
            return {"slice": recs.set_slice(str(data["id"]), data.get("t0"), data.get("t1"))}
        if name == "save_slice":
            return {"id": recs.save_slice(str(data["id"]))}
        if name == "delete":
            recs.delete(str(data["id"]))
            return {}
        if name == "rename":
            recs.rename(str(data["id"]), str(data.get("name", "")))
            return {}
        raise ValueError(f"no monitor action {name}")

    def event(self, group: list | tuple = ()) -> dict:
        """The selected robot's new plot samples (each once), its link. With a mirror (its group of robots): the others' states too."""
        with self.lock:
            if self.selected is None:
                return {"robot": None, "states": [], "cmds": [], "link": None}
            r = self.robots[self.selected]
            s, c, r.ev_state, r.ev_cmd, r.ev_t_state, r.ev_t_cmd = r.samples(r.ev_state, r.ev_cmd, r.ev_t_state,
                                                                             r.ev_t_cmd)
            others = {}
            for n in group if self.selected in group else ():
                if n != self.selected:
                    x = self.robots[n]
                    others[n], _, x.ev_state, x.ev_cmd, x.ev_t_state, x.ev_t_cmd = x.samples(x.ev_state, x.ev_cmd, x.ev_t_state, x.ev_t_cmd)
            snap = r.live.snapshot() if r.live is not None else None
            return {"robot": self.selected, "states": s, "cmds": c, "others": others,
                    "link": None if snap is None else {"connected": snap["connected"], "rate": snap["rate"],
                                                       "t": snap["t"], "missed": snap["missed"],
                                                       "commands": r.live.n_cmds}}

    def state(self) -> dict:
        return {"selected": self.selected,
                "robots": {n: {"joints": list(r.cfg.robot.joints), "prismatic": r.prismatic,
                               "recordings": self.recordings[n].summary()[:40]} for n, r in self.robots.items()}}

    def export(self, query: dict) -> tuple[bytes, str, str]:
        """GET /api/export?robot=&id=&format=csv|json|npz&all=1: a recording's slice (all=1: all of it) as a file."""
        from worldstudio.replay import export

        robot = query.get("robot") or self.selected
        if robot not in self.recordings:
            raise ValueError(f"no robot {robot}")
        d = self.recordings[robot].data(str(query["id"]), sliced=query.get("all") not in ("1", "true"))
        names = ("q", "dq", "tau", "q_cmd", "dq_cmd", "tau_ff")
        if "cols" in query or "joints" in query or "signals" in query:  # the data picked: columns, joints, signal groups
            lst = lambda k: [x for x in str(query.get(k, "")).split(",") if x]  # noqa: E731
            if "cols" in query:
                names = tuple(n for n in names if n in lst("cols"))
            if "joints" in query:
                keep = [i for i, j in enumerate(d["joints"]) if j in lst("joints")]
                d["joints"] = [d["joints"][i] for i in keep]
                for n in ("q", "dq", "tau", "q_cmd", "dq_cmd", "tau_ff"):
                    d[n] = d[n][:, keep]
            if "signals" in query and d.get("signal_names"):
                groups = lst("signals")
                keep = [i for i, n in enumerate(d["signal_names"]) if n.split(".")[0] in groups]
                d["signal_names"] = [d["signal_names"][i] for i in keep]
                d["signals"] = d["signals"][:, keep]
            for n in ("q", "dq", "tau", "q_cmd", "dq_cmd", "tau_ff"):
                if n not in names:
                    d.pop(n, None)
            if not names and not d.get("signal_names"):
                raise ValueError("nothing picked to export")
        return export(d, query.get("format", "csv"), names)
