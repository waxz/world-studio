"""The Tasks tab: ask a robot's nodes for tasks (robotnode/tasks.py: hold, home, teleop, replay, record on the
controller; disturb on the runner) and show what they say back (their task tables, TaskStatus).

The studio is the robot's one requester (fastmq: one writer a topic). A replay's waypoints come from the Replay
editor (replay.py): generated, checked, then sent with the request.
"""

from __future__ import annotations

import threading
import time

import numpy as np

NODES = ("controller", "runner")
ANSWER = 3.0  # s: a request no node took by then is shown as an error


class TaskRobot:
    def __init__(self, cfg, live, bus=None):
        from linkmsg import TaskStatus

        from robotnode.link import _reader

        self.cfg, self.live, self.bus = cfg, live, bus
        self.client = None  # made at the first request (its writers)
        self.readers = {n: _reader(f"{cfg.link.tasks}_{n}", TaskStatus, bus) for n in NODES}
        self.tables: dict[str, dict] = {n: {} for n in NODES}
        self.seen: dict[str, float] = {n: 0.0 for n in NODES}  # wall time a node's table last came
        self.perf: dict[str, dict | None] = {n: None for n in NODES}  # a node's loop's pace (robotnode/perf.py)
        self.sending: dict[int, dict] = {}  # replays whose waypoints are on their way
        self.requested: dict[int, dict] = {}  # asked for, not in a node's table yet: {kind, node, since, params}
        self.lock = threading.RLock()

    def _client(self):
        from robotnode.tasks import TaskClient

        if self.client is None:
            self.client = TaskClient(self.cfg, self.bus)
        return self.client

    def poll(self) -> None:
        for n, r in self.readers.items():
            f = r.latest()
            if f is None:
                continue
            with self.lock:
                self.tables[n] = {x["id"]: {**x, "node": n} for x in (f.layout.meta or {}).get("tasks", [])}
                self.perf[n] = (f.layout.meta or {}).get("perf")
                self.seen[n] = time.time()

    def start(self, kind: str, params: dict) -> int:
        from robotnode.tasks import KINDS

        with self.lock:
            tid = self._client().start(kind, **params)
            if params.get("update"):  # a setting changed in place: the controller adds no row, nothing to wait for
                return tid
            self.requested[tid] = {"kind": kind, "node": KINDS[kind]["node"], "since": time.time(), "params": params}
            return tid

    def start_replay(self, t, q, initial, settle: dict, feedforward: bool, **params) -> int:
        """The waypoints (paced) and the request, in a thread: the id now."""
        from robotnode.tasks import new_id

        tid = new_id()
        with self.lock:
            self.sending[tid] = {"count": len(t), "since": time.time()}

        def work():
            try:
                with self.lock:
                    client = self._client()
                client.start_replay(t, q, tid=tid, initial=initial, settle=settle, feedforward=feedforward, **params)
            finally:
                with self.lock:
                    self.sending.pop(tid, None)

        threading.Thread(target=work, daemon=True).start()
        return tid

    def stop(self, tid: int) -> None:
        with self.lock:
            self._client().stop(int(tid))

    def table(self) -> list[dict]:
        """Every task the nodes report, the replays still being sent, and what was asked for and not answered yet
        (pending; after ANSWER s, an error: the node is not running?)."""
        from robotnode.tasks import KINDS

        now = time.time()
        with self.lock:
            rows = [x for n in NODES for x in self.tables[n].values()]
            have = {x["id"] for x in rows}
            for tid in [t for t in self.requested if t in have or now - self.requested[t]["since"] > 60]:
                del self.requested[tid]  # answered (or long gone)
            for tid, r in self.requested.items():
                late = now - r["since"] > ANSWER
                rows.append({"id": tid, "kind": r["kind"], "node": r["node"], "state": "error" if late else "pending",
                             "phase": "asked", "progress": None, "exclusive": KINDS[r["kind"]]["exclusive"],
                             "message": f"no answer from the {r['node']}: is it running?" if late else "asked",
                             "started": None, "ended": None, "result": {}, "params": r["params"]})
            for tid, s in self.sending.items():
                if not any(x["id"] == tid for x in rows):
                    rows.append({"id": tid, "kind": "replay", "node": "controller", "state": "pending",
                                 "phase": "sending", "message": f"sending {s['count']} waypoints", "progress": None,
                                 "exclusive": True, "started": None, "ended": None, "result": {}, "params": {}})
        return sorted(rows, key=lambda x: (x["state"] not in ("pending", "running"), -(x["id"] or 0)))

    def nodes(self) -> dict:
        now = time.time()
        return {n: {"up": now - self.seen[n] < 3.0, "seen": self.seen[n] or None} for n in NODES}

    def close(self) -> None:
        if self.client is not None:
            self.client.close()


class Tasks:
    """Every robot's tasks; the selected robot (the Tasks tab's)."""

    def __init__(self, robots: dict, teleop, scene):
        self.robots = robots  # name -> TaskRobot
        self.teleop, self.scene = teleop, scene  # teleop: its robots' kinematics (the disturbance arrows)
        self.selected = next(iter(robots), None)  # (a project without robots: none)
        self._arrows: dict[str, set] = {}
        self._push: dict[str, dict] = {}   # a robot's pose when a push began (a see-through copy stays there while it lasts)
        self.last_push: dict[str, dict] = {}   # per robot the last push: q0, the pose it ended in (q1), its params, settled (the arm still at its end)
        self._mark: dict[str, tuple] = {}   # the Disturb card's point of action per robot: (link, point in the link's frame)
        self._mark_at: dict[str, tuple] = {}   # what was last drawn (not again while the arm stands still)

    def set_mark(self, name: str, mark) -> None:
        """The point the Disturb card's force would act on (link, [x y z] m in its frame), shown as a dot; None: removed."""
        if mark is None:
            self._mark.pop(name, None)
        else:
            self._mark[name] = mark
        self._mark_at.pop(name, None)
        if mark is None:
            self.scene.set_mark(name, None)

    def poll(self) -> None:
        for r in self.robots.values():
            r.poll()
        self._draw_disturbances()

    def _draw_disturbances(self) -> None:
        """A running disturbance as an arrow at its link (the force, 1 cm a newton, at most 40 cm)."""
        for name, r in self.robots.items():
            live = {x["id"]: x for x in r.tables["runner"].values() if x["kind"] == "disturb" and x["state"] == "running"}
            if not self.teleop.show_arrows:
                live = {}
            self._draw_wrench(name, r)
            shown = self._arrows.setdefault(name, set())
            for tid in shown - set(live):
                self.scene.set_arrow(name, tid, None, None)
            shown &= set(live)
            tr = self.teleop.robots[name]
            q = tr.measured()
            if q is None:
                continue
            self._draw_mark(name, tr, q)
            run = next((x for x in r.tables["runner"].values() if x["kind"] == "disturb" and x["state"] == "running"), None)
            ctl = next((x for x in r.tables["controller"].values() if x["kind"] == "compliance" and x["state"] == "running"), None)
            self._push_ghost(name, tr, q, run is not None, (run or {}).get("params"), ctl)
            for tid, x in live.items():
                p = x.get("params") or {}
                try:
                    pos, R = tr.kin(p.get("link") or tr.cfg.robot.tip).tip_pose(q)
                except Exception:  # noqa: BLE001  (a link Pinocchio does not have: no arrow)
                    continue
                if p.get("point") is not None:   # the arrow ends where the force acts: the link's origin plus the offset (the link's frame)
                    pos = pos + R @ np.asarray(p["point"], float)
                f = np.asarray(p.get("force") or [0, 0, 0], float)
                if p.get("frame") == "link":   # the link's axes: the arrow turns with it
                    f = R @ f
                dur = p.get("duration")
                if dur and x.get("progress") is not None:   # the profile's share now (a sine swings the arrow), from the task's progress
                    from robotnode.runner.base import disturb_gain

                    f = f * disturb_gain(p.get("profile") or "step", float(x["progress"]) * float(dur), float(dur), float(p.get("ramp") or 0.0), float(p.get("freq") or 1.0))
                if p.get("rate"):   # a steered push (pushlive.py): the force now, a few newtons drawn large enough to see
                    f = np.asarray((x.get("result") or {}).get("force") or [0, 0, 0], float)
                    n = float(np.linalg.norm(f))
                    self.scene.set_arrow(name, tid, pos, f, scale=float(np.clip(0.15 / max(n, 1e-6), 0.02, 0.08)), label=f"{n:.2f} N" if n > 0.005 else "")
                    shown.add(tid)
                    continue
                self.scene.set_arrow(name, tid, pos, f, scale=self.teleop.arrow_scale)
                shown.add(tid)

    def _draw_mark(self, name: str, tr, q) -> None:
        """The Disturb card's point of action: a dot at the link's origin plus the offset, and a line from the origin to it."""
        m = self._mark.get(name)
        if m is None:
            return
        link, point = m
        try:
            o, R = tr.kin(link).tip_pose(q)
        except Exception:  # noqa: BLE001  (a link Pinocchio does not have)
            return
        p = o + R @ np.asarray(point, float)
        key = tuple(np.round(np.concatenate([o, p, R.ravel()]), 4))
        if self._mark_at.get(name) == key:
            return
        self._mark_at[name] = key
        self.scene.set_mark(name, (o, p, R))

    def _push_ghost(self, name: str, tr, q, pushing: bool, params=None, ctl=None) -> None:
        """While a push lasts, and 3 s after, a see-through copy of the arm where it stood when the push began: the arm's give
        is the gap between the two."""
        import time

        g = self._push.get(name)
        now = time.monotonic()
        before = self.__dict__.setdefault("_still_q", {}).get(name)
        if not pushing:   # the pose before a push: the last one seen with none running (the first poll that sees a push comes after it began)
            self._still_q[name] = np.asarray(q, float).copy()
        if pushing:
            if g is None or g.get("end") is not None:
                g = self._push[name] = {"q0": (before if before is not None else np.asarray(q, float)).copy(), "end": None}
                self.scene.ghost(name, tr.cfg, g["q0"], key="push")
            # the pose the push holds the arm in (the newest while it lasts) and whether the arm is still there: what the model's balance predicts
            dq = None
            if tr.live is not None and tr.live.states:
                dq = np.asarray(tr.live.states[-1][3], float)
            if "q_cmd" not in g and tr.live is not None and tr.live.cmds:   # where the drives hold the arm: the command when the push began
                c = tr.live.cmds[-1]
                if c[2] is not None and np.all(np.isfinite(c[2])):
                    g["q_cmd"], g["ff"] = np.asarray(c[2], float).tolist(), (None if c[4] is None else np.asarray(c[4], float).tolist())
            # the pose the push holds: the newest one the arm stands still in (the task table says "running" a poll after the force ends,
            # while the arm already springs back); none yet: the newest, not settled
            still = bool(dq is not None and np.max(np.abs(dq)) < 0.02)
            lp = self.last_push.get(name)
            same = lp is not None and lp.get("q0") == g["q0"].tolist()
            if not (params or {}).get("rate") and (still or not (same and lp.get("settled"))):   # (a steered push is not one the balance predicts)
                # a compliance mode running (impedance, force): it, not the drives' springs, holds the arm against the push
                mode = None if ctl is None else {"mode": (ctl.get("params") or {}).get("mode"), "params": dict(ctl.get("params") or {}),
                                                 "error": (ctl.get("result") or {}).get("error"), "force": (ctl.get("result") or {}).get("force")}
                self.last_push[name] = {"q0": g["q0"].tolist(), "q1": np.asarray(q, float).tolist(), "params": dict(params or {}),
                                        "q_cmd": g.get("q_cmd"), "ff": g.get("ff"), "settled": still, "t": now, "control": mode}
        elif g is not None:
            if g["end"] is None:
                g["end"] = now
            elif now - g["end"] > 3.0:
                self.scene.ghost(name, tr.cfg, None, key="push")
                self._push.pop(name)

    def push_start(self, name: str):
        """The joints where the last push began (radians), while its see-through copy is shown; else None."""
        g = self._push.get(name)
        return None if g is None else g["q0"].tolist()

    def _draw_wrench(self, name: str, r) -> None:
        """The force a running compliance mode commands (or its law estimates) at the tool, as an orange arrow."""
        run = next((x for x in r.tables["controller"].values() if x["kind"] == "compliance" and x["state"] == "running"), None)
        f = (run or {}).get("result", {}).get("force") if self.teleop.show_arrows else None
        q = self.teleop.robots[name].measured()
        if f is None or q is None:
            self.scene.set_arrow(name, "wrench", None, None)
            return
        tr = self.teleop.robots[name]
        try:
            pos, _ = tr.kin(tr.cfg.robot.tip).tip_pose(q)
        except Exception:  # noqa: BLE001
            return
        self.scene.set_arrow(name, "wrench", pos, np.asarray(f[:3], float), color=(234, 130, 20), scale=self.teleop.arrow_scale)

    def control(self, name: str) -> dict | None:
        """The exclusive task running on a robot, or None (the controller holds)."""
        for x in self.robots[name].table():
            if x["exclusive"] and x["state"] in ("pending", "running"):
                return x
        return None

    def state(self) -> dict:
        return {"selected": self.selected,
                "robots": {n: {"tasks": r.table()[:40], "nodes": r.nodes(), "control": self.control(n),
                               "controller": r.cfg.controller.kind, "runner": r.cfg.runner.kind,
                               "perf": r.perf["runner"] if r.nodes()["runner"]["up"] else None,
                               "push_q0": self.push_start(n), "last_push": self.last_push.get(n)}
                           for n, r in self.robots.items()}}

    def close(self) -> None:
        for r in self.robots.values():
            r.close()
