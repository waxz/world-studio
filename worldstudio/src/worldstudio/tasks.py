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
            for tid, x in live.items():
                p = x.get("params") or {}
                try:
                    pos, _ = tr.kin(p.get("link") or tr.cfg.robot.tip).tip_pose(q)
                except Exception:  # noqa: BLE001  (a link Pinocchio does not have: no arrow)
                    continue
                self.scene.set_arrow(name, tid, pos, np.asarray(p.get("force") or [0, 0, 0], float), scale=self.teleop.arrow_scale)
                shown.add(tid)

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
                               "perf": r.perf["runner"] if r.nodes()["runner"]["up"] else None}
                           for n, r in self.robots.items()}}

    def close(self) -> None:
        for r in self.robots.values():
            r.close()
