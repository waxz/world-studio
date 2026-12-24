"""The mirror: what is asked of one robot (teleop targets, control tasks, disturbances) is asked of others too, so that two arms can be
compared under the same commands; and the comparison the page shows (tool, torque, load, what the last push did).

A group of robots moves together: a command to any of them goes to all. The commands of the page only (app.py's action): the tests that
drive one robot themselves (load test, push test, benchmark) stay on their robot. Poses are in each robot's own base frame, joints go by their
order, their signs turned where the other's joint turns the other way (`signs`); an angle the other cannot reach is refused, not cut. Switching it on moves nothing: the next command does, or `match` (the others to this robot's joints).

Action (app.py): mirror {robot?, to: [names]}   the robots that follow this one's commands; []: off
                 mirror_match {robot?}          the others to this robot's pose (a home task to its joints)
"""

from __future__ import annotations

import time

import numpy as np

KINDS = ("hold", "home", "reset", "teleop", "replay", "compliance", "disturb")
TELEOP = ("teleop_target", "teleop_jog", "teleop_from_tool", "teleop_joint_jog", "teleop_joint_set", "teleop_orientation", "teleop_planner")


class Mirror:
    def __init__(self, app):
        self.app = app
        self.group: list[str] = []
        self.ids: dict[tuple[str, int], list[tuple[str, int]]] = {}   # a task and its copies on the others: stopped together
        self.errors: dict[str, str] = {}   # what an other robot refused last
        self._signs: dict[tuple[str, str], np.ndarray] = {}

    # ---- who ----
    def why_not(self, a: str, b: str) -> str | None:
        """Why b cannot follow a's commands, or None."""
        A, B = (self.app.teleop.robots[n] for n in (a, b))
        if A.prismatic != B.prismatic:
            return f"{b} has other joints than {a} ({len(B.prismatic)} and {len(A.prismatic)}, or a sliding one in another place)"
        return None

    def signs(self, a: str, b: str) -> np.ndarray:
        """+1 or -1 per joint: b's angle for a's. A URDF may turn a joint's axis round (rebot_b601_dm's against rebot_b601_rs's): -1 where, at the
        zero pose, the two axes point opposite ways. Only for arms whose axes all lie along each other there; else +1 (by order, as they are)."""
        if (a, b) not in self._signs:
            A, B = (self.app.teleop.robots[n] for n in (a, b))
            out = np.ones(len(A.prismatic))
            Ja, Jb = (r.kin(r.cfg.robot.tip or None).jacobian(np.zeros(len(r.prismatic))) for r in (A, B))
            dots = [float(Ja[k, i] @ Jb[k, i]) for i, p in enumerate(A.prismatic) for k in [slice(0, 3) if p else slice(3, 6)]]
            if all(abs(d) > 0.9 for d in dots):
                out = np.sign(dots)
            self._signs[(a, b)] = out
        return self._signs[(a, b)]

    def joints(self, a: str, b: str, q) -> np.ndarray:
        """a's joint values as b's: the same pose of the arm; outside b's range: refused."""
        B, out = self.app.teleop.robots[b], self.signs(a, b) * np.asarray(q, float)
        for n, v, lo, hi in zip(B.cfg.robot.joints, out, B.lower, B.upper):
            if not lo - 0.02 <= v <= hi + 0.02:
                raise ValueError(f"its {n} cannot go to {v:.2f} (range {lo:.2f} to {hi:.2f})")
        return np.clip(out, B.lower, B.upper)

    def others(self, robot: str | None) -> list[str]:
        return [n for n in self.group if n != robot] if robot in self.group else []

    def set(self, robot: str, to) -> dict:
        to = [n for n in dict.fromkeys(to or []) if n != robot]
        for n in to:
            if n not in self.app.teleop.robots:
                raise ValueError(f"no robot {n}")
            why = self.why_not(robot, n)
            if why:
                raise ValueError("mirror: " + why)
        for n in set(self.group) - {robot, *to}:   # it leaves: the last target is not sent to it again
            r = self.app.teleop.robots[n]
            r.target, r.joint_goal, r.pending = None, None, False
        self.group = [robot, *to] if to else []
        self.errors.clear()
        return self.state()

    # ---- the commands ----
    def _each(self, robot: str, f) -> None:
        """f(other) for each: one that refuses is named and does not hold up the rest."""
        for n in self.others(robot):
            try:
                f(n)
                self.errors.pop(n, None)
            except Exception as e:  # noqa: BLE001
                if self.errors.get(n) != str(e):
                    self.errors[n] = str(e)
                    self.app.message = f"mirror: {n} did not follow: {e}"

    def _frame(self, robot: str, other: str, name):
        """The other's frame for this one's: by name, the tool's for the tool's."""
        A, B = (self.app.teleop.robots[n] for n in (robot, other))
        if not name or name in B.frames:
            return name
        if name == A.cfg.robot.tip:
            return B.cfg.robot.tip
        raise ValueError(f"it has no link {name}")

    def _home(self, robot: str) -> list[float]:
        c = self.app.teleop.robots[robot].cfg
        return [float(x) for x in (c.controller.home if c.controller.home is not None else c.robot.initial)]

    def _start(self, robot: str, other: str, data: dict, tid) -> None:
        body = {**data, "robot": other}
        if data.get("kind") != "replay":
            p = dict(data.get("params") or {})
            if data.get("kind") == "home" and not p.get("q"):   # the same pose, not each its own home
                p["q"] = self._home(robot)
            if isinstance(p.get("q"), (list, tuple)):
                p["q"] = self.joints(robot, other, p["q"]).tolist()
            frames = self.app.teleop.robots[robot].frames
            for k in ("link", "frame"):   # (a disturbance's frame is "world" or "link": no link's name)
                if p.get(k) in frames:
                    p[k] = self._frame(robot, other, p[k])
            body["params"] = p
        elif np.any(self.signs(robot, other) < 0):
            raise ValueError("its joints turn the other way: a replay is not converted")
        out = self.app._tasks_action("start", body)
        if tid is not None and out.get("id") is not None:
            self.ids.setdefault((robot, int(tid)), []).append((other, int(out["id"])))
            self.ids.setdefault((other, int(out["id"])), []).append((robot, int(tid)))
            while len(self.ids) > 400:
                self.ids.pop(next(iter(self.ids)))

    def _stop(self, robot: str, other: str, tid: int) -> None:
        ids = [i for n, i in self.ids.get((robot, tid), []) if n == other]
        if not ids:   # started before the mirror, or by a target: the other's running task of the same kind
            kind = next((x["kind"] for x in self.app.tasks.robots[robot].table() if x["id"] == tid), None)
            ids = [x["id"] for x in self.app.tasks.robots[other].table() if kind in KINDS and x["kind"] == kind and x["state"] in ("pending", "running")]
        for i in ids:
            self.app.tasks.robots[other].stop(i)

    def targets(self, robot: str) -> None:
        """This robot's teleop target, frame and planner to the others (the target itself, not the step that made it: they cannot drift apart)."""
        def one(n: str) -> None:
            tl = self.app.teleop
            goal = tl.robots[robot].joint_goal
            goal = None if goal is None else self.joints(robot, n, goal)   # (refused here, before anything of the other changes)
            if tl.robots[robot].target is not None or tl.robots[robot].joint_goal is not None:
                self.app._ensure_teleop(n)
            with tl.lock:
                a, b = tl.robots[robot], tl.robots[n]
                frame = self._frame(robot, n, a.frame)
                if a.path not in b.paths:
                    raise ValueError(f"it has no planner {a.path}")
                b.path = a.path
                if b.frame != frame:
                    b.frame = frame
                    b.trail.clear()
                    b.trail_t = -np.inf
                b.target = None if a.target is None else {**a.target, "pos": np.array(a.target["pos"], float), "frame": frame}
                b.joint_goal = goal
                if time.monotonic() - b.sent_at > 0.02:   # (a drag: at most every 20 ms, the last one by the loop)
                    b.send(force=True)
                else:
                    b.pending = True

        self._each(robot, one)

    def after(self, name: str, data: dict, out: dict) -> None:
        """An action of the page was done on its robot: the same on the others."""
        if not self.group:
            return
        app = self.app
        if name in TELEOP or (name == "teleop_select" and data.get("frame")):
            self.targets(app.teleop.selected)
        elif name == "tasks_start" and data.get("kind") in KINDS:
            robot = app._robot(data.get("robot"))
            self._each(robot, lambda n: self._start(robot, n, data, out.get("id")))
        elif name == "tasks_stop":
            robot = app._robot(data.get("robot"))
            self._each(robot, lambda n: self._stop(robot, n, int(data["id"])))
        elif name == "tasks_point":
            robot = app._robot(data.get("robot"))
            self._each(robot, lambda n: app._tasks_action("point", {**data, "robot": n, "link": self._frame(robot, n, data.get("link"))}))
        elif name == "preview_go":
            robot = data.get("robot") or app.selected
            q = [float(x) for x in app.robots[robot].q_sliders]
            self._each(robot, lambda n: self._start(robot, n, {"kind": "home", "params": {"q": q}}, out.get("id")))

    def match(self, robot: str) -> dict:
        q = self.app.teleop.robots[robot].measured()
        if q is None:
            raise RuntimeError(f"no state from {robot}: is its runner running?")
        if not self.others(robot):
            raise RuntimeError(f"{robot} has no mirror")
        self._each(robot, lambda n: self._start(robot, n, {"kind": "home", "params": {"q": [float(x) for x in q]}}, None))
        return {}

    # ---- what the page shows ----
    def state(self) -> dict:
        names = list(self.app.teleop.robots)
        return {"group": list(self.group), "why_not": {a: {b: self.why_not(a, b) for b in names if b != a} for a in names}}

    def event(self) -> dict | None:
        """Each robot of the group now: its joints, torque, load, tool, how far it is from its target, how far the last push moved its tool."""
        if not self.group:
            return None
        app, out = self.app, {}
        for n in self.group:
            tr = app.teleop.robots[n]
            q = tr.measured()
            stuck = next((x["message"] for x in app.tasks.robots[n].table() if x["kind"] == "collision" and x["state"] == "running"), None)
            row = {"signs": self.signs(self.group[0], n).tolist(), "stuck": stuck, "q": None if q is None else np.round(q, 5).tolist(), "tau": None, "load": app.robots[n].live_state_load(), "tool": None,
                   "error": None, "push_mm": None, "push_settled": None, "springs": [], "refused": self.errors.get(n), "message": None, "target": None, "planned": None}
            if q is not None:
                with app.teleop.lock:
                    now = app.teleop._now(tr)
                kin = app.robots[n].kin
                row["springs"] = [] if kin is None else [{"name": x["name"], "pull": round(x["pull"], 1), "tau": round(x["tau"], 3), "joint": x["joint"]}
                                                         for x in kin.spring_loads(q)]
                row.update(tool=now["tool"], error=now["error"], target=now["target"], planned=now["planned"], message=(now["run"] or {}).get("message"))
                tau = tr.live.tau if tr.live is not None else None
                row["tau"] = None if tau is None or not np.all(np.isfinite(tau)) else np.round(tau, 4).tolist()
                p = app.tasks.last_push.get(n)
                if p is not None:
                    a, b = (tr.kin().tip_pose(np.asarray(p[k], float))[0] for k in ("q0", "q1"))
                    row["push_mm"], row["push_settled"] = round(float(np.linalg.norm(b - a)) * 1e3, 3), bool(p["settled"])
            out[n] = row
        return {"group": list(self.group), "robots": out}
