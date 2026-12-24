"""A push, or a load, on the robot itself (its running simulator, not a replay): the arm goes to a pose of the Touch or the Load module's maps, and
a force on the tool grows until the arm gives way. So one sees what the numbers of the maps mean.

  push   the arm floats: its weight is carried and its drives are off, so only the joints' friction holds it. Below the smallest push it stands
         still, above it the first joint turns. The friction is the one the maps count with: the stated static friction, or the dynamic one with
         the motor's own drag through the gearing; a design that states none gets the usual one (codesign_sim.usual_friction)
  load   a weight on the tool, the drives hold the pose and know the load; the friction is the simulated drives' own, and what they state of it helps to hold. Past the arm's strength a motor is at its torque
         limit and the arm sinks

  moving    a home task takes the joints to the pose
  ready     there, held by the drives
  pushing   the force goes to what is asked for (robotnode's disturb task with a rate)
  released  a joint turned RELEASE, or Stop: no force, the drives hold the arm where it is
  failed    why, in `message`

MuJoCo only: nothing pushes a real arm."""
from __future__ import annotations

import time
from pathlib import Path

import numpy as np

RELEASE = 0.12        # rad (7 degrees): then the arm has visibly given way, and is held again
SAG = 0.02            # rad: a joint that sank this far under a load is not held any more
NEAR = 0.01           # rad: the arm is at the pose
AT_MOST = 5000.0      # N
G0 = 9.81             # m/s^2


def tip_on_body(kin, tip: str) -> tuple[str, list]:
    """The simulator's body that carries the tip frame (fixed links are merged into the one behind the last joint) and the tip's place in it (m)."""
    m = kin.model
    f = m.getFrameId(tip)
    joint, at, body = m.frames[f].parentJoint, m.frames[f].placement, f
    up = f
    while True:
        p = m.frames[up].parentFrame
        if p == up or m.frames[p].parentJoint != joint:
            break
        up = p
        if m.frames[up].type == kin.pin.FrameType.BODY:
            body = up
    return m.frames[body].name, (m.frames[body].placement.inverse() * at).translation.tolist()


class PushLive:
    def __init__(self, app):
        self.app, self.s = app, None
        self._designs: dict = {}

    # ---- what is asked ----
    def action(self, op: str, data: dict) -> dict:
        if op == "go":
            return self._go(data)
        if op == "stop":
            self._release("stopped")
        elif op == "clear":
            self._release("stopped")
            self.s = None
        else:
            raise ValueError(f"no push action {op}")
        return {"push_live": self.state()}

    def _design(self, f: Path):
        """(kinematics, friction, estimated) of a config, kept while the file stays as it is."""
        from robotnode.benchmark import design_of
        from robotnode.codesign import job
        from robotnode.codesign_sim import usual_friction
        from robotnode.config import load

        key = (str(f), f.stat().st_mtime)
        if key not in self._designs:
            cfg = load(f)
            kin, *_, B = design_of(cfg, job())
            guess = not np.any(np.asarray(B) > 0)
            self._designs = {key: (kin, usual_friction(cfg) if guess else np.asarray(B, float), guess)}
        return self._designs[key]

    def _go(self, data: dict) -> dict:
        """{config, q, kind: push or load, which: easy, hard, j1.. or none (outward; a push only), then: "" (only go there), "grow", "hold", force (N, for hold)}"""

        app = self.app
        f, q, then = app._bench_design(data), np.asarray(data.get("q") or [], float), str(data.get("then") or "")
        if then not in ("", "grow", "hold"):
            raise ValueError("then: grow or hold")
        name = next((n for n, rv in app.robots.items() if rv.cfg.path is not None and Path(rv.cfg.path).resolve() == f), None)
        if name is None:
            raise ValueError(f"{f.stem} is not in the open project: open a project with this arm, or look at the simulated replay")
        rv, tr = app.robots[name], app.teleop.robots[name]
        if rv.cfg.runner.kind != "mujoco":
            raise ValueError(f"{name} runs in {rv.cfg.runner.kind}: only the MuJoCo simulator can push the arm so")
        now = tr.measured()
        if rv.offline or now is None:
            raise RuntimeError(f"no state from {name}: is its simulator running?")
        if q.shape != now.shape or not np.all(np.isfinite(q)):
            raise ValueError("q needs a value for every joint")
        kind, which = str(data.get("kind") or "push"), str(data.get("which") or "")
        if kind not in ("push", "load"):
            raise ValueError("kind: push or load")
        kin, B, guess = self._design(f)
        feel = self._load(kin, f, q) if kind == "load" else self.feel(f, q, which)
        if not feel["need_n"] > 0:
            raise ValueError("the arm cannot hold its own weight at this pose" if kind == "load" else "this design states neither a friction nor a rated torque: any push moves it")
        force = data.get("force")
        force = 0.0 if force is None else float(force)
        if not 0 <= force <= AT_MOST:
            raise ValueError(f"force: 0 to {AT_MOST:g} N")
        s = self.s
        if s is not None and s["robot"] == name and s["phase"] == "pushing" and s["q"] == q.tolist() and (s["kind"], s["which"]) == (kind, which) \
                and not (s["moved_n"] is not None and force < feel["need_n"] and then == "hold"):   # (it gave way, and is to be seen holding: from the pose again)
            s["then"], s["force"] = then or s["then"], force   # the running push: another force
            self._aim()
            return {"push_live": self.state()}
        self._release("stopped")
        self._hits(rv, q, now)
        self.s = s = {"robot": name, "config": str(f), "q": q.tolist(), "which": which, "then": then, "force": force, "feel": feel, "kind": kind, "friction": None if kind == "load" else B.tolist(),
                      "estimate": guess and kind == "push", "phase": "ready", "message": "", "moved_n": None, "moved_joint": None, "force_n": 0.0, "turn": None, "tool_mm": 0.0, "task": None, "home": None, "t": time.monotonic()}
        if np.max(np.abs(now - q)) > NEAR:
            s["home"] = app._tasks_action("start", {"robot": name, "kind": "home", "params": {"q": q.tolist()}})["id"]
            s["phase"] = "moving"
        elif then:
            self._push()
        app.changed()
        return {"push_live": self.state()}

    def feel(self, f: Path, q, which: str) -> dict:
        from robotnode.codesign import feel_at, push_direction

        kin, B, guess = self._design(f)
        return {**feel_at(kin, q, B, push_direction(kin, q, B, which)), "estimate": guess}

    def _load(self, kin, f: Path, q) -> dict:
        """The largest weight the arm holds still at q (need_n, N), by the equation of the press force, with the simulator's own torque limits; and which joint is at
        its limit then."""
        from robotnode.codesign import side_aim, side_view
        from robotnode.config import load
        from robotnode.drive_arch import push_capacity
        from robotnode.runner.mujoco import actuator

        z, u = np.zeros(len(q)), np.array([0.0, 0.0, -1.0])
        g, a = kin.inverse_dynamics(q, z, z), kin.jacobian(q)[:3].T @ u
        lim = np.broadcast_to(np.asarray(actuator(load(f))["effort_limit"], float), len(q))
        each = [push_capacity(g[[i]], a[[i]], lim[[i]], 1.0) for i in range(len(q))]
        t = kin.tip_pose(q)[0]
        return {"q": [round(float(x), 5) for x in q], "need_n": float(min(each)), "joint": int(np.argmin(each)) + 1, "u": u.tolist(), "arm": side_view(kin, q, t), "aim": side_aim(t, u), "r": float(np.hypot(t[0], t[1])), "z": float(t[2])}

    def _hits(self, rv, q, now) -> None:
        """Refused: a pose at which the arm would touch itself or something around it (the maps look at the arm alone)."""
        from worldstudio.verify import WorldShapes, self_distances

        if rv.model.geom is None:
            return
        touching = {(a, b) for a, b, d in self_distances(rv.model, rv.cfg, now) if d < 0.002}   # (a closed gripper's fingers: as they are now)
        near = [x for x in self_distances(rv.model, rv.cfg, q) if (x[0], x[1]) not in touching][:1]
        if rv.cfg.world.objects or rv.cfg.world.ground or rv.cfg.world.assets:
            rv.shapes = rv.shapes or WorldShapes(rv.cfg, rv.model)
            near.append(rv.shapes.closest(q))
        for pair in near:
            if pair is not None and pair[2] < 0.002:
                raise ValueError(f"at this pose {pair[0]} would touch {pair[1]}: click another square")

    # ---- the steps ----
    def _tk(self):
        return self.app.tasks.robots[self.s["robot"]]

    def _row(self, tid) -> dict | None:
        return next((x for x in self._tk().table() if x["id"] == tid), None)

    def _push(self) -> None:
        s, tk = self.s, self._tk()
        link, point = tip_on_body(self._design(Path(s["config"]))[0], self.app.teleop.robots[s["robot"]].cfg.robot.tip)
        s.update(phase="pushing", t=time.monotonic(), moved_n=None, moved_joint=None, turn=None, tool_mm=0.0, force_n=0.0, message="")
        F, rate = self._goal()
        how = {"known": True, "moved": SAG} if s["kind"] == "load" else {"float": True}
        s["task"] = tk.start("disturb", {"link": link, "point": point, "force": F, "rate": rate, "release": RELEASE, "ramp": 0.0, "friction": s["friction"], **how})

    def _goal(self) -> tuple[list, float]:
        """The force the runner goes to and how fast: growing (a quarter of what the arm bears a second, to three times it), or the one asked for."""
        s = self.s
        need = s["feel"]["need_n"]
        F, rate = (3.0 * need, 0.25 * need) if s["then"] == "grow" else (s["force"], need)
        return (F * np.asarray(s["feel"]["u"])).tolist(), max(rate, 0.01)

    def _aim(self) -> None:
        F, rate = self._goal()
        self._tk().start("disturb", {"update": self.s["task"], "force": F, "rate": rate})

    def _release(self, message: str, phase: str = "released") -> None:
        s = self.s
        if s is None or s["phase"] in ("released", "failed"):
            return
        tk = self._tk()
        if s["phase"] == "pushing":   # no force, and the controller told where the arm is now
            tk.stop(s["task"])
            self.app._tasks_action("start", {"robot": s["robot"], "kind": "hold", "params": {"here": True}})
        if s["phase"] == "moving" and s["home"] is not None:
            tk.stop(s["home"])
        s.update(phase=phase, message=message, task=None, home=None, force_n=0.0)

    def step(self) -> None:
        s = self.s
        if s is None or s["phase"] in ("ready", "released", "failed"):
            return
        if self.app.estop or s["robot"] not in self.app.robots:
            self.s["phase"], self.s["message"] = "failed", "stopped by the E-stop"
            return
        now = time.monotonic()
        if s["phase"] == "moving":
            row = self._row(s["home"])
            if row is not None and row["state"] in ("stopped", "error"):
                self._release(row.get("message") or "the move was stopped", "failed")
            elif row is not None and row["state"] == "done":
                at = self.app.teleop.robots[s["robot"]].measured()
                if np.max(np.abs(at - np.asarray(s["q"]))) > 0.05:
                    self._release("the arm did not get there: something held it (a collision?)", "failed")
                elif np.max(np.abs(at - np.asarray(s["q"]))) < NEAR or now - s["t"] > 60:
                    s.update(phase="ready", home=None)
                    if s["then"]:
                        self._push()
            return
        push = self._row(s["task"])
        if push is not None and push["state"] in ("error", "stopped"):
            self._release(f"the simulator says: {push['message']}", "failed")
            return
        res = (push or {}).get("result") or {}
        if "force_n" not in res:
            if now - s["t"] > 3.0:
                self._release("the simulator is older than this page: restart the studio", "failed")
            return
        s.update({k: res.get(k) for k in ("force_n", "moved_n", "moved_joint", "turn")})
        q = self.app.teleop.robots[s["robot"]].measured()
        kin = self._design(Path(s["config"]))[0]
        s["tool_mm"] = round(1e3 * float(np.linalg.norm(kin.tip_pose(q)[0] - kin.tip_pose(q - np.asarray(s["turn"]))[0])), 1)
        if push["state"] == "done":
            self._release("the arm gave way: held again")

    def state(self) -> dict | None:
        s = self.s
        if s is None:
            return None
        return {**{k: s[k] for k in ("robot", "config", "q", "kind", "which", "then", "phase", "message", "moved_n", "moved_joint", "force_n", "turn", "tool_mm", "estimate")},
                "force": s["force"], "need_n": s["feel"]["need_n"], "joint": s["feel"]["joint"]}
