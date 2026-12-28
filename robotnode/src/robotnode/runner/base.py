"""The runner's loop, the same for a simulator and (later) the real robot: each step the newest command is applied, the
robot steps, and every `publish_every` steps its state goes out.

A command's parts, per joint: the target angle and speed, a feed-forward torque, the gains. Missing (NaN): no target
angle means no position term; no speed, 0; no torque, 0; no gains, the runner's (config runner.kp, kd). Before the
first command, and when commands stop for `command_timeout` s (wall time), the robot is held where it is with the
runner's gains (the actuator's: runner.actuator kp, kd) and, in a simulator, the model's gravity torque (controller.feedforward; a
real arm holds with its gains alone).

The collision check (runner.collision.check: coal), the same for every backend: robotnode.model's Guard, Pinocchio + Coal on the
URDF's own shapes (meshes as they are, not a simulator's hulls), on the pairs that can come within 5 cm somewhere in
the joints' ranges, at the measured angles of every published state. A pair closer than `margin` is a hit: logged
(when it starts, and the closest it came when it ends), in `hits`; on_hit: hold also holds the robot where it is and
ignores commands from then on.

A robot (a backend) has: names, dt, kp, kd (its gains), state() -> (t, q, dq, tau), apply(q, dq, tau_ff, kp, kd),
step(), close().
"""

from __future__ import annotations

import time

import numpy as np

from robotnode.config import SENSOR_UNITS, Config


class Runner:
    def __init__(self, cfg: Config, robot, bus=None, log=print):
        from robotnode.link import RobotSide

        self.cfg, self.robot, self.log = cfg, robot, log
        self.side = RobotSide(cfg, bus)
        self.kp = cfg.runner.kp if cfg.runner.kp is not None else robot.kp
        self.kd = cfg.runner.kd if cfg.runner.kd is not None else robot.kd
        self.k = 0
        self.cmd = None
        self.cmd_at = None  # wall time the newest command came
        self.hold_q = None
        self.held = False
        self.put_back = None   # after a reset: (the pose, until when): the controller's commands for the old pose are not obeyed
        self.commands = 0
        self.guard = self._guard() if cfg.runner.collision.check == "coal" else None
        self._kin = self._gravity_model()
        self._grav = (None, None)   # (a held pose, its gravity torque)
        self.hits: list[dict] = []  # a hit: pair, from t, to t, closest m
        self._hit = None  # the hit going on
        self.tripped = False
        # what the controller reads (runner.sensor: a real drive's delay, noise, encoder): the physics and the tasks keep the true state
        from robotnode.runner.sensor import SensorModel

        # the drives' own (the actuator's sensor:, the hardware's defaults), runner.sensor's values over them key by key
        from robotnode.runner.sensor import parse

        reads = {**parse((cfg.runner.actuator or {}).get("sensor") or {}, "actuator.sensor"), **cfg.runner.sensor}
        self.sensor = SensorModel(reads) if reads and cfg.runner.kind != "hardware" else None
        if self.sensor is not None and not self.sensor.active:
            self.sensor = None
        self.watchers: list = []  # callables (t, q, dq, tau) at the publish rate, the true state: what follows the arm outside the physics
        self.trip_task = 0  # the task row that says the collision check holds the robot (until a reset)
        from robotnode.tasks import RequestInbox, TaskBoard

        self.requests = RequestInbox(cfg, bus)  # tasks: the runner serves disturb (robotnode/tasks.py)
        self.board = TaskBoard(cfg, "runner", bus)
        self.disturb: dict[int, dict] = {}
        self.sensor_w = None  # link.sensors (Signals): the config's sensors, with each state
        channels = cfg.sensor_channels()
        if channels:
            if hasattr(robot, "sensors"):
                from linkmsg import Signals

                from robotnode.assets import world_sensors
                from robotnode.link import _writer

                units = {s.name: SENSOR_UNITS[s.kind] for s in cfg.sensors}
                units.update({w["name"]: "0/1, m" if w["kind"] == "ir_sensor" else "beams, 0/1" for w in world_sensors(cfg.world)})
                self.sensor_w = _writer(cfg.link.sensors, Signals, channels, {"units": units}, bus)
            else:
                log(f"[runner] sensors: the {cfg.runner.kind} runner simulates none (MuJoCo and Isaac do): not sent")

    def _guard(self):
        from robotnode.model import Guard, RobotModel

        c = self.cfg.runner.collision
        try:
            model = RobotModel.load(self.cfg.robot.urdf, list(self.cfg.robot.joints))
        except ImportError as e:
            raise ImportError(f"runner.collision.check coal needs Pinocchio here ({e}): set check: none") from e
        for w in model.warnings:
            self.log(f"[collision] {w}")
        g = Guard(model, model.near_pairs(log=self.log), c.margin, start=np.asarray(self.cfg.robot.initial, float))
        self.log(f"[collision] Coal check: {len(g.active)} pairs that can come close, margin {c.margin * 1e3:g} mm, "
                 f"on a hit: {c.on_hit}")
        return g

    def _check(self, t: float, q: np.ndarray) -> None:
        hit = self.guard.check(q)
        if hit is None:
            if self._hit is not None:
                h = self._hit
                h["to"] = t
                self.log(f"[collision] {h['pair'][0]} - {h['pair'][1]}: clear at t {t:.3f} s (closest "
                         f"{h['closest'] * 1e3:.1f} mm)")
                self._hit = None
            return
        a, b, dist, margin = hit
        if self._hit is not None and self._hit["pair"] == (a, b):
            self._hit["closest"] = min(self._hit["closest"], dist)
            return
        self._hit = {"pair": (a, b), "from": t, "to": None, "closest": dist, "margin": margin}
        self.hits.append(self._hit)
        hold = self.cfg.runner.collision.on_hit == "hold"
        self.log(f"[collision] {a} - {b}: {dist * 1e3:.1f} mm apart (margin {margin * 1e3:g} mm) at t {t:.3f} s"
                 + ("; holding where it is, commands ignored" if hold and not self.tripped else ""))
        if hold and not self.tripped:
            self.tripped = True
            self.hold_q = q.copy()
            self.trip_task = (self.trip_task or 1_000_000_000) + 1  # (an id no request uses) a task row of its own, so the studio can show why the arm does not move
            self.board.add({"id": self.trip_task, "kind": "collision", "params": {"pair": [a, b]}}, t, "running",
                            f"holding: {a} - {b} {dist * 1e3:.1f} mm apart (margin {margin * 1e3:g} mm); commands ignored until a reset")

    def _gravity_model(self):
        """The model that holds the arm's weight while no command does (else it sags, and swings as it does); None: the gains alone.
        Not on real motors (nothing there but the gains), nor under a joint_controller of your own (it may add gravity itself)."""
        c = self.cfg
        if c.runner.kind == "hardware" or c.runner.joint_controller or not c.controller.feedforward:
            return None
        try:
            from robotnode.control.kinematics import Kinematics

            return Kinematics(c.robot.urdf, list(c.robot.joints), c.robot.tip)
        except Exception as e:  # noqa: BLE001  (no Pinocchio here, or a model it does not take)
            self.log(f"[runner] holding without gravity compensation: {type(e).__name__}: {e}")
            return None

    def _hold(self, pose: np.ndarray):
        z = np.zeros_like(pose)
        if self._kin is None:
            return pose, z, z, self.kp, self.kd
        if self._grav[0] is None or not np.array_equal(self._grav[0], pose):
            self._grav = (pose.copy(), self._kin.inverse_dynamics(pose, z, z))
        return pose, z, self._grav[1], self.kp, self.kd

    def _target(self, q: np.ndarray):
        now = time.monotonic()
        c = self.side.command()
        if c is not None:
            self.cmd, self.cmd_at, self.held = c, now, False
            self.commands += 1
        if self.tripped:  # the collision check stopped it
            return self._hold(self.hold_q)
        stale = self.cmd is None or now - self.cmd_at > self.cfg.runner.command_timeout
        if stale:
            if not self.held:
                self.hold_q, self.held = q.copy(), True
                if self.cmd is not None:
                    self.log(f"[runner] no command for {self.cfg.runner.command_timeout:g} s: holding where it is")
            return self._hold(self.hold_q)
        c = self.cmd
        if self.put_back is not None:   # the controller goes on from the old pose until it is told (a hold with here:)
            pose, until = self.put_back
            if now < until and np.max(np.abs(np.asarray(c.q, float) - pose)) > 0.05:
                return self._hold(pose)
            self.put_back = None
        fill = lambda a, d: np.where(np.isfinite(a), a, d)  # noqa: E731
        return c.q, fill(c.dq, 0.0), fill(c.tau_ff, 0.0), fill(c.kp, self.kp), fill(c.kd, self.kd)

    # ---- tasks: reset, disturb (its force over time: disturb_gain, below the class) -------------------------------------------------------------------------------------
    def _reading(self, t, q, dq, tau):
        """What the controller is sent: the true state, or (runner.sensor) the late, noisy, rounded reading."""
        return (t, q, dq, tau) if self.sensor is None else self.sensor.read(t, q, dq, tau)

    def _reset(self, req: dict, t: float, p: dict) -> None:
        """Put the joints back (all to the initial pose, or the named ones, or to p["q"]), speeds zero; clear the collision
        hold and the forces. The cause of a freeze is in the result: a collision hold (the pair), or none."""
        try:
            if not hasattr(self.robot, "set_state"):
                raise ValueError(f"the {self.cfg.runner.kind} runner cannot put the joints anywhere (only a simulator can)")
            joints = list(self.cfg.robot.joints)
            _, q, _, _ = self.robot.state()
            q = np.asarray(q, float).copy()
            to = np.asarray(self.cfg.robot.initial if p.get("q") is None else p["q"], float)
            if to.shape != q.shape or not np.all(np.isfinite(to)):
                raise ValueError(f"q: {len(joints)} angles")
            names = p.get("joints")
            pick = list(range(len(joints))) if not names else [joints.index(str(n)) for n in names]
            q[pick] = to[pick]
        except (ValueError, KeyError, TypeError) as e:
            self.board.refuse(req, t, f"refused: {e}")
            self.log(f"[task] {req['id']} reset refused: {e}")
            return
        cause = None
        if self.tripped:
            cause = " - ".join(self._hit["pair"]) if self._hit else "collision"
        self.robot.set_state(q)
        if self.sensor is not None:
            self.sensor.reset()
        for tid in list(self.disturb):
            self.board.end(tid, t, "stopped", "ended by a reset", **_touch(self.disturb.pop(tid)))
        if getattr(self.robot, "set_wrenches", None) is not None:
            self.robot.set_wrenches({})
            self._wrenched = False
        self.tripped, self._hit, self.held, self.cmd = False, None, False, None
        self.put_back = (q.copy(), time.monotonic() + 2.0)
        if self.guard is not None:
            self.guard.check(q)  # the pose the joints are in now
        if self.trip_task:
            self.board.end(self.trip_task, t, "done", "cleared by a reset")
        self.board.add(req, t, "done", f"{len(pick)} joint(s) put back" + (f"; the collision hold ({cause}) cleared" if cause else "; no collision hold was on"))
        self.board.end(req["id"], t, "done", self.board.tasks[req["id"]]["message"], cleared=cause or "")
        self.log(f"[task] {req['id']} reset: {[joints[i] for i in pick]} to {np.round(q[pick], 4).tolist()} rad"
                 + (f"; the collision hold ({cause}) cleared" if cause else ""))

    def _tasks(self, t: float) -> None:
        from robotnode.tasks import KINDS

        for req in self.requests.poll():
            if req["action"] == "stop":
                if req["id"] in self.disturb:
                    d = self.disturb.pop(req["id"])
                    self.board.end(req["id"], t, "stopped", "stopped", **_touch(d))
                    if d.get("float") or d.get("known"):
                        self._held_again()
                    self.log(f"[task] {req['id']} stopped")
                continue
            if KINDS.get(req["kind"], {}).get("node") != "runner":
                continue
            p = req["params"]
            if req["kind"] == "reset":
                self._reset(req, t, p)
                continue
            if p.get("update") is not None:   # a running push with a rate: a new force to go to
                try:
                    d, f = self.disturb.get(int(p["update"])), np.asarray(p.get("force", [0, 0, 0]), float)
                    if d is not None and d.get("rate") and f.shape == (3,) and np.all(np.isfinite(f)):
                        d["f"], d["rate"] = f, max(float(p.get("rate") or d["rate"]), 1e-3)
                except (ValueError, TypeError) as e:   # (a bad request never ends the runner: on motors the arm would drop)
                    self.log(f"[task] {req['id']} disturb update refused: {e}")
                continue
            try:
                if not hasattr(self.robot, "set_wrenches"):
                    raise ValueError(f"the {self.cfg.runner.kind} runner applies no external force")
                link = str(p.get("link") or self.cfg.robot.tip)
                f = np.asarray(p.get("force", [0, 0, 0]), float)
                tau = np.asarray(p.get("torque", [0, 0, 0]), float)
                # where the force acts: m from the link's origin, in the link's frame; not given: at its centre of mass (as before)
                given = p.get("point") is not None
                point = np.asarray(p.get("point") if given else [0, 0, 0], float)
                if f.shape != (3,) or tau.shape != (3,) or point.shape != (3,) or not (np.all(np.isfinite(f)) and np.all(np.isfinite(tau)) and np.all(np.isfinite(point))):
                    raise ValueError("force, torque and point: 3 numbers each")
                at_point = given and hasattr(self.robot, "link_frame")
                if given and not at_point and np.any(point):
                    raise ValueError(f"the {self.cfg.runner.kind} runner applies a force at the centre of mass only (no point offset)")
                # the direction: world (fixed, like a weight) or link (the link's own axes: it turns with the link)
                frame = str(p.get("frame") or "world")
                if frame not in ("world", "link"):
                    raise ValueError(f"frame is {frame}: world or link")
                if frame == "link" and not hasattr(self.robot, "link_frame"):
                    raise ValueError(f"the {self.cfg.runner.kind} runner applies a force in the world frame only")
                dur = p.get("duration")
                dur = None if dur in (None, "", 0) else float(dur)
                profile = str(p.get("profile") or "step")
                if profile not in PROFILES:
                    raise ValueError(f"profile is {profile}: {', '.join(PROFILES)}")
                freq = float(p.get("freq", 1.0) or 1.0)
                if profile in ("sine", "sine_pos") and not 0 < freq <= 50:
                    raise ValueError("freq: above 0 and at most 50 Hz")
                live = None
                if p.get("rate"):   # a push steered while it runs: the force goes to `force` (and to each update's) at `rate` N/s
                    rub = None if p.get("friction") is None else np.asarray(p["friction"], float)
                    if rub is not None and (not hasattr(self.robot, "set_friction") or rub.shape != (len(self.cfg.robot.joints),) or not np.all(np.isfinite(rub)) or np.any(rub < 0)):
                        raise ValueError(f"friction: a value of at least 0 for each joint, in MuJoCo only (this is the {self.cfg.runner.kind} runner)")
                    if (p.get("float") or p.get("known")) and not hasattr(self.robot, "carry"):
                        raise ValueError(f"the {self.cfg.runner.kind} runner cannot hold the arm for a push (MuJoCo only)")
                    live = {"rate": max(float(p["rate"]), 1e-3), "now": np.zeros(3), "release": float(p.get("release") or 0.0), "friction": rub, "float": bool(p.get("float")), "known": bool(p.get("known")), "give": float(p.get("moved") or self.MOVED), "q0": None, "moved": None, "said": 0}
                body = None
                if p.get("contact") is not None:   # a soft body touching the arm: `force` is only its direction (robotnode/contact.py)
                    from robotnode.contact import BodyContact

                    if not np.any(f) or np.any(tau) or frame != "world":
                        raise ValueError("contact: force gives the direction (not zero, the world frame), and no torque")
                    if not hasattr(self.robot, "link_frame"):
                        raise ValueError(f"the {self.cfg.runner.kind} runner cannot say where a link is: no contact")
                    try:
                        body = BodyContact(**dict(p["contact"]))
                    except TypeError as e:
                        raise ValueError(f"contact: k, m, loss, press, speed, gap ({e})") from None
                    f = f / np.linalg.norm(f)
                ramp = max(float(p.get("ramp", 0.05) or 0.0), 0.0)
                self.robot.set_wrenches({link: (np.zeros(3), np.zeros(3))})  # the link is there
            except (ValueError, KeyError, TypeError, IndexError, ArithmeticError) as e:
                self.board.refuse(req, t, f"refused: {e}")
                self.log(f"[task] {req['id']} disturb refused: {e}")
                continue
            self.disturb[req["id"]] = {"link": link, "f": f, "tau": tau, "point": point if at_point else None, "t0": t, "duration": dur, "frame": frame,
                                       "ramp": ramp, "profile": profile, "freq": freq, "contact": body, **(live or {})}
            if body is not None:
                self.board.add(req, t, "running", f"a soft body ({body.k / 1000:g} N/mm, {'trapped' if body.m is None else f'{body.m:g} kg'}) on {link}, pushing along {np.round(f, 2).tolist()}")
                self.log(f"[task] {req['id']} contact: {link}, {p['contact']}")
                continue
            self.board.add(req, t, "running", f"{np.round(f, 2).tolist()} N, {np.round(tau, 2).tolist()} N m ({frame} frame) on {link}" + (f" at {np.round(point * 1000, 1).tolist()} mm from its origin" if at_point else "")
                           + (f" for {dur:g} s" if dur else " until stopped") + ("" if profile == "step" else f", {PROFILES[profile]}" + (f" at {freq:g} Hz" if profile.startswith("sine") else "")))
            self.log(f"[task] {req['id']} disturb: {link}, force {f.tolist()} N, torque {tau.tolist()} N m")
        rub = next((d["friction"] for d in self.disturb.values() if d.get("friction") is not None), None)
        if rub is not getattr(self, "_rubs", None):   # the friction a push assumes, while it runs
            self.robot.set_friction(rub)
            self._rubs = rub
        if not self.disturb and not getattr(self, "_wrenched", False):
            return
        wrenches: dict[str, list] = {}
        for tid, d in list(self.disturb.items()):
            e = t - d["t0"]
            if d["duration"] is not None and e >= d["duration"]:
                self.disturb.pop(tid)
                self.board.end(tid, t, "done", "done", applied=d["duration"], **_touch(d))
                continue
            if d.get("contact") is not None:
                o, R, com = self.robot.link_frame(d["link"])
                at = com if d["point"] is None else o + R @ d["point"]
                x = float(at @ d["f"])
                mass = getattr(self.robot, "point_motion", None)   # (the point's speed and apparent mass along the push; without: from its places)
                v, m = mass(d["link"], at, d["f"]) if mass is not None else ((x - d.get("x", x)) / self.robot.dt, None)
                f_k = d["contact"].step(x, v, self.robot.dt, m) * d["f"]
                d["x"] = x
                w = wrenches.setdefault(d["link"], [np.zeros(3), np.zeros(3)])
                w[0], w[1] = w[0] + f_k, w[1] + np.cross(at - com, f_k)
                if d["duration"] is not None:
                    self.board.update(tid, progress=round(min(e / d["duration"], 1.0), 3))
                continue
            k = disturb_gain(d.get("profile", "step"), e, d["duration"], d["ramp"], d.get("freq", 1.0))
            w = wrenches.setdefault(d["link"], [np.zeros(3), np.zeros(3)])
            f_k, tau_k = k * d["f"], k * d["tau"]
            if d.get("rate"):
                if self._steer(tid, d, t):
                    self.disturb.pop(tid)
                    self._held_again()
                    continue
                f_k = d["now"].copy()
            if d.get("point") is not None or d.get("frame") == "link":
                o, R, com = self.robot.link_frame(d["link"])
                if d.get("frame") == "link":   # given in the link's axes: turned with the link, this step
                    f_k, tau_k = R @ f_k, R @ tau_k
                if d.get("point") is not None:   # the force at the link's origin plus the point: about the centre of mass, plus (p - com) x f
                    tau_k = tau_k + np.cross(o + R @ d["point"] - com, f_k)
            w[0], w[1] = w[0] + f_k, w[1] + tau_k
            if d["duration"] is not None:
                self.board.update(tid, progress=round(min(e / d["duration"], 1.0), 3))
        self.robot.set_wrenches({k: tuple(v) for k, v in wrenches.items()})
        self._wrenched = bool(wrenches)

    def _held_again(self) -> None:
        """After a steered push: the drives hold the arm where it is, not where it was, until the controller knows (a hold with here:)."""
        self.put_back = (np.asarray(self.robot.state()[1], float).copy(), time.monotonic() + 2.0)

    def _drive(self, q) -> None:
        """The drives' step: the command; during a steered push with `float`, no drive at all, the arm's weight carried; with `known`, the command plus
        the joint torque that carries the push (a load the controller was told of)."""
        cmd = self._target(q)
        live = [d for d in self.disturb.values() if d.get("rate")]
        if any(d["float"] for d in live):
            self.robot.carry()
            return
        for d in live:
            if d["known"] and np.any(d["now"]):
                o, R, com = self.robot.link_frame(d["link"])
                cmd = (*cmd[:2], cmd[2] - self.robot.push_torque(d["link"], com if d["point"] is None else o + R @ d["point"], d["now"]), *cmd[3:])
        self.robot.apply(*cmd)

    CALM = (0.3, 1.0)   # s without force at the start of a push with float, and with known (the controller's own friction compensation fades there)
    SHAKE = 0.5         # rad/s of a joint that should stand still
    MOVED = 0.001   # rad: a joint that turned this far under a growing push has let go

    def _steer(self, tid: int, d: dict, t: float) -> bool:
        """A steered push's step: the force nearer to where it should be, and when the first joint lets go (result: force_n now, moved_n and
        moved_joint at that moment, turn: each joint's way in rad). True: a joint went further than `release`, the push is over."""
        q = np.asarray(self.robot.state()[1], float)
        if d["q0"] is None:
            d["q0"] = q.copy()
        d["n"] = d.get("n", 0) + 1
        if d["n"] * self.robot.dt < (self.CALM[1] if d["known"] else self.CALM[0] if d["float"] else 0.0):   # the arm comes to rest first under the changed friction and drives
            d["q0"] = q.copy()
            return False
        if d["known"] and "calm" not in d:   # drives that shake by themselves cannot show what they hold
            v = np.abs(np.asarray(self.robot.state()[2], float))
            d["calm"], j = True, int(np.argmax(v))
            if v[j] > self.SHAKE:
                self.board.end(tid, t, "error", f"joint {j + 1} shakes without any load ({v[j]:.1f} rad/s): its damping gain kd is too high for its small inertia (the kd limit in the Drives card)")
                return True
        step = d["f"] - d["now"]
        size, most = float(np.linalg.norm(step)), d["rate"] * self.robot.dt
        d["now"] = d["f"].copy() if size <= most else d["now"] + step * (most / size)
        if not np.any(d["now"]):   # not pushed yet: what moves until then is not the push's
            d["q0"] = q.copy()
        turn = q - d["q0"]
        j = int(np.argmax(np.abs(turn)))
        if d["moved"] is None and abs(turn[j]) > d["give"]:
            d["moved"] = (round(float(np.linalg.norm(d["now"])), 4), j + 1)
        over = d["release"] > 0 and abs(turn[j]) > d["release"]
        d["said"] += 1
        if over or d["said"] % max(1, int(0.05 / self.robot.dt)) == 0:
            res = {"force_n": round(float(np.linalg.norm(d["now"])), 4), "force": np.round(d["now"], 4).tolist(), "turn": np.round(turn, 5).tolist(),
                   "moved_n": d["moved"][0] if d["moved"] else None, "moved_joint": d["moved"][1] if d["moved"] else None}
            self.board.end(tid, t, "done", "let go: the arm moved far enough", **res) if over else self.board.update(tid, result=res)
        return over

    def tick(self) -> None:
        t, q, dq, tau = self.robot.state()
        self._tasks(t)
        self.board.publish(t)
        if self.sensor is not None:
            self.sensor.push(t, q, dq, tau)
        if self.k % self.cfg.runner.publish_every == 0:
            self.side.publish(*self._reading(t, q, dq, tau))
            for w in self.watchers:
                w(t, q, dq, tau)
            if self.sensor_w is not None:
                self.sensor_w.write(t=t, values=self.robot.sensors())
            if self.guard is not None:
                self._check(t, q)
        self._drive(q)
        self.robot.step()
        self.k += 1

    def run(self, duration: float | None = None, poll=None, stop=None) -> None:
        """Steps until `duration` s of the robot's time (None: the config's; still None: until stop() is true or
        Ctrl-C). Paced to the wall clock at runner.speed (0: as fast as it goes). poll(): called after every step
        (a controller in the same process)."""
        duration = self.cfg.runner.duration if duration is None else duration
        from robotnode.perf import Perf

        speed, dt = self.cfg.runner.speed, self.robot.dt
        wall0, k0 = time.monotonic(), self.k
        self.perf = Perf(dt, speed)  # the loop's pace: in the runner's task table (the studio's simbar)
        clock, busy, n = time.perf_counter, 0.0, 0
        try:
            while duration is None or (self.k - k0) * dt < duration - 1e-12:
                c0 = clock()
                self.tick()
                busy += clock() - c0
                n += 1
                if n >= 25:
                    snap = self.perf.add(self.k * dt, n, busy)
                    busy, n = 0.0, 0
                    if snap is not None:
                        self.board.set_perf(snap)
                if poll is not None:
                    poll()
                if stop is not None and stop():
                    break
                if speed > 0:
                    wait = wall0 + (self.k - k0) * dt / speed - time.monotonic()
                    if wait > 0:
                        time.sleep(wait)
        except KeyboardInterrupt:
            self.log("[runner] stopped")
        t, q, dq, tau = self.robot.state()
        self.side.publish(*self._reading(t, q, dq, tau))


def _touch(d: dict) -> dict:
    """What a contact did (its task's result): the largest force (N), depth (mm) and the impulse (N s)."""
    c = d.get("contact")
    return {} if c is None else {"peak_n": round(c.peak, 2), "depth_mm": round(1e3 * c.depth, 3), "impulse_ns": round(c.impulse, 4)}


PROFILES = {"step": "a step (ramped over `ramp` s)", "smooth": "an S-curve (smoothstep over `ramp` s, on and off)",
            "sine": "a sine about zero (+F to -F)", "sine_pos": "a sine from 0 to F (1 - cos)"}


def disturb_gain(profile: str, e: float, duration, ramp: float, freq: float = 1.0) -> float:
    """The share of the disturb's force (and torque) at e s from its start: its profile over time, the same in the runner, the push test
    and the page's preview.
      step      0 to 1 linearly over ramp, held, and down over ramp before the end (ramp 0: a true step)
      smooth    the same with a smoothstep (3 s^2 - 2 s^3): no jump in the force's rate either
      sine      sin(2 pi freq e): the force swings +F to -F; eased in and out over ramp
      sine_pos  (1 - cos(2 pi freq e)) / 2: 0 to F and back, never pulling the other way"""
    r = max(float(ramp), 0.0)
    left = float("inf") if duration is None else float(duration) - e
    s = 1.0 if r <= 0 else max(0.0, min(e / r, 1.0, left / r))   # the envelope's linear part
    if profile == "smooth":
        return s * s * (3.0 - 2.0 * s)
    if profile == "sine":
        env = s * s * (3.0 - 2.0 * s)
        return env * float(np.sin(2.0 * np.pi * freq * e))
    if profile == "sine_pos":
        off = 1.0 if r <= 0 else max(0.0, min(1.0, left / r))   # (it starts at 0 by itself; eased out at the end)
        return 0.5 * (1.0 - float(np.cos(2.0 * np.pi * freq * e))) * off * off * (3.0 - 2.0 * off) * (1.0 if left > 0 else 0.0)
    return s

