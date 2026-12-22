"""Load tests of the Control tab: the torque each joint needs along a path, standing and moving.

A path is a straight line in joint space from a start pose to an end pose. Two tests, both made of a replay task (the controller drives
the arm; this module only plans the waypoints and reads the states the studio already follows, live.states):

* static: the path is cut into N samples; the arm goes to each, stops, and waits `dwell` s. The torque of each sample is the mean of the
  states where the arm stands there (every joint within a tolerance of the sample and nearly still): the holding torque at that pose and
  reach (the arm's weight, and a payload, no motion).
* moving: the arm goes from start to end in one smooth move at a given peak speed without stopping. The states of the move are binned by
  how far along the path they are: the torque (mean and largest) per bin: gravity plus the motion's own acceleration and friction.

The result is the joints' torques in N m (N for a prismatic joint), the pose, the tool's reach; the percentages of the rated and the
peak torque are worked out in the page, against the limits it shows (the Drives card's what-if values too).
"""
from __future__ import annotations

import threading
import time

import numpy as np

DT = 0.01          # s between the waypoints sent
LEAD = 0.6         # s standing before a moving test starts and after it ends
SETTLE = {"hold": 0.4, "timeout": 20.0}
TOL_Q = 0.012      # rad (m): a joint is "at" a static sample
TOL_DQ = 0.03      # rad/s: and still
BINS = 40
MAX_SAMPLES = 60


def quintic(n: int) -> np.ndarray:
    """Minimum-jerk blend 0 -> 1 in n steps (zero speed and acceleration at both ends)."""
    s = np.linspace(0.0, 1.0, max(n, 2))
    return 10 * s ** 3 - 15 * s ** 4 + 6 * s ** 5


def plan(q0, q1, mode: str, n: int, speed: float, dwell: float):
    """(t, q, samples): the waypoints of the test; samples: the joint poses of a static test (every one a stop), else None."""
    q0, q1 = np.asarray(q0, float), np.asarray(q1, float)
    d = q1 - q0
    rows, t_end = [q0.copy()], 0.0
    ts = [0.0]

    def hold(q, secs):
        nonlocal t_end
        k = max(int(round(secs / DT)), 1)
        for _ in range(k):
            t_end += DT
            ts.append(t_end)
            rows.append(q.copy())

    def move(a, b, peak):
        nonlocal t_end
        dist = float(np.max(np.abs(b - a)))
        T = max(1.875 * dist / max(peak, 1e-3), 0.3)  # a minimum-jerk move's peak speed is 1.875 x its mean
        k = max(int(round(T / DT)), 2)
        for w in quintic(k)[1:]:
            t_end += DT
            ts.append(t_end)
            rows.append(a + (b - a) * w)

    if mode == "static":
        samples = [q0 + d * s for s in np.linspace(0.0, 1.0, n)]
        hold(samples[0], dwell)
        for a, b in zip(samples[:-1], samples[1:]):
            move(a, b, speed)
            hold(b, dwell)
        return np.array(ts), np.array(rows), samples
    hold(q0, LEAD)
    move(q0, q1, speed)
    hold(q1, LEAD)
    return np.array(ts), np.array(rows), None


class Payload:
    """A point mass at the tool frame: the torque it adds to what the arm alone needs (gravity, and, moving, its inertia), by inverse dynamics
    of the arm's model with and without the mass. The simulator's measured torque is the arm's alone: the mass is added here."""

    LAG = 0.1  # s: the acceleration is the speed's change over this

    def __init__(self, kin, mass: float):
        self.kin, self.mass = kin, float(mass)
        self.hist: list[tuple[float, np.ndarray]] = []
        if self.mass > 0:
            pin = kin.pin
            self.m2 = kin.model.copy()
            fr = self.m2.frames[kin.tip]
            self.m2.inertias[fr.parentJoint] = self.m2.inertias[fr.parentJoint] + pin.Inertia(self.mass, np.array(fr.placement.translation), np.zeros((3, 3)))
            self.d2, self.d1 = self.m2.createData(), kin.model.createData()

    def _rnea(self, model, data, q, dq, ddq):
        k = self.kin
        v, a = np.zeros(model.nv), np.zeros(model.nv)
        v[k.idx], a[k.idx] = dq, ddq
        return np.asarray(k.pin.rnea(model, data, k._q(q), v, a))[k.idx]

    def delta(self, t: float, q, dq) -> np.ndarray:
        q, dq = np.asarray(q, float), np.asarray(dq, float)
        self.hist.append((t, dq))
        if self.mass <= 0:
            return np.zeros(len(q))
        ddq = np.zeros(len(q))
        for t0, d0 in reversed(self.hist[:-1]):
            if t - t0 >= self.LAG:
                ddq = (dq - d0) / (t - t0)
                break
        if len(self.hist) > 400:
            del self.hist[:200]
        return self._rnea(self.m2, self.d2, q, dq, ddq) - self._rnea(self.kin.model, self.d1, q, dq, ddq)


class LoadTest:
    def __init__(self, app):
        self.app = app
        self.runs: dict[str, dict] = {}
        self.lock = threading.Lock()
        self.guards: dict[str, object] = {}
        self.tips: dict[str, np.ndarray] = {}   # the tool positions of each robot's last scan

    def _guard(self, tr):
        """The runner's own collision check (Coal on the URDF's shapes) for the poses and paths of a test; None where it is not available."""
        key = tr.cfg.robot.name if hasattr(tr.cfg.robot, "name") else id(tr)
        if key not in self.guards:
            try:
                from robotnode.model import Guard, RobotModel

                model = RobotModel.load(tr.cfg.robot.urdf, list(tr.cfg.robot.joints))
                c = tr.cfg.runner.collision
                self.guards[key] = Guard(model, model.near_pairs(), c.margin, start=np.asarray(tr.cfg.robot.initial, float))
            except Exception:  # no Pinocchio/Coal here, or a model it cannot read: no check
                self.guards[key] = None
        return self.guards[key]

    # ---- state for the page ----------------------------------------------------------------------------------------------
    def state(self) -> dict:
        with self.lock:
            return {n: {k: v for k, v in r.items() if k not in ("thread", "stop") and not k.startswith("_")} for n, r in self.runs.items()}

    # ---- actions ---------------------------------------------------------------------------------------------------------
    def action(self, name: str, data: dict) -> dict:
        robot = self.app._robot(data.get("robot"))
        if name == "stop":
            r = self.runs.get(robot)
            if r and r.get("stop") is not None:
                r["stop"].set()
            tid = r.get("tid") if r else None
            if tid is not None:
                try:
                    self.app.tasks.robots[robot].stop(int(tid))
                except Exception:
                    pass
            return {}
        if name == "clear":
            with self.lock:
                self.runs.pop(robot, None)
            return {}
        if name == "scan":
            return self.scan(robot, int(data.get("samples", 3000)), int(data.get("seed", 0)), data.get("ranges"), bool(data.get("even", True)))
        if name == "show":
            return self.show(robot, data)
        if name != "start":
            raise ValueError(f"no loadtest action {name}")
        old = self.runs.get(robot)
        if old and old.get("state") in ("planning", "running"):
            raise ValueError("a load test is running: stop it first")
        tr = self.app.teleop.robots[robot]
        n = len(tr.cfg.robot.joints)
        q0, q1 = (np.asarray(data[k], float) for k in ("start", "end"))
        if q0.shape != (n,) or q1.shape != (n,):
            raise ValueError(f"start and end need {n} values (the joints' angles, radians)")
        mode = str(data.get("mode", "static"))
        if mode not in ("static", "moving"):
            raise ValueError("mode: static or moving")
        samples = int(data.get("samples", 7))
        if not 2 <= samples <= MAX_SAMPLES:
            raise ValueError(f"samples: 2 to {MAX_SAMPLES}")
        speed = float(data.get("speed", 0.5))
        dwell = float(data.get("dwell", 2.0))
        if speed <= 0 or dwell < 0.5:
            raise ValueError("speed above 0, dwell at least 0.5 s")
        if np.allclose(q0, q1):
            raise ValueError("the start and the end are the same pose")
        lo, hi = tr.lower, tr.upper
        bad = [tr.cfg.robot.joints[k] for k in range(n) if q0[k] < lo[k] - 1e-6 or q0[k] > hi[k] + 1e-6 or q1[k] < lo[k] - 1e-6 or q1[k] > hi[k] + 1e-6]
        if bad:
            raise ValueError(f"outside the joint limits: {', '.join(bad)}")
        payload = float(data.get("payload", 0.0))
        if payload < 0:
            raise ValueError("payload: 0 kg or more")
        guard = self._guard(tr)
        if guard is not None:   # the runner would hold the arm at a hit: say so before the test starts
            for w in np.linspace(0.0, 1.0, 120):
                hit = guard.check(q0 + (q1 - q0) * w)
                if hit is not None:
                    raise ValueError(f"the path hits {hit[0]} - {hit[1]} at {w * 100:.0f} % of the way: move an end")
        t, q, smp = plan(q0, q1, mode, samples, speed, dwell)
        stop = threading.Event()
        run = {"mode": mode, "state": "planning", "message": "sending the path", "progress": 0.0, "rows": [], "tid": None,
               "joints": list(tr.cfg.robot.joints), "start": q0.tolist(), "end": q1.tolist(), "duration": float(t[-1]),
               "samples": samples if mode == "static" else BINS, "speed": speed, "dwell": dwell, "payload": payload, "stop": stop, "wall": time.time()}
        with self.lock:
            self.runs[robot] = run
        th = threading.Thread(target=self._run, args=(robot, run, t, q, smp), daemon=True)
        run["thread"] = th
        th.start()
        return {"duration": float(t[-1])}

    # ---- the workspace scan ----------------------------------------------------------------------------------------------
    def scan(self, robot: str, samples: int, seed: int, ranges=None, even: bool = True) -> dict:
        """Poses the robot can stand in (no self-collision by the runner's own check, the tool not below the base plane) and, at each, what the
        arm's own weight asks of every joint (g) and what each kilogram at the tool adds (d): the page works out the payload each pose holds
        against the limits it shows (rated, peak, the Drives card's what-if values).

        ranges: [low, high] per joint to draw from (default: the joint limits). A torque does not depend on the first joint's angle (it turns the
        arm about the vertical), so a narrow range there costs nothing and leaves the samples to the joints that matter.
        even: pick the poses evenly over the tool's reach and height (random joint angles crowd near the base); else plain random joint angles."""
        tr = self.app.teleop.robots[robot]
        kin = tr.kin()
        n = len(tr.cfg.robot.joints)
        samples = int(np.clip(samples, 100, 8000))
        rng = np.random.default_rng(seed)
        lo = np.where(np.isfinite(tr.lower), tr.lower, -np.pi)
        hi = np.where(np.isfinite(tr.upper), tr.upper, np.pi)
        if ranges is not None:
            r = np.asarray(ranges, float)
            if r.shape != (n, 2):
                raise ValueError(f"ranges: {n} pairs of low, high")
            lo, hi = np.maximum(lo, np.minimum(r[:, 0], r[:, 1])), np.minimum(hi, np.maximum(r[:, 0], r[:, 1]))
            if np.any(hi < lo):
                raise ValueError("a sampling range is outside the joint's limits")
        guard = self._guard(tr)
        cand, tips = [], []
        tried = rejected = below = 0
        want = samples * (8 if even else 1)
        while len(cand) < want and tried < want * 8:
            tried += 1
            q = rng.uniform(lo, hi)
            p, _ = kin.tip_pose(q)
            if p[2] < 0.0:
                below += 1
                continue
            if guard is not None and guard.check(q) is not None:
                rejected += 1
                continue
            cand.append(q)
            tips.append(p)
        tips = np.array(tips).reshape(-1, 3)
        pick = list(range(len(cand)))
        if even and len(cand) > samples:   # round robin over cells of (reach, height): every cell that has poses gets its share
            reach = np.hypot(tips[:, 0], tips[:, 1])
            cr = np.minimum((reach / max(reach.max(), 1e-9) * 24).astype(int), 23)
            cz = np.minimum(((tips[:, 2] - tips[:, 2].min()) / max(np.ptp(tips[:, 2]), 1e-9) * 16).astype(int), 15)
            cells: dict[tuple, list[int]] = {}
            for k in rng.permutation(len(cand)):
                cells.setdefault((int(cr[k]), int(cz[k])), []).append(int(k))
            pick = []
            while len(pick) < samples:
                for c in list(cells):
                    pick.append(cells[c].pop())
                    if not cells[c]:
                        del cells[c]
                    if len(pick) >= samples:
                        break
        Q, G, D, reach, z, T = [], [], [], [], [], []
        for k in pick:
            q, p = cand[k], tips[k]
            J = kin.jacobian(q)[:3]
            Q.append(q)
            G.append(kin.inverse_dynamics(q, np.zeros(n), np.zeros(n)))   # gravity only (no speed, no acceleration)
            D.append(J.T @ np.array([0.0, 0.0, 9.81]))                   # the torque a kilogram at the tool asks to hold it
            reach.append(float(np.hypot(p[0], p[1])))
            z.append(float(p[2]))
            T.append(p)
        self.tips[robot] = np.array(T).reshape(-1, 3)
        r4 = lambda a: np.round(np.asarray(a, float), 4).tolist()  # noqa: E731
        return {"joints": list(tr.cfg.robot.joints), "q": r4(Q), "g": r4(G), "d": r4(D), "reach": r4(reach), "z": r4(z), "samples": len(Q),
                "tried": tried, "colliding": rejected, "below_base": below, "collision_check": guard is not None, "even": bool(even),
                "ranges": r4(np.stack([lo, hi], axis=1))}

    # ---- the 3D view -------------------------------------------------------------------------------------------------------
    def show(self, robot: str, data: dict) -> dict:
        """A sampled pose as a see-through robot in the 3D view (q: None hides it); the scan's tool positions as a coloured point cloud (colors: one
        [r, g, b] per pose of the last scan; None hides it)."""
        tr = self.app.teleop.robots[robot]
        scene = self.app.scene
        if "q" in data:
            q = data["q"]
            scene.ghost(robot, tr.cfg, None if q is None else np.asarray(q, float), key="loadtest")
        if "colors" in data:
            c = data["colors"]
            tips = self.tips.get(robot)
            if c is None or tips is None:
                scene.sample_cloud(robot, None, None)
            else:
                c = np.asarray(c, float)
                if len(c) != len(tips):
                    raise ValueError("colors: one per pose of the last scan")
                scene.sample_cloud(robot, tips, np.clip(c, 0, 255).astype(np.uint8))
        return {}

    # ---- the run -----------------------------------------------------------------------------------------------------------
    def _run(self, robot: str, run: dict, t, q, smp) -> None:
        app = self.app
        try:
            tk = app.tasks.robots[robot]
            tr = app.teleop.robots[robot]
            live = tr.live
            if live is None:
                raise ValueError("no link to the robot: the load test needs the running nodes")
            tid = tk.start_replay(t, q, q[0], {**SETTLE, "tol_q": app.settle_tol(robot)}, True, name="load test")
            run["tid"] = tid
            kin = tr.kin()
            comp = Payload(kin, run.get("payload", 0.0))
            run["_drive"] = self._drive(robot, len(tr.cfg.robot.joints))
            seen = live.n_states
            buf: list[tuple] = []  # (t, q, dq, tau) while the replay phase runs
            t_start = time.time()
            limit = float(t[-1]) + 120.0
            pushed = 0.0
            while not run["stop"].is_set():
                time.sleep(0.02)
                if time.time() - pushed > 0.5:   # the page follows the test
                    pushed = time.time()
                    app.changed()
                row = next((x for x in tk.table() if x["id"] == tid), None)
                if time.time() - t_start > limit:
                    raise TimeoutError("the test did not finish in time")
                if row is None:
                    continue
                st, ph = row["state"], row.get("phase")
                with live.lock:
                    new = [s for s in live.states if s[0] > seen]
                    seen = live.n_states
                if ph == "replay" and st == "running":
                    run["state"], run["message"] = "running", "on the path"
                    buf.extend((s[1], s[2], s[3], np.asarray(s[4], float) + comp.delta(s[1], s[2], s[3]), np.asarray(s[4], float)) for s in new)
                    run["progress"] = float(row.get("progress") or 0.0)
                    run["rows"] = self._analyse(run, buf, smp, kin, partial=True)
                elif st in ("pending", "running"):
                    run["state"], run["message"] = "planning", f"{ph or 'starting'} (to the start pose)"
                elif st == "error":
                    raise RuntimeError(row.get("message") or "the replay failed")
                else:
                    break
            run["rows"] = self._analyse(run, buf, smp, kin, partial=False)
            run["state"] = "stopped" if run["stop"].is_set() else "done"
            run["progress"] = 1.0 if run["state"] == "done" else run["progress"]
            run["message"] = f"{len([r for r in run['rows'] if r.get('n')])} of {len(run['rows'])} samples measured" if run["rows"] else "no samples"
        except Exception as e:  # shown, not raised: this is a thread
            run["state"], run["message"] = "error", str(e)
        finally:
            app.changed()

    def _drive(self, robot: str, n: int) -> dict:
        """The joints' armature, viscous damping and Coulomb friction as the simulator has them (the runner's actuator: dof_armature,
        dof_damping, dof_frictionloss): the model torque of a moving test needs them. Zeros where the actuator is not known."""
        out = {k: np.zeros(n) for k in ("armature", "damping", "friction")}
        try:
            rows = self.app.robots[robot].actuator_state().get("joints") or []
            if len(rows) == n:
                for k in out:
                    out[k] = np.array([float(r.get(k) or 0.0) for r in rows])
        except Exception:  # noqa: BLE001
            pass
        return out

    def _model(self, run: dict, kin, Q, DQ, DDQ) -> np.ndarray:
        """The model's torque per state: inverse dynamics of the arm (gravity, Coriolis, inertia), the rotors' armature times the acceleration,
        the damping and the friction (sign of the speed, where the joint moves), and the payload at the tool (inverse dynamics with the mass).
        The simulator's measured torque (with the payload added the same way) agrees with it."""
        dr = run.get("_drive") or {k: np.zeros(Q.shape[1]) for k in ("armature", "damping", "friction")}
        pay = Payload(kin, run.get("payload", 0.0))
        out = []
        for q, dq, ddq in zip(Q, DQ, DDQ):
            t = kin.inverse_dynamics(q, dq, ddq) + dr["armature"] * ddq + dr["damping"] * dq + dr["friction"] * np.sign(dq) * (np.abs(dq) > 1e-3)
            if pay.mass > 0:
                t = t + pay._rnea(pay.m2, pay.d2, q, dq, ddq) - pay._rnea(kin.model, pay.d1, q, dq, ddq)
            out.append(t)
        return np.array(out).reshape(len(Q), -1)

    def _analyse(self, run: dict, buf: list, smp, kin, partial: bool) -> list[dict]:
        if not buf:
            return []
        T = np.array([b[0] for b in buf])
        Q = np.array([b[1] for b in buf])
        DQ = np.array([b[2] for b in buf])
        TAU = np.array([b[3] for b in buf])
        zero = np.zeros(Q.shape[1])
        q0, q1 = np.asarray(run["start"]), np.asarray(run["end"])

        def pose(qq):
            p, _ = kin.tip_pose(qq)
            return float(np.hypot(p[0], p[1])), float(p[2])

        rows = []
        if run["mode"] == "static":
            for k, s in enumerate(smp):
                near = (np.max(np.abs(Q - s), axis=1) < TOL_Q) & (np.max(np.abs(DQ), axis=1) < TOL_DQ)
                idx = np.where(near)[0]
                reach, z = pose(s)
                row = {"i": k, "s": k / max(len(smp) - 1, 1), "reach": reach, "z": z, "q": s.tolist(), "n": 0}
                if len(idx) >= 5:
                    idx = idx[len(idx) // 3:]  # the settled part: the first third is the arrival's ringing
                    qs = Q[idx].mean(0)
                    row.update(n=len(idx), tau=TAU[idx].mean(0).tolist(), tau_max=np.abs(TAU[idx]).max(0).tolist(),
                               tau_model=self._model(run, kin, qs[None], zero[None], zero[None])[0].tolist())
                rows.append(row)
            return rows
        DDQ = None
        if not partial and len(T) > 5:   # the joints' acceleration: the speed's change, smoothed over ~20 ms (the states come every few ms)
            k = max(1, int(round(0.01 / max(float(np.median(np.diff(T))), 1e-4))))
            DDQ = np.zeros_like(DQ)
            DDQ[k:-k] = (DQ[2 * k:] - DQ[:-2 * k]) / (T[2 * k:] - T[:-2 * k])[:, None]
            # the payload's torque again with this acceleration (live, it had the speed's change over 0.1 s): the measured column and the
            # model then count the payload alike, and the measured one is the better for it
            pay = Payload(kin, run.get("payload", 0.0))
            if pay.mass > 0 and len(buf[0]) > 4:
                RAW = np.array([b[4] for b in buf])
                TAU = RAW + np.array([pay._rnea(pay.m2, pay.d2, q, dq, a) - pay._rnea(kin.model, pay.d1, q, dq, a) for q, dq, a in zip(Q, DQ, DDQ)])
        d = q1 - q0
        den = float(d @ d)
        s_of = np.clip(((Q - q0) @ d) / den, 0.0, 1.0)
        for b in range(BINS):
            lo, hi = b / BINS, (b + 1) / BINS
            idx = np.where((s_of >= lo) & (s_of < hi + (1e-9 if b == BINS - 1 else 0)) & (np.max(np.abs(DQ), axis=1) > 0.02))[0]
            qm = q0 + d * (lo + hi) / 2
            reach, z = pose(qm)
            row = {"i": b, "s": (lo + hi) / 2, "reach": reach, "z": z, "q": qm.tolist(), "n": int(len(idx))}
            if len(idx):
                row.update(tau=TAU[idx].mean(0).tolist(), tau_max=np.abs(TAU[idx]).max(0).tolist(),
                           speed=float(np.abs(DQ[idx]).max()))
                if not partial and DDQ is not None:
                    row["tau_model"] = self._model(run, kin, Q[idx], DQ[idx], DDQ[idx]).mean(0).tolist()
            rows.append(row)
        return rows
