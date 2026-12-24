"""The co-design metrics by simulation: the same questions as robotnode/codesign.py, put to a simulated arm (MuJoCo) instead of the equations, at the
same poses, so that the two can be compared pose by pose.

  load    a mass on the tool; a servo with the drives' torque limits lifts it 13 mm and lowers it again, speeding up and slowing down at 2 m/s^2. The
          largest mass with which the tool stays within 0.1 mm of the path
  press   the arm holds its pose while a push (down, in, left or right on the tool) grows; the largest it holds in all four, within 0.1 mm
  stop    the tool moves at the job's speed, the command becomes the present position, the design's own gains and torque limits brake: the largest way
          of the tool, the worst of six directions
  speed   the highest tool speed whose simulated stop stays within the job's distance
  touch   along one direction a pose: the push that turns a joint against its dry friction, and the peak force on a spring (a hand) the tool meets
  reach   the tool's place with the arm stretched out level

What the simulation has and the equations leave out: the arm's inertia and weight change as it moves, and Coriolis and centrifugal forces. What both
leave out (so their agreement says nothing about it): friction while lifting and stopping, self-collisions, the drives' speed limits, delays, bending.
Both read the same URDF and drives: a wrong mass there is wrong in both."""
from __future__ import annotations

import numpy as np

from robotnode import codesign as cd
from robotnode import drive_arch as da
from robotnode.design_tests import G0, even_poses, level_pose
from robotnode.drive_verify import _Arm

SIM_PARTS = ("load", "stop", "speed", "touch")
TOL = {"load_kg": (0.05, 0.05), "press_n": (0.05, 1.0), "reach_m": (0.01, 1e-3), "stop_load_mm": (0.10, 1.0), "stop_empty_mm": (0.10, 1.0),
       "top_speed": (0.10, 0.02), "push_n": (0.05, 0.2), "hit_n": (0.05, 0.2)}   # the methods agree at a pose: within (share, or this much)
CPU_POSES = 200                      # the most poses without a graphics card
OFF, RISE, DT = 1e-4, 0.08, 5e-4     # m the tool may stray; s of one speeding up; s a step


def lift_path(kin, q0, dt: float = DT):
    """The joints' way of a tool that goes up and down again, each with 2 m/s^2 to and from the middle, not turning: (q, qd, qdd, acc up, the tool every 10 steps). None:
    the arm cannot make it there (near a singular pose)."""
    seg = [1, -1, -1, 1]
    a = np.repeat(np.array(seg, float) * cd.ACCEL, int(round(RISE / dt)))
    a = np.r_[a, np.zeros(int(0.04 / dt))]
    v = np.r_[0.0, np.cumsum(a) * dt]
    q, Q, V = np.asarray(q0, float).copy(), [], []
    for k in range(len(v)):
        up = np.array([0, 0, 1.0])
        w = da.tip_qdd(kin.jacobian(q), v[k] * up)
        mid = da.tip_qdd(kin.jacobian(q + dt / 2 * w), v[k] * up)
        Q.append(q.copy()), V.append(w)
        q = q + dt * mid
    Q, V = np.array(Q), np.array(V)
    A = np.gradient(V, dt, axis=0)
    z0 = kin.tip_pose(q0)[0]
    T = np.array([kin.tip_pose(x)[0] for x in Q[::10]])
    want = z0 + np.outer((np.cumsum(v) - v)[::10] * dt, [0, 0, 1.0])
    if np.abs(V).max() > cd.QD_MAX or np.linalg.norm(T - want, axis=1).max() > 1e-3:
        return None
    return Q, V, A, np.r_[a, 0.0], T


class Sim:
    """A design's arm in MuJoCo with torque-limited position servos (implicit in their damping), and its tests at one pose."""

    def __init__(self, kin, urdf, joints, jref, peak, kp, kd, friction):
        self.kin, self.jref, self.peak, self.kp, self.kd, self.B = kin, *(np.asarray(x, float) for x in (jref, peak, kp, kd, friction))
        self.arm = _Arm(kin, urdf, joints, jref, servo=True)
        m = self.arm.m
        m.opt.integrator = self.arm.mj.mjtIntegrator.mjINT_IMPLICITFAST
        self.act = np.array([m.actuator(f"servo/{j}").id for j in joints])
        self.limits(True)

    def limits(self, on: bool):
        m = self.arm.m
        m.actuator_forcelimited[self.act] = 1 if on else 0
        m.actuator_forcerange[self.act] = np.c_[-self.peak, self.peak]

    def gains(self, kp, kd):
        m = self.arm.m
        m.actuator_gainprm[self.act, 0], m.actuator_biasprm[self.act, 1], m.actuator_biasprm[self.act, 2] = 1.0, -kp, -kd

    def begin(self, q, qd, load: float, dt: float):
        a = self.arm
        a.m.opt.timestep = dt
        a.m.body_mass[a.pay] = max(load, 1e-9)
        a.m.dof_frictionloss[:] = 0
        a.set(q, qd)

    def stiff(self, q, load: float):
        """Gains of the test's servo: 25 Hz on every joint's inertia with the load on the tool (the lift and the push ask what the torque allows, not what the
        design's gains do). The load is given each time: a test must not depend on the one before it."""
        self.arm.m.body_mass[self.arm.pay] = max(load, 1e-9)
        self.arm.set(q)
        M, w = np.diag(self.arm.mass()), 2 * np.pi * 25
        return M * w * w, 1.8 * M * w

    def record(self, rec, t, force):
        d = self.arm.d
        if rec is not None and t >= rec["next"] - 1e-9:
            use = np.abs(d.actuator_force[self.act]) / self.peak
            rec["next"] += rec["every"]
            for k, v in (("t", t), ("q", d.qpos[self.arm.adr].copy()), ("tool", self.arm.tip().copy()), ("force", np.asarray(force, float).copy()), ("use", use)):
                rec[k].append(v)

    def lift(self, path, load: float, rec=None) -> bool:
        a, (Q, V, A, up, T) = self.arm, path
        mj, m, d = a.mj, a.m, a.d
        kp, kd = self.stiff(Q[0], load)
        self.gains(kp, kd)
        self.begin(Q[0], None, load, DT)
        acc, ma = np.zeros(m.nv), np.zeros(m.nv)
        for k in range(len(Q)):
            mj.mj_step1(m, d)
            acc[a.dof] = A[k]
            mj.mj_mulM(m, d, ma, acc)
            d.ctrl[self.act] = (ma + d.qfrc_bias - d.qfrc_passive)[a.dof] + kp * Q[k] + kd * V[k]
            far = k % 10 == 0 and np.linalg.norm(a.tip() - T[k // 10]) > OFF   # (the arm as it is at step k, before it moves on)
            mj.mj_step2(m, d)
            self.record(rec, k * DT, [0, 0, -load * (G0 + up[k])])
            if far:
                return False
        return True

    def holds(self, q, push, t: float = 0.25) -> bool:
        a = self.arm
        mj, m, d = a.mj, a.m, a.d
        kp, kd = self.stiff(q, float(np.linalg.norm(push)) / G0)
        self.gains(kp, kd)
        self.begin(q, None, 0.0, DT)
        p0 = a.tip().copy()
        for k in range(int(t / DT)):
            mj.mj_step1(m, d)
            e = a.ext(force=min(1.0, k * DT / 0.1) * push)
            d.qfrc_applied[:] = 0
            d.qfrc_applied[a.dof] = e
            d.ctrl[self.act] = (d.qfrc_bias - d.qfrc_passive)[a.dof] - e + kp * q
            mj.mj_step2(m, d)
            if k % 20 == 0 and np.linalg.norm(a.tip() - p0) > OFF:
                return False
        return True

    def stop(self, q, V, load: float, rec=None, limit: float = cd.GONE) -> float:
        """The tool's largest way after the command became q while the joints moved at V; inf: over `limit`."""
        a, kin, z = self.arm, self.kin, np.zeros(len(q))
        mj, m, d = a.mj, a.m, a.d
        self.gains(self.kp, self.kd)
        self.begin(q, V, load, DT)
        p0, far, since, v_was = a.tip().copy(), 0.0, 0.0, None
        for k in range(int(1.0 / DT)):
            mj.mj_step1(m, d)
            x = d.qpos[a.adr].copy()
            J = kin.jacobian(x)[:3]
            v = J @ d.qvel[a.dof]
            acc = np.zeros(3) if v_was is None else (v - v_was) / DT
            v_was = v
            self.ctrl_stop(q, kin.inverse_dynamics(x, z, z) + load * G0 * J[2])
            mj.mj_step2(m, d)
            self.record(rec, k * DT, -load * (acc + [0, 0, G0]))
            way = float(np.linalg.norm(a.tip() - p0))
            since = 0.0 if way > far + 1e-7 else since + DT
            far = max(far, way)
            if far >= limit:
                return np.inf
            if since > 0.06 and rec is None:
                break
            if rec is not None and since > 0.15:
                break
        return far

    def ctrl_stop(self, q, weight):
        self.arm.d.ctrl[self.act] = self.kp * q + weight

    def feel(self, q, u, top: float, rec=None, t: float = 2.0) -> tuple[np.ndarray, np.ndarray]:
        """The drives hold q while a push along u grows from 0 to `top` N: (the push, the torque of every joint's motor) as it grows. The joints' dry friction takes
        its share first; the weight is carried (gravity and springs off)."""
        a, dt = self.arm, 1e-3
        mj, m, d = a.mj, a.m, a.d
        old = (m.opt.gravity.copy(), m.opt.noslip_iterations, m.dof_solimp.copy(), m.dof_solref.copy(), m.opt.disableflags)
        try:
            kp, kd = self.stiff(q, 0.0)
            self.gains(kp, kd)
            self.begin(q, None, 0.0, dt)
            m.opt.disableflags |= mj.mjtDisableBit.mjDSBL_SPRING
            m.opt.gravity[:], m.opt.noslip_iterations = 0.0, 50
            m.dof_solimp[:], m.dof_solref[:] = [0.99, 0.999, 0.001, 0.5, 2.0], [0.004, 1.0]
            m.dof_frictionloss[a.dof] = self.B
            F, T = [], []
            for k in range(int(t / dt) + 1):
                f = top * k * dt / t
                d.qfrc_applied[:] = 0
                d.qfrc_applied[a.dof] = a.ext(force=f * u)
                d.ctrl[self.act] = kp * q
                mj.mj_step(m, d)
                if k % 20 == 0:
                    F.append(f), T.append(np.abs(d.actuator_force[self.act]))
                self.record(rec, k * dt, f * u)
            return np.array(F), np.array(T)
        finally:
            m.opt.gravity[:], m.opt.noslip_iterations, m.dof_solimp[:], m.dof_solref[:], m.opt.disableflags = old
            m.dof_frictionloss[:] = 0

    def hit(self, q, u, rec=None) -> float:
        """The first peak (N) of a hand's spring that the tool meets at HIT_V along u, the drives only carrying the arm."""
        a, dt = self.arm, 5e-5
        mj, m, d = a.mj, a.m, a.d
        self.gains(0 * self.kp, 0 * self.kd)
        self.begin(q, None, 0.0, dt)
        c = a.jac()[0].T @ u
        w = np.linalg.solve(a.mass(), c)
        a.set(q, cd.HIT_V * w / float(c @ w))
        p0, peak = a.tip().copy(), 0.0
        for k in range(int(0.3 / dt)):
            mj.mj_step1(m, d)
            F = cd.HIT_K * max(0.0, float((a.tip() - p0) @ u))
            if F < peak * 0.98:
                break
            peak = max(peak, F)
            d.qfrc_applied[:] = 0
            d.qfrc_applied[a.dof] = (d.qfrc_bias - d.qfrc_passive)[a.dof] + a.ext(force=-F * u)
            d.ctrl[self.act] = 0
            mj.mj_step2(m, d)
            self.record(rec, k * dt, -F * u)
        return peak


def largest(ok, guess: float, least: float, most: float = np.inf) -> float:
    """The largest x with ok(x), to 0.4 %; the search starts at guess (it only saves time: a wrong one is left). 0: not even `least`."""
    x = min(max(guess, least), most)
    lo, hi = x * 0.97, x * 1.03
    while not ok(lo):
        lo, hi = lo * 0.8, lo
        if lo < least:
            return 0.0
    while ok(hi):
        if hi >= most:
            return most
        lo, hi = hi, hi * 1.25
        if hi > 1e5:
            return np.inf
    while hi - lo > 0.004 * hi:
        mid = (lo + hi) / 2
        lo, hi = (mid, hi) if ok(mid) else (lo, mid)
    return (lo + hi) / 2


# ---- both methods at one pose -----------------------------------------------------------------------------------------------------
def _stops(S: Sim, q):
    return cd.Stops(S.kin, np.array([q]), S.jref, S.kp, S.kd, S.peak)


def _dir(k: int, t):
    return cd.directions(t)[(4, 0, 2)[k % 3]]


def equation(d, part: str, k: int, q, j) -> dict:
    """{metric: value} of a module's equations at one pose, the k-th (d: benchmark.design_of's design); {}: the arm cannot make the test's move there."""
    kin, _, _, jref, peak, kp, kd, B = d
    z = np.zeros(len(q))
    if part == "load":
        up, D, J = np.array([0, 0, 1.0]), cd.directions(kin.tip_pose(q)[0]), kin.jacobian(q)[:3]
        g = kin.inverse_dynamics(q, z, z)
        ways = ((up, -1.0), (D[0], 1.0), (D[2], 1.0), (D[2], -1.0))
        return {"load_kg": da.dyn_payload(kin, q, jref, up, cd.ACCEL, peak), "press_n": min(da.push_capacity(g, J.T @ u, peak, s) for u, s in ways)}
    if part in ("stop", "speed"):
        E = cd.Stops(kin, np.array([q]), jref, kp, kd, peak)
        if not len(E.of):
            return {}
        if part == "stop":
            return {"stop_load_mm": 1e3 * float(E.worst(j["load"], j["speed"])[0]), "stop_empty_mm": 1e3 * float(E.worst(0.0, j["speed"])[0])}
        return {"top_speed": float(E.top_speed(j["load"], j["stop_within"], np.ones(1, bool))[0])}
    if part == "touch":
        u, J = _dir(k, kin.tip_pose(q)[0]), kin.jacobian(q)[:3]
        A = J @ np.linalg.solve(kin.mass_matrix(q) + np.diag(jref), J.T)
        out = {"hit_n": cd.HIT_V * float(np.sqrt(cd.HIT_K / (u @ A @ u)))}
        if np.any(B > 0):
            out["push_n"] = float(np.min(B / np.maximum(np.abs(J.T @ u), 1e-12)))
        return out
    raise ValueError(f"no simulation of {part}: one of {', '.join(SIM_PARTS)}")


def at_pose(S: Sim, part: str, k: int, q, j) -> dict | None:
    """{metric: (equation, simulation)} at the pose q (the k-th); None: the arm cannot make the test's move there."""
    kin, path = S.kin, lift_path(S.kin, q) if part == "load" else None
    if part == "load" and path is None:
        return None
    E = equation((kin, None, None, S.jref, S.peak, S.kp, S.kd, S.B), part, k, q, j)
    if not E:
        return None
    if part == "load":
        D, up = cd.directions(kin.tip_pose(q)[0]), np.array([0, 0, 1.0])
        out = {"load_kg": largest(lambda m: S.lift(path, m), E["load_kg"], 0.01),
               "press_n": largest(lambda f: all(S.holds(q, f * u) for u in (-up, D[0], D[2], -D[2])), E["press_n"], 0.05)}
    elif part == "stop":
        V = _stops(S, q).V
        out = {f"stop_{n}_mm": 1e3 * max(S.stop(q, v * j["speed"], m) for v in V) for n, m in (("load", j["load"]), ("empty", 0.0))}
    elif part == "speed":
        V = _stops(S, q).V
        out = {"top_speed": largest(lambda s: all(S.stop(q, v * s, j["load"], limit=j["stop_within"]) < np.inf for v in V), E["top_speed"], 0.01, cd.V_TOP)}
    else:
        from robotnode.drive_verify import _bisect, sim_breakaway

        u, out = _dir(k, kin.tip_pose(q)[0]), {}
        out["hit_n"] = S.hit(q, u)
        if "push_n" in E:
            S.gains(0 * S.kp, 0 * S.kd)
            S.arm.d.ctrl[:] = 0
            S.arm.m.body_mass[S.arm.pay] = 1e-9
            F = E["push_n"]
            out["push_n"] = _bisect(lambda f: not sim_breakaway(S.arm, q, S.B, force=f * u), 0.5 * F, 1.5 * F, 8)
    return {k: (E[k], out[k]) for k in out}


_S: Sim | None = None


def _start(cfg, j):
    global _S
    from robotnode.benchmark import design_of

    _S = Sim(*design_of(cfg, j))


def _one(a):
    return at_pose(_S, *a)


def _workers(n: int) -> int:
    import os

    return max(1, min(4, (os.cpu_count() or 2) // 2, n // 8))


def poses(kin, j, n: int, seed: int = 5, box: dict | None = None) -> np.ndarray:
    """n poses of the job's work zone (and of the box, even_poses), other ones than the equations' 6000."""
    Q = even_poses(kin, max(600, 4 * n), seed, box)
    r = np.array([np.hypot(*kin.tip_pose(q)[0][:2]) for q in Q])
    Q = Q[(r >= j["zone_min"]) & (r <= j["zone_max"])][:n]
    if len(Q) < min(n, 10):
        raise ValueError(f"co-design simulation: only {len(Q)} poses in the work zone {j['zone_min']:g} to {j['zone_max']:g} m: set the job's zone" + (" or a wider sample range" if box else ""))
    return Q


def simulate(cfg, part: str, j: dict, n: int = 60, box: dict | None = None) -> dict:
    """Both methods at n poses: {"poses": [{"q", "r", "z", "v": {metric: [equation, simulation]}}], "check": {metric: {...}}, "left_out"}."""
    import multiprocessing as mp

    if part not in SIM_PARTS:
        raise ValueError(f"no simulation of {part}: one of {', '.join(SIM_PARTS)}")
    from robotnode.benchmark import design_of

    d = design_of(cfg, j)
    kin = d[0]
    Q = poses(kin, j, n, box=box)
    got, how = None, {}
    try:
        from robotnode import codesign_gpu

        got, how = codesign_gpu.run(cfg, part, j, Q)          # every pose at once
    except codesign_gpu.NoGpu as e:
        how = {"device": "CPU", "why": str(e)}
        Q = Q[:CPU_POSES]
    todo, w = [(part, k, q, j) for k, q in enumerate(Q)], _workers(len(Q))
    if got is not None:
        pass
    elif w == 1:
        _start(cfg, j)
        got = [_one(x) for x in todo]
    else:
        with mp.get_context("fork" if "fork" in mp.get_all_start_methods() else "spawn").Pool(w, _start, (cfg, j)) as pool:
            got = pool.map(_one, todo, chunksize=2)
    rows = []
    num = lambda x: round(float(x), 4) if np.isfinite(x) else None  # noqa: E731
    for k, (q, g) in enumerate(zip(Q, got)):
        if g is not None:
            t = kin.tip_pose(q)[0]
            rows.append({"k": k, "q": [round(float(x), 5) for x in q], "r": round(float(np.hypot(t[0], t[1])), 4), "z": round(float(t[2]), 4),
                         "v": {m: [num(x) for x in p] for m, p in g.items()}})
    if not rows:
        raise ValueError("co-design simulation: the arm can make the test's move at none of the poses")
    check = {m: compare(m, [r["v"][m] for r in rows]) for m in rows[0]["v"]}
    if part == "load":
        ql = level_pose(kin)
        a = _Arm(kin, d[1], d[2], d[3])
        a.set(ql)
        check["reach_m"] = compare("reach_m", [[float(np.hypot(*kin.tip_pose(ql)[0][:2])), float(np.hypot(*a.tip()[:2]))]])
    out = {"poses": rows, "check": check, "left_out": len(Q) - len(rows), "how": {**how, "asked": n}}
    if part == "touch":
        S = Sim(*d)
        guess = not np.any(S.B > 0)
        if guess:
            S.B = usual_friction(cfg)
        out["feel"] = {**push_curve(S, box), "estimate": bool(guess and np.any(S.B > 0))}
    return out


def push_curve(S: Sim, box: dict | None = None, f: dict | None = None, rec=None) -> dict:
    """The growing push of f (codesign.feel_at; none: codesign.feel, the typical pose), simulated: what every joint's motor gives (joint_nm, N m) against the push
    (N); torque_nm: that of the joint that feels it first."""
    f = f or cd.feel(S.kin, S.B, box)
    F, T = S.feel(np.array(f["q"]), np.array(f["u"]), push_top(f), rec)
    r = lambda x: [round(float(v), 4) for v in x]  # noqa: E731
    return {**f, "push_n": r(F), "torque_nm": r(T[:, f["joint"] - 1]), "joint_nm": [r(x) for x in T.T]}


def push_top(f: dict) -> float:
    """How far the push grows: past the first joint's limit, and to the third's when that is not far."""
    if not f["need_n"] > 0:
        return 10.0
    need = sorted(j["need_n"] for j in f["joints"] if j["need_n"] is not None)
    return max(2.6 * f["need_n"], min(1.25 * need[min(2, len(need) - 1)], 6 * f["need_n"]))


def compare(metric: str, pairs) -> dict:
    """The two methods' value of a metric over the same poses (the one 90 % of the poses reach; touch: the middle one), and how well single poses agree.
    agree: the values within the metric's tolerance, and 9 of 10 poses too."""
    rel, ab = TOL[metric]
    P = np.array([[np.inf if x is None else x for x in p] for p in pairs], float)
    pct = 50 if metric in ("push_n", "hit_n", "reach_m") else 90 if metric.startswith("stop") else 10
    val = lambda y: (lambda s: float(s[min(len(s) - 1, int(round(pct / 100 * (len(s) - 1))))]))(np.sort(y))  # noqa: E731
    near = lambda e, s: bool((not np.isfinite(e) and not np.isfinite(s)) or abs(s - e) <= max(rel * abs(e), ab))  # noqa: E731
    e, s = val(P[:, 0]), val(P[:, 1])
    ok = np.array([near(*p) for p in P])
    both = np.isfinite(P).all(1) & (np.abs(P[:, 0]) > 1e-9)
    off = 100 * (P[both, 1] / P[both, 0] - 1)
    fin = lambda x: float(x) if np.isfinite(x) else None  # noqa: E731
    return {"equation": fin(e), "simulation": fin(s), "within": int(ok.sum()), "poses": len(P), "tol_pct": 100 * rel, "tol_abs": ab, "percentile": pct,
            "median_off_pct": float(np.median(off)) if len(off) else None, "worst_off_pct": float(off[np.argmax(np.abs(off))]) if len(off) else None,
            "one_stops": int((np.isfinite(P[:, 0]) != np.isfinite(P[:, 1])).sum()), "agree": bool(near(e, s) and ok.mean() >= 0.9)}


def usual_friction(cfg) -> np.ndarray:
    """An estimate for drives that state no friction (codesign.USUAL_FRICTION of the rated torque; zeros without a rated torque)."""
    from robotnode.benchmark import _drives, _fill

    n = len(cfg.robot.joints)
    rated = _fill(_drives(cfg, cd.job())[1], "rated_torque", np.nan, n)
    return cd.USUAL_FRICTION * rated if np.all(np.isfinite(rated)) else np.zeros(n)


# ---- one pose to look at ------------------------------------------------------------------------------------------------------------
LEAD = 0.2      # s of the way before the stop signal, or the hit, that is shown


def movie(cfg, part: str, j: dict, k: int, q, value: float | None, metric: str = "") -> dict:
    """The simulated arm at one pose as frames for the 3D view: load, the lift with `value` kg; stop, the worst direction at the job's speed; speed, that at
    `value` m/s; touch, the hit, or (metric push_n) the push that grows from zero. t (s, 0: the test begins), q, tool (m, base frame), force (N, on the tool), use (each joint's torque over its peak)."""
    from robotnode.benchmark import design_of

    S, q = Sim(*design_of(cfg, j)), np.asarray(q, float)
    rec = {"next": 0.0, "every": 0.005, "t": [], "q": [], "tool": [], "force": [], "use": []}
    lead, mass, curve = [], 0.0, None
    if part == "touch" and metric.startswith("push_") and not np.any(S.B > 0):
        S.B = usual_friction(cfg)

    def lead_in(x, u, m):   # the way to the test's point, drawn backwards at the same tool velocity
        for i in range(int(LEAD / 0.005)):
            w = da.tip_qdd(S.kin.jacobian(x), u)
            if np.abs(w).max() > cd.QD_MAX:
                break
            x = x - 0.005 * w
            lead.append({"t": -0.005 * (i + 1), "q": x, "tool": S.kin.tip_pose(x)[0], "force": np.array([0, 0, -m * G0]), "use": np.full(len(q), np.nan)})

    if part == "load":
        path, mass = lift_path(S.kin, q), 0.99 * float(value or 0.0)
        if path is None:
            raise ValueError("the arm cannot make the lift at this pose")
        for share in (1.0, 0.98, 0.95, 0.9):   # (the largest load is known to 0.4 %: a little less if this one just slips)
            for f in ("t", "q", "tool", "force", "use"):
                rec[f].clear()
            rec["next"], mass = 0.0, 0.99 * share * float(value or 0.0)
            if S.lift(path, mass, rec):
                break
        else:
            raise ValueError("the simulated arm cannot lift this load here")
        what = f"lifts {mass:.2f} kg by {1e3 * cd.ACCEL * RISE ** 2:.0f} mm and lowers it"
    elif part in ("stop", "speed"):
        v, mass = j["speed"] if part == "stop" else float(value or 0.0), j["load"]
        E = _stops(S, q)
        if not len(E.of) or v <= 0:
            raise ValueError("no stop to show at this pose")
        V = E.V[int(np.argmax([S.stop(q, x * v, mass) for x in E.V]))] * v
        way = S.stop(q, V, mass, rec)
        lead_in(q, S.kin.jacobian(q)[:3] @ V, mass)
        what = f"stops from {v:.2f} m/s with {mass:g} kg: " + (f"{1e3 * way:.0f} mm more" if np.isfinite(way) else "does not stop")
    elif part == "touch" and metric.startswith("push_"):
        rec["every"], u = 0.02, _dir(k, S.kin.tip_pose(q)[0]) if k >= 0 else cd.push_direction(S.kin, q, S.B, metric[5:])
        f = cd.feel_at(S.kin, q, S.B, u)
        curve = push_curve(S, None, f, rec)
        what = f"is pushed from 0 to {push_top(f):.1f} N: " + (f"joint {f['joint']}'s motor feels it from {f['need_n']:.1f} N" if f["need_n"] > 0 else "without friction the motors feel it from the start")
    elif part == "touch":
        rec["every"] = 0.0005
        u = _dir(k, S.kin.tip_pose(q)[0])
        F = S.hit(q, u, rec)
        rec["use"] = [np.full(len(q), np.nan)] * len(rec["t"])   # (the drives only carry the arm)
        lead_in(q, cd.HIT_V * u, 0.0)
        what = f"meets a hand at {cd.HIT_V:g} m/s: {F:.0f} N"
    else:
        raise ValueError(f"no simulation of {part}")
    out = {f: [x[f] for x in reversed(lead)] + rec[f] for f in ("t", "q", "tool", "force", "use")}
    r = lambda x, n: [None if not np.isfinite(y) else round(float(y), n) for y in x]  # noqa: E731
    return {"t": r(out["t"], 5), "q": [r(x, 5) for x in out["q"]], "tool": [r(x, 5) for x in out["tool"]], "force": [r(x, 2) for x in out["force"]],
            "use": [r(x, 3) for x in out["use"]], "mass": mass, "what": what, "joints": list(cfg.robot.joints), **({"feel": curve} if curve else {})}
