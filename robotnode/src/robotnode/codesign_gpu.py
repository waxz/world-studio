"""The simulated tests of robotnode/codesign_sim.py for all poses at once on an NVIDIA graphics card (MuJoCo Warp: MuJoCo's equations, thousands of
arms side by side). Each arm of the batch stands at one pose and tries one load, push or speed; a search over the loads tries 16 a pose at a time and
takes two or three rounds, where the processor halves the interval one simulation after the other.

The tests are the processor's, step for step, with three differences: numbers in single precision; the push that grows until a joint slips is judged by a
joint speed of 5e-4 rad/s, not 1e-6 (MuJoCo Warp has no noslip solver, so a joint that sticks creeps by some 1e-5); the lift's way is a spline.

It runs in a process of its own (python -m robotnode.codesign_gpu): a graphics driver that fails takes no studio with it, and in WSL the process must find
Windows' CUDA library before a Linux one that some package installed. NoGpu: why it cannot; codesign_sim then uses the processor."""
from __future__ import annotations

import os
import pickle
import subprocess
import sys
import time
from pathlib import Path

import numpy as np

from robotnode import codesign as cd

WORLDS = 8192     # arms at once (about 1 GB of a graphics card's memory for a 6-joint arm)
TRIES = 16        # values tried per pose and round of a search
SLIP = 5e-4       # rad/s: a joint this fast slips
LIFT, HOLD, STOP, PUSH, HIT = range(5)


class NoGpu(RuntimeError):
    pass


def run(cfg, part: str, j: dict, Q) -> tuple[list, dict]:
    """(codesign_sim.at_pose of every pose, {"device", "arms", "steps", "seconds"}). NoGpu: no card, no MuJoCo Warp, or it failed."""
    if os.environ.get("ROBOTNODE_GPU") == "0":
        raise NoGpu("switched off (ROBOTNODE_GPU=0)")
    if cfg.path is None:
        raise NoGpu("a config without a file")
    import importlib.util as iu

    if iu.find_spec("mujoco_warp") is None:
        raise NoGpu("MuJoCo Warp is not installed (the mujoco-warp package of MuJoCo's version)")
    env = dict(os.environ, PYTHONPATH=os.pathsep.join(p for p in sys.path if p))
    if Path("/usr/lib/wsl/lib/libcuda.so.1").exists():   # WSL: Windows' driver, not one of Linux
        env["LD_LIBRARY_PATH"] = os.pathsep.join(x for x in ("/usr/lib/wsl/lib", env.get("LD_LIBRARY_PATH", "")) if x)
    try:
        p = subprocess.run([sys.executable, "-m", "robotnode.codesign_gpu"], input=pickle.dumps((str(cfg.path), part, j, np.asarray(Q))), capture_output=True, env=env, timeout=600)
    except subprocess.TimeoutExpired:
        raise NoGpu("the graphics card took over 10 minutes") from None
    if p.returncode != 0:
        raise NoGpu((p.stderr.decode(errors="replace").strip().splitlines() or ["the graphics card's process failed"])[-1][:300])
    return pickle.loads(p.stdout.split(MARK, 1)[1])


MARK = b"@@gpu@@"


class Batch:
    """N arms side by side for one test, reused from round to round (their number is fixed)."""

    def __init__(self, S, mode: int, N: int, dt: float, steps: int, limit: float = 0.0, plans=None):
        import mujoco_warp as mjw
        import warp as wp

        self.S, self.mode, self.N, self.dt, self.steps, self.limit, self.wp, self.mjw = S, mode, N, dt, steps, limit, wp, mjw
        a, mj = S.arm, S.arm.mj
        import copy

        m = copy.deepcopy(a.m)
        n, nv = len(a.dof), m.nv
        m.opt.timestep = dt
        m.dof_frictionloss[:] = 0
        if mode == PUSH:
            m.opt.gravity[:] = 0
            m.opt.disableflags |= mj.mjtDisableBit.mjDSBL_SPRING
            m.dof_solimp[:], m.dof_solref[:], m.dof_frictionloss[a.dof] = [0.9999, 0.9999, 0.001, 0.5, 2.0], [2 * dt, 1.0], S.B
        d = mj.MjData(m)
        a.mj.mj_forward(m, d)
        self.m = mjw.put_model(m, {"body_mass": N, "actuator_gainprm": N, "actuator_biasprm": N})
        self.d = mjw.put_data(m, d, nworld=N, nconmax=1, njmax=nv + 4)
        jnt = np.array([int(m.dof_jntid[i]) for i in a.dof])

        def above(b):
            out = []
            while b:
                out.append(b)
                b = int(m.body_parentid[b])
            return out
        carries = np.array([[1 if int(m.jnt_bodyid[h]) in above(b) else 0 for b in range(m.nbody)] for h in jnt])
        arr = lambda x, t: wp.array(np.asarray(x), dtype=t)  # noqa: E731
        z = lambda *s, t=float: wp.zeros(s if len(s) > 1 else s[0], dtype=t)  # noqa: E731
        self.k, self.pid, self.far, self.since, self.done = z(1, t=int), z(N, t=int), z(N), z(N), z(N, t=int)
        self.kp, self.kd, self.q0, self.f, self.p0, self.ma, self.acc = z(N, n), z(N, n), z(N, n), z(N, t=wp.vec3), z(N, t=wp.vec3), z(N, nv), z(N, nv)
        self.mass0, self.base = np.tile(m.body_mass.astype(np.float32), (N, 1)), (m.actuator_gainprm.copy(), m.actuator_biasprm.copy())
        if plans is None:
            plans = tuple(np.zeros((1, 1, x), np.float32) for x in (n, n, nv)) + (np.zeros((1, 1, 3), np.float32),)
        Qp, Vp, Ap, Tp = plans
        self.plans = (wp.array(Qp, dtype=float), wp.array(Vp, dtype=float), wp.array(Ap, dtype=float), wp.array(Tp, dtype=wp.vec3))
        self.static = [a.pay, arr(a.dof.astype(np.int32), int), arr(jnt.astype(np.int32), int), arr((m.jnt_type[jnt] == mj.mjtJoint.mjJNT_SLIDE).astype(np.int32), int),
                       arr(carries.astype(np.int32), int), arr(carries[:, a.pay].astype(np.int32), int), float(-m.opt.gravity[2]), float(limit)]
        from robotnode import codesign_warp as cw

        self.kernels = (cw.plan, cw.drive, cw.count)
        self.graph = None

    CHUNK = 40

    def _one(self):
        wp, mjw, m, d = self.wp, self.mjw, self.m, self.d
        plan, drive, count = self.kernels
        mjw.step1(m, d)
        if self.mode == LIFT:
            wp.launch(plan, (self.N, m.nv), [self.k, self.pid, self.plans[2], self.acc])
            mjw.mul_m(m, d, self.ma, self.acc)
        wp.launch(drive, self.N, [self.mode, self.dt, self.k, *self.static, self.pid, self.plans[0], self.plans[1], self.plans[3], self.ma, self.kp, self.kd, self.q0, self.f, self.p0,
                                  d.xpos, d.xipos, d.xaxis, d.xanchor, m.body_mass, d.qfrc_bias, d.qfrc_passive, d.qvel, d.ctrl, d.qfrc_applied, self.far, self.since, self.done])
        mjw.step2(m, d)
        wp.launch(count, 1, [self.k])

    def go(self, pid, q, qd, load, kp, kd, f, p0):
        """One test of all arms: (done: 0 to the end, 1 failed, 2 finished; far). Every value one a arm."""
        wp, a, N = self.wp, self.S.arm, self.N
        if len(pid) < N:   # (a last part-filled batch: its first arm again)
            pad = lambda x: np.r_[np.asarray(x), np.repeat(np.asarray(x)[:1], N - len(pid), 0)]  # noqa: E731
            done, far = self.go(*map(pad, (pid, q, qd, load, kp, kd, f, p0)))
            return done[:len(pid)], far[:len(pid)]
        put = lambda dst, x, t=np.float32: dst.assign(np.asarray(x, t))  # noqa: E731
        mass, qpos, qvel = self.mass0.copy(), np.zeros((N, a.m.nq), np.float32), np.zeros((N, a.m.nv), np.float32)
        mass[:, a.pay], qpos[:, a.adr], qvel[:, a.dof] = np.maximum(load, 1e-9), q, qd
        g, b = np.tile(self.base[0], (N, 1, 1)), np.tile(self.base[1], (N, 1, 1))
        act = self.S.act
        g[:, act, 0], b[:, act, 1], b[:, act, 2] = 1.0, -kp, -kd
        put(self.m.body_mass, mass), put(self.m.actuator_gainprm, g), put(self.m.actuator_biasprm, b), put(self.d.qpos, qpos), put(self.d.qvel, qvel)
        for x in (self.d.ctrl, self.d.qfrc_applied, self.d.qacc_warmstart, self.d.qacc, self.d.time, self.far, self.since, self.done, self.k):
            x.zero_()
        put(self.pid, pid, np.int32), put(self.kp, kp), put(self.kd, kd), put(self.q0, q), put(self.f, f), put(self.p0, p0)
        if self.graph is None:
            with wp.ScopedCapture() as c:
                for _ in range(self.CHUNK):
                    self._one()
            self.graph = c.graph
        for i in range(0, self.steps, self.CHUNK):
            wp.capture_launch(self.graph)
            if i % (5 * self.CHUNK) == 0 and np.all(self.done.numpy()):
                break
        Steps.n += min(i + self.CHUNK, self.steps) * N
        bad = ~np.isfinite(self.d.qpos.numpy()).all(1)
        done = self.done.numpy().copy()
        done[bad & (done == 0)] = 1
        return done, self.far.numpy().astype(float)


class Steps:
    n = 0
    arms = 0


def search(ok, guess, least: float, most: float = np.inf) -> np.ndarray:
    """codesign_sim.largest for many poses at once: ok(X) of the values X (poses, TRIES) says which hold."""
    n, K = len(guess), np.arange(1, TRIES + 1)
    lo, hi, out = np.zeros(n), np.full(n, np.inf), np.full(n, np.nan)
    X = np.clip(np.maximum(guess, least)[:, None] * np.linspace(0.9, 1.1, TRIES), None, most)
    for _ in range(12):
        good = ok(X)
        first = np.where(good.all(1), TRIES, np.argmin(good, 1))            # the first value that does not hold
        for i in np.flatnonzero(np.isnan(out)):
            c = first[i]
            if c > 0:
                lo[i] = max(lo[i], X[i, c - 1])
            if c < TRIES:
                hi[i] = min(hi[i], X[i, c])
            if lo[i] >= most:
                out[i] = most
            elif hi[i] <= least:
                out[i] = 0.0
            elif np.isinf(hi[i]):
                out[i] = np.inf if lo[i] > 1e5 else np.nan
                X[i] = np.clip(lo[i] * 1.12 ** K, None, most)
            elif lo[i] == 0:
                X[i] = np.sort(hi[i] * 0.85 ** K)
            elif hi[i] - lo[i] <= 0.004 * hi[i]:
                out[i] = (lo[i] + hi[i]) / 2
            else:
                X[i] = lo[i] + (hi[i] - lo[i]) * K / (TRIES + 1)
        if not np.isnan(out).any():
            break
    return np.where(np.isnan(out), lo, out)


def lift_plan(kin, q, dt: float, nodes: int = 17):
    """codesign_sim.lift_path as a function of the height: the joints' curve on which the tool goes straight up, by Runge-Kutta over `nodes` heights and a spline
    through them. (Q, V, A, the tool's place) every step; None: the arm cannot make it."""
    from scipy.interpolate import CubicSpline

    from robotnode import codesign_sim as cs
    from robotnode import drive_arch as da

    a = np.repeat(np.array([1, -1, -1, 1], float) * cd.ACCEL, int(round(cs.RISE / dt)))
    a = np.r_[a, np.zeros(int(0.04 / dt))]
    v = np.r_[0.0, np.cumsum(a) * dt][:-1]
    s = np.cumsum(v) * dt - v * dt
    H, up = np.linspace(0, s.max() * 1.0001, nodes), np.array([0, 0, 1.0])
    w, h = lambda x: da.tip_qdd(kin.jacobian(x), up), H[1]  # noqa: E731
    q = np.asarray(q, float)
    X, W = [q], [w(q)]
    for _ in H[1:]:
        k1 = W[-1]
        k2 = w(q + h / 2 * k1)
        k3 = w(q + h / 2 * k2)
        q = q + h / 6 * (k1 + 2 * k2 + 2 * k3 + w(q + h * k3))
        X.append(q), W.append(w(q))
    P = np.array([kin.tip_pose(x)[0] for x in X])
    if np.abs(W).max() * v.max() > cd.QD_MAX or np.linalg.norm(P - P[0] - H[:, None] * up, axis=1).max() > 1e-3:
        return None
    C, D = CubicSpline(H, np.array(X), bc_type=((1, W[0]), (1, W[-1]))), CubicSpline(H, P)
    return C(s), C(s, 1) * v[:, None], C(s, 1) * a[:, None] + C(s, 2) * (v * v)[:, None], D(s)


_D = None


def _start(path, j):
    global _D
    from robotnode.benchmark import design_of
    from robotnode.config import load

    _D = design_of(load(path), j)


def _prepare(x):
    """What the card needs of a pose, by the processor: the equations' values, and the test's way, directions and inertia."""
    part, k, q, j = x
    from robotnode import codesign_sim as cs

    kin, _, _, jref, peak, kp, kd, B = _D
    p = {"E": cs.equation(_D, part, k, q, j), "p0": kin.tip_pose(q)[0]}
    J = kin.jacobian(q)[:3]
    if part == "load":
        p["plan"] = lift_plan(kin, q, cs.DT)
        if p["plan"] is None:
            return None
        D = cd.directions(p["p0"])
        p["M"], p["JJ"], p["ways"] = np.diag(kin.mass_matrix(q)) + jref, (J * J).sum(0), np.array([[0, 0, -1.0], D[0], D[2], -D[2]])
    elif part in ("stop", "speed"):
        p["V"] = cd.Stops(kin, np.array([q]), jref, kp, kd, peak).V
    else:
        u = cs._dir(k, p["p0"])
        w = np.linalg.solve(kin.mass_matrix(q) + np.diag(jref), J.T @ u)
        p["u"], p["qd"] = u, cd.HIT_V * w / float((J.T @ u) @ w)
    return p if p["E"] else None


def simulate(path: str, part: str, j: dict, Q) -> tuple[list, dict]:
    import multiprocessing as mp

    t0 = time.perf_counter()
    todo, n = [(part, k, q, j) for k, q in enumerate(Q)], max(1, min(8, (os.cpu_count() or 2) // 2, len(Q) // 25))
    if n == 1:
        _start(path, j)
        P = [_prepare(x) for x in todo]
    else:
        with mp.get_context("fork" if "fork" in mp.get_all_start_methods() else "spawn").Pool(n, _start, (path, j)) as pool:   # (before the card is touched)
            P = pool.map(_prepare, todo, chunksize=8)
        _start(path, j)
    ready = time.perf_counter() - t0
    import warp as wp

    wp.config.quiet = True
    wp.init()
    if not wp.is_cuda_available():
        raise NoGpu("no NVIDIA graphics card that CUDA can use")
    from robotnode import codesign_sim as cs

    S = cs.Sim(*_D)
    keep = [i for i, p in enumerate(P) if p is not None]
    out: list = [None] * len(P)
    if not keep:
        return out, {}
    P, Qk, joints = [P[i] for i in keep], np.asarray(Q)[keep], np.asarray(Q).shape[1]
    n, p0 = len(P), np.array([p["p0"] for p in P])
    E = {m: np.array([p["E"][m] for p in P]) for m in P[0]["E"]}
    sim, arms = {}, 0
    w2 = (2 * np.pi * 25) ** 2

    def tests(batch, of, qd, load, kp, kd, f):   # any number of tests, a batch at a time
        nonlocal arms
        arms += len(of)
        d, x = zip(*(batch.go(of[s], Qk[of[s]], qd[s], load[s], kp[s], kd[s], f[s], p0[of[s]]) for s in (slice(i, i + batch.N) for i in range(0, len(of), batch.N))))
        return np.concatenate(d), np.concatenate(x)

    size = lambda m: min(WORLDS, m)  # noqa: E731
    if part == "load":
        M, JJ = np.array([p["M"] for p in P]), np.array([p["JJ"] for p in P])
        plans = [np.array([p["plan"][i] for p in P], np.float32) for i in range(4)]
        A = np.zeros((*plans[2].shape[:2], S.arm.m.nv), np.float32)
        A[:, :, S.arm.dof] = plans[2]
        of, z = np.repeat(np.arange(n), TRIES), np.zeros((n * TRIES, joints))
        b = Batch(S, LIFT, size(n * TRIES), cs.DT, plans[0].shape[1], cs.OFF, (plans[0], plans[1], A, plans[3]))

        def lifts(X):
            m = X.ravel()
            I = M[of] + m[:, None] * JJ[of]
            return (tests(b, of, z, m, I * w2, 1.8 * I * np.sqrt(w2), np.zeros((len(of), 3)))[0] == 0).reshape(X.shape)
        sim["load_kg"] = search(lifts, E["load_kg"], 0.01)
        of4, way = np.repeat(np.arange(n), TRIES * 4), np.array([p["ways"] for p in P])
        h = Batch(S, HOLD, size(len(of4)), cs.DT, int(0.25 / cs.DT), cs.OFF)

        def holds(X):
            F = np.repeat(X.ravel(), 4)
            I = M[of4] + F[:, None] / cs.G0 * JJ[of4]
            f = F[:, None] * np.tile(way[:, None], (1, TRIES, 1, 1)).reshape(-1, 3)
            return (tests(h, of4, np.zeros((len(of4), joints)), np.zeros(len(of4)), I * w2, 1.8 * I * np.sqrt(w2), f)[0] == 0).reshape(n, TRIES, 4).all(2)
        sim["press_n"] = search(holds, E["press_n"], 0.05)
    elif part in ("stop", "speed"):
        V, of = np.concatenate([p["V"] for p in P]), np.repeat(np.arange(n), [len(p["V"]) for p in P])
        tries = 1 if part == "stop" else TRIES
        ofs = np.tile(of, tries)
        b, gains = Batch(S, STOP, size(len(ofs)), cs.DT, int(1.0 / cs.DT)), [np.broadcast_to(x, (len(ofs), joints)) for x in (S.kp, S.kd)]

        def worst(speed, load, limit):   # speed (poses, tries): the longest way of a pose's directions
            d, x = tests(b, ofs, np.tile(V, (tries, 1)) * speed.T[:, of].reshape(-1, 1), np.full(len(ofs), load), *gains, np.full((len(ofs), 3), limit))
            y = np.full((tries, n), -np.inf)
            np.maximum.at(y, (np.repeat(np.arange(tries), len(of)), ofs), np.where(d == 1, np.inf, x))
            return y.T
        if part == "stop":
            for name, load in (("load", j["load"]), ("empty", 0.0)):
                sim[f"stop_{name}_mm"] = 1e3 * worst(np.full((n, 1), j["speed"]), load, cd.GONE)[:, 0]
        else:
            sim["top_speed"] = search(lambda X: np.isfinite(worst(X, j["load"], j["stop_within"])), E["top_speed"], 0.01, cd.V_TOP)
    else:
        U, z = np.array([p["u"] for p in P]), np.zeros((n, joints))
        sim["hit_n"] = tests(Batch(S, HIT, size(n), 5e-5, int(0.3 / 5e-5)), np.arange(n), np.array([p["qd"] for p in P]), z[:, 0], z, z, U)[1]
        if "push_n" in E:
            of, o = np.repeat(np.arange(n), TRIES), np.zeros((n * TRIES, joints))
            b = Batch(S, PUSH, size(len(of)), 2e-4, 500)
            sim["push_n"] = search(lambda X: (tests(b, of, o, o[:, 0], o, o, X.ravel()[:, None] * U[of])[0] == 0).reshape(X.shape), E["push_n"], 1e-3)
    for i, k in enumerate(keep):
        out[k] = {m: (float(E[m][i]), float(sim[m][i])) for m in E}
    return out, {"device": wp.get_device().name, "arms": arms, "steps": Steps.n, "seconds": round(time.perf_counter() - t0, 1), "prepare_s": round(ready, 1)}


def main() -> None:
    path, part, j, Q = pickle.load(sys.stdin.buffer)
    out_fd = os.dup(1)
    os.dup2(2, 1)   # (what Warp prints goes to the error stream)
    try:
        got = simulate(path, part, j, Q)
    except Exception as e:  # noqa: BLE001
        import traceback

        sys.stdout.flush()
        traceback.print_exc()
        print(f"{type(e).__name__}: {e}".replace("\n", " "), file=sys.stderr)
        sys.exit(1)
    with os.fdopen(out_fd, "wb") as f:
        f.write(MARK + pickle.dumps(got))


if __name__ == "__main__":
    main()
