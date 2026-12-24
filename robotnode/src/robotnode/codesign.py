"""The co-design metrics: what a body and its position controller give together, at a job: load, stop, touch, price. docs/design-metrics.md derives them.

A job is a work zone (the tool's distance from the base axis), a workpiece, a tool speed and a distance to stop within. Over poses spread even over the arm's reach:

  load       P(q): the largest tip mass every joint can still move at 2 m/s^2 within its peak torque. The value 90 % of the zone's poses reach, and of its outer
             0.1 m if that is less
  press      the push up, out or sideways the arm can hold in 90 % of the zone (down is easier: the weight helps)
  stop       d(q, m, v): the command becomes the present position, tau = kp (q_s - q) - kd dq + weight of arm and load, |tau| <= peak, with the design's own
             position gains; the tool's largest way |J (q - q_s)|, the worst of six directions. 90 % of the zone's poses stop within the value
  top speed  v_max: the highest tool speed from which the tool still stops within the job's distance, with the load, in 90 % of the zone
  touch      F_s: the smallest push whose torque passes a joint's friction (easiest and hardest direction)
  hit        the first peak against a hand that cannot move away, F = v sqrt(k m_e), 0.25 m/s and 75 N/mm (ISO/TS 15066), m_e the mass felt at the tool
  price      the motors' lowest shop price (actuator_library.yaml), when the actuator names them (motors:)

Mass matrix and weight are taken at the stop pose; against MuJoCo (tools/codesign_audit.py,
four arms) load and press agree, the stop of a single pose is mostly -5 to +2 % off. Not in it: self-collisions, the drives' speed limits, the joints' friction (a real
arm stops a little earlier), delays, bending.
Each group is a module of its own (PARTS), measured alone or together: the same poses, so the same numbers; `job` names the values it depends on.
A value that rests on the poses drawn carries `pm`, one standard deviation of drawing other poses (bootstrap).
"""
from __future__ import annotations

import numpy as np

from robotnode import drive_arch as da
from robotnode.design_tests import G0, design_metrics, even_poses, fill_poses, level_pose

JOB = {"zone_min": 0.3, "zone_max": 0.65, "load": 2.0, "press": 20.0, "reach": 0.75, "speed": 1.0, "stop_within": 0.05, "full_peak": False}
JOB_LIMITS = {"zone_min": (0.0, 5.0), "zone_max": (0.05, 5.0), "load": (0.0, 200.0), "press": (0.0, 5000.0), "reach": (0.0, 5.0), "speed": (0.05, 3.0), "stop_within": (0.005, 1.0)}
SAMPLING = {"poses": 6000, "grid": 0.0, "sim_poses": 60,   # poses of the equations; the maps' cell (m; 0: chosen from the reach and the poses); poses of the simulation
            "r_min": 0.0, "r_max": 5.0, "z_min": 0.0, "z_max": 5.0, "tilt_min": 0.0, "tilt_max": 180.0}   # the tool poses looked at: m from the base axis, m high, deg off straight down
SAMPLING_LIMITS = {"poses": (1000, 24000), "grid": (0.0, 0.2), "sim_poses": (10, 2000), "r_min": (0.0, 5.0), "r_max": (0.0, 5.0), "z_min": (0.0, 5.0), "z_max": (0.0, 5.0),
                   "tilt_min": (0.0, 180.0), "tilt_max": (0.0, 180.0)}
SPEEDS = (0.1, 0.25, 0.5, 0.75, 1.0, 1.25, 1.5)   # m/s, of the curve stop over speed
PARTS = {   # the modules: what each asks, the job's values it uses, its metrics
    "load": {"title": "Load", "asks": "What can it move and press with, and how far does it reach?", "job": ("zone_min", "zone_max", "load", "press", "reach", "full_peak"),
             "metrics": ("load_kg", "press_n", "reach_m")},
    "stop": {"title": "Stop", "asks": "How far does the tool still move after a stop signal?", "job": ("zone_min", "zone_max", "load", "speed", "full_peak"),
             "metrics": ("stop_load_mm", "stop_empty_mm", "stop_typical_mm")},
    "speed": {"title": "Highest speed", "asks": "How fast may the tool go and still stop within the distance?", "job": ("zone_min", "zone_max", "load", "stop_within", "full_peak"),
              "metrics": ("top_speed",)},
    "touch": {"title": "Touch", "asks": "How small a push does it feel, and how hard is a hit?", "job": (), "metrics": ("push_easy_n", "push_hard_n", "hit_n")},
    "price": {"title": "Price", "asks": "What do the motors cost?", "job": (), "metrics": ("price_usd",)}}
ENOUGH = 8         # poses behind a square of a map: with fewer of its own, the squares around it count too
PUSH_CELL = 0.03   # m: the finest square of the push maps
NO_LEVER = 0.005   # m: a joint with a shorter lever arm to the tool hardly turns when the tool is pushed
USUAL_FRICTION = 0.05   # of the rated torque: an estimate for drives that state no friction
SPEED_CELL = 0.03  # m: the finest square of the highest-speed maps (a pose there costs 14 stops)
FAR, ACCEL, HIT_V, HIT_K, QD_MAX, V_TOP, GONE = 0.1, 2.0, 0.25, 75e3, 10.0, 1.5, 1.0


def job(over: dict | None = None) -> dict:
    """JOB with `over`'s values, checked."""
    out = dict(JOB)
    for k, v in (over or {}).items():
        if k not in JOB:
            raise ValueError(f"job {k}: one of {', '.join(JOB)}")
        if k == "full_peak":
            out[k] = bool(v)
            continue
        lo, hi = JOB_LIMITS[k]
        try:
            x = float(v)
        except (TypeError, ValueError):
            raise ValueError(f"job {k}: {lo:g} to {hi:g}") from None
        if not (np.isfinite(x) and lo <= x <= hi):
            raise ValueError(f"job {k}: {lo:g} to {hi:g}")
        out[k] = x
    if out["zone_max"] < out["zone_min"] + 0.05:
        raise ValueError("job: the work zone's outer edge must be at least 0.05 m beyond its inner edge")
    return out


def sampling(over: dict | None = None) -> dict:
    """SAMPLING with `over`'s values, checked."""
    out = dict(SAMPLING)
    for k, v in (over or {}).items():
        if k not in SAMPLING:
            raise ValueError(f"sampling {k}: one of {', '.join(SAMPLING)}")
        lo, hi = SAMPLING_LIMITS[k]
        try:
            x = float(v)
        except (TypeError, ValueError):
            x = np.nan
        if not (np.isfinite(x) and lo <= x <= hi) or (k == "grid" and 0 < x < 0.01):
            raise ValueError(f"sampling {k}: {lo:g} to {hi:g}" + (" m, 0.01 at least (0: automatic)" if k == "grid" else ""))
        out[k] = int(x) if k in ("poses", "sim_poses") else x
    for k, least, unit, what in (("r", 0.05, "m", "distance"), ("z", 0.05, "m", "height"), ("tilt", 10.0, "deg", "tilt")):
        if out[f"{k}_max"] < out[f"{k}_min"] + least - 1e-9:
            raise ValueError(f"sampling {what}: its end must be at least {least:g} {unit} beyond its start")
    return out


def tool_range(s: dict) -> dict:
    """The part of a sampling that says which tool poses are looked at, only what is narrower than all of them ({}: every pose)."""
    return {k: s[k] for k in ("r_min", "r_max", "z_min", "z_max", "tilt_min", "tilt_max") if s[k] != SAMPLING[k]}


def box_of(s: dict) -> dict:
    """tool_range as even_poses takes it."""
    w = tool_range(s)
    return {k: (s[f"{k}_min"], s[f"{k}_max"]) for k in ("r", "z", "tilt") if f"{k}_min" in w or f"{k}_max" in w}


def directions(t) -> np.ndarray:
    """Out, in, left, right, up, down at the tool point t (6 x 3)."""
    o = np.array([t[0], t[1], 0.0]) / max(float(np.hypot(t[0], t[1])), 1e-9)
    s = np.array([-o[1], o[0], 0.0])
    return np.array([o, -o, s, -s, [0, 0, 1.0], [0, 0, -1.0]])


def stop_way(M, g, J, V0, kp, kd, peak, T: float = 1.0, h: float = 5e-4) -> np.ndarray:
    """The tool's largest way (m) while the position mode holds the pose where the stop came, for many states at once: M (n, k, k), weight torque g (n, k),
    J (n, 3, k), joint velocities V0 (n, k). Velocity step implicit in the gains (stable on light joints), the torque held at its limit where it is reached.
    inf: the drives cannot even hold the weight there, or the tool went over GONE."""
    out = np.full(len(V0), np.inf)
    idx = np.flatnonzero((np.abs(g) <= peak).all(1))                      # (a weight over the peak: it falls, however slowly)
    M, g, J, v = M[idx], g[idx], J[idx], V0[idx].copy()
    x, far, since = np.zeros_like(v), np.zeros(len(idx)), np.zeros(len(idx))
    soft, eye = h * kd + h * h * kp, np.arange(V0.shape[1])

    def step_inverse(M, free):
        A = M.copy()
        A[:, eye, eye] += free * soft
        return np.linalg.inv(A)

    free = np.abs(g - kp * h * v - kd * v) <= peak                        # the joints below their limit
    inv = step_inverse(M, free)                                           # kept until a joint reaches or leaves its limit
    for i in range(int(T / h)):
        if i % 20 == 0 and i:                                             # the states whose way has not grown for 60 ms are done
            keep = (since < 0.06) & (far < GONE)
            if not keep.all():
                out[idx] = far
                idx, M, g, J, x, v, far, since, free, inv = (a[keep] for a in (idx, M, g, J, x, v, far, since, free, inv))
        if not len(idx):
            break
        for _ in range(3):
            side = np.sign(g - kp * (x + h * v) - kd * v)
            b = h * np.where(free, -kp * x - (kd + h * kp) * v, side * peak - g)
            w = v + np.matmul(inv, b[..., None])[..., 0]
            now = np.abs(g - kp * (x + h * w) - kd * w) <= peak
            ch = np.flatnonzero((now != free).any(1))
            if not len(ch):
                break
            free[ch] = now[ch]
            inv[ch] = step_inverse(M[ch], free[ch])
        v = w
        x = x + h * v
        d = np.sqrt((np.matmul(J, x[..., None])[..., 0] ** 2).sum(1))
        since = np.where(d > far + 1e-7, 0.0, since + h)
        far = np.maximum(far, d)
    out[idx] = far
    return np.where(out >= GONE, np.inf, out)


class Stops:
    """The poses as arrays, and d(m, v) over them."""

    def __init__(self, kin, Q, jref, kp, kd, peak):
        self.kp, self.kd, self.peak = (np.asarray(a, float) for a in (kp, kd, peak))
        k, z = Q.shape[1], np.zeros(Q.shape[1])
        M, g, J, V, of = [], [], [], [], []
        for i, q in enumerate(Q):
            J6 = kin.jacobian(q)
            Mi, gi = kin.mass_matrix(q) + np.diag(jref), kin.inverse_dynamics(q, z, z)
            D = directions(kin.tip_pose(q)[0])
            for e, dq in zip(D, da.tip_qdd(J6, D.T).T):
                if np.abs(dq).max() <= QD_MAX and np.linalg.norm(J6[:3] @ dq - e) < 1e-3:   # (a way the arm can move in, no joint racing)
                    M.append(Mi), g.append(gi), J.append(J6[:3]), V.append(dq), of.append(i)
        self.n, self.of = len(Q), np.array(of, int)
        self.M, self.g, self.J, self.V = (np.array(a, float).reshape(len(of), *s) for a, s in ((M, (k, k)), (g, (k,)), (J, (3, k)), (V, (k,))))

    def worst(self, load: float, speed, pick=None) -> np.ndarray:
        """Per pose the longest way (m) of its directions; nan where the arm can move in none. speed: one, or one a pose."""
        s = np.ones(len(self.of), bool) if pick is None else pick[self.of]
        of, J = self.of[s], self.J[s]
        V = self.V[s] * np.broadcast_to(np.asarray(speed, float), self.n)[of][:, None]
        d = stop_way(self.M[s] + load * np.einsum("nki,nkj->nij", J, J), self.g[s] + load * G0 * J[:, 2], J, V, self.kp, self.kd, self.peak)
        out = np.full(self.n, -np.inf)
        np.maximum.at(out, of, d)
        return np.where(out == -np.inf, np.nan, out)

    def top_speed(self, load: float, within: float, pick) -> np.ndarray:
        """Per pose the highest speed (to V_TOP) with a way of `within` at most, by halving."""
        lo, hi = np.zeros(self.n), np.full(self.n, V_TOP)
        ok = self.worst(load, V_TOP, pick) <= within
        lo[ok] = V_TOP
        for _ in range(7):
            mid = np.where(ok, V_TOP, (lo + hi) / 2)
            good = self.worst(load, mid, pick) <= within
            lo, hi = np.where(good, mid, lo), np.where(good, hi, mid)
        return np.where(pick & np.isin(np.arange(self.n), self.of), lo, np.nan)


_WORK = None


def _ways(a):
    Q, load, speed = a
    return Stops(_WORK[0], Q, *_WORK[1:]).worst(load, speed) if len(Q) else np.zeros(0)


def stops_over(kin, Q, jref, kp, kd, peak, cases) -> list[np.ndarray]:
    """Stops.worst (m, a pose) for every (load, speed) of cases; on up to 8 processors (a quarter of them all) when this is the main process."""
    import multiprocessing as mp
    import os

    global _WORK
    _WORK = (kin, jref, kp, kd, peak)
    cpus = os.cpu_count() or 2
    w = min(8, max(cpus // 4, min(4, cpus // 2))) if mp.parent_process() is None and "fork" in mp.get_all_start_methods() else 1
    try:
        if w < 2 or len(Q) * len(cases) < 1500:
            S = Stops(kin, Q, jref, kp, kd, peak)
            return [S.worst(m, v) for m, v in cases]
        parts = np.array_split(Q, w)
        with mp.get_context("fork").Pool(w) as pool:
            got = pool.map(_ways, [(p, m, v) for m, v in cases for p in parts], chunksize=1)
        return [np.concatenate(got[i * w:(i + 1) * w]) for i in range(len(cases))]
    finally:
        _WORK = None


def loads_of(load: float) -> list[float]:
    """The loads the stop is shown for: empty, half the workpiece, the workpiece."""
    return [0.0, load / 2, load] if load > 0 else [0.0]


def feel(kin, B, box: dict | None = None, seed: int = 1) -> dict:
    """A push on the tool that grows from zero, at the arm's typical pose (the middle one of 300 by its smallest push), away from the base: which joint's motor
    feels it first, its lever arm (m) and its friction (N m), the push (N) that passes it. B: each joint's back-drive torque (0: no friction)."""
    Q = even_poses(kin, 300, seed, box)
    rows = [feel_at(kin, q, B) for q in Q]
    f = np.array([x["need_n"] if np.any(np.asarray(B) > 0) else 1 / x["lever_m"] for x in rows])
    return rows[int(np.argsort(f)[len(f) // 2])]


def side_view(kin, q, t) -> list:
    """The arm as a line of (distance from the base axis, height) points, seen from the side its tool (at t) reaches to: the base, each joint, the tool."""
    a = np.array([t[0], t[1], 0.0]) / max(float(np.hypot(t[0], t[1])), 1e-9)
    kin.tip_pose(q)
    order = sorted(kin.model.getJointId(kin.model.names[i]) for i in range(1, kin.model.njoints))
    P = [np.zeros(3), *(kin.data.oMi[i].translation.copy() for i in order), np.asarray(t, float)]
    return [[round(float(p @ a), 3), round(float(p[2]), 3)] for p in P]


def side_aim(t, u) -> list:
    """The direction u in that view: outward, up, and to the side (out of the picture)."""
    a = np.array([t[0], t[1], 0.0]) / max(float(np.hypot(t[0], t[1])), 1e-9)
    return [round(float(u @ a), 3), round(float(u[2]), 3), round(float(u @ np.array([-a[1], a[0], 0.0])), 3)]


def feel_at(kin, q, B, u=None) -> dict:
    t, B = kin.tip_pose(q)[0], np.asarray(B, float)
    u = directions(t)[0] if u is None else np.asarray(u, float)
    lever = np.maximum(np.abs(kin.jacobian(q)[:3].T @ u), 1e-9)
    k = int(np.argmin(B / lever)) if np.any(B > 0) else int(np.argmax(lever))
    need = B / lever
    return {"joints": [{"lever_m": float(a), "friction_nm": float(b), "need_n": float(c) if a > NO_LEVER else None} for a, b, c in zip(lever, B, need)],
            "q": [round(float(x), 5) for x in q], "u": [round(float(x), 5) for x in u], "r": round(float(np.hypot(t[0], t[1])), 4), "z": round(float(t[2]), 4), "arm": side_view(kin, q, t), "aim": side_aim(t, u),
            "joint": k + 1, "lever_m": float(lever[k]), "friction_nm": float(B[k]), "need_n": float(B[k] / lever[k])}


def push_needs(kin, q, B, dirs) -> tuple[float, float, np.ndarray]:
    """The smallest push (N) on the tool at pose q that some joint feels: along the easiest and the hardest of the directions `dirs`, and for each joint the
    push it needs along its own best direction (inf: a push on the tool turns it by less than NO_LEVER)."""
    Jv = kin.jacobian(q)[:3]
    lever = np.linalg.norm(Jv, axis=0)
    each = np.where(lever > NO_LEVER, B / np.maximum(lever, 1e-9), np.inf)
    hard = np.min(B / np.maximum(np.abs(dirs @ Jv), 1e-9), axis=1).max()
    return float(each.min()), float(hard), each


def push_direction(kin, q, B, which: str) -> np.ndarray | None:
    """The direction of a push on the tool: "easy" and "hard" for the arm, "j3" the best for joint 3; else None (away from the base)."""
    Jv, dirs = kin.jacobian(q)[:3], da.sphere_dirs(100)
    if which == "hard":
        return dirs[int(np.argmax(np.min(np.asarray(B) / np.maximum(np.abs(dirs @ Jv), 1e-9), axis=1)))]
    lever = np.linalg.norm(Jv, axis=0)
    if which == "easy":
        j = int(np.argmin(np.where(lever > NO_LEVER, np.asarray(B) / np.maximum(lever, 1e-9), np.inf)))
    elif which[:1] == "j" and which[1:].isdigit() and 1 <= int(which[1:]) <= len(lever):
        j = int(which[1:]) - 1
    else:
        return None
    if lever[j] <= NO_LEVER:
        raise ValueError(f"a push on the tool does not turn joint {j + 1} at this pose")
    u = Jv[:, j] / lever[j]
    return u if u @ directions(kin.tip_pose(q)[0])[0] >= 0 else -u       # (both ways need the same push: the one away from the base)


def push_maps(kin, B, n: int = 6000, seed: int = 1, grid: float = 0.0, box: dict | None = None) -> dict:
    """push_needs over the arm's poses: side-view maps "push_easy", "push_hard", "push_j1".. and for every square one of its poses ("pose"); "joints": each
    joint's friction and the push that 10, 50, 90 % of the poses stay below."""
    B, dirs = np.asarray(B, float), da.sphere_dirs(100)
    Q = even_poses(kin, n, seed, box)
    T = np.array([kin.tip_pose(q)[0] for q in Q])
    r, z = np.hypot(T[:, 0], T[:, 1]), T[:, 2]
    rmax, zmax = float(r.max()), float(z.max())
    cell = max(float(grid), PUSH_CELL) if grid else round(max(rmax, zmax) / 20, 3)
    E = fill_poses(kin, r, z, cell, 4, box)
    P = np.array([kin.tip_pose(q)[0] for q in E]).reshape(-1, 3)
    Q, r, z = np.r_[Q, E], np.r_[r, np.hypot(P[:, 0], P[:, 1])], np.r_[z, P[:, 2]]
    easy, hard, each = zip(*(push_needs(kin, q, B, dirs) for q in Q))
    V = {"push_easy": np.array(easy), "push_hard": np.array(hard), **{f"push_j{j + 1}": x for j, x in enumerate(np.array(each).T)}}
    maps = {"rmax": rmax, "zmax": zmax, "cell": {k: cell for k in V}, "poses": {k: len(Q) for k in V}, "filled": True}
    for k, v in V.items():
        maps[k] = _map(r, z, v, rmax, zmax, cell)
    nz, nr = len(maps["push_easy"]), len(maps["push_easy"][0])
    maps["pose"] = _typical_poses(Q, r, z, np.array(list(V.values())).T, nz, nr, cell)
    num = lambda x: float(x) if np.isfinite(x) else None  # noqa: E731
    at = lambda v: [num(np.sort(v)[int(round(p * (n - 1)))]) for p in (0.1, 0.5, 0.9)]  # noqa: E731
    n = min(n, len(V["push_easy"]) - len(E))
    return {"maps": maps, "easy": at(V["push_easy"][:n]), "hard": at(V["push_hard"][:n]),
            "joints": [{"friction_nm": float(B[j]), "push_n": at(V[f"push_j{j + 1}"][:n])} for j in range(len(B))]}


def _typical_poses(Q, r, z, val, nz: int, nr: int, cell: float) -> list:
    """For every square of a map one of its poses, the one nearest to the square's typical values (val: a row a pose)."""
    log = np.log(np.maximum(np.where(np.isfinite(val), val, 1e6), 1e-3))
    cr, cz, pose = np.minimum((r / cell).astype(int), nr - 1), np.minimum((z / cell).astype(int), nz - 1), [[None] * nr for _ in range(nz)]
    held: dict = {}
    for i, c in enumerate(zip(cz.tolist(), cr.tolist())):
        held.setdefault(c, []).append(i)
    for (a, b), idx in held.items():
        x = log[idx]
        pose[a][b] = [round(float(v), 3) for v in Q[idx[int(np.argmin(np.abs(x - np.median(x, axis=0)).sum(1)))]]]
    return pose


def _share(x, pct: float, seed: int = 0) -> tuple[float | None, float | None]:
    """(the percentile, one standard deviation of it from drawing other poses); None: beyond what stops or holds."""
    x = np.asarray(x, float)
    x = x[~np.isnan(x)]
    if len(x) < 20:
        return None, None
    y = np.where(np.isfinite(x), x, 1e9)
    v = float(np.percentile(y, pct))
    if v > 1e6:
        return None, None
    b = np.percentile(np.random.default_rng(seed).choice(y, (200, len(y))), pct, axis=1)
    b = b[b < 1e6]
    return v, float(b.std())


def _map(r, z, val, rmax: float, zmax: float, cell: float) -> list:
    """The median of val in cells of the side view (rows from z = 0 up): None where the arm does not get, -1 where most do not stop. A cell with fewer than ENOUGH
    poses counts those of the 8 cells around it too; one without any, but with 6 of those 8 filled, is a gap left by chance and gets their median."""
    nr, nz = int(np.ceil(rmax / cell)), int(np.ceil(zmax / cell))
    out = [[None] * nr for _ in range(nz)]
    ok = ~np.isnan(val)
    cr, cz = np.minimum((r[ok] / cell).astype(int), nr - 1), np.minimum((z[ok] / cell).astype(int), nz - 1)
    own: dict = {}
    for a, b, v in zip(cz.tolist(), cr.tolist(), val[ok].tolist()):
        own.setdefault((a, b), []).append(v)
    for a in range(nz):
        for b in range(nr):
            x = own.get((a, b), [])
            if len(x) < ENOUGH:
                near = [own[a + i, b + k] for i in (-1, 0, 1) for k in (-1, 0, 1) if (i or k) and (a + i, b + k) in own]
                if not x and len(near) < 6:
                    continue
                x = x + [v for y in near for v in y]
            m = float(np.median(x))
            out[a][b] = round(m, 4) if np.isfinite(m) else -1
    return out


def codesign_metrics(kin, jref, peak, rated, backdrive, kp, kd, j: dict | None = None, n: int = 6000, seed: int = 1, samples: bool = False, parts=None, grid: float = 0.0,
                     box: dict | None = None) -> dict:
    """parts: the modules to measure (PARTS; none: all).  grid: the maps' cell (m; 0: a 30th of the reach for the load, a 15th for the stop and the speed);
      squares the n poses leave empty get poses of their own (fill_poses), which only the maps use.  box: only these tool poses (even_poses).
      samples (load and stop measured): also "samples", the raw value of every pose.  {"values": {key: (value, pm)}, "maps": ..., "checks": ...} for the job j (job())."""
    j = job(j)
    jref, peak, kp, kd = (np.broadcast_to(np.asarray(a, float), len(kin.lower)).copy() for a in (jref, peak, kp, kd))
    parts = tuple(PARTS) if parts is None else tuple(parts)
    if samples and not {"load", "stop"} <= set(parts):
        raise ValueError("co-design metrics: the samples need the modules load and stop")
    V, out = {}, {"job": j, "checks": {}, "maps": {}}
    if "touch" in parts:
        d = design_metrics(kin, jref, peak, np.asarray(rated, float), backdrive, box=box)
        V.update(push_easy_n=(d["push_easy_n"], None), push_hard_n=(d["push_hard_n"], None), hit_n=(HIT_V * float(np.sqrt(HIT_K * d["tip_mass_kg"])), None))
    if not {"load", "stop", "speed"} & set(parts):
        return {"values": V, **out}
    if not np.all(np.isfinite(peak) & (peak > 0)):
        raise ValueError("co-design metrics: the drives need a torque limit on every joint (Drives card)")
    if {"stop", "speed"} & set(parts) and not (np.all(np.isfinite(kp)) and np.all(np.isfinite(kd))):
        raise ValueError("co-design metrics: the design has no position gains (kp, kd)")
    Q = even_poses(kin, n, seed, box)
    n = len(Q)
    T = np.array([kin.tip_pose(q)[0] for q in Q])
    r, z = np.hypot(T[:, 0], T[:, 1]), T[:, 2]
    zone, far = (r >= j["zone_min"]) & (r <= j["zone_max"]), (r >= j["zone_max"] - FAR) & (r <= j["zone_max"])
    if far.sum() < 20 or zone.sum() < 90:
        if box:
            raise ValueError("co-design metrics: hardly any pose of the sample range is in the work zone: make one of them wider")
        raise ValueError(f"co-design metrics: the arm reaches {r.max():.2f} m from its axis, too little of the work zone {j['zone_min']:g} to {j['zone_max']:g} m: set the job's zone")
    rmax, zmax = float(r.max()), float(z.max())
    out["maps"] = {"rmax": rmax, "zmax": zmax, "cell": {}, "per_cell": {}, "poses": {}, "filled": True}
    side = max(rmax, zmax)

    def more(cell, r, z):                                                  # poses for the maps alone, so that no square stays empty; the values above do not use them
        E = fill_poses(kin, r, z, cell, 4 if cell >= 0.02 else 2, box)
        P = np.array([kin.tip_pose(q)[0] for q in E]).reshape(-1, 3)
        return E, np.r_[r, np.hypot(P[:, 0], P[:, 1])], np.r_[z, P[:, 2]]

    def draw(key, r, z, val, cell):
        _, in_cell = np.unique(np.c_[(r / cell).astype(int), (z / cell).astype(int)], axis=0, return_counts=True)
        out["maps"]["cell"][key], out["maps"]["per_cell"][key] = cell, float(np.median(in_cell))
        out["maps"]["poses"][key] = len(r)
        out["maps"][key] = _map(r, z, val, rmax, zmax, cell)

    out.update(poses=int(n), zone_poses=int(zone.sum()))
    mm = lambda a: tuple(None if x is None else 1e3 * x for x in a)  # noqa: E731
    if "load" in parts:
        up, z0 = np.array([0, 0, 1.0]), np.zeros(Q.shape[1])
        load = np.array([da.dyn_payload(kin, q, jref, up, ACCEL, peak) for q in Q])
        press = []
        for q, t in zip(Q[zone], T[zone]):
            g, J, D = kin.inverse_dynamics(q, z0, z0), kin.jacobian(q)[:3], directions(t)
            press.append(min(da.push_capacity(g, J.T @ u, peak, s) for u, s in ((up, -1.0), (D[0], 1.0), (D[2], 1.0), (D[2], -1.0))))
        V.update(load_kg=min(_share(load[zone], 10), _share(load[far], 10)), press_n=_share(press, 10),
                 reach_m=(float(np.hypot(*kin.tip_pose(level_pose(kin))[0][:2])), None))
        out["checks"] = {k: V[k][0] >= j[want] for k, want in (("load_kg", "load"), ("press_n", "press"), ("reach_m", "reach"))}
        cell = float(grid) or round(side / (30 if n >= 5000 else 15), 3)
        E, rm, zm = more(cell, r, z)
        val = np.r_[load, [da.dyn_payload(kin, q, jref, up, ACCEL, peak) for q in E]]
        draw("load_kg", rm, zm, val, cell)
        M = out["maps"]["load_kg"]
        out["maps"]["pose"] = _typical_poses(np.r_[Q, E], rm, zm, val[:, None], len(M), len(M[0]), cell)
    pick = zone & (np.cumsum(zone) % 3 == 0)
    if "stop" in parts:
        loads = loads_of(j["load"])
        cell = float(grid) or round(side / 15, 3)
        E, rm, zm = more(cell, r, z)
        every = stops_over(kin, np.r_[Q, E], jref, kp, kd, peak, [(m, j["speed"]) for m in loads])
        ways = [d[:n] for d in every]
        stop0, stop = ways[0], ways[-1]
        V.update(stop_load_mm=mm(_share(stop[zone], 90)), stop_empty_mm=mm(_share(stop0[zone], 90)), stop_typical_mm=mm(_share(stop[zone], 50)))
        out["stops"] = [{"load": m, "typical": mm(_share(d[zone], 50))[0], "p90": mm(_share(d[zone], 90))[0]} for m, d in zip(loads, ways)]
        for k, d in enumerate(every):
            draw("stop_mm" if k == len(ways) - 1 else f"stop_mm_{k}", rm, zm, 1e3 * d, cell)
    if "speed" in parts:   # (a third of the zone's poses: only theirs are worked out when the stop is not asked for)
        top = Stops(kin, Q[pick], jref, kp, kd, peak).top_speed(j["load"], j["stop_within"], np.ones(int(pick.sum()), bool))
        V["top_speed"] = _share(top, 10)
        some = slice(None, None, 4 if n >= 5000 else 2)                   # the curves and maps: every fourth pose
        loads, rs, zs, inz = loads_of(j["load"]), r[some], z[some], zone[some]
        cell = max(float(grid), SPEED_CELL) if grid else round(side / 15, 3)
        E, rm, zm = more(cell, rs, zs)
        W = np.array(stops_over(kin, Q[some], jref, kp, kd, peak, [(m, v) for m in loads for v in SPEEDS])).reshape(len(loads), len(SPEEDS), -1)
        shown = sorted({0, len(loads) - 1})                               # (the loads with a map)
        X = np.array(stops_over(kin, E, jref, kp, kd, peak, [(loads[k], v) for k in shown for v in SPEEDS])).reshape(len(shown), len(SPEEDS), -1) if len(E) else None
        fastest = lambda d: np.array([np.nan if np.isnan(x).any() else V_TOP if x[-1] <= j["stop_within"]  # noqa: E731
                                      else np.interp(j["stop_within"], np.r_[0, np.minimum(x, 10 * GONE)], np.r_[0, SPEEDS]) for x in np.maximum.accumulate(d, axis=0).T])
        num = lambda x: None if x is None else round(x, 3)  # noqa: E731
        out["curve"] = {"speeds": list(SPEEDS), "within_mm": 1e3 * j["stop_within"], "poses": int(inz.sum()), "loads": []}
        for k, (m, d) in enumerate(zip(loads, W)):
            d = np.maximum.accumulate(d, axis=0)
            v = fastest(d)
            last = k == len(loads) - 1                                    # the workpiece: the metric's own finer search
            out["curve"]["loads"].append({"load": m, "typical": [num(mm(_share(x[inz], 50))[0]) for x in d], "p90": [num(mm(_share(x[inz], 90))[0]) for x in d],
                                          "top_typical": num(_share(top if last else v[inz], 50)[0]), "top_p90": num(_share(top if last else v[inz], 10)[0])})
            if last or k == 0:
                draw("top_speed" if last else "top_speed_0", rm, zm, v if X is None else np.r_[v, fastest(X[shown.index(k)])], cell)
    if samples:
        out["samples"] = dict(q=Q, xyz=T, r=r, zone=zone, outer=far, load_kg=load, stop_empty_mm=1e3 * stop0, stop_load_mm=1e3 * stop)
    return {"values": V, **out}
