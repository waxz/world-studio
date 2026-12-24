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
A value that rests on the poses drawn carries `pm`, one standard deviation of drawing other poses (bootstrap).
"""
from __future__ import annotations

import numpy as np

from robotnode import drive_arch as da
from robotnode.design_tests import G0, design_metrics, even_poses, level_pose

JOB = {"zone_min": 0.3, "zone_max": 0.65, "load": 2.0, "press": 20.0, "reach": 0.75, "speed": 1.0, "stop_within": 0.05, "full_peak": False}
JOB_LIMITS = {"zone_min": (0.0, 5.0), "zone_max": (0.05, 5.0), "load": (0.0, 200.0), "press": (0.0, 5000.0), "reach": (0.0, 5.0), "speed": (0.05, 3.0), "stop_within": (0.005, 1.0)}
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
    """The median of val in cells of the side view (rows from z = 0 up): None where no pose fell, -1 where most do not stop."""
    nr, nz = int(np.ceil(rmax / cell)), int(np.ceil(zmax / cell))
    out = [[None] * nr for _ in range(nz)]
    cr, cz = np.minimum((r / cell).astype(int), nr - 1), np.minimum((z / cell).astype(int), nz - 1)
    for a, b in set(zip(cz.tolist(), cr.tolist())):
        x = val[(cz == a) & (cr == b)]
        x = x[~np.isnan(x)]
        if len(x):
            m = float(np.median(x))
            out[a][b] = round(m, 4) if np.isfinite(m) else -1
    return out


def codesign_metrics(kin, jref, peak, rated, backdrive, kp, kd, j: dict | None = None, n: int = 6000, seed: int = 1, samples: bool = False) -> dict:
    """samples: also "samples", the raw value of every pose.  {"values": {key: (value, pm)}, "maps": ..., "checks": ...} for the job j (job())."""
    j = job(j)
    jref, peak, kp, kd = (np.broadcast_to(np.asarray(a, float), len(kin.lower)).copy() for a in (jref, peak, kp, kd))
    if not np.all(np.isfinite(peak) & (peak > 0)):
        raise ValueError("co-design metrics: the drives need a torque limit on every joint (Drives card)")
    if not (np.all(np.isfinite(kp)) and np.all(np.isfinite(kd))):
        raise ValueError("co-design metrics: the design has no position gains (kp, kd)")
    Q = even_poses(kin, n, seed)
    T = np.array([kin.tip_pose(q)[0] for q in Q])
    r, z = np.hypot(T[:, 0], T[:, 1]), T[:, 2]
    zone, far = (r >= j["zone_min"]) & (r <= j["zone_max"]), (r >= j["zone_max"] - FAR) & (r <= j["zone_max"])
    if far.sum() < 20 or zone.sum() < 90:
        raise ValueError(f"co-design metrics: the arm reaches {r.max():.2f} m from its axis, too little of the work zone {j['zone_min']:g} to {j['zone_max']:g} m: set the job's zone")
    up, z0 = np.array([0, 0, 1.0]), np.zeros(Q.shape[1])
    load = np.array([da.dyn_payload(kin, q, jref, up, ACCEL, peak) for q in Q])
    press = []
    for q, t in zip(Q[zone], T[zone]):
        g, J, D = kin.inverse_dynamics(q, z0, z0), kin.jacobian(q)[:3], directions(t)
        press.append(min(da.push_capacity(g, J.T @ u, peak, s) for u, s in ((up, -1.0), (D[0], 1.0), (D[2], 1.0), (D[2], -1.0))))
    S = Stops(kin, Q, jref, kp, kd, peak)
    stop0, stop = S.worst(0.0, j["speed"]), S.worst(j["load"], j["speed"])
    pick = zone & (np.cumsum(zone) % 3 == 0)
    top = S.top_speed(j["load"], j["stop_within"], pick)
    d = design_metrics(kin, jref, peak, np.asarray(rated, float), backdrive)
    lz, lf = _share(load[zone], 10), _share(load[far], 10)
    mm = lambda a: tuple(None if x is None else 1e3 * x for x in a)  # noqa: E731
    ql = level_pose(kin)
    V = {"load_kg": min(lz, lf), "press_n": _share(press, 10), "reach_m": (float(np.hypot(*kin.tip_pose(ql)[0][:2])), None),
         "stop_load_mm": mm(_share(stop[zone], 90)), "stop_empty_mm": mm(_share(stop0[zone], 90)), "stop_typical_mm": mm(_share(stop[zone], 50)),
         "top_speed": _share(top[pick], 10), "push_easy_n": (d["push_easy_n"], None), "push_hard_n": (d["push_hard_n"], None),
         "hit_n": (HIT_V * float(np.sqrt(HIT_K * d["tip_mass_kg"])), None)}
    rmax, zmax = float(r.max()), float(z.max())
    cell = round(max(rmax, zmax) / 16, 3)
    return {"values": V, "job": j,
            "checks": {"load_kg": V["load_kg"][0] >= j["load"], "press_n": V["press_n"][0] >= j["press"], "reach_m": V["reach_m"][0] >= j["reach"]},
            "maps": {"cell": cell, "rmax": rmax, "zmax": zmax, "load_kg": _map(r, z, load, rmax, zmax, cell), "stop_mm": _map(r, z, 1e3 * stop, rmax, zmax, cell)},
            "poses": int(n), "zone_poses": int(zone.sum()),
            **({"samples": dict(q=Q, xyz=T, r=r, zone=zone, outer=far, load_kg=load, stop_empty_mm=1e3 * stop0, stop_load_mm=1e3 * stop)} if samples else {})}
