"""The design tests of an arm, before anything is built: torque budget, payload over the reach, back-drivability, safe stop.

They need the arm's URDF and its drives' values only (no controller), and are the numbers tools/validate_design.py compares with published ones
(docs/design-validation/report.md says how far they can be trusted):

  torque budget     the share of poses where the arm carries its own weight within the drives' RATED (continuous) torque; the worst joint's
                    gravity torque over its PEAK torque
  payload           the tip mass moved at the PEAK torque at 2 m/s^2: at 90 % of the poses (as arm makers rate it), and at 80-100 % of the reach
  back-drivability  the push on the tool that moves the unpowered arm (its easiest and its hardest direction, median pose); the tip's effective mass
  safe stop         one joint brakes from the speed that moves the tool at 1 m/s, the arm stretched out level, its weight against the brake: the time
                    and the tool's path, the worst joint. The other joints must hold still within their own peak torque.
"""
from __future__ import annotations

import numpy as np

from robotnode import drive_arch as da

G0 = 9.81


def even_poses(kin, n: int = 300, seed: int = 1) -> np.ndarray:
    """n poses within the joint limits, the tool not below the base, even over the tool's reach and height (random angles crowd near the base)."""
    rng = np.random.default_rng(seed)
    lo, hi = np.maximum(kin.lower, -np.pi), np.minimum(kin.upper, np.pi)
    Q, tried = [], 0
    while len(Q) < n * 8 and tried < n * 400:
        tried += 1
        q = rng.uniform(lo, hi)
        if kin.tip_pose(q)[0][2] >= 0:
            Q.append(q)
    if len(Q) < n:
        raise ValueError("design tests: hardly any pose has the tool above the base")
    T = np.array([kin.tip_pose(q)[0] for q in Q])
    r, z = np.hypot(T[:, 0], T[:, 1]), T[:, 2]
    cr = np.minimum((r / max(r.max(), 1e-9) * 24).astype(int), 23)
    cz = np.minimum(((z - z.min()) / max(np.ptp(z), 1e-9) * 16).astype(int), 15)
    cells: dict = {}
    for k in rng.permutation(len(Q)):
        cells.setdefault((int(cr[k]), int(cz[k])), []).append(int(k))
    pick: list[int] = []
    while len(pick) < n:
        for c in list(cells):
            pick.append(cells[c].pop())
            if not cells[c]:
                del cells[c]
            if len(pick) >= n:
                break
    return np.array([Q[k] for k in pick])


def level_pose(kin, seed: int = 0) -> np.ndarray:
    """The arm stretched out level: of many poses the one whose tool is farthest out from the vertical through the base, refined."""
    rng = np.random.default_rng(seed)
    lo, hi = np.maximum(kin.lower, -np.pi), np.minimum(kin.upper, np.pi)
    reach = lambda q: float(np.hypot(*kin.tip_pose(q)[0][:2]))  # noqa: E731
    best = max((rng.uniform(lo, hi) for _ in range(3000)), key=reach)
    r, step = reach(best), 0.3
    while step > 1e-3:
        cand = np.clip(best + rng.normal(0, step, (60, len(lo))), lo, hi)
        c = max(cand, key=reach)
        if reach(c) > r + 1e-7:
            best, r = c, reach(c)
        else:
            step *= 0.6
    return best


def add_mass(kin, joint: int, m: float, at, inertia=None) -> None:
    """A mass m (kg; negative: taken off) put on the link that joint `joint` turns, at the point `at` (m, in that joint's frame), with its own inertia
    about its centre (3 x 3, optional): a drive swapped or moved, a hand taken off. Changes kin's model."""
    b = kin.order[joint]
    Y = kin.model.inertias[b]
    at, I2 = np.asarray(at, float), np.zeros((3, 3)) if inertia is None else np.asarray(inertia, float)
    M = Y.mass + m
    if M < 1e-6:
        raise ValueError(f"the link after joint {joint + 1} weighs {Y.mass:.3f} kg: {-m:.3f} kg cannot be taken off it")
    c = (Y.mass * Y.lever + m * at) / M
    sq = lambda d: float(d @ d) * np.eye(3) - np.outer(d, d)  # noqa: E731
    I = Y.inertia + Y.mass * sq(Y.lever - c) + np.sign(m) * I2 + m * sq(at - c)
    kin.model.inertias[b] = kin.pin.Inertia(M, c, (I + I.T) / 2)
    kin.data = kin.model.createData()


def brake(kin, q, joint: int, jref, peak, speed: float, load: float = 0.0, friction=0.0) -> dict:
    """Joint `joint` braking from `speed` (rad/s) at the pose q with `load` kg at the tip, the others holding still: the time, the tool's path (m).
    The brake: the joint's peak torque plus its friction (N m, helps while it turns), less the weight it moves down with. A joint that would need more
    than its peak to hold still limits the braking ("limited_by"). None when gravity is more than the brake."""
    q = np.asarray(q, float)
    n = q.size
    peak = np.asarray(peak, float)
    J = kin.jacobian(q)[:3]
    M = kin.mass_matrix(q) + np.diag(np.asarray(jref, float)) + load * J.T @ J
    g = kin.inverse_dynamics(q, np.zeros(n), np.zeros(n)) + load * J.T @ np.array([0, 0, G0])
    s = 1.0 if g[joint] >= 0 else -1.0                    # the braking torque points as the one that holds the arm up (it is moving down)
    a, by = (peak[joint] + friction - abs(g[joint])) / M[joint, joint], joint
    for i in range(n):
        if i != joint and abs(M[i, joint]) > 1e-9:
            c = s * M[i, joint]                            # the holding joint's torque: g_i + c a, within +-peak_i
            lim = (peak[i] - g[i]) / c if c > 0 else (-peak[i] - g[i]) / c
            if lim < a:
                a, by = lim, i
    if a <= 0:
        return {"time": None, "path": None, "limited_by": by}
    t = float(speed / a)
    return {"time": t, "path": float(speed * t / 2 * np.linalg.norm(J[:, joint])), "limited_by": by}


def design_metrics(kin, jref, peak, rated, backdrive, n: int = 300, seed: int = 1, accel: float = 2.0, tool_speed: float = 1.0) -> dict:
    """The tests' numbers. jref: reflected rotor inertia (kg m^2), peak / rated: joint torques (N m), backdrive: the torque at each joint's output that
    turns it unpowered (drive_arch.backdrive_torque)."""
    peak, rated, B = (np.asarray(x, float) for x in (peak, rated, backdrive))
    Q = even_poses(kin, n, seed)
    k = len(peak)
    up = np.array([0, 0, 1.0])
    g = np.array([kin.inverse_dynamics(q, np.zeros(k), np.zeros(k)) for q in Q])
    reach = np.array([np.hypot(*kin.tip_pose(q)[0][:2]) for q in Q])
    pay = np.array([da.dyn_payload(kin, q, jref, up, accel, peak) for q in Q])
    dirs = da.sphere_dirs(100)
    easy, hard, mass = [], [], []
    for q in Q[:: max(1, n // 100)]:
        Jv = kin.jacobian(q)[:3]
        with np.errstate(divide="ignore"):
            f = np.min(B / np.maximum(np.abs(dirs @ Jv), 1e-12), axis=1)
        easy.append(f.min())
        hard.append(f.max())
        A = Jv @ np.linalg.solve(kin.mass_matrix(q) + np.diag(jref), Jv.T)
        mass.append(float(np.median(1.0 / np.einsum("ij,jk,ik->i", dirs, A, dirs))))
    far = reach >= 0.8 * reach.max()
    ql = level_pose(kin)
    Jl = kin.jacobian(ql)[:3]
    stops = []
    for j in range(k):
        r = np.linalg.norm(Jl[:, j])
        if r > 0.1 * reach.max():                          # a joint that moves the tool (not the last roll)
            stops.append((j, brake(kin, ql, j, jref, peak, tool_speed / r)))
    bad = [j for j, b in stops if b["time"] is None]
    worst = max((b for _, b in stops if b["time"] is not None), key=lambda b: b["path"], default=None)
    return {"payload_kg": float(np.percentile(pay, 10)), "payload_far_kg": float(np.percentile(pay[far], 10)), "payload_median_kg": float(np.median(pay)),
            "own_weight_rated_pct": float(100 * np.mean(np.all(np.abs(g) <= rated, axis=1))), "gravity_peak_pct": float(100 * np.max(np.abs(g) / peak)),
            "push_easy_n": float(np.median(easy)), "push_hard_n": float(np.median(hard)), "tip_mass_kg": float(np.median(mass)),
            "stop_ms": None if worst is None or bad else 1e3 * worst["time"], "stop_mm": None if worst is None or bad else 1e3 * worst["path"],
            "reach_m": float(reach.max()), "reach_level_m": float(np.hypot(*kin.tip_pose(ql)[0][:2]))}
