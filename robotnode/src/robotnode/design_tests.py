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


def tool_direction(kin) -> np.ndarray:
    """The way the tool points, in the tip's frame: the last joint's axis, from the joint before it towards the tip."""
    q = np.zeros(len(kin.lower))
    axis = kin.jacobian(q)[3:, -1]
    if np.linalg.norm(axis) < 0.5:
        raise ValueError("the tool's tilt needs an arm whose last joint turns")
    t, R = kin.tip_pose(q)
    before = kin.data.oMi[kin.model.parents[kin.model.frames[kin.tip].parentJoint]].translation
    return R.T @ axis * (1.0 if float((t - before) @ axis) >= 0 else -1.0)


def tool_inside(box: dict | None, kin):
    """f(p, R): is the tool above the base and in the box (even_poses)?"""
    box = box or {}
    ways = tool_direction(kin) if "tilt" in box else None
    return lambda p, R: (p[2] >= 0 and ("r" not in box or box["r"][0] <= np.hypot(p[0], p[1]) <= box["r"][1]) and ("z" not in box or box["z"][0] <= p[2] <= box["z"][1])
                         and (ways is None or box["tilt"][0] <= np.degrees(np.arccos(np.clip(-(R[2] @ ways), -1, 1))) <= box["tilt"][1]))


def fill_poses(kin, r, z, cell: float, per: int, box: dict | None = None, seed: int = 2, tries: int = 300_000) -> np.ndarray:
    """More poses for a side-view map with squares of `cell` m whose poses are at r, z: until every square the arm can reach holds `per` of them, or `tries` random poses are
    used up (squares at the very edge can stay below). None beyond the largest r and z given."""
    rng, inside = np.random.default_rng(seed), tool_inside(box, kin)
    lo, hi = np.maximum(kin.lower, -np.pi), np.minimum(kin.upper, np.pi)
    rmax, zmax, held, out = float(np.max(r)), float(np.max(z)), {}, []
    for c in zip((np.asarray(r) / cell).astype(int).tolist(), (np.asarray(z) / cell).astype(int).tolist()):
        held[c] = held.get(c, 0) + 1
    for _ in range(tries // 1000):
        for q in rng.uniform(lo, hi, (1000, len(lo))):
            p, R = kin.tip_pose(q)
            d = float(np.hypot(p[0], p[1]))
            c = (int(d / cell), int(p[2] / cell))
            if d <= rmax and p[2] <= zmax and held.get(c, 0) < per and inside(p, R):
                held[c] = held.get(c, 0) + 1
                out.append(q)
    return np.array(out).reshape(-1, len(lo))


def even_poses(kin, n: int = 300, seed: int = 1, box: dict | None = None) -> np.ndarray:
    """n poses within the joint limits, the tool not below the base, even over the tool's reach and height (random angles crowd near the base).
    box: only poses whose tool is in it: "r" (m, m) from the base axis, "z" (m, m) high, "tilt" (deg, deg) its direction off straight down. A narrow box
    can give fewer than n, 200 at least."""
    rng = np.random.default_rng(seed)
    lo, hi = np.maximum(kin.lower, -np.pi), np.minimum(kin.upper, np.pi)
    box = box or {}
    inside = tool_inside(box, kin)
    Q, tried, want, most = [], 0, n * (4 if box else 8), min(n * 400, 600_000) if box else n * 400
    while len(Q) < want and tried < most:
        tried += 1
        q = rng.uniform(lo, hi)
        if inside(*kin.tip_pose(q)):
            Q.append(q)
    if box and len(Q) < min(n, 200):
        raise ValueError(f"sample range: only {len(Q)} of {tried} random poses have the tool in it: make it wider")
    if len(Q) < n and not box:
        raise ValueError("design tests: hardly any pose has the tool above the base")
    n = min(n, len(Q))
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


def design_metrics(kin, jref, peak, rated, backdrive, n: int = 300, seed: int = 1, accel: float = 2.0, tool_speed: float = 1.0, box: dict | None = None) -> dict:
    """The tests' numbers. jref: reflected rotor inertia (kg m^2), peak / rated: joint torques (N m), backdrive: the torque at each joint's output that
    turns it unpowered (drive_arch.backdrive_torque)."""
    peak, rated, B = (np.asarray(x, float) for x in (peak, rated, backdrive))
    Q = even_poses(kin, n, seed, box)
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
