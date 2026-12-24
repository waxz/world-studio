"""What the drive architecture does at the tool: how heavy a push at the tip feels, and how far the tip gives.

The joints' reflected rotor inertia J_ref = Jm N^2 (the armature in the simulators) is added to the links' own inertia
M_links(q); the arm's Jacobian J(q) maps both to the tool (docs/hybrid-drive-analysis.md):

    M = M_links + diag(J_ref)
    apparent mass along u      m(u) = 1 / (u^T Jv M^-1 Jv^T u)           (Jv: the 3 x n translational rows)
    operational-space inertia  Lambda = (J M^-1 J^T)^-1                  (6 x 6, damped near a singularity)
    compliance                 C = J K^-1 J^T, K = diag(k_i)             (K^-1 = 0 for a rigid joint)
    tip give along u           u^T Cvv u = sum_i (Jv_i . u)^2 / k_i      (joint i's share is its term)

Pure numpy over a robotnode.control.kinematics.Kinematics: no simulator needed.
"""
from __future__ import annotations

import numpy as np

AXES = {"x": (1, 0, 0), "y": (0, 1, 0), "z": (0, 0, 1)}


def direction(u) -> np.ndarray:
    """A unit vector: 'x' | 'y' | 'z' | [x, y, z]."""
    v = np.asarray(AXES[u] if isinstance(u, str) and u in AXES else u, float).reshape(-1)
    if v.size != 3 or not np.all(np.isfinite(v)) or np.linalg.norm(v) < 1e-9:
        raise ValueError("direction: x, y, z or three numbers that are not all zero")
    return v / np.linalg.norm(v)


def _apparent_mass(Jv: np.ndarray, M: np.ndarray, u: np.ndarray) -> float | None:
    """1 / (u^T Jv M^-1 Jv^T u); None where the arm cannot move the tip along u (a singular pose)."""
    a = Jv.T @ u
    k = float(a @ np.linalg.solve(M, a))
    return 1.0 / k if k > 1e-12 else None


def analyse(kin, q, jref, stiffness=None, u="z", weights=None) -> dict:
    """The numbers for the pose q (config order). jref: reflected rotor inertia per joint (kg m^2); stiffness: the output stiffness
    per joint (N m/rad; None or 0 or inf: rigid, no give); u: the direction of the push."""
    q = np.asarray(q, float)
    n = q.size
    jref = np.asarray(jref, float).reshape(-1)
    if jref.size != n or not np.all(np.isfinite(jref)) or np.any(jref < 0):
        raise ValueError(f"jref: {n} inertias, none negative")
    k = np.full(n, np.inf) if stiffness is None else np.array([np.inf if v in (None, 0) else float(v) for v in stiffness], float)
    if k.size != n or np.any(k < 0) or np.any(np.isnan(k)):
        raise ValueError(f"stiffness: {n} values, none negative")
    u = direction(u)
    Ml = kin.mass_matrix(q)
    M = Ml + np.diag(jref)
    J = kin.jacobian(q)
    Jv, Jw = J[:3], J[3:]
    pos, _ = kin.tip_pose(q)
    m_tot = _apparent_mass(Jv, M, u)
    m_links = _apparent_mass(Jv, Ml, u)
    m_rotor = _apparent_mass(Jv, np.diag(np.where(jref > 0, jref, np.inf)), u) if np.any(jref > 0) else None
    # the operational-space inertia, damped at a singularity
    A = J @ np.linalg.solve(M, J.T)
    lam = np.linalg.inv(A + 1e-9 * np.eye(6))
    lam_v = np.linalg.inv(A[:3, :3] + 1e-9 * np.eye(3))
    ev_v = np.linalg.eigvalsh(lam_v)
    kinv = np.where(np.isfinite(k) & (k > 0), 1.0 / np.where(np.isfinite(k) & (k > 0), k, 1.0), 0.0)
    C = (J * kinv) @ J.T
    Cvv, Cww = C[:3, :3], C[3:, 3:]
    a = Jv.T @ u                      # joint torque per N along u
    share = a * a * kinv              # m/N: each joint's part of the give along u
    give = float(share.sum())
    jl = np.diag(Ml)
    joints = [{"i": i, "j_link": float(jl[i]), "j_ref": float(jref[i]),
               "ratio": (float(jref[i] / jl[i]) if jl[i] > 1e-12 else None),
               "torque_per_n": float(a[i]),
               "give_mm_per_n": float(share[i] * 1e3),
               "give_share": (float(share[i] / give) if give > 0 else None),
               "defl_rad_per_nm": (float(kinv[i]) if kinv[i] else 0.0),
               "reach_m": float(np.linalg.norm(Jv[:, i]))} for i in range(n)]
    return {
        "pos": pos.tolist(), "u": u.tolist(),
        "mass": {"total": m_tot, "links": m_links, "rotors": m_rotor,
                 "rotor_share": (None if not m_tot or not m_links else float(1.0 - m_links / m_tot) if m_tot > m_links else 0.0)},
        "lambda_v_eig": [float(x) for x in ev_v],
        "lambda_diag": [float(x) for x in np.diag(lam)],
        "compliance": {"give_mm_per_n": give * 1e3,
                       "vv_eig_mm_per_n": [float(x) * 1e3 for x in np.linalg.eigvalsh(Cvv)],
                       "ww_eig_deg_per_nm": [float(np.degrees(x)) for x in np.linalg.eigvalsh(Cww)],
                       "about_u_deg_per_nm": float(np.degrees(float(u @ Cww @ u))),
                       "rigid_joints": [i for i in range(n) if not kinv[i]]},
        "joints": joints, "singular": bool(np.linalg.cond(J) > 1e6)}


def push_jacobian(kin, q, link=None, point=None) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    """(Jv, Jw, p): the linear velocity of a point on a link (its origin plus `point`, in the link's frame; default: the tip) and the link's
    angular velocity per joint speed, base frame axes, and the point. A force F there and a torque T ask the joints for Jv^T F + Jw^T T: the
    runner's disturbance (robotnode/runner/base.py) applies the same wrench."""
    if link is None:
        J = kin.jacobian(q)
        o, R = kin.tip_pose(q)
    else:
        J = kin.frame_jacobian(q, link)
        o, R = kin.frame_pose(q, link)
    r = R @ np.asarray(point if point is not None else [0.0, 0.0, 0.0], float)
    Jv, Jw = J[:3], J[3:]
    skew = np.array([[0, -r[2], r[1]], [r[2], 0, -r[0]], [-r[1], r[0], 0]])
    return Jv - skew @ Jw, Jw, o + r


def deflection(kin, q, stiffness, force, torque=None, link=None, point=None, iters: int = 40, ff=None, frame: str = "world") -> dict:
    """How far the arm really gives under a push, not just the small-push slope analyse() gives: a force (N) and a torque (N m), base frame,
    at a point on a link (its origin plus `point`, the link's frame; default: the tip), as the Disturb card pushes. The drives hold the
    pose q like springs (stiffness per joint, N m/rad; 0, None or inf: rigid) with their gravity feed-forward taken at q, so the arm settles
    where  K (x - q) + g(x) - g(q) = Jv(x)^T F + Jw(x)^T T  (Newton's method on the compliant joints). As the arm bends its lever grows and
    gravity pulls further, so a large push bends it more than the slope says. converged False: no balance found (the push folds the arm).
    along_mm: the point's move along the force; linear_along_mm: the slope's answer (the springs alone, uJ K^-1 J^T F).
    q is where the springs pull to (the drives' target); ff: their feed-forward torque (default: gravity at q). x: the pose it settles in.
    frame: world (the force and torque keep their direction, like a weight) or link (given in the link's axes: they turn with it as the
    arm gives, so the balance is solved with the link's turn; the runner's disturbance takes the same frame)."""
    q = np.asarray(q, float)
    n = q.size
    k = np.array([np.inf if v in (None, 0) else float(v) for v in stiffness], float)
    soft = np.isfinite(k) & (k > 0)
    F = np.asarray(force, float)
    T = np.zeros(3) if torque is None else np.asarray(torque, float)
    z = np.zeros(n)
    g0 = kin.inverse_dynamics(q, z, z) if ff is None else np.asarray(ff, float)
    idx = np.flatnonzero(soft)

    if frame not in ("world", "link"):
        raise ValueError(f"frame is {frame}: world or link")

    def wrench(x):   # the force and torque in the base frame at the pose x
        if frame == "world":
            return F, T
        R = (kin.tip_pose(x) if link is None else kin.frame_pose(x, link))[1]
        return R @ F, R @ T

    def load(x):
        Jv, Jw, _ = push_jacobian(kin, x, link, point)
        Fw, Tw = wrench(x)
        return Jv.T @ Fw + Jw.T @ Tw

    def res(x):
        return (k * (x - q))[idx] + (kin.inverse_dynamics(x, z, z) - g0)[idx] - load(x)[idx]

    x, ok = q.copy(), not idx.size
    tau0 = load(q)
    if idx.size:
        x[idx] = q[idx] + (tau0 + g0 - kin.inverse_dynamics(q, z, z))[idx] / k[idx]     # the linear answer to start from
        for _ in range(iters):
            r = res(x)
            if np.max(np.abs(r)) < 1e-7:
                ok = True
                break
            e = 1e-6
            Jr = np.column_stack([(res(x + e * np.eye(n)[i]) - r) / e for i in idx])
            try:
                step = np.linalg.solve(Jr, -r)
            except np.linalg.LinAlgError:
                break
            x[idx] += np.clip(step, -0.3, 0.3)
    Jv0, _, p0 = push_jacobian(kin, q, link, point)
    _, _, p1 = push_jacobian(kin, x, link, point)
    fn = float(np.linalg.norm(F))
    F0 = wrench(q)[0]
    u = F0 / fn if fn > 0 else np.zeros(3)   # the direction it starts in
    dq_lin = np.where(soft, tau0 / np.where(soft, k, 1.0), 0.0)
    return {"converged": bool(ok), "dq": (x - q).tolist(), "x": x.tolist(), "dq_linear": dq_lin.tolist(), "tip_mm": ((p1 - p0) * 1e3).tolist(),
            "along_mm": float(u @ (p1 - p0) * 1e3), "moved_mm": float(np.linalg.norm(p1 - p0) * 1e3),
            "linear_along_mm": float(u @ Jv0 @ dq_lin * 1e3), "force_n": fn, "torque_nm": float(np.linalg.norm(T)),
            "tau_push": tau0.tolist()}


def _pcts(x) -> dict:
    a = np.asarray([v for v in x if v is not None and np.isfinite(v)], float)
    if not a.size:
        return {"n": 0}
    p = np.percentile(a, [0, 10, 50, 90, 100])
    return {"n": int(a.size), "min": float(p[0]), "p10": float(p[1]), "median": float(p[2]), "p90": float(p[3]), "max": float(p[4]), "mean": float(a.mean())}


def push_capacity(g, a, lim, sign: float) -> float:
    """The largest push F (N, along sign * u) the arm can hold within the joint limits `lim`, standing against gravity torque g: every joint
    needs |g_i - sign F a_i| <= lim_i, a_i the joint's torque per N along u. 0 when the arm cannot hold its own weight."""
    best = np.inf
    for gi, ai, li in zip(g, a, lim):
        if not np.isfinite(li):
            continue
        if abs(gi) > li:
            return 0.0
        b = sign * ai
        if abs(b) < 1e-12:
            continue
        best = min(best, (li + gi) / b if b > 0 else (li - gi) / -b)
    return float(best) if np.isfinite(best) else float("inf")


G0 = 9.81


def tip_qdd(J, acc) -> np.ndarray:
    """The joint acceleration that gives the tip the linear acceleration acc (m/s^2) from rest, turning the tool as little as the joints left over allow:
    first Jv q'' = acc (least squares where the arm cannot), then, in what that leaves free, Jw q'' = 0 (J the 6 x n tip Jacobian). A 6-joint arm away
    from a singular pose does both exactly: the tool translates, as it does carrying a load, and how the arm moves is set by the task, not by the
    drives or the payload. Two task levels, so metres and radians are never mixed in one least-squares fit."""
    J = np.asarray(J, float)
    Jv, Jw = J[:3], J[3:]
    tol = 1e-9 * max(1.0, float(np.abs(J).max()))
    Pv = pinv_abs(Jv, tol)
    q1 = Pv @ np.asarray(acc, float)
    Nv = np.eye(J.shape[1]) - Pv @ Jv
    return q1 + Nv @ pinv_abs(Jw @ Nv, tol) @ (-(Jw @ q1))


def pinv_abs(A, tol: float) -> np.ndarray:
    """The pseudo-inverse with an absolute cut-off: singular values below tol count as zero (numpy's is relative, so a matrix of rounding noise,
    an empty null space, would be inverted)."""
    U, s, Vt = np.linalg.svd(np.asarray(A, float), full_matrices=False)
    inv = np.where(s > tol, 1.0 / np.where(s > tol, s, 1.0), 0.0)
    return (Vt.T * inv) @ U.T


def dyn_payload(kin, q, jref, u, accel, lim, g=None) -> float:
    """The heaviest payload (kg, a point mass at the tip) the drives can carry while the tip accelerates at `accel` m/s^2 along u (and along -u: the
    worse) from rest, the tool kept from turning as far as the joints allow (tip_qdd), within the joint torque limits `lim`. The arm moves by q'' = tip_qdd (the tool translates); the joints then carry
    tau0 = M q'' + gravity, M with the reflected rotor inertia (armature) on its diagonal, and the payload adds Jv^T m (a u + g up). 0 when the arm cannot
    do it unloaded. Larger reflected inertia (a higher ratio) takes torque from the payload."""
    q = np.asarray(q, float)
    n = q.size
    M = kin.mass_matrix(q) + np.diag(np.asarray(jref, float).reshape(-1))
    J = kin.jacobian(q)
    Jv = J[:3]
    g = kin.inverse_dynamics(q, np.zeros(n), np.zeros(n)) if g is None else g
    u = np.asarray(u, float)
    best = np.inf
    for sgn in (1.0, -1.0):
        acc = sgn * accel * u
        tau0 = M @ tip_qdd(J, acc) + g
        c = Jv.T @ (acc + np.array([0.0, 0.0, G0]))
        best = min(best, push_capacity(tau0, -c, lim, 1.0))
    return float(best)


def sweep(kin, Q, dirs, jref, stiffness=None, friction=None, rated=None, peak=None, forces=None, accels=None) -> dict:
    """The tip disturbance over many poses (rows of Q, config order) and push directions: per pose and direction the apparent mass (total, links,
    rotors' share), the give, the breakaway force of the drive (min_i friction_i / |torque per N_i|: what a push must overcome to move the
    arm through its gearing) and the push the arm holds within the rated and the peak torques (against its own weight, both senses);
    and over the `forces` levels the share of poses that hold each push. Pure numpy."""
    Q = np.atleast_2d(np.asarray(Q, float))
    n = Q.shape[1]
    fr = np.zeros(n) if friction is None else np.asarray(friction, float).reshape(-1)
    lr = np.full(n, np.inf) if rated is None else np.asarray(rated, float).reshape(-1)
    lp = np.full(n, np.inf) if peak is None else np.asarray(peak, float).reshape(-1)
    names = [d if isinstance(d, str) else "[" + ",".join(f"{x:g}" for x in d) + "]" for d in dirs]
    U = [direction(d) for d in dirs]
    rows = []
    for q in Q:
        g = kin.inverse_dynamics(q, np.zeros(n), np.zeros(n))
        pos, _ = kin.tip_pose(q)
        r = {"reach": float(np.hypot(pos[0], pos[1])), "z": float(pos[2]), "dirs": []}
        for u in U:
            res = analyse(kin, q, jref, stiffness, u)
            a = np.asarray([j["torque_per_n"] for j in res["joints"]], float)
            nz = np.abs(a) > 1e-9
            fb = float(np.min(fr[nz] / np.abs(a[nz]))) if np.any(nz) and np.any(fr > 0) else None
            r["dirs"].append({"m": res["mass"]["total"], "m_links": res["mass"]["links"], "rotor_share": res["mass"]["rotor_share"],
                              "give": res["compliance"]["give_mm_per_n"], "f_break": fb,
                              "cap_rated": [push_capacity(g, a, lr, 1.0), push_capacity(g, a, lr, -1.0)],
                              "cap_peak": [push_capacity(g, a, lp, 1.0), push_capacity(g, a, lp, -1.0)], "a": a.tolist()})
        for k, u in enumerate(U):
            if accels:
                r["dirs"][k]["dyn"] = {f"{a:g}": [min(dyn_payload(kin, q, jref, u, a, lr, g), 1e6), min(dyn_payload(kin, q, jref, u, a, lp, g), 1e6)] for a in accels}
        r["g"] = g.tolist()
        rows.append(r)
    summary = []
    for k, name in enumerate(names):
        col = lambda key: [row["dirs"][k][key] for row in rows]  # noqa: E731
        cap = lambda key: [min(c) for c in col(key)]  # noqa: E731   the worse sense of the push
        summary.append({"dir": name, "mass": _pcts(col("m")), "mass_links": _pcts(col("m_links")), "rotor_share": _pcts(col("rotor_share")),
                        "give_mm_per_n": _pcts(col("give")), "f_break": _pcts(col("f_break")),
                        "cap_rated": _pcts([min(v, 1e6) for v in cap("cap_rated")]), "cap_peak": _pcts([min(v, 1e6) for v in cap("cap_peak")]),
                        **({"dyn": {f"{a:g}": {"rated": _pcts([row["dirs"][k]["dyn"][f"{a:g}"][0] for row in rows]), "peak": _pcts([row["dirs"][k]["dyn"][f"{a:g}"][1] for row in rows])} for a in accels}} if accels else {})})
    levels = []
    for F in (forces or []):
        for k, name in enumerate(names):
            for s in (1.0, -1.0):
                ok_r = ok_p = 0
                for row in rows:
                    a, g = np.asarray(row["dirs"][k]["a"]), np.asarray(row["g"])
                    tau = np.abs(g - s * float(F) * a)
                    ok_r += bool(np.all(tau <= lr + 1e-9))
                    ok_p += bool(np.all(tau <= lp + 1e-9))
                levels.append({"F": float(F), "dir": name, "sign": s, "ok_rated": ok_r / len(rows), "ok_peak": ok_p / len(rows)})
    for row in rows:
        for d in row["dirs"]:
            d.pop("a", None)
        row.pop("g", None)
    return {"dirs": names, "poses": len(rows), "rows": rows, "summary": summary, "levels": levels}


# ---- back-drivability by direction -------------------------------------------------------------------------------------------------
def sphere_dirs(n: int) -> np.ndarray:
    """n unit vectors spread evenly over the sphere (a Fibonacci lattice)."""
    i = np.arange(n) + 0.5
    phi, th = np.arccos(1.0 - 2.0 * i / n), np.pi * (1.0 + 5.0 ** 0.5) * i
    return np.stack([np.cos(th) * np.sin(phi), np.sin(th) * np.sin(phi), np.cos(phi)], axis=1)


def breakaway(A: np.ndarray, friction) -> tuple[np.ndarray, np.ndarray]:
    """For rows of A (joint torque per unit push along each direction, m x n): the push that first moves some joint, min_i f_i / |A_ki|, and which
    joint it is. inf where no joint feels the push (the arm cannot move that way: a singular direction)."""
    f = np.asarray(friction, float).reshape(1, -1)
    a = np.abs(np.atleast_2d(A))
    with np.errstate(divide="ignore", invalid="ignore"):
        r = np.where(a > 1e-9, f / np.where(a > 1e-9, a, 1.0), np.inf)
    idx = r.argmin(axis=1)
    return r[np.arange(len(r)), idx], idx


def hardest_dirs(C: np.ndarray, scale) -> list[np.ndarray]:
    """The direction u in which min_i scale_i / |C_i . u| (C_i the columns of the 3 x n C) is largest, exactly. With w_i = C_i / scale_i that value is
    1 / max_i |w_i . u|; the unit u that minimises max_i |w_i . u| is v / |v| for the vertex v of the polytope {v : |w_i . v| <= 1 for all i} farthest
    from the origin (a convex function is largest at a vertex). A vertex has three constraints active: every triple and sign is solved and the feasible
    one farthest out kept. When the w_i span less than three dimensions some direction loads no joint (the value is infinite there): that direction."""
    C = np.asarray(C, float)
    sc = np.maximum(np.asarray(scale, float).reshape(-1), 1e-12)
    keep = np.linalg.norm(C, axis=0) > 1e-9
    W = (C / sc)[:, keep]
    if W.shape[1] == 0:
        return []
    _, sv, Vt = np.linalg.svd(W.T, full_matrices=True)
    if (sv > 1e-9 * max(1.0, sv.max())).sum() < 3:
        return [Vt[-1] / np.linalg.norm(Vt[-1])]
    best, bv = -1.0, None
    m = W.shape[1]
    for i in range(m):
        for j in range(i + 1, m):
            for k in range(j + 1, m):
                A = W[:, [i, j, k]].T
                if abs(np.linalg.det(A)) < 1e-12 * np.prod(np.linalg.norm(A, axis=1)):
                    continue
                for sj in (1.0, -1.0):
                    for sk in (1.0, -1.0):
                        v = np.linalg.solve(A, [1.0, sj, sk])
                        if np.all(np.abs(W.T @ v) <= 1.0 + 1e-9):
                            nv = float(v @ v)
                            if nv > best:
                                best, bv = nv, v
    return [] if bv is None else [bv / np.linalg.norm(bv)]


def _side(dirs, val, jnt, names, thresholds, m=None) -> dict:
    """The spread over the directions: easiest and hardest over every row; the median, the shares and which joint governs over the first m (the even
    sphere; the rows after it are directions added for the extremes, which would bias a share)."""
    m = len(val) if m is None else int(m)
    ok_all = np.isfinite(val)
    if not np.any(ok_all):
        return {"n": int(m), "finite": 0}
    va = np.where(ok_all, val, np.nan)
    lo, hi = int(np.nanargmin(va)), int(np.nanargmax(va))
    jall = jnt
    val, jnt, ok = val[:m], jnt[:m], ok_all[:m]
    v = np.where(ok, val, np.nan)
    share = {names[j]: float(np.mean(jnt[ok] == j)) for j in sorted(set(int(x) for x in jnt[ok]))}
    v_lo, v_hi = float(va[lo]), float(va[hi])
    return {"n": int(len(val)), "finite": int(ok.sum()), "locked": float(np.mean(~ok)),
            "easiest": {"dir": dirs[lo].tolist(), "value": v_lo, "joint": names[int(jall[lo])]},
            "hardest": {"dir": dirs[hi].tolist(), "value": v_hi, "joint": names[int(jall[hi])]},
            "median": float(np.nanmedian(v)) if np.any(ok) else v_lo, "anisotropy": (v_hi / v_lo if v_lo > 0 else None),
            "above": {f"{t:g}": float(np.mean(~ok | (val > t))) for t in thresholds}, "by_joint": share}


def backdrive_torque(friction, ratio=None, efficiency=None, rotor_drag=0.0) -> np.ndarray:
    """The torque at each joint's OUTPUT that first turns it from the outside: the output-side friction plus the motor's own drag (cogging, bearings,
    rotor_drag N m at the rotor) seen through the gearing, N times as much, and all of it divided by the reverse efficiency, since the push
    reaches the rotor only that much reduced. A high ratio therefore multiplies the rotor's drag; a poor efficiency multiplies everything."""
    f = np.asarray(friction, float).reshape(-1)
    n = np.ones_like(f) if ratio is None else np.asarray(ratio, float).reshape(-1)
    e = np.ones_like(f) if efficiency is None else np.clip(np.asarray(efficiency, float).reshape(-1), 0.05, 1.0)
    r = np.broadcast_to(np.asarray(rotor_drag, float), f.shape)
    if n.shape != f.shape or e.shape != f.shape or np.any(n <= 0) or np.any(r < 0):
        raise ValueError("ratio, efficiency: one value per joint (ratio positive); rotor_drag not negative")
    return (f + n * r) / e


def detect_torque(breakaway_t, ratio=None, noise=0.01, sigma=3.0, unc=0.3, efficiency=None, load=None) -> np.ndarray:
    """The external torque at each joint's output a torque (current) monitor can tell from the drive's own, from the motor current:
      sigma N noise         the current estimate's noise (noise N m at the rotor, sigma standard deviations), N times as large at the output;
      unc B                 the share `unc` of the back-drive torque B = (tau_f + N tau_drag)/eta that the friction model does not know;
      unc (1 - eta) |load|  the gear mesh's friction, which grows with the torque the gear carries (load: the joint's torque at the pose, gravity):
                            the same share of it unknown.
    A high ratio raises the first two (N), a poorer gear efficiency the last two."""
    b = np.asarray(breakaway_t, float).reshape(-1)
    n = np.ones_like(b) if ratio is None else np.asarray(ratio, float).reshape(-1)
    if n.shape != b.shape or np.any(n <= 0) or noise < 0 or sigma < 0 or unc < 0:
        raise ValueError("detect: ratio one per joint (positive); noise, sigma, unc not negative")
    th = sigma * n * float(noise) + unc * b
    if load is not None:
        e = np.ones_like(b) if efficiency is None else np.clip(np.asarray(efficiency, float).reshape(-1), 0.05, 1.0)
        th = th + unc * (1.0 - e) * np.abs(np.asarray(load, float).reshape(-1))
    return th


CONTACT = {"k": 75e3, "m": 0.6}     # ISO/TS 15066 Annex A: hand and fingers, effective spring constant 75 N/mm and effective mass 0.6 kg


def impact_force(m_robot, speed, k: float = CONTACT["k"], m: float = CONTACT["m"]):
    """The peak force of a transient contact (ISO/TS 15066 Annex A): two masses meeting through a spring, F = v sqrt(k mu), mu = (1/m_R + 1/m_H)^-1 the
    reduced mass of the robot's apparent mass m_R along the motion and the body region's effective mass m_H, k the body region's effective stiffness. It is
    over before any torque monitor can act, so the arm's reflected inertia (a high ratio) sets it, not the stop."""
    mr = np.asarray(m_robot, float)
    with np.errstate(divide="ignore", invalid="ignore"):
        mu = 1.0 / (1.0 / mr + 1.0 / float(m))
    return float(speed) * np.sqrt(float(k) * mu)


def clamp_force(m: float, speed: float, k: float, f_drive: float = 0.0, f_detect: float = 0.0, reaction: float = 0.01, f_friction: float = 0.0) -> dict:
    """A body region trapped between the tool and a surface (ISO/TS 15066, constrained contact), along one direction, in closed form. The tool of
    apparent mass m reaches the body (stiffness k, N/m) moving at `speed`; the position controller holds that speed, its drives pushing as hard as the body
    pushes back, until their push reaches f_drive (N, the most the drives give along the motion within their peak torque); the torque monitor sees the
    contact force pass f_detect and, `reaction` s later, stops the drives; from then the arm is carried (its weight compensated) and only the drives'
    back-drive friction f_friction (N along the motion) slows it.
        speed held        F(t) = k v t                                          until F = f_drive (t_1 = f_drive / (k v))
        drives saturated  F(t) = f_drive + v sqrt(k m) sin(w (t - t_1)),       w = sqrt(k/m)
        after the stop    m x'' = -k x - f_friction     F_peak = -f_friction + sqrt((F_s + f_friction)^2 + k m v_s^2)   (F_s, v_s at the stop)
    A monitor that never sees the contact (f_detect above f_drive + v sqrt(k m)) leaves the body clamped. Returns the peak force, when the monitor sees
    the contact and when the stop acts (s), whether the peak came before the stop and whether the contact was seen."""
    m, v, k = float(m), float(speed), float(k)
    fd = max(float(f_drive), 0.0)
    w = np.sqrt(k / m)
    c = v * np.sqrt(k * m)
    t1 = fd / (k * v) if v > 0 else 0.0
    top, t_top = fd + c, t1 + np.pi / 2 / w      # the peak with no stop: the drives saturated, the arm's momentum spent

    def state(t):
        if t <= t1:
            return k * v * t, v
        x = w * (t - t1)
        return fd + c * np.sin(x), v * np.cos(x)

    base = {"t_saturate": float(t1)}
    if f_detect <= fd:
        t_det = f_detect / (k * v) if v > 0 else 0.0
    elif f_detect <= top:
        t_det = t1 + np.arcsin((f_detect - fd) / c) / w
    else:
        return {**base, "peak": float(top), "t_detect": None, "t_stop": None, "t_peak": float(t_top), "before_stop": True, "detected": False}
    t_stop = t_det + float(reaction)
    if t_stop >= t_top and t_top > t1:
        return {**base, "peak": float(top), "t_detect": float(t_det), "t_stop": float(t_stop), "t_peak": float(t_top), "before_stop": True, "detected": True}
    Fs, vs = state(t_stop)
    pk = -f_friction + np.sqrt((Fs + f_friction) ** 2 + k * m * vs ** 2)
    t2 = t_stop + (np.pi / 2 - np.arctan2(Fs + f_friction, np.sqrt(k * m) * vs)) / w
    return {**base, "peak": float(max(pk, Fs)), "t_detect": float(t_det), "t_stop": float(t_stop), "t_peak": float(t2), "before_stop": False, "detected": True}


def clamp_trace(c: dict, m: float, speed: float, k: float, f_drive: float, f_friction: float, n: int = 200):
    """The force on the body against time for the clamp of clamp_force (its result c), from the contact to the peak: (t, F) arrays."""
    w = np.sqrt(k / m)
    v = float(speed)
    fd = max(float(f_drive), 0.0)
    cc = v * np.sqrt(k * m)
    t1 = c.get("t_saturate", fd / (k * v) if v > 0 else 0.0)
    t = np.linspace(0.0, c["t_peak"], n)
    F = np.where(t <= t1, k * v * t, fd + cc * np.sin(w * np.maximum(t - t1, 0.0)))
    if not c["before_stop"]:
        ts = c["t_stop"]
        if ts <= t1:
            Fs, vs = k * v * ts, v
        else:
            Fs, vs = fd + cc * np.sin(w * (ts - t1)), v * np.cos(w * (ts - t1))
        A = np.hypot(Fs + f_friction, np.sqrt(k * m) * vs)
        psi = np.arctan2(Fs + f_friction, np.sqrt(k * m) * vs)
        late = t > ts
        F[late] = -f_friction + A * np.sin(w * (t[late] - ts) + psi)
    return t, np.maximum(F, 0.0)


def clamp_event(kin, q, jref, peak, backdrive_t, threshold, u="-z", speed=0.25, k=CONTACT["k"], reaction=0.01, g=None) -> dict:
    """The clamp of clamp_force for the arm at q, moving along u (default down: a hand trapped on the table under the tool). From the arm: the apparent
    mass along u, the push its drives can give along u within the peak torque (against its own weight), the contact force the monitor sees (min_i
    threshold_i / |a_i|), and the back-drive friction along the motion (sum_i B_i |w_i| / a.w, w = M^-1 a: the joints moving as a force along u
    moves them). After the stop the force left on the body is at most what it takes to back-drive the arm along -u (min_i B_i / |a_i|): soft
    tissue does not spring the arm back, so a stiffer drive train keeps the body clamped."""
    q = np.asarray(q, float)
    n = q.size
    u = direction(u) if not (isinstance(u, str) and u.startswith("-")) else -direction(u[1:])
    M = kin.mass_matrix(q) + np.diag(np.asarray(jref, float).reshape(-1))
    a = kin.jacobian(q)[:3].T @ u
    w = np.linalg.solve(M, a)
    aw = float(a @ w)
    if aw <= 1e-12:
        return {}
    g = kin.inverse_dynamics(q, np.zeros(n), np.zeros(n)) if g is None else np.asarray(g, float)
    B = np.asarray(backdrive_t, float).reshape(-1)
    th = np.asarray(threshold, float).reshape(-1)
    m = 1.0 / aw
    f_drive = min(push_capacity(g, a, np.asarray(peak, float), -1.0), 1e6)     # the arm pushing along u: the body pushes back along -u
    nz = np.abs(a) > 1e-9
    f_det = float(np.min(th[nz] / np.abs(a[nz])))
    f_fr = float(np.sum(B * np.abs(w)) / aw)
    f_bd = float(np.min(B[nz] / np.abs(a[nz])))
    c = clamp_force(m, speed, k, f_drive, f_det, reaction, f_fr)
    left = min(c["peak"], f_bd) if c["detected"] else max(float(f_drive), 0.0)     # never seen: the drives keep pressing
    return {**c, "mass": m, "f_drive": float(f_drive), "f_detect": f_det, "f_friction": f_fr, "residual": float(left), "f_backdrive": f_bd}


def backdrive_map(kin, q, jref, friction, n: int = 500, names=None, planes: int = 72, force_thresholds=(2, 5, 10, 20), moment_thresholds=(0.5, 1, 2, 5),
                  ratio=None, efficiency=None, rotor_drag=0.0, detect=None, stiffness=None, speed=None, contact=None, clamp=None) -> dict:
    """What moves the tip, by direction, at the pose q: the push (N) along u that first moves the arm through its drives, min_i friction_i / |(Jv^T u)_i|
    (the drives unpowered, or powered with zero torque and the arm's weight carried: friction only), the same for a moment about u (Jw), and the
    apparent mass along u. Over the sphere of directions (easiest, hardest, how lopsided, which joint governs how many directions, the share of directions that
    need more than a given push) and along the three great circles for plots. Pure numpy."""
    q = np.asarray(q, float)
    nj = q.size
    names = list(names) if names else [f"j{i + 1}" for i in range(nj)]
    f = np.asarray(friction, float).reshape(-1)
    if f.size != nj or np.any(f < 0) or not np.all(np.isfinite(f)):
        raise ValueError(f"friction: {nj} values, none negative")
    f_out = f
    f = backdrive_torque(f, ratio, efficiency, rotor_drag)    # what each joint takes to turn from outside: friction + rotor drag x N, over the reverse efficiency
    J = kin.jacobian(q)
    Jv, Jw = J[:3], J[3:]
    M = kin.mass_matrix(q) + np.diag(np.asarray(jref, float).reshape(-1))
    Minv = np.linalg.inv(M)
    U = sphere_dirs(n)
    m0 = len(U)
    # the extremes exactly: the easiest push (twist) is along a joint's own column of Jv (Jw), min_i f_i / |J_i|; the largest and smallest apparent
    # mass along the eigenvectors of Jv M^-1 Jv^T. These directions join the even sphere for the extremes only (_side, m0).
    col = lambda A: [c / np.linalg.norm(c) for c in A.T if np.linalg.norm(c) > 1e-9]  # noqa: E731
    _, ev = np.linalg.eigh(Jv @ Minv @ Jv.T)
    # and the hardest, exactly: a vertex of {u : |J_i . u| <= s_i} (hardest_dirs), for the back-drive torque and for the monitor's threshold
    th0 = None
    if detect is not None:
        g0 = kin.inverse_dynamics(q, np.zeros(nj), np.zeros(nj))
        th0 = (detect_torque(f, ratio, detect.get("noise", 0.01), detect.get("sigma", 3.0), detect.get("unc", 0.3), efficiency, g0) if isinstance(detect, dict)
               else np.asarray(detect, float).reshape(-1))
    hv = hardest_dirs(Jv, f) + (hardest_dirs(Jv, th0) if th0 is not None else [])
    hw = hardest_dirs(Jw, f) + (hardest_dirs(Jw, th0) if th0 is not None else [])
    Uf = np.vstack([U, *col(Jv), ev.T, *hv])
    Um = np.vstack([U, *col(Jw), *hw])
    fb, fj = breakaway(Uf @ Jv, f)
    mb, mj = breakaway(Um @ Jw, f)
    Av = Uf @ Jv
    k = np.einsum("ki,ij,kj->k", Av, Minv, Av)
    mass = np.where(k > 1e-12, 1.0 / np.where(k > 1e-12, k, 1.0), np.nan)
    Ml = kin.mass_matrix(q)
    Minv_l = np.linalg.inv(Ml)
    kl = np.einsum("ki,ij,kj->k", Av, Minv_l, Av)
    m_links = np.where(kl > 1e-12, 1.0 / np.where(kl > 1e-12, kl, 1.0), np.nan)
    share = np.where(np.isfinite(mass) & np.isfinite(m_links) & (mass > 0), 1.0 - m_links / mass, np.nan)
    out = {"pos": kin.tip_pose(q)[0].tolist(), "joints": names, "breakaway_torque": f.tolist(), "output_friction": f_out.tolist(), "force": _side(Uf, fb, fj, names, force_thresholds, m0), "moment": _side(Um, mb, mj, names, moment_thresholds, m0),
           "mass": ({"min": float(np.nanmin(mass)), "max": float(np.nanmax(mass)), "anisotropy": float(np.nanmax(mass) / np.nanmin(mass)),
                                                                                                                      "links_min": float(np.nanmin(m_links)), "links_max": float(np.nanmax(m_links)),
                                                                                                                      "rotor_share_median": float(np.nanmedian(share[:m0])), "rotor_share_max": float(np.nanmax(share))}
                                                                                                                     if np.any(np.isfinite(mass)) and np.any(np.isfinite(m_links)) else {})}
    if detect is not None:     # the push, and the moment, a torque monitor sees (detect: its threshold per joint at the output, N m, or {noise, sigma, unc} for detect_torque)
        th = th0
        if th.size != nj or np.any(th < 0):
            raise ValueError(f"detect: {nj} thresholds, none negative")
        dv, dj = breakaway(Av, th)
        dm, dk = breakaway(Um @ Jw, th)
        out["detect"] = {"threshold": th.tolist(), "force": _side(Uf, dv, dj, names, force_thresholds, m0), "moment": _side(Um, dm, dk, names, moment_thresholds, m0)}
    if speed is not None:     # a transient contact (ISO/TS 15066 Annex A): the arm's apparent mass m_R along u meets a body region of mass m_H and stiffness k
        imp = impact_force(mass, speed, **(contact or {}))
        if np.any(np.isfinite(imp)):
            c = {**CONTACT, **(contact or {})}
            out["impact"] = {"speed": float(speed), "body_k": c["k"], "body_m": c["m"], "min": float(np.nanmin(imp)), "median": float(np.nanmedian(imp[:m0])), "max": float(np.nanmax(imp))}
    if clamp is not None and detect is not None:     # a body trapped under the tool, the monitor stopping the drives (clamp_event); clamp: peak (N m per joint), speed, reaction, dir
        c = {**CONTACT, **(contact or {})}
        out["clamp"] = clamp_event(kin, q, jref, clamp["peak"], f, out["detect"]["threshold"], clamp.get("dir", "-z"), float(clamp.get("speed", 0.25)), c["k"],
                                   float(clamp.get("reaction", 0.01)))
    ang = np.linspace(0.0, 2 * np.pi, planes, endpoint=False)
    out["planes"] = {}
    for name, (a, b) in {"xz": (0, 2), "xy": (0, 1), "yz": (1, 2)}.items():
        D = np.zeros((planes, 3))
        D[:, a], D[:, b] = np.cos(ang), np.sin(ang)
        pf, pj = breakaway(D @ Jv, f)
        pm, pk = breakaway(D @ Jw, f)
        Ap = D @ Jv
        kk = np.einsum("ki,ij,kj->k", Ap, Minv, Ap)
        pmass = np.where(kk > 1e-12, 1.0 / np.where(kk > 1e-12, kk, 1.0), np.nan)
        cl = lambda x: [None if not np.isfinite(v) else float(v) for v in x]  # noqa: E731
        out["planes"][name] = {"angle": ang.tolist(), "force": cl(pf), "joint": [int(x) for x in pj], "moment": cl(pm), "mjoint": [int(x) for x in pk], "mass": cl(pmass)}
    return out
