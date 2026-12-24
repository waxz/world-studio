"""Shared parts of the calculations of research/report (version 2): the arms, the same tool tasks for every arm, the stop with full gain matrices, a wrong load estimate and any
torque limit, the proportional brake, and the load. Used by tools/report_reach.py, report_brakes.py, report_touch.py and report_load_error.py; nothing is run here."""
import json
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
import contact_design as cd  # noqa: E402
import design_direct as dd  # noqa: E402
import design_optimize as do  # noqa: E402
import extension_estimates as ee  # noqa: E402
import stop_minimal as sm  # noqa: E402
import wrist_effect as we  # noqa: E402

from robotnode import codesign as cm  # noqa: E402
from robotnode import drive_arch as da  # noqa: E402
from robotnode.design_tests import add_mass, even_poses, level_pose  # noqa: E402

NEW = do.OUT / "new_arm.json"
ARM1, ARM2 = (json.loads(NEW.read_text())[k]["design"] for k in ("same price", "strong"))
BASE = dict(elbow_at="shoulder")
LOAD, H, UP, Z6 = 2.0, 5e-4, np.array([0, 0, 1.0]), np.zeros(6)


def level_reach(d):
    return float(np.hypot(*cd.model(d).tip_pose(level_pose(cd.model(d)))[0][:2]))


def shorter(reach, lo=.7, hi=1.0):
    """The factor of the reBot's upper arm that gives this level reach (halving; the level pose is found once)."""
    q = level_pose(cd.model(dd.REBOT))
    r = lambda f: float(np.hypot(*cd.model(dd.REBOT | dict(lu=f)).tip_pose(q)[0][:2]))  # noqa: E731
    for _ in range(40):
        m = (lo + hi) / 2
        lo, hi = (m, hi) if r(m) < reach else (lo, m)
    return (lo + hi) / 2


class Arm:
    """design d; ground: the elbow motor's housing stands on the base (motor coordinates); loss: 10 % less torque of motor 3 and 0.3 kg more on the upper arm (assumed)."""

    def __init__(self, d, ground=False, loss=False):
        self.d, self.joint = d, cd.model(d)
        v = do.drives(d)
        c = lambda k: np.array([x[k] for x in v], float)  # noqa: E731
        self.jref, self.peak, self.rated, self.fr, self.N, self.eta = (c(k) for k in ("jref", "peak", "rated", "fr", "N", "eta"))
        if loss:
            add_mass(self.joint, 1, .3, [-.118 * d["lu"], 0, -.03])
            self.peak, self.rated = self.peak * [1, 1, .9, 1, 1, 1], self.rated * [1, 1, .9, 1, 1, 1]
        self.kin = ee.AtMotors(self.joint) if ground else self.joint
        self.Gi = getattr(self.kin, "Gi", np.eye(6))
        self.K, self.D = self.Gi.T @ np.diag(sm.KP) @ self.Gi, self.Gi.T @ np.diag(sm.KD) @ self.Gi   # equal gains in the JOINTS for every arm


def tasks(poses, seed=1, kin=None):
    """Tool poses: the arm's (default: the reBot's) sampled poses in the work zone -> [(number, q, position, rotation)]."""
    k = kin or cd.model(dd.REBOT)
    out = []
    for i, q in enumerate(even_poses(k, poses, seed)):
        p, R = k.tip_pose(q)
        if .3 <= np.hypot(p[0], p[1]) <= .65:
            out.append((i, q, p, R))
    return out


def reach_tasks(arm, T):
    """The joint angles of every task on this arm (nan: out of reach or of the joint ranges)."""
    return np.array([np.full(6, np.nan) if (x := we.solve(arm.joint, q, p, R)) is None else x for _, q, p, R in T])


def loads(arm, Q, share=1.0):
    return np.array([np.nan if np.isnan(q).any() else da.dyn_payload(arm.kin, q, arm.jref, UP, cm.ACCEL, arm.peak * share) for q in Q])


def starts(arm, T, Q, load=LOAD):
    """Every start (task, direction) this arm can make: M, g with the load, J, V, key = task index x 10 + direction."""
    M, g, J, V, key, g0 = [], [], [], [], [], []
    for n, ((_, _, p, _), q) in enumerate(zip(T, Q)):
        if np.isnan(q).any():
            continue
        J6 = arm.kin.jacobian(q)
        Mi, gi, D = arm.kin.mass_matrix(q) + np.diag(arm.jref), arm.kin.inverse_dynamics(q, Z6, Z6), cm.directions(p)
        for w, (e, dq) in enumerate(zip(D, da.tip_qdd(J6, D.T).T)):
            if np.abs(dq).max() <= cm.QD_MAX and np.linalg.norm(J6[:3] @ dq - e) < 1e-3:
                M.append(Mi + load * J6[:3].T @ J6[:3]), g.append(gi + load * cm.G0 * J6[2]), g0.append(gi), J.append(J6[:3]), V.append(dq), key.append(n * 10 + w)
    return dict(M=np.array(M), g=np.array(g), g0=np.array(g0), J=np.array(J), V=np.array(V), key=np.array(key))


def stop(A, K, D, peak, ff=None, T=1.0, h=H):
    """The tool's largest way (mm); the controller adds the weight torque ff (default: the true one). tau = ff - K x - D v within the peak; M a = tau - g.
    ff = g is tools/controller_fairness.py's stop_way. inf: the peak torque is below the weight, or the way passed 1 m."""
    g, V0 = A["g"], A["V"]
    ff = g if ff is None else ff
    out = np.full(len(V0), np.inf)
    idx = np.flatnonzero((np.abs(g) <= peak).all(1))
    M, J, v, g, ff = A["M"][idx], A["J"][idx], V0[idx].copy(), g[idx], ff[idx]
    x, far, since = np.zeros_like(v), np.zeros(len(idx)), np.zeros(len(idx))
    S = h * D + h * h * K
    ask = lambda x, w: ff - (x + h * w) @ K.T - w @ D.T  # noqa: E731
    inverse = lambda M, f: np.linalg.inv(M + f[:, :, None] * S)  # noqa: E731
    free = np.abs(ask(x, v)) <= peak
    inv = inverse(M, free)
    for i in range(int(T / h)):
        if i % 20 == 0 and i:
            keep = (since < .06) & (far < cm.GONE)
            if not keep.all():
                out[idx] = far
                idx, M, g, ff, J, x, v, far, since, free, inv = (a[keep] for a in (idx, M, g, ff, J, x, v, far, since, free, inv))
        if not len(idx):
            break
        for _ in range(4):
            side = np.sign(ask(x, v))
            b = h * np.where(free, ff - g - x @ K.T - v @ (D + h * K).T, side * peak - g)
            w = v + np.einsum("nij,nj->ni", inv, b)
            now = np.abs(ask(x, w)) <= peak
            ch = np.flatnonzero((now != free).any(1))
            if not len(ch):
                break
            free[ch] = now[ch]
            inv[ch] = inverse(M[ch], free[ch])
        v = w
        x = x + h * v
        d = np.linalg.norm(np.einsum("nij,nj->ni", J, x), axis=1)
        since = np.where(d > far + 1e-7, 0.0, since + h)
        far = np.maximum(far, d)
    out[idx] = far
    return 1e3 * np.where(out >= cm.GONE, np.inf, out)


def brake(A, peak):
    """The proportional brake (mm): all joints slow down in the same proportion, so the tool goes on straight, as hard as the first motor's peak torque allows.
    Torque g - a M V with |..| <= peak, way = |J V| / (2 a). No gains. inf: a motor cannot hold the weight."""
    m, g = np.einsum("nij,nj->ni", A["M"], A["V"]), A["g"]
    with np.errstate(divide="ignore", invalid="ignore"):
        a = np.where(m > 0, (g + peak) / m, (g - peak) / m).min(1)
    way = 1e3 * np.linalg.norm(np.einsum("nij,nj->ni", A["J"], A["V"]), axis=1) / (2 * a)
    return np.where((np.abs(g) <= peak).all(1) & (a > 0), way, np.inf)


def worst(key, d, n, only=None):
    """Per task the longest way of its directions (nan: no start); only: the allowed keys."""
    m = np.ones(len(key), bool) if only is None else np.isin(key, only)
    out = np.full(n, -np.inf)
    np.maximum.at(out, key[m] // 10, d[m])
    return np.where(out == -np.inf, np.nan, out)


def paired(a, b, pct, B=2000, seed=0):
    """Change of the percentile a against b in %, with the 95 % interval of drawing the tasks again (the same for both): the sampling error only."""
    a, b = np.where(np.isfinite(a), a, 1e9), np.where(np.isfinite(b), b, 1e9)
    I = np.random.default_rng(seed).integers(0, len(a), (B, len(a)))
    f = lambda x, y: 100 * (np.percentile(x, pct, axis=-1) / np.percentile(y, pct, axis=-1) - 1)  # noqa: E731
    return float(f(a, b)), *np.percentile(f(a[I], b[I]), [2.5, 97.5])
