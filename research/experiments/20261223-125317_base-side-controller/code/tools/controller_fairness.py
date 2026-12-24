"""Is the shorter stop of the base-side elbow motor mechanics or controller? The same starts (pose, direction, speed) for both arms, the torque limits at the motors, and
  own gains at the motors   the page's gains on each arm's own motor angles (the published comparison): the base-side arm's shoulder joint is then 750, not 450 N m/rad stiff
  equal gains in the joints the base-side arm's motors commanded so that the JOINTS have the reBot's stiffness and damping
  stiff joints on the reBot the reBot with the joint stiffness the base-side arm had by accident
  gains x s                 both arms with stiffness x s, damping x sqrt(s): the best of the grid for each arm
PYTHONPATH=robotnode/src:linkmsg/src python tools/controller_fairness.py"""
import sys
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
import contact_design as cd  # noqa: E402
import design_direct as dd  # noqa: E402
import design_optimize as do  # noqa: E402
import exprec  # noqa: E402
import extension_estimates as ee  # noqa: E402
import stop_minimal as sm  # noqa: E402

from robotnode import codesign as cm  # noqa: E402
from robotnode.design_tests import add_mass, even_poses  # noqa: E402

POSES, LOAD, H, SCALES = 6000, 2.0, 5e-4, (.5, 1, 2, 4)


def stop_way(M, g, J, V0, K, D, peak, T=1.0, h=H):
    """robotnode/codesign.py's stop_way for full gain matrices K, D (tested against it for diagonal ones)."""
    n, k = V0.shape
    out = np.full(n, np.inf)
    idx = np.flatnonzero((np.abs(g) <= peak).all(1))
    M, g, J, v = M[idx], g[idx], J[idx], V0[idx].copy()
    x, far, since = np.zeros_like(v), np.zeros(len(idx)), np.zeros(len(idx))
    S = h * D + h * h * K
    ask = lambda x, w: g - (x + h * w) @ K.T - w @ D.T  # noqa: E731
    free = np.abs(ask(x, v)) <= peak
    inverse = lambda M, f: np.linalg.inv(M + f[:, :, None] * S)  # noqa: E731
    inv = inverse(M, free)
    for i in range(int(T / h)):
        if i % 20 == 0 and i:
            keep = (since < .06) & (far < cm.GONE)
            if not keep.all():
                out[idx] = far
                idx, M, g, J, x, v, far, since, free, inv = (a[keep] for a in (idx, M, g, J, x, v, far, since, free, inv))
        if not len(idx):
            break
        for _ in range(4):
            side = np.sign(ask(x, v))
            b = h * np.where(free, -x @ K.T - v @ (D + h * K).T, side * peak - g)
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
    return np.where(out >= cm.GONE, np.inf, out)


def starts(kind):
    """The arm's stops in its motors' coordinates: (M, g, J, V) with the load, pose number, direction, joint speeds, peak, G^-1."""
    d = dd.REBOT | (dict(elbow_at="shoulder") if kind != "reBot RS" else {})
    kin, v = cd.model(d), do.drives(d)
    loss = kind == "base side, losses"
    if loss:
        add_mass(kin, 1, .3, [-.118, 0, -.03])
    base = even_poses(cd.model(dd.REBOT), POSES, 1)                           # (the same poses for all)
    if kind != "reBot RS":
        kin = ee.AtMotors(kin)
    Gi = getattr(kin, "Gi", np.eye(6))
    j, peak = (np.array([x[k] for x in v], float) for k in ("jref", "peak"))
    peak = peak * (np.array([1, 1, .9, 1, 1, 1]) if loss else 1)
    S = cm.Stops(kin, base, j, sm.KP, sm.KD, peak)
    M = S.M + LOAD * np.einsum("nki,nkj->nij", S.J, S.J)
    e = np.einsum("nij,nj->ni", S.J, S.V)
    D = np.array([cm.directions(kin.tip_pose(q)[0]) for q in base])
    way = np.array([int(np.argmax(D[i] @ a)) for i, a in zip(S.of, e)])
    T = np.array([kin.tip_pose(q)[0] for q in base])
    r = np.hypot(T[:, 0], T[:, 1])
    ok = ((r >= .3) & (r <= .65))[S.of]
    return dict(M=M[ok], g=(S.g + LOAD * cm.G0 * S.J[:, 2])[ok], J=S.J[ok], V=S.V[ok], of=S.of[ok], way=way[ok], peak=peak, Gi=Gi, racing=np.abs(S.V @ Gi.T).max(1)[ok])


def job(a):
    kind, law, s = a
    A = starts(kind)
    K, D, Gi = np.diag(sm.KP) * s, np.diag(sm.KD) * np.sqrt(s), A["Gi"]
    if law == "joints":                                                   # the stiffness K seen at the joints: at the motors G^-T K G^-1
        K, D = Gi.T @ K @ Gi, Gi.T @ D @ Gi
    elif law == "stiff":                                                  # the reBot's joints as stiff as the base-side arm's with motor gains
        G = np.linalg.inv(ee.AtMotors(cd.model(dd.REBOT | dict(elbow_at="shoulder"))).Gi)
        K, D = G.T @ K @ G, G.T @ D @ G
    d = 1e3 * stop_way(A["M"], A["g"], A["J"], A["V"], K, D, A["peak"])
    err = np.nan
    if kind == "reBot RS" and law == "motors" and s == 1:
        err = float(np.nanmax(np.abs(d - 1e3 * cm.stop_way(A["M"], A["g"], A["J"], A["V"], sm.KP, sm.KD, A["peak"]))))
    return a, A["of"] * 10 + A["way"], d, err


NAME = {"motors": "gains at the motors", "joints": "equal gains in the joints", "stiff": "stiff joints"}

if __name__ == "__main__":
    B, L = "base side", "base side, losses"
    JOBS = [("reBot RS", "motors", s) for s in SCALES] + [("reBot RS", "stiff", 1)] + [(k, "motors", 1) for k in (B, L)] + [(k, "joints", s) for k in (B, L) for s in SCALES]
    with exprec.run("base-side-controller", question="Is the shorter stop of the base-side elbow motor caused by the mechanics or by a stiffer controller?", inputs=[do.BASE],
                    settings=dict(poses=POSES, pose_seed=1, load_kg=LOAD, speed_m_s=1.0, step_s=H, kp=sm.KP, kd=sm.KD, scales=SCALES, losses=dict(torque=.1, mass_kg=.3), jobs=JOBS, rule="only starts that every arm can make (all speeds below 10 rad/s at joints and motors)")) as x:
        with ProcessPoolExecutor(8) as ex:
            R = list(ex.map(job, JOBS))
        print("full-matrix stop against codesign.stop_way, largest difference (mm):", np.nanmax([e for *_, e in R]))
        same = set.intersection(*(set(k.tolist()) for _, k, _, _ in R))
        poses, res = np.array(sorted({k // 10 for k in same})), {}
        for a, k, d, _ in R:
            m = np.isin(k, list(same))
            w = np.full(POSES, -np.inf)
            np.maximum.at(w, k[m] // 10, d[m])
            res[f"{a[0]}, {NAME[a[1]]}, x {a[2]:g}"] = w[poses]
        print("poses", len(poses), "starts", len(same), "not stopped:", {n: int(np.isinf(w).sum()) for n, w in res.items() if np.isinf(w).any()})
        x.table("stops", dict(case=np.repeat(list(res), len(poses)), pose=np.tile(poses, len(res)), stop_mm=np.concatenate([np.where(np.isfinite(w), w, 1e4) for w in res.values()])), units=dict(stop_mm="mm"),
                about=dict(case="arm, control law, factor of the stiffness", pose="number of the pose", stop_mm="stop from 1 m/s with 2 kg, the worst direction that all arms can make (10000: does not stop)"), note="The same poses and directions for all.")
        f = "reBot RS, gains at the motors, x 1"
        x.metric("stop", "stops", "stop_mm", "p90", by="case", unit="mm", label="Stop, 90 % of the poses", better="lower", reference=f), x.metric("typical", "stops", "stop_mm", "median", by="case", unit="mm", label="Stop, typical pose", better="lower", reference=f)
        rng = np.random.default_rng(0)
        I = rng.integers(0, len(poses), (1000, len(poses)))
        pairs = [(B, f"{B}, gains at the motors, x 1", f), (B + " eq", f"{B}, equal gains in the joints, x 1", f), (L + " eq", f"{L}, equal gains in the joints, x 1", f), ("reBot stiff", "reBot RS, stiff joints, x 1", f)]
        pairs += [(f"{k} eq, x {s:g} both", f"{k}, equal gains in the joints, x {s:g}", f"reBot RS, gains at the motors, x {s:g}") for k in (B, L) for s in SCALES if s != 1]
        C = []
        for n, a, b in pairs:
            p = 100 * (np.percentile(res[a][I], 90, axis=1) / np.percentile(res[b][I], 90, axis=1) - 1)
            C.append((n, 100 * (np.percentile(res[a], 90) / np.percentile(res[b], 90) - 1), *np.percentile(p, [2.5, 97.5]), 100 * (np.median(res[a]) / np.median(res[b]) - 1), 100 * float(np.mean(res[a] > res[b]))))
            print("%-32s p90 %+6.1f %% [%+.1f, %+.1f]  typical %+6.1f %%  longer in %4.1f %% of the poses" % C[-1])
        x.table("changes", dict(zip(("comparison", "p90_pct", "low_pct", "high_pct", "typical_pct", "worse_share_pct"), map(np.array, zip(*C)))), units=dict(p90_pct="%", low_pct="%", high_pct="%", typical_pct="%", worse_share_pct="%"), about=dict(comparison="against the reBot RS with the same factor", p90_pct="change of the 90 % stop", low_pct="95 % interval, low (poses drawn again, in pairs)", high_pct="95 % interval, high", typical_pct="change of the typical stop", worse_share_pct="share of the poses with a longer stop"))
        x.chart("bars", metric="stop", title="Stop with 2 kg, 90 % of the poses"), x.chart("curve", "stops", y="stop_mm", by="case", title="Stop over all poses", only=(f, f"{B}, gains at the motors, x 1", f"{B}, equal gains in the joints, x 1", "reBot RS, stiff joints, x 1"))
        x.finding("Ideal controller without delay; joint end stops and collisions are not in it. Losses are assumed.")
