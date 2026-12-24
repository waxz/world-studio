"""What a longer or shorter wrist does, at the SAME tasks: the tool at the same place and in the same direction for every arm (the joint angles solved again), so the random poses' noise is
out. The two wrist links (joint 4 to 5, joint 5 to 6), each alone and both x 0.8, 1.2 and 1.4, and for comparison the upper arm and the forearm; the reBot B601-RS, masses as they are.
For each task: the load by tools/design_task.py's rule and the joint that limits it; the lever of the load at each joint (m, horizontal); the stop with 2 kg (tools/stop_map.py's hold).
PYTHONPATH=robotnode/src:linkmsg/src python tools/wrist_effect.py  ->  docs/design-validation/wrist_effect.json"""
import json
import sys
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
import contact_design as cd  # noqa: E402
import design_direct as dd  # noqa: E402
import design_optimize as do  # noqa: E402
import link_effect as le  # noqa: E402
import stop_map as sp  # noqa: E402
import stop_speed as ss  # noqa: E402

CASES = {"reBot": {}, "link 1 x 0.8": {"wrist a": .8}, "link 1 x 1.2": {"wrist a": 1.2}, "link 2 x 0.8": {"wrist b": .8}, "link 2 x 1.2": {"wrist b": 1.2}, "link 2 x 1.4": {"wrist b": 1.4}, "link 1 x 0.78, 2 x 1.28": {"wrist a": .78, "wrist b": 1.28}, **{f"wrist x {f}": {"wrist a": f, "wrist b": f} for f in (.8, 1.2, 1.4)}, "upper arm x 1.2": {"lu": 1.2}, "forearm x 1.2": {"lf": 1.2}, "upper arm x 0.8": {"lu": .8}, "forearm x 0.8": {"lf": .8}}


def solve(kin, q, p, R):
    """The joint angles near q that put the tool at p, R (damped Newton); None if it cannot within the joint limits."""
    q = q.copy()
    for _ in range(80):
        p1, R1 = kin.tip_pose(q)
        E = R @ R1.T
        e = np.r_[p - p1, .5 * np.array([E[2, 1] - E[1, 2], E[0, 2] - E[2, 0], E[1, 0] - E[0, 1]])]
        if np.abs(e).max() < 1e-7:
            return q if (q >= kin.lower - 1e-6).all() and (q <= kin.upper + 1e-6).all() else None
        J = kin.jacobian(q)
        d = J.T @ np.linalg.solve(J @ J.T + 1e-7 * np.eye(6), e)
        q = q + d * min(1, .25 / np.abs(d).max())
    return None


def tasks(a):
    seed, n = a
    from robotnode.drive_arch import dyn_payload, tip_qdd
    K, rng = {}, np.random.default_rng(seed)
    for c, x in CASES.items():
        le.SCALE.clear()
        le.SCALE.update({k: v for k, v in x.items() if k.startswith("wrist")})
        d = dd.REBOT | {k: v for k, v in x.items() if k in ("lu", "lf")}
        v = do.drives(d)
        K[c] = (cd.model(d), np.array([y["jref"] for y in v]), np.array([y["peak"] for y in v]))
    k0, out = K["reBot"][0], []
    while len(out) < n:
        q0 = rng.uniform(np.maximum(k0.lower, -3), np.minimum(k0.upper, 3))
        p, R = k0.tip_pose(q0)
        if not (.3 <= np.hypot(p[0], p[1]) <= .65 and 0 <= p[2] <= .7) or np.linalg.svd(k0.jacobian(q0), compute_uv=False)[-1] < .05:
            continue
        row = {}
        for c, (kin, jr, pk) in K.items():
            q = q0 if c == "reBot" else solve(kin, q0, p, R)
            if q is None:
                break
            J6 = kin.jacobian(q)
            z = np.zeros(6)
            g = kin.inverse_dynamics(q, z, z)
            load = float(dyn_payload(kin, q, jr, np.array([0, 0, 1.0]), 2.0, pk))
            a_ = kin.inverse_dynamics(q, z, tip_qdd(J6, np.array([0, 0, 2.0]))) + jr * tip_qdd(J6, np.array([0, 0, 2.0]))
            use = np.abs(a_ + J6[2] * load * (sp.G0 + 2.0)) / pk
            V0 = [dq for e in sp.dirs(p).values() if np.abs(dq := tip_qdd(J6, e)).max() <= sp.QD_MAX and np.linalg.norm(J6[:3] @ dq - e) < 1e-3]
            if not V0:
                break
            M = kin.mass_matrix(q) + np.diag(jr) + 2 * J6[:3].T @ J6[:3]
            way = float(ss.six(M, g + 2 * sp.G0 * J6[2], J6[:3], pk, np.array(V0), T=.4)[0].max())
            row[c] = [load, way, int(np.argmax(use)) + 1, *np.abs(J6[2]).tolist(), float(abs(g[1])), float(np.abs(tip_qdd(J6, np.array([0, 0, 1.0]))).max())]
        if len(row) == len(K):
            out.append([row[c] for c in K])
    return out


if __name__ == "__main__":
    with ProcessPoolExecutor(int(sys.argv[1]) if len(sys.argv) > 1 else 24) as ex:
        X = np.array([r for c in ex.map(tasks, [(s, 25) for s in range(96)]) for r in c])
    b, out = X[:, 0], {}
    for i, c in enumerate(CASES):
        x = X[:, i]
        out[c] = dict(load_p10=float(np.percentile(x[:, 0], 10)), load_median=float(np.median(x[:, 0])), load_paired_pct=float(np.median(100 * (x[:, 0] / b[:, 0] - 1))), better_pct=float(100 * np.mean(x[:, 0] > b[:, 0] * 1.0001)),
                      stop_p90=float(np.percentile(x[:, 1], 90)), stop_paired_pct=float(np.median(100 * (x[:, 1] / b[:, 1] - 1))), limited_by={j: float(100 * np.mean(x[:, 2] == j)) for j in range(1, 7)},
                      lever_m=np.median(x[:, 3:9], 0).tolist(), own_shoulder_nm=float(np.median(x[:, 9])))
        print(f"{c:24s} load 90 % {out[c]['load_p10']:.2f} typical {out[c]['load_median']:.2f} paired {out[c]['load_paired_pct']:+.1f} % (better in {out[c]['better_pct']:.0f} %)  stop 90 % {out[c]['stop_p90']:.0f} paired {out[c]['stop_paired_pct']:+.1f} %  limited by J",
              {k: round(v) for k, v in out[c]["limited_by"].items()}, "lever", np.round(out[c]["lever_m"], 3), "own J2", round(out[c]["own_shoulder_nm"], 2))
    print("tasks", len(X))
    (do.OUT / "wrist_effect.json").write_text(json.dumps(dict(tasks=len(X), cases=out), indent=1), newline="\n")
