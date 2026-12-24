"""How sure is the load of the new arms? tools/design_task.job on 8 sets of 6,000 poses (the same sets for every arm), and all together: the least of the zone's and the far part's 90 % value,
as in the search, and the zone's alone. Adds "load" to docs/design-validation/new_arm.json.
Then the load under 300 random errors in the motor values (tools/motor_uncertainty.py's factors) again, now with 4,000 poses instead of 600: replaces "errors"' load.
PYTHONPATH=robotnode/src:linkmsg/src python tools/new_arm_load.py"""
import json
import sys
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
import contact_design as cd  # noqa: E402
import design_direct as dd  # noqa: E402,F401  (the wrist links' lengths)
import design_optimize as do  # noqa: E402

F = do.OUT / "new_arm.json"


def loads(a, n=6000):
    from robotnode.design_tests import even_poses
    from robotnode.drive_arch import dyn_payload
    d, seed = a
    kin, v = cd.model(d), do.drives(d)
    jr, pk = (np.array([x[k] for x in v], float) for k in ("jref", "peak"))
    out = []
    for q in even_poses(kin, n, seed):
        p = kin.tip_pose(q)[0]
        r = float(np.hypot(p[0], p[1]))
        if .3 <= r <= .65:
            out.append((r, dyn_payload(kin, q, jr, np.array([0, 0, 1.0]), 2.0, pk)))
    return out


def trial(s):
    import motor_uncertainty as mu
    rng = np.random.default_rng(s)
    f = {k: {a: float(np.exp(rng.uniform(np.log(lo), np.log(20 if a == "jref" and k == "robstride_rs00" else hi)))) for a, (lo, hi) in mu.R.items()} for k in mu.BASE}
    for k, v in mu.BASE.items():
        do.CAT[k].update({a: v[a] * f[k][a] for a in f[k]})
    N, out = json.load(open(F)), []
    for n in ("reBot RS", "same price", "strong"):
        P = np.array(loads((N[n]["design"], 11 + s % 8), 4000))
        out.append(min(np.percentile(P[:, 1], 10), np.percentile(P[P[:, 0] >= .55, 1], 10)))
    return out


if __name__ == "__main__":
    N = json.load(open(F))
    A = ["reBot RS", "same price", "strong", "cheap"]
    with ProcessPoolExecutor(28) as ex:
        X = list(ex.map(loads, [(N[n]["design"], s) for n in A for s in range(11, 19)]))
    val = lambda P: min(np.percentile(P[:, 1], 10), np.percentile(P[P[:, 0] >= .55, 1], 10))  # noqa: E731
    B = None
    for k, n in enumerate(A):
        S = [np.array(x) for x in X[8 * k:8 * k + 8]]
        P = np.concatenate(S)
        each = np.array([val(p) for p in S])
        B = each if B is None else B
        N[n]["load"] = dict(all=float(val(P)), each=each.tolist(), typical=float(np.median(P[:, 1])), zone_p10=float(np.percentile(P[:, 1], 10)), gain_pct=[float(x) for x in 100 * (each / B - 1)])
        print(f"{n:11s} load {val(P):.2f} (sets {each.min():.2f} to {each.max():.2f}) typical {np.median(P[:, 1]):.2f}  gain of each set %", np.round(100 * (each / B - 1), 1), "all", round(100 * (val(P) / N["reBot RS"]["load"]["all"] - 1), 1))
    F.write_text(json.dumps(N, indent=1), newline="\n")
    with ProcessPoolExecutor(28) as ex:
        T = np.array(list(ex.map(trial, range(300), chunksize=4)))
    for c, n in ((1, "same price"), (2, "strong")):
        x = 100 * (T[:, c] / T[:, 0] - 1)
        N["errors"][n]["load"] = dict(better_pct=float(np.mean(x > 0) * 100), change_pct=np.percentile(x, [5, 50, 95]).tolist())
        print("with motor errors", n, N["errors"][n]["load"])
    F.write_text(json.dumps(N, indent=1), newline="\n")
