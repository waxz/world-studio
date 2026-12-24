"""tools/design_task.py's search with the type of EACH of the six motors a variable (there: one type for joints 1-2, one for 3, one for 4-6).
Same goals, limits, prices and rules; more rounds, for 17^6 motor sets in place of 17^3. The groups are kept after every round.
PYTHONPATH=robotnode/src:linkmsg/src python tools/design_six.py [seeds] [rounds]  ->  docs/design-validation/design_six.json"""
import json
import os
import sys
import time
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
import design_optimize as do  # noqa: E402
import design_task as dt  # noqa: E402

M = [f"m{j}" for j in range(1, 7)]
KEYS = ("load_kg", "stop_mm", "price", "reach_level_m", "push_hard_n", "arm_kg", "bend", "force_n")
six = lambda d: {**{f"m{j}": do.motor(d, j) for j in range(1, 7)}, **{k: d[k] for k in ("elbow_at", "wrist_at", "lu", "lf", "tu", "tf")}}  # noqa: E731


def random_design(rng):
    return {**{k: str(rng.choice(do.IDS)) for k in M}, "elbow_at": str(rng.choice(["elbow", "shoulder"])), "wrist_at": str(rng.choice(["joints", "elbow"])), **{k: float(rng.uniform(*b)) for k, b in do.CONT.items()}}


def child(a, b, rng):
    c = {k: (a if rng.random() < .5 else b)[k] for k in a}
    for k, (lo, hi) in do.CONT.items():
        if rng.random() < .5:
            w = rng.random()
            c[k] = w * a[k] + (1 - w) * b[k]
        if rng.random() < .3:
            c[k] += rng.normal(0, .12 * (hi - lo))
        c[k] = float(np.clip(c[k], lo, hi))
    for k in M:
        if rng.random() < .1:                                        # as many motor changes per child as with three groups at .2
            c[k] = do.IDS[int(np.clip(do.IDS.index(c[k]) + rng.integers(-2, 3), 0, len(do.IDS) - 1))] if rng.random() < .7 else str(rng.choice(do.IDS))
    for k, o in (("elbow_at", ("elbow", "shoulder")), ("wrist_at", ("joints", "elbow"))):
        if rng.random() < .1:
            c[k] = o[1 - o.index(c[k])]
    return c


def search(seed, ex, lim, POP, GEN):
    rng = np.random.default_rng(seed)
    H = [(d, None) for d in (random_design(rng) for _ in range(POP))]
    H = list(zip([d for d, _ in H], ex.map(dt.evaluate, [d for d, _ in H], chunksize=4)))
    pop, groups = list(range(POP)), [list(range(POP))]
    S = [dt.score(r, lim) for _, r in H]
    for _ in range(1, GEN):
        rank, crowd = do.fronts([S[i] for i in pop])
        pick = lambda: H[pop[min(rng.integers(0, POP, 2), key=lambda i: (rank[i], -crowd[i]))]][0]  # noqa: E731
        kids = [child(pick(), pick(), rng) for _ in range(POP)]
        n = len(H)
        H += list(zip(kids, ex.map(dt.evaluate, kids, chunksize=4)))
        S += [dt.score(r, lim) for _, r in H[n:]]
        A = pop + list(range(n, n + POP))
        rank, crowd = do.fronts([S[i] for i in A])
        pop = [A[i] for i in sorted(range(len(A)), key=lambda i: (rank[i], -crowd[i]))[:POP]]
        groups.append(pop)
    return H, S, groups


if __name__ == "__main__":
    seeds, GEN, POP = int(sys.argv[1]) if len(sys.argv) > 1 else 3, int(sys.argv[2]) if len(sys.argv) > 2 else 120, 96
    T = json.load(open(do.OUT / "design_task.json"))
    lim, W = T["limits"], T["weights"]
    a, b = dt.evaluate(do.BUILT), dt.evaluate(six(do.BUILT))
    assert all(abs(a[k] - b[k]) < 1e-9 for k in KEYS), "six motors chosen as the groups must give the same arm"
    f0 = np.array(dt.score(a, lim)[1])
    w_ = lambda s, w: float(np.array(w) / sum(w) @ (np.array(s[1]) / np.abs(f0)))  # noqa: E731
    out = dict(runs=[], rounds=GEN)
    with ProcessPoolExecutor(min(28, os.cpu_count())) as ex:
        best = {}
        for seed in range(seeds):
            t = time.time()
            H, S, G = search(seed, ex, lim, POP, GEN)
            ok = [i for i, s in enumerate(S) if s[0] == 0]
            ch = {n: min(ok, key=lambda i: w_(S[i], w)) for n, w in W.items()}
            print("seed", seed, round(time.time() - t), "s, allowed", len(ok), {n: ([round(x, 2) for x in S[i][1]], [H[i][0][k].split("_", 1)[1][:14] for k in M], H[i][0]["elbow_at"], i // POP + 1) for n, i in ch.items()}, flush=True)
            for n, i in ch.items():
                if n not in best or w_(S[i], W[n]) < best[n][0]:
                    best[n] = (w_(S[i], W[n]), H[i][0], seed, i)
            out["runs"].append(dict(keys=list(KEYS) + ["violation"], arms=[[None if r[k] is None else round(float(r[k]), 4) for k in KEYS] + [round(S[i][0], 4)] for i, (_, r) in enumerate(H)], groups=G, designs={str(i): H[i][0] for i in {*G[-1], *ch.values()}}))
        names = ["current", "three groups: B", "three groups: C"] + list(best)
        D = [do.BUILT, T["chosen"]["equal"]["design"], T["chosen"]["stop first"]["design"]] + [best[n][1] for n in best]
        chk = dict(zip(names, ex.map(dt.evaluate, D, [1200] * len(D), [3000] * len(D))))
    out |= dict(chosen={n: dict(design=v[1], seed=v[2], index=v[3], round=v[3] // POP + 1) for n, v in best.items()}, checked=chk, limits=lim, today=a)
    for n, r in chk.items():
        print(n, {k: round(r[k], 3) for k in KEYS}, "own", round(r["own_weight_rated_pct"], 1))
    (do.OUT / "design_six.json").write_text(json.dumps(out), newline="\n")
