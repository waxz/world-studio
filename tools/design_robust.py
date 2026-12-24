"""Does the optimized arm still beat today's when the catalogue is wrong? Every motor's torque and rotor inertia off by up to 25 %, friction and a belt's cost by up to
2 times, a link's mass by up to 15 %, each drawn on its own; both arms with the same draw. PYTHONPATH=robotnode/src:linkmsg/src python tools/design_robust.py"""
import json
import sys
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
import design_optimize as do

N = 200


def one(a):
    """(design, seed) -> today's arm and the design under one draw of wrong inputs."""
    f, seed, n = a            # (the poses drawn anew too: with 80-120 fixed poses the payload of one design moved by 15 % with the pose set)
    rng = np.random.default_rng(seed)
    keep = do.CAT
    do.CAT = {k: {**v, **{x: v[x] * rng.uniform(.75, 1.25) for x in ("peak", "rated", "jref")}, "fr": v["fr"] * 2 ** rng.uniform(-1, 1)} for k, v in keep.items()}
    g = rng.uniform(.85, 1.15)
    r = [do.evaluate({**d, "tu": d["tu"] * g, "tf": d["tf"] * g}, n, seed=seed) for d in (do.BUILT, f)]
    do.CAT = keep
    return [[x["payload_kg"], x["stop_mm"] or 1e3, x["push_hard_n"]] for x in r]


def summary(R):
    a, b = R[:, 0], R[:, 1]
    p, s = b[:, 0] > a[:, 0], b[:, 1] < a[:, 1]
    return dict(draws=len(R), payload_better=int(p.sum()), stop_better=int(s.sum()), both=int((p & s).sum()), payload_ratio=[round(float(x), 3) for x in np.percentile(b[:, 0] / a[:, 0], [10, 50, 90])],
                stop_ratio=[round(float(x), 3) for x in np.percentile(b[:, 1] / a[:, 1], [10, 50, 90])])


if __name__ == "__main__":
    O = json.loads((do.OUT / "optimize.json").read_text())
    nominal = O["chosen"]["balanced"]["design"]
    b = O["base"]
    cand = {json.dumps(d["d"], sort_keys=True): d for d in O["designs"] if d["ok"] and d["payload_kg"] >= .97 * b["payload_kg"] and d["reach_level_m"] >= b["reach_level_m"] - 5e-4 and d["stop_mm"] <= b["stop_mm"]}
    cand = list(cand.values())
    print("candidates", len(cand))
    with ProcessPoolExecutor(28) as ex:
        n1 = np.array(list(ex.map(one, [(nominal, 10000 + i, 700) for i in range(N)], chunksize=4)))
        K = 40
        R = np.array(list(ex.map(one, [(c["d"], i, 250) for c in cand for i in range(K)], chunksize=8))).reshape(len(cand), K, 2, 3)
        score = [summary(r) for r in R]
        best = max(range(len(cand)), key=lambda i: (score[i]["both"], score[i]["payload_ratio"][0]))
        n2 = np.array(list(ex.map(one, [(cand[best]["d"], 10000 + i, 700) for i in range(N)], chunksize=4)))      # fresh draws: not the ones it was picked on
        exact = {k: list(ex.map(do.evaluate, [d] * 8, [2500] * 8, range(1, 9))) for k, d in (("today", do.BUILT), ("nominal", nominal), ("robust", cand[best]["d"]))}
        full = {k: {m: [round(float(np.mean([r[m] for r in v])), 4), round(float(np.std([r[m] for r in v])), 4)] for m in v[0]} for k, v in exact.items()}   # 2500 poses, 8 sets: mean, spread
    out = dict(nominal=dict(design=nominal, **summary(n1)), robust=dict(design=cand[best]["d"], picked_on=score[best], **summary(n2)), candidates=len(cand), exact=full,
               scatter=dict(nominal=(n1[:, 1, :2] / n1[:, 0, :2]).round(3).tolist(), robust=(n2[:, 1, :2] / n2[:, 0, :2]).round(3).tolist()))
    (do.OUT / "robust.json").write_text(json.dumps(out, indent=1))
    print("best on paper:", summary(n1))
    print("robust pick:", out["robust"])
    for k, v in full.items():
        print(k, {m: v[m] for m in ("payload_kg", "payload_far_kg", "reach_level_m", "stop_mm", "push_hard_n", "own_weight_rated_pct", "arm_kg", "bend", "tip_mass_kg")})
