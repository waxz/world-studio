"""The last groups of tools/design_six.py (and the arms it picked) measured again with 10 times the poses, the limits taken from today's arm measured the same way;
the pick by weights among those that still pass. The search scores with 120 poses, and its best arms profit from that score's error.
PYTHONPATH=robotnode/src:linkmsg/src python tools/design_six_check.py  ->  docs/design-validation/design_six_checked.json"""
import json
import os
import sys
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
import design_optimize as do  # noqa: E402
import design_task as dt  # noqa: E402
import payload_cases as pc  # noqa: E402

if __name__ == "__main__":
    O, T = json.load(open(do.OUT / "design_six.json")), json.load(open(do.OUT / "design_task.json"))
    D = {json.dumps(d, sort_keys=True): (d, s) for s, r in enumerate(O["runs"]) for d in r["designs"].values()}
    D = [(d, s) for d, s in D.values()]
    old = {"current": do.BUILT, "three groups: equal": T["chosen"]["equal"]["design"], "three groups: stop first": T["chosen"]["stop first"]["design"]}
    with ProcessPoolExecutor(min(28, os.cpu_count())) as ex:
        E = list(ex.map(dt.evaluate, [d for d, _ in D] + list(old.values()), [1200] * (len(D) + 3), [3000] * (len(D) + 3)))
        b = E[len(D)]
        lim = dict(kg=b["arm_kg"] + 1e-6, push=b["push_hard_n"] + 1e-6, own=b["own_weight_rated_pct"] - 1e-6)
        S = [dt.score(r, lim) for r in E]
        ok = [i for i in range(len(D)) if S[i][0] == 0]
        f0 = np.array(S[len(D)][1])
        w_ = lambda i, w: float(np.array(w) / sum(w) @ (np.array(S[i][1]) / np.abs(f0)))  # noqa: E731
        W = T["weights"]
        ch = {n: min(ok, key=lambda i: w_(i, w)) for n, w in W.items()}
        print("measured again", len(D), "still allowed", len(ok), "limits", lim)
        out = dict(limits=lim, measured=len(D), passed=len(ok), chosen={})
        pick = {**{n: (D[i][0], E[i], w_(i, W[n]), D[i][1]) for n, i in ch.items()}, **{n: (d, E[len(D) + k], w_(len(D) + k, W["equal"]), None) for k, (n, d) in enumerate(old.items())}}
        C = dict(zip(pick, ex.map(pc.curves, [v[0] for v in pick.values()])))
    for n, (d, r, w, s) in pick.items():
        out["chosen"][n] = dict(design=d, seed=s, weighted=w, violation=dt.score(r, lim)[0], load_cases=dict(zone_p10=C[n]["zone_p10"], zone_median=C[n]["zone_median"], bins=C[n]["bins"]), **{k: r[k] for k in ("load_kg", "stop_mm", "price", "reach_level_m", "push_easy_n", "push_hard_n", "arm_kg", "bend", "force_n", "own_weight_rated_pct", "tip_mass_kg")})
        print(n, {k: round(r[k], 3) for k in ("load_kg", "stop_mm", "price", "reach_level_m", "push_hard_n", "arm_kg", "bend", "force_n", "own_weight_rated_pct")}, "w", round(w, 3), "seed", s, "viol", round(out["chosen"][n]["violation"], 3), "\n   ", [do.motor(d, j).split("_", 1)[1] for j in range(1, 7)], d["elbow_at"], d["wrist_at"], {k: round(d[k], 3) for k in ("lu", "lf", "tu", "tf")}, "long/short/dyn typical", [round(x, 2) for x in C[n]["zone_median"]], "90%", [round(x, 2) for x in C[n]["zone_p10"]])
    out["front"] = [dict(design=D[i][0], seed=D[i][1], **{k: E[i][k] for k in ("load_kg", "stop_mm", "price")}) for i in ok if not any(do.dominates(S[j], S[i]) for j in ok)]
    (do.OUT / "design_six_checked.json").write_text(json.dumps(out, indent=1), newline="\n")
