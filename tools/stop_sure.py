"""The stop and the load of the talk's arms with many poses (8 sets of 12,000, the same joint-angle seeds for every arm), because one set of 3,000 moves the stop by about 2 mm.
Adds "sure" to docs/design-validation/new_arm.json and evolution_direct.json: median and spread of the sets.
PYTHONPATH=robotnode/src:linkmsg/src python tools/stop_sure.py"""
import json
import sys
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
import design_direct as dd  # noqa: E402
import design_optimize as do  # noqa: E402
import evolution_example as ee  # noqa: E402
import new_arm_load as nl  # noqa: E402

FN, FE = do.OUT / "new_arm.json", do.OUT / "evolution_direct.json"
N, X = json.load(open(FN)), json.load(open(FE))
EX = ["current", "upper arm 212 mm", "upper arm 283 mm", "wrist cubemars_ake60_8_kv80", "elbow cubemars_ak10_9_v3_kv60", "child"]
ARM = ["reBot RS", "same price", "strong", "cheap"]
D = {**{n: ee.B | ee.CASES[n] for n in EX}, **{n: N[n]["design"] for n in ARM}}


def one(a):
    n, s = a
    P = np.array(nl.loads((D[n], s), 12000))
    return dd.hold(D[n], 12000, (2.0, 0.0), seed=s) + [min(np.percentile(P[:, 1], 10), np.percentile(P[P[:, 0] >= .55, 1], 10))]


if __name__ == "__main__":
    J = [(n, s) for n in D for s in range(21, 29)]
    with ProcessPoolExecutor(12) as ex:
        E = dict(zip(J, ex.map(one, J)))
    for n in D:
        v = np.array([E[n, s] for s in range(21, 29)])
        b = np.array([E["current" if n in EX else "reBot RS", s] for s in range(21, 29)])
        r = {k: dict(mean=float(v[:, i].mean()), sd=float(v[:, i].std(ddof=1)), change_pct=float(100 * (v[:, i].mean() / b[:, i].mean() - 1)), better_sets=int(sum(v[:, i] < b[:, i]) if i < 2 else sum(v[:, i] > b[:, i]))) for i, k in enumerate(("stop2", "stop0", "load"))}
        (X if n in EX else N)[n]["sure"] = r
        print(f"{n:32s}", {k: [round(z, 2) for z in q.values()] for k, q in r.items()}, "room", dd.room(D[n]) if n in ARM else dd.room(dd.REBOT | {k: v for k, v in ee.CASES[n].items() if k in ("lu", "lf")} | ({f"m{j}": ee.CASES[n]["wrist"] for j in (4, 5, 6)} if "wrist" in ee.CASES[n] else {}) | ({"m3": ee.CASES[n]["elbow"]} if "elbow" in ee.CASES[n] else {})), flush=True)
    FN.write_text(json.dumps(N, indent=1), newline="\n")
    FE.write_text(json.dumps(X, indent=1), newline="\n")
