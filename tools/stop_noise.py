"""How far does the stop value (90 % of the poses, 2 kg) move only because of the sample of poses?  Each arm, several sizes and seeds.
PYTHONPATH=robotnode/src:linkmsg/src python tools/stop_noise.py [poses ...]"""
import json
import sys
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
import design_direct as dd  # noqa: E402
import design_optimize as do  # noqa: E402

N = json.load(open(do.OUT / "new_arm.json"))
C = {"reBot": {}, "upper 0.90": dict(lu=.9), "upper 0.91": dict(lu=.91), "same price": N["same price"]["design"], "strong": N["strong"]["design"], "cheap": N["cheap"]["design"]}


def one(a):
    n, k, s = a
    return a, dd.hold(dd.REBOT | C[n], k, (2.0, 0.0), seed=s)


if __name__ == "__main__":
    K = [int(x) for x in sys.argv[1:]] or [3000, 24000]
    with ProcessPoolExecutor(12) as ex:
        E = dict(ex.map(one, [(n, k, s) for k in K for n in C for s in range(1, 7)]))
    for k in K:
        for n in C:
            v = np.array([E[n, k, s] for s in range(1, 7)])
            print(k, f"{n:12s} 2 kg", v[:, 0].round(1), "mean", v[:, 0].mean().round(1), "sd", v[:, 0].std(ddof=1).round(1), "| empty mean", v[:, 1].mean().round(1), "sd", v[:, 1].std(ddof=1).round(1), flush=True)
