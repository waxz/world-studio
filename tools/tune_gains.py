"""The algorithm layer: the controller's position and speed gains tuned for each arm (path tracking and the push test, robotnode.benchmark), 36 settings each.
PYTHONPATH=robotnode/src:linkmsg/src python tools/tune_gains.py -> docs/design-validation/gains.json (arms: tools/export_design.py built, balanced)"""
import copy
import json
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

import numpy as np

from robotnode.benchmark import run
from robotnode.config import load

ROOT = Path(__file__).resolve().parents[1]
KP, KD = [.3, .5, .75, 1, 1.3, 1.6], [.05, .1, .2, .33, .6, 1.0]      # factors on the arm's own gains


def one(a):
    arm, p, d, bench = a
    c = copy.deepcopy(load(ROOT / f"examples/{arm}/{arm}.yaml"))
    c.controller.kp, c.controller.kd = np.asarray(c.controller.kp, float) * p, np.asarray(c.controller.kd, float) * d
    try:
        return a, {k: v["value"] for k, v in run(c, bench)["metrics"].items()}
    except Exception as e:  # noqa: BLE001
        return a, {"error": str(e)[:200]}


if __name__ == "__main__":
    R = {(n, p, d, b): {"error": "to do"} for n in ("rebot_reference", "rebot_codesign") for p in KP for d in KD for b in ("tracking", "push_step")}
    for workers in (26, 12, 6, 3, 1):      # (many starts at once share a derived file and some fail: those again, fewer at a time)
        todo = [k for k, v in R.items() if "error" in v]
        if todo:
            with ProcessPoolExecutor(workers) as ex:
                R.update(ex.map(one, todo))
    print("failed:", [k for k, v in R.items() if "error" in v])
    (ROOT / "docs/design-validation/gains.json").write_text(json.dumps([[*k, v] for k, v in R.items()]))
