"""robotnode/codesign.py against the research scripts' numbers of the talk's four arms (new_arm.json "sure": 96,000 poses).
PYTHONPATH=robotnode/src:linkmsg/src python tools/codesign_check.py"""
import json
import sys
import time
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
import contact_design as cd  # noqa: E402
import design_direct as dd  # noqa: E402,F401
import design_optimize as do  # noqa: E402
import stop_minimal as sm  # noqa: E402

from robotnode.codesign import codesign_metrics  # noqa: E402
from robotnode.drive_arch import backdrive_torque  # noqa: E402

N = json.load(open(do.OUT / "new_arm.json"))
for n in ("reBot RS", "same price", "strong", "cheap"):
    v, t, s = do.drives(N[n]["design"]), time.time(), N[n]
    c = lambda k: np.array([x[k] for x in v], float)  # noqa: E731
    r = codesign_metrics(cd.model(N[n]["design"]), c("jref"), c("peak"), c("rated"), backdrive_torque(c("fr"), c("N"), c("eta"), .02), sm.KP, sm.KD)
    print(n, {k: tuple(None if a is None else round(a, 2) for a in x) for k, x in r["values"].items()}, "checks", r["checks"], f"{time.time() - t:.0f} s")
    print("   talk: load", round(s["sure"]["load"]["mean"], 2), "stop", round(s["sure"]["stop2"]["mean"], 1), "empty", round(s["sure"]["stop0"]["mean"], 1), "typical", round(s["stop"]["2"][0], 1), "vmax", round(s["vmax"]["2"][1], 2), "press", round(s["force_n"], 1), "push", round(s["push_easy_n"], 2), round(s["push_hard_n"], 2), "reach", round(s["reach_level_m"], 2))
