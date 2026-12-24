"""One design variable at a time on today's arm: link length and link wall (mass), against payload, reach, stopping path and bending.
PYTHONPATH=robotnode/src:linkmsg/src python tools/design_effects.py -> docs/design-validation/effects.json"""
import json
import sys
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
import design_optimize as do

V = [.7, .8, .9, 1.0, 1.1, 1.2, 1.3, 1.4]
W = [.5, .75, 1.0, 1.25, 1.5, 2.0]


def f(d):
    return do.evaluate(d, 300)


if __name__ == "__main__":
    jobs = [("length of both links", v, {**do.BUILT, "lu": v, "lf": v}) for v in V] + [("wall of both links", v, {**do.BUILT, "tu": v, "tf": v}) for v in W]
    jobs += [("upper arm shorter, forearm longer", v, {**do.BUILT, "lu": 2 - v, "lf": 1 + (v - 1) * .236 / .228}) for v in V if v <= 1.31]
    with ProcessPoolExecutor(22) as ex:
        R = list(ex.map(f, [j[2] for j in jobs]))
    out = [dict(what=a, x=v, **{k: r[k] for k in ("payload_kg", "reach_level_m", "stop_mm", "bend", "arm_kg", "tip_mass_kg", "push_hard_n")}) for (a, v, _), r in zip(jobs, R)]
    (do.OUT / "effects.json").write_text(json.dumps(out, indent=1))
    for o in out:
        print({k: (round(x, 3) if isinstance(x, float) else x) for k, x in o.items()})
