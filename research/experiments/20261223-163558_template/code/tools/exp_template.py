"""Copy this file for a new experiment: one question, one file. How to work: research/experiments/GUIDE.md.
PYTHONPATH=robotnode/src:linkmsg/src python tools/exp_template.py"""
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
import exprec  # noqa: E402

# 1  Every number that decides the result stands here, with its unit in the name.
SET = dict(seed=1, samples=200, speed_m_s=1.0, arms={"A": 8.0, "B": 10.0})


def measure(brake, rng):
    """2  The measurement. It returns raw values, no averages. (Here: a stop from speed v with a brake in m/s2, and 5 % spread.)"""
    a = brake * (1 + .05 * rng.normal(size=SET["samples"]))
    return 1e3 * SET["speed_m_s"] ** 2 / (2 * a)


if __name__ == "__main__":
    with exprec.run("template", question="Which arm stops earlier?", settings=SET, inputs=[]) as x:
        rng = np.random.default_rng(SET["seed"])
        way = {n: measure(b, rng) for n, b in SET["arms"].items()}
        # 3  Raw data: one row a measurement, sorted by the group
        x.table("stops", dict(arm=np.repeat(list(way), SET["samples"]), sample=np.tile(np.arange(SET["samples"]), len(way)), way_mm=np.concatenate(list(way.values()))),
                units=dict(way_mm="mm"), about=dict(arm="the arm", sample="number of the stop", way_mm="stop distance"))
        # 4  Metrics: a rule on a raw column. Python and Excel both calculate it
        x.metric("stop_p90", "stops", "way_mm", "p90", by="arm", unit="mm", label="Stop, 90 % of the stops", better="lower", reference="A")
        # 5  Charts: the same in the HTML report and in Excel
        x.chart("bars", metric="stop_p90", title="Stop distance"), x.chart("curve", "stops", y="way_mm", by="arm", title="All stops")
        # 6  What it says, and what it does not say
        x.finding("A made-up example: it only shows the form.")
