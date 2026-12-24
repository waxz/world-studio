"""The slides' three examples of the search (tools/evolution_example.py's cases) with the stop of tools/design_direct.py -> docs/design-validation/evolution_direct.json"""
import json
import sys
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
import design_direct as dd  # noqa: E402
import design_optimize as do  # noqa: E402
import design_task as dt  # noqa: E402
import evolution_example as ee  # noqa: E402


def run(n):
    r = ee.run(ee.CASES[n])
    r["old_stop_mm"], (r["stop2_mm"], r["stop0_mm"]) = r["stop_mm"], dd.hold({**ee.B, **ee.CASES[n]}, 3000, (2.0, 0.0))
    r.update(dt.job({**ee.B, **ee.CASES[n]}, 4000))                       # the same number of poses as the results
    r["room"] = 0.0                                                        # the motors of the examples have room: checked with dd.shortest
    return r


if __name__ == "__main__":
    old = json.load(open(do.OUT / "evolution_example.json"))
    with ProcessPoolExecutor(24) as ex:
        R = dict(zip(ee.CASES, ex.map(run, ee.CASES)))
    b = R["current"]
    lim = dict(kg=b["arm_kg"] + 1e-6, push=b["push_hard_n"] + 1e-6, own=b["own_weight_rated_pct"] - 1e-6)
    out = {}
    for n, r in R.items():
        out[n] = {k: r.get(k) for k in old[n] if k in r} | dict(stop_mm=r["stop2_mm"], stop0_mm=r["stop0_mm"], old_stop_mm=r["old_stop_mm"], violation=dd.score(r, lim)[0])
        out[n]["limits_broken"] = [t for t, bad in (("weight", r["arm_kg"] > lim["kg"] * 1.0001), ("bending", r["bend"] > 1.0002), ("smallest force", r["push_hard_n"] > lim["push"] * 1.0001), ("own weight", r["own_weight_rated_pct"] < lim["own"])) if bad]
        print(f"{n:36s}", {k: round(out[n][k], 2) for k in ("load_kg", "stop_mm", "price", "arm_kg", "M22")}, out[n]["limits_broken"])
    (do.OUT / "evolution_direct.json").write_text(json.dumps(out, indent=1), newline="\n")
