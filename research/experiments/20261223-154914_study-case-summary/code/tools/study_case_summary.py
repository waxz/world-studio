"""The draws of case 1 together: 5, 50 and 95 % of each value.   python tools/study_case_summary.py RUN RUN ..."""
import sys
from pathlib import Path

import numpy as np
import pandas as pd

import exprec

if __name__ == "__main__":
    F = [Path(r) / "raw/draws.csv" for r in sys.argv[1:]]
    T = pd.concat([pd.read_csv(f) for f in F])
    with exprec.run("study-case-summary", question="How sure is the answer for case 1?", inputs=F, settings=dict(runs=sys.argv[1:])) as x:
        rows = []
        for k, g in T.groupby("change", sort=False):
            r = dict(change=k, draws=len(g))
            for c in ("load", "load_ok", "stop", "stop_pct", "ok_0", "ok_6", "ok_15", "ok_20", "mix_0", "mix_6", "mix_15", "mix_20"):
                r |= {f"{c}_{n}": float(g[c].quantile(q)) for n, q in (("p5", .05), ("p50", .5), ("p95", .95))}
            for t in (0, 6, 15, 20):
                r[f"cool_{t}"] = 100 * float((g[f"mix_{t}"] <= 100).mean())
            r["load_sure"], r["ok0_sure"], r["ok15_sure"] = 100 * float((g.load >= 3).mean()), 100 * float((g.ok_0 >= 90).mean()), 100 * float((g.ok_15 >= 90).mean())
            rows.append(r)
            print("%-38s load %.2f (%.2f-%.2f) kg, >= 3 kg in %3.0f %% of draws | stop %.0f (%.0f-%.0f) mm | stations ok, 5 s: %.0f (%.0f-%.0f) %%, 6 s: %.0f, 15 s: %.0f (%.0f-%.0f), 20 s: %.0f (%.0f-%.0f) | mixed work within rated in %% of draws, 5/6/15/20 s: %.0f %.0f %.0f %.0f | >= 90 %% of stations in %% of draws: 5 s %.0f, 15 s %.0f" % (
                k[:38], r["load_p50"], r["load_p5"], r["load_p95"], r["load_sure"], r["stop_p50"], r["stop_p5"], r["stop_p95"], r["ok_0_p50"], r["ok_0_p5"], r["ok_0_p95"], r["ok_6_p50"], r["ok_15_p50"], r["ok_15_p5"], r["ok_15_p95"], r["ok_20_p50"], r["ok_20_p5"], r["ok_20_p95"], r["cool_0"], r["cool_6"], r["cool_15"], r["cool_20"], r["ok0_sure"], r["ok15_sure"]))
        x.table("summary", {c: np.array([r[c] for r in rows]) for c in rows[0]}, about=dict(change="the arm"))
        T = T.sort_values("change", kind="stable")
        x.table("draws", {c: T[c].to_numpy() for c in T.columns}, about=dict(change="the arm", draw="number of the draw"))
