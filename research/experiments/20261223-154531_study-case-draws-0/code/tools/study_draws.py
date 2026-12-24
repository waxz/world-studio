"""How sure is the ranking of S2 and S3? The best changes with random errors in peak and rated torque, rotor inertia, friction (one factor a motor type, the same for every arm in a draw), belt loss, spring friction and the price of added parts.
PYTHONPATH=robotnode/src:linkmsg/src python tools/study_draws.py PART        (0 1 2 3: 15 draws each)
PYTHONPATH=robotnode/src:linkmsg/src python tools/study_draws.py ranking RUN RUN ...   (the draws of these runs together)"""
import sys
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

import numpy as np
import pandas as pd
import study_cases as cs
import study_core as sc
import study_pairs as sp

import exprec

RS00 = sp.RS00
ARMS = {k: sp.join((k,)) for k in ("spring", "wrist", "belt", "bars", "J2 N13.5", "J2 J8009P", "J4 N12.5", "walls", "J1 RS00")} | {
    "motor 4 at the elbow": dict(d=dict(m4_at="elbow"), usd=40.0), "elbow motor on the upper arm": dict(d=cs.AT, usd=cs.BELT_USD), "J3 AKE80-8": dict(d=dict(m3="cubemars_ake80_8_kv30")), "J6 AKE60-8": dict(d=dict(m6="cubemars_ake60_8_kv80"))} | {
    " + ".join(c): sp.join(c) for c in (("spring", "J4 N12.5"), ("wrist", "spring"), ("wrist", "spring", "J4 N12.5"), ("wrist", "spring", "J1 RS00"), ("wrist", "belt", "J4 N12.5"), ("wrist", "J2 J8009P"))}
COLS = ("load", "load_typical", "cycle", "cycle_typical", "stop", "stop_typical")
N = 15


def one(a):
    s, k, ch, Q, pairs, w = a
    return s, k, sc.measure((k, ch, Q, dict(pairs=pairs, draw=w, stop_every=5, touch=False)))[1]


def ranking(runs):
    T = pd.concat([pd.read_parquet(f) if f.suffix == ".parquet" else pd.read_csv(f) for r in runs for f in [next((Path(r) / "raw").glob("draws.*"))]])
    with exprec.run("study-ranking", question="Which change gives most load, heat reserve and stop, for its money and mass, over all draws?", inputs=[next((Path(r) / "raw").glob("draws.*")) for r in runs], settings=dict(runs=[str(r) for r in runs])) as x:
        out = []
        for k, g in T.groupby("change", sort=False):
            r = dict(change=k, draws=len(g), usd=float(g.extra_usd.median()), kg=float(g.extra_kg.iloc[0]))
            for c in COLS:
                v = g[f"{c}_pct"].replace([np.inf], np.nan).dropna()
                r |= {c: v.median(), f"{c}_lo": v.quantile(.05), f"{c}_hi": v.quantile(.95)}
            r |= dict(load_sure=100 * (g.load_pct > 0).mean(), cycle_sure=100 * (g.cycle_typical_pct > 0).mean(), stop_sure=100 * (g.stop_pct < 0).mean())
            for c, u in (("load", 1), ("cycle_typical", 1), ("stop", -1)):
                for n, z in (("100usd", g.extra_usd / 100), ("kg", g.extra_kg)):
                    r[f"{c}_per_{n}"] = float((u * g[f"{c}_pct"] / z).median()) if z.median() > .02 else np.nan
            out.append(r)
        R = pd.DataFrame(out)
        x.table("draws", {c: T[c].to_numpy() for c in T.sort_values("change", kind="stable").columns} if T.change.is_monotonic_increasing else {c: T.sort_values("change", kind="stable")[c].to_numpy() for c in T.columns}, about=dict(change="the change, against the reBot with the same draw"))
        x.table("ranking", {c: R[c].to_numpy() for c in R.columns}, about=dict(change="the change", load_sure="share of draws with more load", stop_sure="share of draws with a shorter stop", cycle_sure="share with more typical endless load"))
        for t in ("load", "cycle_typical", "stop"):
            print(f"-- {t}: median change % (5-95 %), sure %, per 100 USD, per kg")
            for _, r in R.sort_values(t, ascending=t == "stop").iterrows():
                print("%-34s $%+5.0f %+5.2f kg  %+6.1f (%+6.1f to %+6.1f)  sure %3.0f  per $100 %6.1f  per kg %6.1f" % (r.change, r.usd, r.kg, r[t], r[f"{t}_lo"], r[f"{t}_hi"], r[f"{t.split('_')[0]}_sure"], r[f"{t}_per_100usd"], r[f"{t}_per_kg"]))
        x.metric("load", "draws", "load_pct", "median", by="change", unit="%", label="Change of load", better="higher"), x.metric("cycle", "draws", "cycle_typical_pct", "median", by="change", unit="%", label="Change of typical endless load", better="higher"), x.metric("stop", "draws", "stop_pct", "median", by="change", unit="%", label="Change of stop", better="lower")
        x.finding("The ranges of the draws are ASSUMED. Prices of added parts 0.5 to 2 times the assumed price.")


if __name__ == "__main__":
    if sys.argv[1] == "ranking":
        ranking(sys.argv[2:])
        sys.exit()
    P = int(sys.argv[1])
    C = {"reBot": {}} | ARMS
    with exprec.run(f"study-draws-{P}", question="Do the best changes stay best when motor values, friction, losses and prices are wrong?", inputs=[sc.do.BASE, sc.JOBFILE, sc.lib.FILE], settings=dict(job=sc.JOB, changes=C, draws=N, part=P, stop="every 5th task", cycles=60)) as x:
        with ProcessPoolExecutor(8) as ex:
            Q = sc.angles(ex, [(1.0,) * 4])[(1.0,) * 4]
            pairs = sc.cycles(Q)[:60]
            for i in sorted({i for k, c in C.items() for i in sc.Arm(c, Q).ids}):
                sc._add_ratio(i)
            W = {s: sc.draw(np.random.default_rng([77, s])) for s in range(P * N, P * N + N)}
            U = {s: float(np.exp(np.random.default_rng([78, s]).uniform(np.log(.5), np.log(2)))) for s in W}
            R = {(s, k): o for s, k, o in ex.map(one, [(s, k, c, Q, pairs, W[s]) for k, c in C.items() for s in W])}
        rows = []
        for k, c in ARMS.items():
            for s in W:
                a, b = R[s, k], R[s, "reBot"]
                m = sc.compare(a, b, sc.JOB["tasks"])
                rows.append(dict(change=k, draw=s, extra_usd=a["usd"] - b["usd"] + (U[s] - 1) * c.get("usd", 0.0), extra_kg=a["kg"] - b["kg"]) | {f"{q}_pct": m[q][2] for q in COLS} | {q: m[q][0] for q in COLS})
        x.table("draws", {q: np.array([r[q] for r in rows]) for q in rows[0]}, about=dict(change="the change, against the reBot with the same draw", draw="number of the draw") | {q: sc.JOB and q for q in COLS})
        x.metric("load", "draws", "load_pct", "median", by="change", unit="%", label="Change of load", better="higher")
        for k in ARMS:
            v = np.array([[r["load_pct"], r["cycle_typical_pct"], r["stop_pct"]] for r in rows if r["change"] == k])
            print("%-34s load %+6.1f  cycle typ %+6.1f  stop %+6.1f" % (k, *np.nanmedian(v, 0)))
