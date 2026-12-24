"""S3: which changes add up? Pairs of the best changes of S2, and a few sets of three or four, with the same metrics. For each pair the sum of the two single gains stands beside the gain of the pair.
PYTHONPATH=robotnode/src:linkmsg/src python tools/study_pairs.py pairs|sets"""
import itertools
import sys
from concurrent.futures import ProcessPoolExecutor

import numpy as np
import study_cases as cs
import study_changes as sg
import study_core as sc

import exprec

RS00, RS06 = "robstride_rs00", "robstride_rs06"
ONE = {"spring": dict(spring=dict(kg=1, fr=.5), usd=cs.SPRING_USD), "wrist": dict(d=dict(wrist_at="elbow"), usd=cs.WRIST_USD), "belt": cs.BELT, "bars": cs.BAR, "J2 N13.5": dict(d=dict(m2=f"{RS06}@13.5")), "J2 J8009P": dict(d=dict(m2="damiao_dm_j8009p_2ec")),
       "J4 N12.5": dict(d=dict(m4=f"{RS00}@12.5")), "J4 J4340P": dict(d=dict(m4="damiao_dm_j4340p_2ec_24v")), "walls": dict(d=dict(wu=.7, wf=.7)), "J1 RS00": dict(d=dict(m1=RS00))}
NOT = [{"belt", "bars"}, {"J2 N13.5", "J2 J8009P"}, {"J4 N12.5", "J4 J4340P"}]
SETS = [("spring", "J4 N12.5"), ("wrist", "spring"), ("wrist", "spring", "J1 RS00"), ("wrist", "spring", "J4 N12.5"), ("wrist", "spring", "J4 N12.5", "J1 RS00"), ("spring", "J4 N12.5", "J1 RS00"), ("spring", "J4 N12.5", "walls", "J1 RS00"), ("wrist", "spring", "walls", "J1 RS00"),
        ("wrist", "belt", "J4 N12.5"), ("wrist", "belt", "J4 N12.5", "J1 RS00"), ("bars", "wrist", "J4 N12.5"), ("belt", "J4 N12.5", "J1 RS00"), ("wrist", "J2 J8009P", "J4 N12.5"), ("wrist", "J2 J8009P", "J4 N12.5", "J1 RS00"), ("wrist", "J2 N13.5", "J4 N12.5", "J1 RS00"), ("wrist", "spring", "belt", "J4 N12.5")]


def join(names):
    out = {}
    for n in names:
        for k, v in ONE[n].items():
            out[k] = {**out.get(k, {}), **v} if isinstance(v, dict) else out.get(k, 0) + v if k in ("usd", "parts") else v
    return out


if __name__ == "__main__":
    W = sys.argv[1]
    combos = [(a, b) for a, b in itertools.combinations(ONE, 2) if {a, b} not in NOT] if W == "pairs" else SETS
    C = {"reBot": {}} | dict(ONE) | {" + ".join(c): join(c) for c in combos}
    with exprec.run(f"study-pairs-{W}", question="Which of the best changes add up, and which cancel?", inputs=[sc.do.BASE, sc.JOBFILE, sc.lib.FILE], settings=dict(job=sc.JOB, changes=C)) as x:
        with ProcessPoolExecutor(8) as ex:
            Q = sc.angles(ex, [(1.0,) * 4])[(1.0,) * 4]
            pairs = sc.cycles(Q)
            R = dict(ex.map(sc.measure, [(k, c, Q, dict(pairs=pairs)) for k, c in C.items()]))
        out = sg.rows(list(C), R, R["reBot"], sc.JOB["tasks"])
        by = {r["change"]: r for r in out}
        for r in out:
            p = r["change"].split(" + ")
            for m in ("load", "load_typical", "cycle_typical", "stop"):
                r[f"{m}_sum"] = sum(by[q][f"{m}_pct"] for q in p) if p[0] in by else 0.0
        for r in out:
            print(sg.show(r, R["reBot"]), "| sum of singles: load %+.0f cycle typ %+.0f stop %+.0f" % (r["load_sum"], r["cycle_typical_sum"], r["stop_sum"]))
        sg.raw(x, list(C), R)
        x.table("changes", {k: np.array([r[k] for r in out]) for k in out[0]}, about=dict(change="the set of changes") | sg.ABOUT | {f"{m}_sum": "sum of the single gains in %, for comparison" for m in ("load", "load_typical", "cycle_typical", "stop")})
        x.metric("load", "outer", "load_kg", "p10", by="change", unit="kg", label="Load, 85 % torque", better="higher", reference="reBot"), x.metric("cycle", "cycles", "load_kg", "median", by="change", unit="kg", label="Load of an endless cycle, typical", better="higher", reference="reBot"), x.metric("stop", "stops", "stop_mm", "p90", by="change", unit="mm", label="Stop, 2 kg", better="lower", reference="reBot")
        x.finding("Calculated, middle values of all assumed numbers. The set was chosen after S2 was seen.")
