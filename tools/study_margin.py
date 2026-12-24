"""What must a bench test find so that the claim for set A falls? One value at a time is made worse until less than 90 % of the outer tasks carry 3 kg, or less than 90 % of the stations stay within rated torque at 15 s.
PYTHONPATH=robotnode/src:linkmsg/src python tools/study_margin.py --job tools/study_job_light.yaml CASE_RUN"""
import csv
import sys
from concurrent.futures import ProcessPoolExecutor

import numpy as np
import study_case as ca
import study_core as sc

import exprec

A, B = " + ".join(ca.STOCK), " + ".join(("wrist",) + ca.STOCK)
F = np.round(np.arange(1.0, .39, -.01), 2)

if __name__ == "__main__":
    src = exprec.ROOT / next(a for a in sys.argv[1:] if "study-case-light" in a) / "raw/stations.csv"
    with exprec.run("study-margin", question="How much worse may the real motors and the spring be before the claim falls?", inputs=[sc.do.BASE, sc.JOBFILE, src], settings=dict(job=sc.JOB, arms=[A, B], factors=F.tolist())) as x:
        with ProcessPoolExecutor(8) as ex:
            Q = sc.angles(ex, [(1.0,) * 4])[(1.0,) * 4]
        r = np.array([t[2] for t in sc.job_tasks()])
        Qo = Q[(r >= sc.OUT) & ~np.isnan(Q).any(1)]
        rows = []
        for k in (A, B):
            arm = sc.Arm(ca.ARMS[k], Q)
            amp = arm.kin.amp
            t = sc.load_terms(arm, Qo, 2.0)
            lim = sc.SHARE * arm.peak
            ok = lambda T, L: 100 * float((sc.load(*T, L)[0] >= sc.LOAD - 1e-9).mean())  # noqa: E731
            for name, j in (("peak torque of J2", [1]), ("peak torque of J3", [2]), ("peak torque of J4", [3]), ("peak torque of all motors", range(6))):
                for f in F:
                    L = lim.copy()
                    L[list(j)] *= f
                    rows.append((k, name, f, ok(t, L)))
            for f in F:
                arm.kin.amp = amp * f
                rows.append((k, "torque of the spring", f, ok(sc.load_terms(arm, Qo, 2.0), lim)))
            arm.kin.amp = amp
            S = [q for q in csv.DictReader(open(src)) if q["change"] == k and q["cycle_s"] == "15"]
            V = np.array([[float(q[f"j{i}"]) for i in range(1, 7)] for q in S])
            for name, j in (("rated torque of J2", [1]), ("rated torque of J3", [2]), ("rated torque of J4", [3]), ("rated torque of all motors", range(6))):
                for f in F:
                    U = V.copy()
                    U[:, list(j)] /= f
                    rows.append((k, name, f, 100 * float((U.max(1) <= 1).mean())))
            for name in dict.fromkeys(q[1] for q in rows):
                v = [(f, y) for kk, n, f, y in rows if kk == k and n == name]
                bad = next((f for f, y in v if y < 90), None)
                print("%-38s %-28s now %.0f %% | falls below 90 %% at %s of the assumed value" % (k, name, v[0][1], bad))
        x.table("margin", {n: np.array(v) for n, v in zip(("change", "value", "factor", "ok_pct"), zip(*rows))}, about=dict(change="the arm", value="what is made worse", factor="share of the assumed value", ok_pct="outer tasks that carry 3 kg (peak, spring) or stations within rated torque at 15 s (rated)"))
