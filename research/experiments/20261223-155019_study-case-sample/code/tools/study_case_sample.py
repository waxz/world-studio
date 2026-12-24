"""How much does the heat of case 1 depend on the sample of tasks and cycles? Other seeds and a small sample (600 tasks, 120 cycles), for the reBot and the best sets.
PYTHONPATH=robotnode/src:linkmsg/src python tools/study_case_sample.py --job tools/study_job_light.yaml"""
from concurrent.futures import ProcessPoolExecutor

import numpy as np
import study_case as ca
import study_core as sc

import exprec

NAMES = ("reBot", " + ".join(ca.BEST), " + ".join(ca.STOCK), " + ".join(("wrist",) + ca.STOCK))
GROUPS = 10


def part(a):
    k, Q, pairs, P, mom = a
    arm = sc.Arm(ca.ARMS[k], Q)
    return k, [[None if e is None else np.sqrt(e[i][1] / e[i][0]) / arm.rated for e in ca.energies(arm, Q, pairs, P, mom=mom, stay=s)] for s in (False, True) for i in range(4)]


if __name__ == "__main__":
    with exprec.run("study-case-sample", question="How much does the heat of case 1 depend on the drawn cycles?", inputs=[sc.do.BASE, sc.JOBFILE], settings=dict(job=sc.JOB, arms=NAMES)) as x:
        with ProcessPoolExecutor(8) as ex:
            Q, pairs, P, (m1, m2, _) = ca.setup(ex)
            r = np.array([t[2] for t in sc.job_tasks()])
            ok = np.flatnonzero(~np.isnan(Q[:, 0]))
            g, rows, jobs = np.random.default_rng(77), [], []
            draws = {}
            for d in range(GROUPS):                                                       # 120 cycles between places of a fresh group of 240 of the reached tasks (= about 600 drawn tasks)
                few = g.choice(ok, 240, replace=False)
                draws[d] = [(int(a), int(b), float(np.radians(g.uniform(30, 120))) * g.choice([-1, 1])) for a, b in (g.choice(few, 2, replace=False) for _ in range(120))]
            jobs = [(k, Q, draws[d], P, (m1, m2)) for k in NAMES for d in draws]
            R = list(ex.map(part, jobs))
        for k in NAMES:
            v = [[100 * np.mean([z.max() <= 1 for z in e[c] if z is not None]) for c in range(8)] for kk, e in R if kk == k]
            v = np.array(v)
            for c in range(8):
                s, t = ("cool pose", "pick place")[c // 4], sc.JOB["cycle"]["totals_s"][c % 4]
                rows += [(k, s, t, d, v[d, c]) for d in range(GROUPS)]
            print("%-38s stations within rated, mean (smallest-largest of %d samples of 120 cycles): " % (k, GROUPS) + " | ".join("%s %s s: %.0f (%.0f-%.0f)" % (("cool", "pick")[c // 4], sc.JOB["cycle"]["totals_s"][c % 4] or 5, v[:, c].mean(), v[:, c].min(), v[:, c].max()) for c in (0, 2, 4, 6)))
        x.table("samples", {n: np.array(v) for n, v in zip(("change", "waiting", "cycle_s", "sample", "ok_pct"), zip(*rows))}, about=dict(change="the arm", waiting="where the arm waits", sample="number of the sample", ok_pct="share of the cycles in which no motor passes its rated torque"))
