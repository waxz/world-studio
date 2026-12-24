"""How sure is the answer for case 1? Three parts, each for the arm as sold, sets A and B, and both with the turned gripper (90 deg, base +0.3 m).
wide: 1,000 draws of peak and rated torque (one factor a motor type) from four ranges. draws: 60 draws of all values of study_core.draw (peak, rated, rotor inertia, friction, spring friction).
one: one assumed value at a time (gripper mass, torque share, acceleration; every margin of peak and rated torque and spring).
Passed: 90 % of the outer places carry item + gripper (part 1), 90 % of the stations stay within rated torque at 15 s in the cool pose (part 2).
PYTHONPATH=robotnode/src:linkmsg/src python tools/study_sure.py --job tools/study_job_bench.yaml"""
from concurrent.futures import ProcessPoolExecutor

import numpy as np
import study_case as ca
import study_core as sc
import study_dir as sd
import study_reach as sr

import exprec

NAMES = ["as sold", "set A", "set B", "set A | gripper 90 deg, base +0.3", "set B | gripper 90 deg, base +0.3"]
WIDE = {"peak 0.9-1.1, rated 0.8-1.1": (.9, .8), "peak 0.8-1.1, rated 0.7-1.1": (.8, .7), "peak 0.8-1.1, rated 0.6-1.1": (.8, .6), "peak 0.7-1.1, rated 0.6-1.1": (.7, .6)}
N, M = 1000, 60
KEYS = ("robstride_rs06", "robstride_rs00", "damiao_dm_j4340p_2ec_24v")
SHARES, GRIP, ACC = (.7, .75, .8, .85, .9, 1.0), (.5, 1.0, 1.5, 2.0), (1.0, 2.0, 3.0, 4.0)
F = np.round(np.arange(1.0, .39, -.01), 2)


def one(name):
    ch = sd.ARMS[name]
    Q = sd.posed(ch)
    _, _, r, z, d = sr.tasks(sd.BASE)
    P, (m1, m2, _) = sd.cool_poses(ch), ca.items()
    out = ~np.isnan(Q[:, 0]) & (r >= sc.OUT)
    Qo, pairs = Q[out], sd.pairs_of(Q, d, "mixed", 120)
    arm = sc.Arm(ch, Q)
    col = np.array([KEYS.index(i) for i in arm.ids])
    T = {a: sc.load_terms(arm, Qo, a) for a in ACC}
    carry = lambda t, lim, m=sc.LOAD: 100 * float((sc.load(*t, lim)[0] >= m - 1e-9).mean())  # noqa: E731
    use = {(g, i): ca.heat(E, arm.rated, i)[4] for g in GRIP for E in [ca.energies(arm, Q, pairs, P, g=g, mom=(m1, m2))] for i in (0, 1, 2)}
    cool = lambda U: 100 * float((U.max(1) <= 1).mean())  # noqa: E731
    wide, draws, var = [], [], []
    for k, (p, q) in WIDE.items():
        g = np.random.default_rng(5)
        fp, fr = g.uniform(p, 1.1, (N, 3)), g.uniform(q, 1.1, (N, 3))
        for i in range(N):
            wide.append((name, k, i, carry(T[2.0], sc.SHARE * arm.peak * fp[i][col] - arm.sfr), cool(use[1.0, 2] / fr[i][col]), cool(use[1.0, 1] / fr[i][col])))
    for i in range(M):
        w = sc.draw(np.random.default_rng([91, i]))
        a = sc.Arm(ch, Q, w)
        E = ca.energies(a, Q, pairs[:60], P, mom=(m1, m2))
        L = sc.load(*sc.load_terms(a, Qo, 2.0), sc.SHARE * a.peak - a.sfr)[0]
        draws.append((name, i, sc.pct(L, 10), 100 * float((L >= sc.LOAD - 1e-9).mean()), *(ca.heat(E, a.rated, j)[0] for j in (0, 1, 2))))
    lim = sc.SHARE * arm.peak - arm.sfr
    for g in GRIP:
        var.append((name, "gripper, kg", g, carry(T[2.0], lim, 2.0 + g), cool(use[g, 2])))
    for s in SHARES:
        var.append((name, "share of the peak torque", s, carry(T[2.0], s * arm.peak - arm.sfr), cool(use[1.0, 2])))
    for a in ACC:
        var.append((name, "acceleration, m/s2 (load only)", a, carry(T[a], lim), cool(use[1.0, 2])))
    for j in (2, 3, 4):
        for w, v in (("peak", 0), ("rated", 1)):
            for f in F:
                l, u = lim.copy(), use[1.0, 2].copy()
                if v:
                    u[:, j - 1] /= f
                else:
                    l[j - 1] = f * sc.SHARE * arm.peak[j - 1] - arm.sfr[j - 1]
                var.append((name, f"{w} torque of motor {j}", f, carry(T[2.0], l), cool(u)))
    if hasattr(arm.kin, "amp"):
        amp = arm.kin.amp
        for f in F[::4]:
            arm.kin.amp = amp * f
            var.append((name, "torque of the spring", f, carry(sc.load_terms(arm, Qo, 2.0), lim), np.nan))
    return name, wide, draws, var


if __name__ == "__main__":
    with exprec.run("study-sure", question="How far may the assumed values be wrong before the answer for case 1 falls?", inputs=[sc.do.BASE, sc.JOBFILE, sc.lib.FILE], settings=dict(job=sc.JOB, arms={k: sd.ARMS[k] for k in NAMES}, ranges=WIDE, draws=[N, M], gripper=GRIP, shares=SHARES, accel=ACC)) as x:
        with ProcessPoolExecutor(5) as ex:
            R = list(ex.map(one, NAMES))
        S = []
        for name, wide, draws, var in R:
            print(name)
            for k in WIDE:
                w = np.array([v[3:] for v in wide if v[1] == k])
                S.append((name, k, *(100 * float(c.mean()) for c in (w[:, 0] >= 90, w[:, 1] >= 90, (w[:, 0] >= 90) & (w[:, 1] >= 90), (w[:, 0] >= 90) & (w[:, 2] >= 90)))))
                print("   1,000 draws, %s: load passed in %3.0f %%, heat at 15 s in %3.0f %%, both in %3.0f %% (at 6 s %3.0f %%)" % S[-1][1:])
            v = np.array([q[2:] for q in draws])
            print("   60 draws of all values: load %.2f (%.2f-%.2f) kg; stations at 5 s %.0f (%.0f-%.0f), 6 s %.0f (%.0f-%.0f), 15 s %.0f (%.0f-%.0f) %%; load passed %d, 15 s passed %d, both %d of 60" % (*(float(np.percentile(v[:, c], q)) for c in (0, 2, 3, 4) for q in (50, 5, 95)), (v[:, 1] >= 90).sum(), (v[:, 4] >= 90).sum(), ((v[:, 1] >= 90) & (v[:, 4] >= 90)).sum()))
            for w in dict.fromkeys(q[1] for q in var):
                t = [q[2:] for q in var if q[1] == w]
                if "torque of" in w:
                    print("   %-30s load below 90 %% at %s, heat at %s of the value" % (w, next((f for f, a, b in t if a < 90), None), next((f for f, a, b in t if b < 90), None)))
                else:
                    print("   %-30s" % w, "; ".join("%g: %.0f / %.0f" % q for q in t))
        x.table("wide", {n: np.array(v) for n, v in zip(("arm", "range", "draw", "carry_pct", "cool15_pct", "cool6_pct"), zip(*(q for o in R for q in o[1])))}, about=dict(arm="the arm", range="ranges of the factors", carry_pct="% of outer places that carry 3 kg", cool15_pct="% of stations within rated torque at 15 s", cool6_pct="the same at 6 s"))
        x.table("summary", {n: np.array(v) for n, v in zip(("arm", "range", "load_passed", "heat_passed", "both_passed", "both_6s_passed"), zip(*S))}, about=dict(arm="the arm", both_passed="% of 1,000 draws in which part 1 and part 2 (15 s) are passed", both_6s_passed="the same with 6 s"))
        x.table("draws", {n: np.array(v) for n, v in zip(("arm", "draw", "load_kg", "carry_pct", "ok_0", "ok_6", "ok_15"), zip(*(q for o in R for q in o[2])))}, about=dict(arm="the arm", ok_0="% of stations within rated torque, about 5 s"))
        x.table("vary", {n: np.array(v) for n, v in zip(("arm", "value", "level", "carry_pct", "cool15_pct"), zip(*(q for o in R for q in o[3])))}, about=dict(arm="the arm", value="what is varied", level="its value, or the factor on it"))
        x.finding("Calculated. The ranges are ASSUMED; the wider ones ask what happens if the makers' values are less true than we think.")
