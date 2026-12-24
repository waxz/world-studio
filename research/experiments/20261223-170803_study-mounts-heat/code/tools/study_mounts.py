"""Load, heat, stop and touch of case 1 on the mounts of study_jaw, for the old motors and the sets A and B.
Mounts: "turned" gripper 90 deg, base +0.3 m (any jaw angle: suction, round parts); "long" gripper 60 deg, base +0.3 m, upper arm and forearm x 1.3, a jaw angle drawn from 0, 30 .. 150 deg for every place;
"seven" gripper 90 deg, base +0.3 m and a 7th motor (RS00, 0.31 kg, 125 USD, 0.05 m longer) that gives every jaw angle.
PYTHONPATH=robotnode/src:linkmsg/src python tools/study_mounts.py heat|stop|sure --job tools/study_job_bench.yaml [--seed N]"""
import sys
from concurrent.futures import ProcessPoolExecutor

import numpy as np
import study_case as ca
import study_core as sc
import study_dir as sd
import study_jaw as sj
import study_reach as sr
import study_sure as su

import exprec

M7 = (.31, sj.L7)
MOUNT = {"straight": dict(base=.2), "turned": dict(base=.3, bend=90, j6="before"), "long": dict(base=.3, bend=60, j6="before", d=dict(lu=1.3, lf=1.3), jaw=1), "seven": dict(base=.3, bend=90, j6="extra", j7=M7, usd=125)}
SETS = {"old motors": (), "set A": sd.A, "set B": sd.B}


def arm_of(s, m):
    c = sd.join(SETS[s], MOUNT[m])
    c["usd"] = sd.sp.join(SETS[s]).get("usd", 0.0) + MOUNT[m].get("usd", 0.0)
    return c


ARMS = {f"{s} | {m}": arm_of(s, m) for m in ("long", "seven", "turned", "straight") for s in SETS}


def chain(ch):
    k = sr.sc.cd.model(sc.REBOT | ch.get("d", {}))
    if ch.get("bend"):
        sc.turn_gripper(k, ch["bend"])
    return sc.seventh(k, *ch["j7"]) if ch.get("j7") else k


def posed(ch, seed=sd.SEED):
    k = chain(ch)
    P, X, *_ = sr.tasks(ch.get("base", sd.BASE), seed=seed)
    lim = sr.limits(k, ch)
    if ch.get("jaw"):
        phi = sj.ANG[np.random.default_rng([8, seed or 0]).integers(len(sj.ANG), size=len(P))]
        return sj.solve6(k, *lim, P, X, phi, np.random.default_rng([6, seed or 0]))
    return sr.solve(k, *lim, P, X, np.random.default_rng([5, seed or 0]), turned=bool(ch.get("bend")))


sr.chain, sd.posed = chain, posed                                                       # study_dir's and study_sure's parts then work on these mounts
sd.ARMS = ARMS


def push(name):
    ch = ARMS[name]
    Q = posed(ch)
    t = sc.touch(sc.Arm(ch, Q), Q)
    return name, float(np.median(t[:, 0])), float(np.percentile(t[:, 0], 90))


def way(a):
    name, model, Q = a
    return sd.way((name, ARMS[name], "48v", model, Q))


if __name__ == "__main__":
    W = sys.argv[1]
    inp, cfg = [sc.do.BASE, sc.JOBFILE, sc.lib.FILE], dict(job=sc.JOB, arms=ARMS, seed=sd.SEED)
    if W == "sure":
        su.NAMES = ["old motors | long", "set A | long", "old motors | seven", "set A | seven", "set B | long", "set B | seven"][1:]
        N = [n for n in su.NAMES if not n.startswith("old")]
        with exprec.run("study-mounts-sure", question="How far may the motor data be wrong on the new mounts?", inputs=inp, settings=cfg | dict(ranges=su.WIDE, draws=su.N, names=N)) as x:
            with ProcessPoolExecutor(4) as ex:
                R = list(ex.map(su.one, N))
            for name, wide, draws, var in R:
                print(name)
                for k in su.WIDE:
                    w = np.array([v[3:] for v in wide if v[1] == k])
                    print("   %s: load passed in %3.0f %%, heat at 15 s in %3.0f %%, both %3.0f %%, with 6 s %3.0f %%" % (k, *(100 * float(c.mean()) for c in (w[:, 0] >= 90, w[:, 1] >= 90, (w[:, 0] >= 90) & (w[:, 1] >= 90), (w[:, 0] >= 90) & (w[:, 2] >= 90)))))
                for w in dict.fromkeys(q[1] for q in var):
                    t = [q[2:] for q in var if q[1] == w]
                    print("   %-30s" % w, "load below 90 %% at %s, heat at %s" % (next((f for f, a, b in t if a < 90), None), next((f for f, a, b in t if b < 90), None)) if "torque of" in w else "; ".join("%g: %.0f / %.0f" % q for q in t))
            x.table("wide", {n: np.array(v) for n, v in zip(("arm", "range", "draw", "carry_pct", "cool15_pct", "cool6_pct"), zip(*(q for o in R for q in o[1])))}, about=dict(arm="set and mount", carry_pct="% of far places that carry 3 kg"))
            x.table("vary", {n: np.array(v) for n, v in zip(("arm", "value", "level", "carry_pct", "cool15_pct"), zip(*(q for o in R for q in o[3])))}, about=dict(arm="set and mount", value="what is varied", level="its value, or the factor on it"))
    elif W == "stop":
        with exprec.run("study-mounts-stop", question="Stop with 2 kg and touch on the new mounts?", inputs=inp, settings=cfg | dict(volt="48v", noload_rpm=sd.NOLOAD, load_kg=2.0)) as x:
            with ProcessPoolExecutor(8) as ex:
                T = dict((n, v) for n, *v in ex.map(push, ARMS))
                Q = dict(zip(MOUNT, ex.map(posed, [MOUNT[m] for m in MOUNT])))
                R = {}
                for (n, m, *_), o in zip([(n, m) for n in ARMS for m in ("line",)], ex.map(way, [(n, m, Q[n.split(" | ")[1]]) for n in ARMS for m in ("line",)])):
                    R[n] = o[1:]
            rows = []
            for m in MOUNT:
                N = [f"{s} | {m}" for s in SETS]
                can = None
                for n in N:
                    c = R[n][0][(R[n][2] <= 1).all(1)]
                    can = c if can is None else np.intersect1d(can, c)
                Y = {n: sc.rc.worst(R[n][0], R[n][1], len(Q[m]), can) for n in N}
                t = np.all([~np.isnan(y) for y in Y.values()], 0)
                for n in N:
                    y = np.where(np.isfinite(Y[n][t]), Y[n][t], 1e4)
                    rows.append(dict(arm=n, places=int(t.sum()), stop_p90=float(np.percentile(y, 90)), stop_median=float(np.median(y)), lost=100 * float((y >= 1e4).mean()), push_median=T[n][0], push_p90=T[n][1], starts_ok=100 * float((R[n][2] <= 1).all(1).mean())))
                    print("%-24s %4d places: 90 %% stop %5.0f mm, median %5.0f, not within 1 m %.1f %% | push %.1f N (p90 %.1f) | starts possible %.0f %%" % tuple(rows[-1].values()))
            x.table("stop_touch", {k: np.array([q[k] for q in rows]) for k in rows[0]}, about=dict(arm="set and mount", stop_p90="stop with 2 kg from 1 m/s, not exceeded in 90 % of the places, mm; torque falls to zero at no-load speed, only starts that all three arms of a mount can make", push_median="smallest push that a motor feels, hardest direction, median, N"))
    else:
        with exprec.run("study-mounts-heat", question="What do the arms carry, and stay cool, on the new mounts?", inputs=inp, settings=cfg) as x:
            m1, m2, _ = ca.items()
            N = [n for n in ARMS if "long" in n or "seven" in n]
            with ProcessPoolExecutor(6) as ex:
                R = list(ex.map(sd.heat, [(k, ARMS[k], (m1, m2)) for k in N]))
            for s, rows, _, _ in R:
                print("%-24s $%.0f %.2f kg (without motor 7) | R6 at the drawn jaw angle %3.0f %% | down %3.0f, 45 %3.0f, forward %3.0f, all %3.0f %%" % (s["arm"], s["usd"], s["kg"], s["R6"], s["down"], s["deg45"], s["forward"], s["all"]))
                for q in rows:
                    print("     %-8s %4d places: load %.2f kg (motor %d), %3.0f %% carry 3 kg | stations, cool pose 5/6/15/20 s: %3.0f %3.0f %3.0f %3.0f, at the place: %3.0f %3.0f %3.0f %3.0f | speed ok %3.0f" % (q["direction"], q["places"], q["load_kg"], q["stopped_by"], q["load_ok"], *(q[f"{w}_{t}"] for w in ("cool", "stay") for t in (0, 6, 15, 20)), q["speed_ok"]))
            x.table("reach", {k: np.array([o[0][k] for o in R]) for k in R[0][0]}, about=dict(arm="set and mount"))
            F = [q for o in R for q in o[1]]
            x.table("directions", {k: np.array([q[k] for q in F]) for k in F[0]}, about=dict(arm="set and mount", places="reached places of the zone that is counted", load_kg="nine of ten places are at least as strong", load_ok="% of these places that carry 3 kg", cool_15="% of stations within rated torque at 15 s"))
            x.finding("Calculated; collisions are not checked, brackets and links are not drawn.")
