"""The real cases (tools/study_job_bench.yaml, _light.yaml, _lathe.yaml, _sanding.yaml) on the reBot and on the changed arms of S2 and S3.
Load: can the arm move the heaviest item with the gripper? Heat: the mean square of the motor torque over the item masses, the gripper always in the hand:
    tau = a + G b + on m b,   E[tau^2] = (a + G b)^2 + on (2 (a + G b) b E[m] + b^2 E[m^2])
for each cycle on its own (one fixed station) and for all cycles mixed. What is left of the cycle time is waiting: at the pick place, or in a cool pose (with the way there and back) if that is cooler. Pushing: tau = g(q) + J^T (F u).
PYTHONPATH=robotnode/src:linkmsg/src python tools/study_case.py ranking|draws PART|poses --job tools/study_job_light.yaml"""
import csv
import sys
from concurrent.futures import ProcessPoolExecutor

import numpy as np
import study_cases as cs
import study_core as sc
import study_draws as sd
import study_pairs as sp

import exprec

JOB, C = sc.JOB, sc.JOB["cycle"]
ROOT = exprec.ROOT
G_KG = JOB.get("gripper_kg", 0.0)
BEST = ("wrist", "spring", "J4 N12.5", "J1 RS00")
SHOP = ("wrist", "spring", "J1 RS00")
SIMPLE = ("spring", "J4 N12.5", "J1 RS00")
STOCK = ("spring", "J4 J4340P", "J1 RS00")                                             # catalogue motors only
SETS = [BEST, SHOP, STOCK, ("wrist", "spring", "J4 J4340P", "J1 RS00"), ("J2 J8009P", "J4 J4340P", "J1 RS00"), ("spring", "J1 RS00"), ("spring", "J4 N12.5", "J1 RS00"), ("wrist", "J2 J8009P", "J1 RS00"), ("wrist", "belt", "J4 N12.5", "J1 RS00"), ("bars", "wrist", "J4 N12.5", "J1 RS00")]
ARMS = {"reBot": {}} | {k: sp.join((k,)) for k in ("spring", "wrist", "belt", "bars", "J2 N13.5", "J2 J8009P", "J4 N12.5", "J4 J4340P", "walls", "J1 RS00")} | {" + ".join(s): sp.join(s) for s in SETS}


def items():
    """(E[m], E[m^2], masses) of the items of the job."""
    it = JOB["items"]
    if "fixed_kg" in it:
        return it["fixed_kg"], it["fixed_kg"] ** 2, np.array([it["fixed_kg"]])
    rd = lambda f: csv.DictReader(open(ROOT / f, encoding="utf8"))  # noqa: E731
    W = {r["product_id"]: float(r["product_weight_g"]) / 1e3 for r in rd(it["products"]) if r["product_weight_g"]}
    m = np.array([W[r["product_id"]] for r in rd(it["orders"]) if r["product_id"] in W])
    m = m[m <= it["max_kg"]]
    return float(m.mean()), float((m ** 2).mean()), m


def cool_poses(n=60000):
    """Postures to wait in: all parts at least 5 cm over the table, the tool within 0.45 m, and simple distances (10 cm) between upper arm, wrist, tool and base column."""
    kin, g = sc.Arm({}).joint, np.random.default_rng(3)
    lo, hi = np.maximum(kin.lower, -np.pi), np.minimum(kin.upper, np.pi)
    Q = g.uniform(lo + .05, hi - .05, (n, 6))
    Q[:, 0], Q[:, 5] = 0, 0
    Q[:, 4] *= .3
    import study_mujoco as mu
    import mujoco as mj
    m, d, a, tip = mu.model(sc.Arm({}))
    ids = [m.body(f"link{i}").id for i in (2, 3, 4, 5)] + [tip]
    pts = lambda a_, b_: a_ + np.linspace(0, 1, 7)[:, None] * (b_ - a_)  # noqa: E731
    far = lambda A, B: np.linalg.norm(A[:, None] - B[None], axis=2).min()  # noqa: E731
    out = []
    for q in Q:
        d.qpos[a] = q
        mj.mj_kinematics(m, d)
        P = d.xpos[ids].copy()
        if P[1:, 2].min() < .05 - JOB["places"].get("base_m", 0.0) or np.hypot(*P[4, :2]) > .45:
            continue
        up, fo, hand, col = pts(P[0], P[1]), pts(P[1], P[2]), pts(P[2], P[4]), pts(np.array([0, 0, 0.]), np.array([0, 0, .15]))
        if far(up, hand) > .10 and far(col, hand) > .12 and far(col, fo) > .10:
            out.append(q)
    return np.array(out)


POSES = None


def cool(arm, P):
    """The coolest of these poses for this arm (largest share of the rated torque), empty hand with the gripper."""
    t = np.array([arm.kin.inverse_dynamics(q, sc.Z6, sc.Z6) + G_KG * sc.G0 * arm.kin.jacobian(q)[2] for q in P])
    u = np.abs(t) / arm.rated
    i = int(u.max(1).argmin())
    return P[i], float(u[i].max())


def energies(arm, Q, pairs, P, g=G_KG, mom=(0, 0), stay=False):
    """Per cycle: [(total time s, integral of E[tau^2] dt (6)) for each cycle time of the job]; stay: never use the cool pose."""
    m1, m2 = mom
    T3 = sc.cycle_terms(arm, Q, pairs)
    qf = None if stay else cool(arm, P)[0]
    out = []
    for c, (ia, _, turn) in zip(T3, pairs):
        if c is None:
            out.append(None)
            continue
        t = c["t"] * c["total"]
        a, b = c["weight"] + c["accel"] + c["friction"] + g * (c["load"] + c["load_accel"]), c["load"] + c["load_accel"]
        on = c["on"]
        e = a ** 2 + on * (2 * a * b * m1 + b ** 2 * m2)
        busy = (t[:-1, None] * e[:-1]).sum(0)
        tb = t[:-1].sum()
        wait = e[-1]
        r = []
        if qf is not None:
            qa = Q[ia].copy()
            f = qf.copy()
            f[0] = qa[0]
            z = sc.cycle_terms(arm, np.array([qa, f]), [(0, 1, 0.0)])[0]
            tz = z["t"][:82] * z["total"]
            az = (z["weight"] + z["accel"] + z["friction"] + g * (z["load"] + z["load_accel"]))[:82]
            way, tway = (tz[:, None] * az ** 2).sum(0), tz.sum()
            still = (arm.kin.inverse_dynamics(f, sc.Z6, sc.Z6) + g * sc.G0 * arm.kin.jacobian(f)[2]) ** 2
        for tot in C["totals_s"]:
            w = C["rest_s"] if tot == 0 else max(0.0, tot - tb)
            x = busy + w * wait
            if qf is not None and w >= tway:
                y = busy + way + (w - tway) * still
                if (y / arm.rated ** 2).max() < (x / arm.rated ** 2).max():
                    x = y
            r.append((tb + w, x))
        out.append(r)
    return out


def heat(E, rated, k):
    """(share of the reached cycles whose hottest motor stays within rated torque, use of rated torque per motor for all cycles mixed, median of the hottest, median time)."""
    X = [e[k] for e in E if e is not None]
    T, I = np.array([x[0] for x in X]), np.array([x[1] for x in X])
    one = np.sqrt(I / T[:, None]) / rated
    return 100 * float((one.max(1) <= 1).mean()), np.sqrt(I.sum(0) / T.sum()) / rated, float(np.median(one.max(1))), float(np.median(T)), one


def one(a):
    k, ch, Q, pairs, P, mom, w, full = a
    k, o = sc.measure((k, ch, Q, dict(pairs=[], draw=w, stop_every=1 if full else 5, touch=full)))
    arm = sc.Arm(ch, Q, w)
    Q2 = Q.copy()
    if v := ch.get("window"):
        b = sc.bend_deg(Q2, arm.d["lf"])
        Q2[~((b >= v[0]) & (b <= v[1]))] = np.nan
    n = len(C["totals_s"])
    v = np.array([c["speed"] / arm.speed for c in sc.cycle_terms(arm, Q2, pairs) if c is not None])
    o["speed_ok"], o["speed_most"] = 100 * float((v.max(1) <= 1).mean()), 100 * float(np.percentile(v.max(1), 90))
    o["fold"] = [heat(E, arm.rated, i) for E in [energies(arm, Q2, pairs, P, mom=mom)] for i in range(n)]
    o["stay"] = [heat(E, arm.rated, i) for E in [energies(arm, Q2, pairs, P, mom=mom, stay=True)] for i in range(n)] if full else None
    if full and G_KG:
        o["light"] = {g: [heat(E, arm.rated, i) for E in [energies(arm, Q2, pairs, P, g=g, mom=mom)] for i in range(n)] for g in (0.0, .42)}
    o["pose"] = cool(arm, P)
    return k, o


def row(k, o, base, n):
    c = sc.compare(o | dict(cycle=np.array([1.0]), hold=np.array([1.0])), base | dict(cycle=np.array([1.0]), hold=np.array([1.0])), n)
    L = o["load"][~np.isnan(o["load"])]
    r = dict(change=k, extra_usd=o["usd"] - base["usd"], extra_kg=o["kg"] - base["kg"], load=c["load"][0], load_pct=c["load"][2], load_ok=100 * float((L >= sc.LOAD - 1e-9).mean()), stop=c["stop"][0], stop_pct=c["stop"][2], stop_typical=c["stop_typical"][0], stop_typical_pct=c["stop_typical"][2], push=c["push"][0] if "push" in c else np.nan, push_pct=c["push"][2] if "push" in c else np.nan, speed_ok=o["speed_ok"], speed_p90=o["speed_most"])
    for i, t in enumerate(C["totals_s"]):
        s, m, med, tm, _ = o["fold"][i]
        r |= {f"ok_{t}": s, f"mix_{t}": 100 * float(m.max()), f"mixj_{t}": int(m.argmax()) + 1, f"hot_{t}": 100 * med, f"time_{t}": tm}
        if o.get("stay"):
            r |= {f"stay_ok_{t}": o["stay"][i][0], f"stay_mix_{t}": 100 * float(o["stay"][i][1].max())}
        for g in (0.0, .42):
            if "light" in o:
                r |= {f"g{g}_ok_{t}": o["light"][g][i][0], f"g{g}_mix_{t}": 100 * float(o["light"][g][i][1].max())}
    return r


def setup(ex):
    Q = sc.angles(ex, [(1.0,) * 4])[(1.0,) * 4]
    return Q, sc.cycles(Q), cool_poses(), items()


def ranking():
    with exprec.run(f"study-case-{sc.JOBFILE.stem.split('_')[-1]}", question=f"Which arm does this job: {JOB['name']}?", inputs=[sc.do.BASE, sc.JOBFILE, sc.lib.FILE], settings=dict(job=JOB, changes=ARMS)) as x:
        with ProcessPoolExecutor(8) as ex:
            Q, pairs, P, (m1, m2, m) = setup(ex)
            print("tasks reached %.1f %%, outer %d | items: mean %.3f, root mean square %.3f kg, n %d | waiting poses that pass the distances: %d" % (100 * (~np.isnan(Q).any(1)).mean(), sum(~np.isnan(Q).any(1) & np.array([t[2] >= sc.OUT for t in sc.job_tasks()])), m1, np.sqrt(m2), len(m), len(P)))
            R = dict(ex.map(one, [(k, c, Q, pairs, P, (m1, m2), None, True) for k, c in ARMS.items()]))
        rows = [row(k, R[k], R["reBot"], JOB["tasks"]) for k in ARMS]
        for r in rows:
            print("%-40s $%+5.0f %+.2f kg | load %.2f kg, %3.0f %% of outer tasks carry %.1f kg | stop %.0f (%+.0f %%) | cycles within rated speed %.0f %%, speed p90 %.0f %% of rated" % (r["change"][:40], r["extra_usd"], r["extra_kg"], r["load"], r["load_ok"], sc.LOAD, r["stop"], r["stop_pct"], r["speed_ok"], r["speed_p90"]))
            for t in C["totals_s"]:
                print("      cycle %4.1f s: stations within rated %3.0f %% (waiting at the pick place %3.0f %%) | mixed work: hottest motor J%d at %3.0f %% of rated (at the pick place %3.0f %%)" % (r[f"time_{t}"], r[f"ok_{t}"], r[f"stay_ok_{t}"], r[f"mixj_{t}"], r[f"mix_{t}"], r[f"stay_mix_{t}"]) + (" | gripper 0 / 0.42 kg more: %3.0f / %3.0f %%, mixed %3.0f / %3.0f %%" % tuple(r[f"g{g}_{w}_{t}"] for w in ("ok", "mix") for g in (0.0, .42)) if f"g0.0_ok_{t}" in r else ""))
        print("cool pose:", {k: (np.degrees(o["pose"][0]).round(0).tolist(), round(100 * o["pose"][1])) for k, o in R.items() if k in ("reBot", " + ".join(BEST), " + ".join(SHOP))})
        print("per motor, mixed, % of rated:", {k: {t: (100 * R[k]["fold"][i][1]).round(0).tolist() for i, t in enumerate(C["totals_s"])} for k in ("reBot", " + ".join(BEST), " + ".join(SHOP))})
        x.table("cases", {k: np.array([r[k] for r in rows]) for k in rows[0]}, about=dict(change="the arm", load_ok="% of the outer tasks that move the full load", ok_0="% of stations (cycles repeated for ever) within rated torque; the number: cycle time in s, 0 = shortest", mix_0="use of the rated torque of the hottest motor, all cycles mixed, %", stay_ok_0="the same as ok, waiting always at the pick place"))
        A = [(k, i, C["totals_s"][j], *R[k]["fold"][j][4][i]) for k in ARMS for j in range(len(C["totals_s"])) for i in range(len(R[k]["fold"][j][4]))]
        x.table("stations", {n: np.array(v) for n, v in zip(("change", "station", "cycle_s", "j1", "j2", "j3", "j4", "j5", "j6"), zip(*A))}, about=dict(change="the arm", station="number of the cycle", cycle_s="cycle time of the job, 0 = shortest", **{f"j{j}": f"effective torque of motor {j} over its rated torque" for j in range(1, 7)}))
        x.table("rest", dict(change=np.array(list(ARMS)), **{f"q{j + 1}_deg": np.array([np.degrees(R[k]["pose"][0][j]) for k in ARMS]) for j in range(6)}, use=np.array([R[k]["pose"][1] for k in ARMS])), about=dict(change="the arm", use="largest share of the rated torque in the waiting pose"))
        x.finding("Calculated. Assumed: gripper mass, places, holding times, turn, waiting pose checked by simple distances only.")


def draws(part):
    names = ["reBot", " + ".join(SIMPLE), " + ".join(STOCK), " + ".join(BEST), " + ".join(("wrist",) + STOCK)]
    with exprec.run(f"study-case-draws-{part}", question="Does the answer for this job hold when motor values, friction and losses are wrong?", inputs=[sc.do.BASE, sc.JOBFILE, sc.lib.FILE], settings=dict(job=JOB, changes={k: ARMS[k] for k in names}, part=part, draws=sd.N, cycles=60, stop="every 5th task")) as x:
        with ProcessPoolExecutor(8) as ex:
            Q, pairs, P, (m1, m2, _) = setup(ex)
            pairs = pairs[:60]
            for i in sorted({i for k in names for i in sc.Arm(ARMS[k], Q).ids}):
                sc._add_ratio(i)
            W = {s: sc.draw(np.random.default_rng([77, s])) for s in range(part * sd.N, (part + 1) * sd.N)}
            todo = [(s, k) for s in W for k in names]
            R = dict(zip(todo, (o for _, o in ex.map(one, [(k, ARMS[k], Q, pairs, P, (m1, m2), W[s], False) for s, k in todo]))))
        rows = [dict(draw=s) | row(k, R[s, k], R[s, "reBot"], JOB["tasks"]) for k in names for s in W]
        x.table("draws", {k: np.array([r[k] for r in rows]) for k in ["change"] + [q for q in rows[0] if q != "change"]}, about=dict(change="the arm", draw="number of the draw"))
        for k in names:
            print(k, {q: round(float(np.median([r[q] for r in rows if r["change"] == k])), 1) for q in ("load", "load_ok", "stop", "ok_0", "ok_15", "mix_0", "mix_15")})


if __name__ == "__main__":
    ranking() if sys.argv[1] == "ranking" else draws(int(sys.argv[2]))
