"""Case 1 for each direction of the tool: reach, load, heat and stop, for the arm as sold, the two sets and the same with a changed gripper mount, base height and links.
Load: 90 % value over the reached places of a direction, 0.55 to 0.65 m from the base axis; for the tool pointing down 0.40 to 0.50 m, because farther out almost nothing is reached.
Heat: 200 stations a direction, both places of the station with that direction. Stop: 2 kg at the tool, only starts that both arms of a pair can make.
PYTHONPATH=robotnode/src:linkmsg/src python tools/study_dir.py heat|stop|final --job tools/study_job_bench.yaml [--seed N]"""
import sys
from concurrent.futures import ProcessPoolExecutor

import numpy as np
import study_case as ca
import study_core as sc
import study_pairs as sp
import study_reach as sr

import exprec

SEED = int(sys.argv[sys.argv.index("--seed") + 1]) if "--seed" in sys.argv else None
A, B = ca.STOCK, ("wrist",) + ca.STOCK
MOUNT = {"": {}, " | gripper 90 deg, base +0.3": dict(bend=90, base=.3), " | gripper 60 deg, base +0.3, links x 1.1": dict(bend=60, base=.3, d=dict(lu=1.1, lf=1.1)), " | links x 1.1": dict(d=dict(lu=1.1, lf=1.1))}
DIRS = ("down", "45 down", "forward")
BASE = sc.JOB["places"].get("base_m", 0.0)
NOLOAD = {"robstride_rs06": 480, "robstride_rs00": 315, "damiao_dm_j4340p_2ec_24v": 52, "damiao_dm_j4340p_2ec_48v": 100}      # rpm, library and makers' pages; robstride at 48 V


def join(names, m):
    c = sp.join(names)
    return c | {k: v for k, v in m.items() if k != "d"} | dict(d=c.get("d", {}) | m.get("d", {}))


ARMS = {n + k: join(s, m) for n, s in (("as sold", ()), ("set A", A), ("set B", B)) for k, m in MOUNT.items()}


def posed(ch, seed=SEED):
    k = sr.chain(ch)
    P, X, *_ = sr.tasks(ch.get("base", BASE), seed=seed)
    return sr.solve(k, *sr.limits(k, ch), P, X, np.random.default_rng([5, seed or 0]), turned=bool(ch.get("bend")))


def cool_poses(ch, n=60000):
    """study_case.cool_poses for any mount and base: all parts 5 cm over the table, tool within 0.45 m, simple distances between upper arm, wrist, tool and base column."""
    k = sr.chain(ch)
    g, h = np.random.default_rng(3), ch.get("base", BASE)
    lo, hi = sr.limits(k, ch)
    Q = g.uniform(lo + .05, hi - .05, (n, 6))
    Q[:, 0], Q[:, 5] = 0, 0
    Q[:, 4] *= .3
    sr.AXES = sr.axes(k)
    p, _, _, o = sr.fk(k, Q)
    pts = lambda a, b: a[:, None] + np.linspace(0, 1, 7)[None, :, None] * (b - a)[:, None]  # noqa: E731
    far = lambda X, Y: np.linalg.norm(X[:, :, None] - Y[:, None], axis=3).min((1, 2))  # noqa: E731
    P = np.concatenate([o[:, 1:5], p[:, None]], 1)                                          # joints 2 to 5, tool
    zero = np.zeros((n, 3))
    up, fo, hand, col = pts(P[:, 0], P[:, 1]), pts(P[:, 1], P[:, 2]), pts(P[:, 2], P[:, 4]), pts(zero, zero + [0, 0, .15])
    if ch.get("bend"):
        hand = np.concatenate([pts(P[:, 2], o[:, 5]), pts(o[:, 5], p)], 1)                  # the bent gripper: wrist to flange, flange to tool
    ok = (P[:, 1:, 2].min(1) > .05 - h) & (np.hypot(p[:, 0], p[:, 1]) < .45) & (far(up, hand) > .10) & (far(col, hand) > .12) & (far(col, fo) > .10)
    return Q[ok]


def pairs_of(Q, d, name, n=200):
    c, g = sc.JOB["cycle"], np.random.default_rng([sc.JOB["cycle"]["seed"], SEED or 0])
    ok = np.flatnonzero(~np.isnan(Q).any(1) & ((d == name) if name != "mixed" else True))
    return [(*g.choice(ok, 2, replace=False), np.radians(g.uniform(*c["turn_deg"])) * g.choice([-1, 1])) for _ in range(n)]


def heat(a):
    name, ch, mom = a
    Q = posed(ch)
    _, _, r, z, d = sr.tasks(BASE, seed=SEED)
    arm, P, ok = sc.Arm(ch, Q), cool_poses(ch), ~np.isnan(Q).any(1)
    out = [dict(arm=name, usd=arm.usd(), kg=arm.kg()) | sr.shares(Q, r, z, d)]
    lim = sc.SHARE * arm.peak - arm.sfr
    f = lambda q: tuple(sc.load(*sc.load_terms(arm, q, sc.JOB["accel_m_s2"]), lim))  # noqa: E731
    L, rows, st = f(Q), [], []
    for n in DIRS + ("mixed",):
        zone = ok & (d == n) & ((r >= .40) & (r <= .50) if n == "down" else r >= sc.OUT) if n != "mixed" else ok & (r >= sc.OUT)
        x = L[0][zone]
        pr = pairs_of(Q, d, n)
        E, S = ca.energies(arm, Q, pr, P, mom=mom), ca.energies(arm, Q, pr, P, mom=mom, stay=True)
        w = [ca.heat(E, arm.rated, i) for i in range(4)] + [ca.heat(S, arm.rated, i) for i in range(4)]
        v = np.array([c["speed"] / arm.speed for c in sc.cycle_terms(arm, Q, pr)])
        rows.append(dict(arm=name, direction=n, places=int(zone.sum()), load_kg=sc.pct(x, 10) if len(x) else np.nan, load_ok=100 * float((x >= sc.LOAD - 1e-9).mean()) if len(x) else np.nan, stopped_by=int(np.bincount(L[1][zone]).argmax()) if len(x) else 0,
                         **{f"cool_{t}": w[i][0] for i, t in enumerate(sc.JOB["cycle"]["totals_s"])}, **{f"stay_{t}": w[4 + i][0] for i, t in enumerate(sc.JOB["cycle"]["totals_s"])}, hot_15=100 * w[2][2], speed_ok=100 * float((v.max(1) <= 1).mean())))
        st += [(name, n, i, t, float(u)) for j, t in enumerate(sc.JOB["cycle"]["totals_s"]) for i, u in enumerate(w[j][4].max(1))]
    return out[0], rows, st, (r, z, d, L[0])


def stop(A_, K, D, peak, w0, T=1.0, h=sc.rc.H):
    """report_core.stop with a torque limit that falls in a straight line with the motor's speed: peak (1 - speed / no-load speed), in braking too (pessimistic). w0 None: the full peak torque at every speed."""
    g, V0 = A_["g"], A_["V"]
    out, cm = np.full(len(V0), np.inf), sc.cm
    p0 = np.broadcast_to(peak, V0.shape)
    lim_ = lambda v, p: p if w0 is None else p * np.clip(1 - np.abs(v) / w0, .02, 1)  # noqa: E731
    idx = np.flatnonzero((np.abs(g) <= peak).all(1))
    M, J, v, g = A_["M"][idx], A_["J"][idx], V0[idx].copy(), g[idx]
    x, far, since, p0 = np.zeros_like(v), np.zeros(len(idx)), np.zeros(len(idx)), p0[idx]
    S = h * D + h * h * K
    inverse = lambda M, f: np.linalg.inv(M + f[:, :, None] * S)  # noqa: E731
    ask = lambda x, w, g: g - (x + h * w) @ K.T - w @ D.T  # noqa: E731
    free = np.abs(ask(x, v, g)) <= lim_(v, p0)
    inv = inverse(M, free)
    for i in range(int(T / h)):
        if i % 20 == 0 and i:
            keep = (since < .06) & (far < cm.GONE)
            if not keep.all():
                out[idx] = far
                idx, M, g, J, x, v, far, since, free, inv, p0 = (a[keep] for a in (idx, M, g, J, x, v, far, since, free, inv, p0))
        if not len(idx):
            break
        lim = lim_(v, p0)
        for _ in range(4):
            side = np.sign(ask(x, v, g))
            b = h * np.where(free, -x @ K.T - v @ (D + h * K).T, side * lim - g)
            w = v + np.einsum("nij,nj->ni", inv, b)
            now = np.abs(ask(x, w, g)) <= lim
            ch = np.flatnonzero((now != free).any(1))
            if not len(ch):
                break
            free[ch] = now[ch]
            inv[ch] = inverse(M[ch], free[ch])
        v = w
        x = x + h * v
        d = np.linalg.norm(np.einsum("nij,nj->ni", J, x), axis=1)
        since = np.where(d > far + 1e-7, 0.0, since + h)
        far = np.maximum(far, d)
    out[idx] = far
    return 1e3 * np.where(out >= cm.GONE, np.inf, out)


def way(a):
    """One arm, one voltage of motor 4, one torque model."""
    name, ch, volt, model, Q = a
    arm, T = sc.Arm(ch, Q), sc.job_tasks(seed=SEED)
    X = sc.rc.starts(arm, sc.as_tasks(T), Q, 2.0)
    X["V"] = X["V"] * sc.JOB["speed_m_s"]
    w0 = np.array([NOLOAD[i.replace("24v", volt)] * 2 * np.pi / 60 for i in arm.ids])
    y = stop(X, arm.K, arm.D, sc.SHARE * arm.peak - arm.sfr, None if model == "full" else w0)
    return (name, volt, model), X["key"], y, np.abs(X["V"]) / w0, np.abs(X["V"]) / arm.speed


if __name__ == "__main__":
    W = sys.argv[1]
    if W == "stop":
        with exprec.run("study-dir-stop", question="How much shorter is the stop with 2 kg, on starts that both arms can make and with torque that falls with speed?", inputs=[sc.do.BASE, sc.JOBFILE], settings=dict(job=sc.JOB, load_kg=2.0, noload_rpm=NOLOAD, seed=SEED, line="peak x (1 - speed / no-load speed), in braking too")) as x:
            Q = posed({})
            _, _, r, z, d = sr.tasks(BASE, seed=SEED)
            C = {"as sold": {}, "set A": sp.join(A), "set B": sp.join(B)}
            todo = [(k, c, v, m, Q) for k, c in C.items() for v in ("24v", "48v") for m in ("full", "line")]
            with ProcessPoolExecutor(8) as ex:
                R = {o[0]: o[1:] for o in ex.map(way, todo)}
            rows = []
            for k in ("set A", "set B"):
                for v in ("24v", "48v"):
                    keys, _, w0, wr = R[k, v, "full"]
                    print(k, v, "starts above rated speed of a motor %.0f %%, above no-load speed %.1f %%" % (100 * (wr > 1).any(1).mean(), 100 * (w0 > 1).any(1).mean()))
                    for rule, lim in (("no-load", w0), ("rated", wr)):
                        s = R["as sold", v, "full"]
                        can = np.intersect1d(keys[(lim <= 1).all(1)], s[0][((s[2] if rule == "no-load" else s[3]) <= 1).all(1)])
                        for m in ("full", "line"):
                            a_, b_ = (sc.rc.worst(R[n, v, m][0], R[n, v, m][1], len(Q), can) for n in (k, "as sold"))
                            for n in ("all",) + DIRS:
                                t = ~np.isnan(a_) & ~np.isnan(b_) & ((d == n) | (n == "all"))
                                u, w = (np.where(np.isfinite(y[t]), y[t], 1e4) for y in (a_, b_))
                                rows.append(dict(arm=k, volt=v, starts=rule, torque=m, direction=n, tasks=int(t.sum()), sold_p90=float(np.percentile(w, 90)), arm_p90=float(np.percentile(u, 90)), sold_median=float(np.median(w)), arm_median=float(np.median(u)), sold_lost=100 * float((w >= 1e4).mean()), arm_lost=100 * float((u >= 1e4).mean())))
                                if n == "all" or (v, rule, m) == ("48v", "no-load", "line"):
                                    q = rows[-1]
                                    print("  starts below %-8s torque %-5s %-8s %4d places: 90 %% stop sold %5.0f -> %5.0f mm, median %5.0f -> %5.0f, not stopped within 1 m %.1f -> %.1f %%" % (rule, m, n, q["tasks"], q["sold_p90"], q["arm_p90"], q["sold_median"], q["arm_median"], q["sold_lost"], q["arm_lost"]))
            x.table("stops", {k: np.array([q[k] for q in rows]) for k in rows[0]}, about=dict(arm="compared with the arm as sold", volt="voltage of motor 4", starts="starts counted: no motor of either arm above its no-load or its rated speed", torque="full: peak torque at every speed; line: falls to zero at the no-load speed", sold_lost="% of places with a direction in which the tool moves more than 1 m (or the weight cannot be held)"))
        sys.exit()
    N = list(ARMS) if W == "heat" else ["as sold", "set A", "set B"] + [k for k in ARMS if "gripper" in k]
    with exprec.run(f"study-dir-{W}", question="What does each arm do in each direction of the tool?", inputs=[sc.do.BASE, sc.JOBFILE, sc.lib.FILE], settings=dict(job=sc.JOB, arms={k: ARMS[k] for k in N}, seed=SEED)) as x:
        m1, m2, _ = ca.items()
        with ProcessPoolExecutor(8) as ex:
            R = list(ex.map(heat, [(k, ARMS[k], (m1, m2)) for k in N]))
        for s, rows, _, _ in R:
            print("%-52s $%.0f %.2f kg | R6 %3.0f %% | reached: down %3.0f, 45 %3.0f, forward %3.0f, all %3.0f %% | farthest down (95 %%) %.2f m" % (s["arm"], s["usd"], s["kg"], s["R6"], s["down"], s["deg45"], s["forward"], s["all"], s["far_down_p95"]))
            for q in rows:
                print("     %-8s %4d places: load %.2f kg (motor %d), %3.0f %% carry 3 kg | stations in rated, cool pose 5/6/15/20 s: %3.0f %3.0f %3.0f %3.0f, at the place: %3.0f %3.0f %3.0f %3.0f | speed ok %3.0f" % (q["direction"], q["places"], q["load_kg"], q["stopped_by"], q["load_ok"], *(q[f"{w}_{t}"] for w in ("cool", "stay") for t in (0, 6, 15, 20)), q["speed_ok"]))
        x.table("reach", {k: np.array([o[0][k] for o in R]) for k in R[0][0]}, about=dict(arm="the arm", R6="tool-down places from 0.30 to 0.50 m that are reached, %"))
        F = [q for o in R for q in o[1]]
        x.table("directions", {k: np.array([q[k] for q in F]) for k in F[0]}, about=dict(arm="the arm", direction="direction of the tool; mixed: all", places="reached places of the zone that is counted", load_kg="nine of ten places are at least as strong", load_ok="% of these places that carry 3 kg", stopped_by="motor that most often sets the load", cool_15="% of stations within rated torque at 15 s, waiting in the cool pose", stay_15="the same, waiting at the pick place", speed_ok="% of the cycles with all motors below rated speed"))
        x.table("stations", {n: np.array(v) for n, v in zip(("arm", "direction", "station", "cycle_s", "use"), zip(*(q for o in R for q in o[2])))}, about=dict(arm="the arm", use="effective over rated torque of the hottest motor, cool pose"))
        x.finding("Calculated. Collisions are not checked; the gripper's turn is a mount that has not been drawn.")
