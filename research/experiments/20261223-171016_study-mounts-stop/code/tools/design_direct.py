"""The arm search that changes only what can be changed on the reBot now: the six motors and four link lengths. Every motor stays at its joint (another place needs a belt or a
linkage) and the links keep their walls (another wall needs a strength analysis): both are for later. The stop is the one that a review asked for.

  variables   the motor type of each of the six joints (17 types), upper arm and forearm length x 0.7 to 1.4 of the reBot B601-RS's (236, 239 mm), the wrist links joint 4-5 x 0.6 to 1.4 (104 mm)
              and joint 5-6 x 0.8 to 1.4 (60 mm); a wrist link's structure weighs in proportion to its length
  goals       load at the work distance up (moving, 2 m/s^2; 90 % of the poses, 0.3 to 0.65 m); stop way down: from 1 m/s with 2 kg, the normal position controller, the worst of six
              directions, 90 % of the poses of the work zone (tools/stop_map.py); price of the six motors down
  limits      as tools/design_task.py: 2 kg, 20 N, level reach 0.75 m; not heavier, not bending more, not less sensitive, own weight held as often as the reBot RS;
              room: two motors in a row must not touch, 5 mm between them: joint 3-4 and 4-5: (D + D') / 2 + 5, joint 5-6 (its motor stands across): D5 / 2 + H6 / 2 + 5
              (the reBot: 62 of 104 mm and 59 of 60 mm). Motor sizes: the makers' pages
NSGA-II as tools/design_six.py: 96 arms, 80 rounds, three seeds, round 1 random in the ranges. An arm that breaks a limit gets no stop (its rank is by the limits alone).
The last groups are measured again with finer poses; the pick is by equal weights. Motor data: the makers' (2026-12-22).
PYTHONPATH=robotnode/src:linkmsg/src python tools/design_direct.py [seeds] [rounds]  ->  docs/design-validation/design_direct.json"""
import json
import sys
import time
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
import contact_design as cd  # noqa: E402
import design_optimize as do  # noqa: E402
import design_task as dt  # noqa: E402
import stop_map as sp  # noqa: E402
import stop_minimal as sm  # noqa: E402

M6, AT = [f"m{i}" for i in range(1, 7)], dict(elbow_at="elbow", wrist_at="joints", tu=1.0, tf=1.0)
CONT = {k: do.CONT[k] for k in ("lu", "lf")} | dict(la=(.6, 1.4), lb=(.8, 1.4))
SIZE = {"cubemars_ak10_9_v3_kv60": (98, 61.7), "cubemars_ak45_10_v3_kv75": (53, 45.2), "cubemars_ak60_6_v3_kv80": (79, 43), "cubemars_ak70_10_kv100": (89, 50.3), "cubemars_ak70_9_v3_kv60": (89, 49),
        "cubemars_ak80_8_kv60": (98, 43.9), "cubemars_ak80_9_v3_kv100": (98, 38.5), "cubemars_ake60_8_kv80": (69, 25), "cubemars_ake80_8_kv30": (87, 32), "robstride_rs00": (57, 51), "robstride_rs06": (88, 49),
        "damiao_dm_j4310_2ec": (57, 46), "damiao_dm_j4340_2ec": (57, 53.3), "damiao_dm_j4340p_2ec_24v": (57, 56.5), "damiao_dm_j8009p_2ec": (98, 61.7), "myactuator_rmd_x6_6": (76, 38), "myactuator_rmd_x8_9": (98, 51)}
GAP, LEN = 5.0, dict(lu=236.0, lf=239.3, la=104.0, lb=60.3)                      # mm: the distances between the joints on the reBot
_urdf, _lumps, _bend = do.urdf, do.lumps, do.bend


def lumps(d):
    out = _lumps(d)
    for link, f in (("link4", d.get("la", 1.0)), ("link5", d.get("lb", 1.0))):
        (m, c, I), *rest = out[link]
        out[link] = [(m * f, c * f, I * f)] + [(m_, np.asarray(c_) * f, I_) for m_, c_, I_ in rest]
    return out


def urdf(d, path):
    import xml.etree.ElementTree as ET
    p = _urdf(d, path)
    t = ET.parse(path)
    for n, f in (("joint5", d.get("la", 1.0)), ("joint6", d.get("lb", 1.0))):
        o = next(j for j in t.getroot().findall("joint") if j.get("name") == n).find("origin")
        o.set("xyz", " ".join(repr(float(v) * f) for v in o.get("xyz").split()))
    t.write(path)
    return p


def bend(d):
    """do.bend with the wrist's length in the part beyond the forearm."""
    L0, a0 = (.236, .228), .28
    f = lambda a, lu, lf, tu, tf: ((a + lf) ** 3 - a ** 3) / tf + ((a + lf + lu) ** 3 - (a + lf) ** 3) / tu  # noqa: E731
    a = a0 + 1e-3 * (LEN["la"] * (d.get("la", 1.0) - 1) + LEN["lb"] * (d.get("lb", 1.0) - 1))
    return f(a, L0[0] * d["lu"], L0[1] * d["lf"], d["tu"], d["tf"]) / f(a0, *L0, 1, 1)


do.lumps, do.urdf, do.bend = lumps, urdf, bend


def shortest(d):
    """mm: the least distance between the joints for the motors' room: forearm, joint 4-5, joint 5-6."""
    D = {i: SIZE[d[f"m{i}"]] for i in range(1, 7)}
    return dict(lf=(D[3][0] + D[4][0]) / 2 + GAP, la=(D[4][0] + D[5][0]) / 2 + GAP, lb=D[5][0] / 2 + D[6][1] / 2 + GAP)


def room(d):
    return sum(max(0.0, m / (LEN[k] * d.get(k, 1.0)) - 1) for k, m in shortest(d).items() if m > LEN[k] * d.get(k, 1.0) + .5)


def broken(r, lim):
    return dt.score(r, lim)[0] + r["room"]
KEYS = ("load_kg", "stop2_mm", "stop0_mm", "price", "reach_level_m", "push_easy_n", "push_hard_n", "arm_kg", "bend", "force_n", "own_weight_rated_pct", "stop_mm")
REBOT = dict(zip(M6, ["robstride_rs06"] * 3 + ["robstride_rs00"] * 3)) | AT | dict(lu=1.0, lf=1.0, la=1.0, lb=1.0)


def hold(d, n, loads=(2.0,), T=.4, h=5e-4, seed=1):
    """90 % of the poses stop within this way (mm), for each load: tools/stop_minimal.six, all poses and directions at once."""
    from robotnode.design_tests import even_poses
    from robotnode.drive_arch import tip_qdd
    kin, v = cd.model(d), do.drives(d)
    jr, pk = np.array([x["jref"] for x in v]), np.array([x["peak"] for x in v])
    A = []
    for q in even_poses(kin, n, seed):
        J6, t = kin.jacobian(q), kin.tip_pose(q)[0]
        if not .3 <= np.hypot(t[0], t[1]) <= .65:
            continue
        J = J6[:3]
        V = [dq if np.abs(dq := tip_qdd(J6, e)).max() <= sp.QD_MAX and np.linalg.norm(J @ dq - e) < 1e-3 else None for e in sp.dirs(t).values()]
        if any(x is not None for x in V):
            A.append((kin.mass_matrix(q) + np.diag(jr), kin.inverse_dynamics(q, np.zeros(6), np.zeros(6)), J, np.array([np.zeros(6) if x is None else x for x in V])))
    M, g, J, V0 = (np.array(x) for x in zip(*A))
    out = []
    for m in loads:
        Mi = np.linalg.inv(M + m * np.einsum("pki,pkj->pij", J, J))
        G, x, v_, far = (g + m * sp.G0 * J[:, 2])[:, None], np.zeros_like(V0), V0.copy(), np.zeros(V0.shape[:2])
        for i in range(int(T / h)):
            v_ = v_ + h * (np.clip(-sm.KP * x - sm.KD * v_ + G, -pk, pk) - G) @ Mi
            x = x + h * v_
            if i % 4 == 3:
                far = np.maximum(far, np.sum((x @ J.transpose(0, 2, 1)) ** 2, 2))
        out.append(float(np.percentile(1e3 * np.sqrt(far.max(1)), 90)))
    return out


def score(r, lim):
    v = broken(r, lim)
    return (v, [-r["load_kg"], r["stop2_mm"], r["price"]]) if v == 0 else (v, [0.0, 1e3, 1e4])


def evaluate(a):
    d, lim, n, m, k = a
    r = dt.evaluate(d, n, m)
    r["room"] = room(d)
    r["stop2_mm"] = r["stop0_mm"] = None
    if lim is None or broken(r, lim) == 0:
        r["stop2_mm"], r["stop0_mm"] = hold(d, k, (2.0, 0.0)) if k >= 1500 else (hold(d, k)[0], None)
    return r


def random_design(rng):
    return {**{k: str(rng.choice(do.IDS)) for k in M6}, **AT, **{k: float(rng.uniform(*b)) for k, b in CONT.items()}}


def child(a, b, rng):
    c = {k: (a if rng.random() < .5 else b)[k] for k in a}
    for k, (lo, hi) in CONT.items():
        if rng.random() < .5:
            w = rng.random()
            c[k] = w * a[k] + (1 - w) * b[k]
        if rng.random() < .3:
            c[k] += rng.normal(0, .12 * (hi - lo))
        c[k] = float(np.clip(c[k], lo, hi))
    for k in M6:
        if rng.random() < .1:
            c[k] = do.IDS[int(np.clip(do.IDS.index(c[k]) + rng.integers(-2, 3), 0, len(do.IDS) - 1))] if rng.random() < .7 else str(rng.choice(do.IDS))
    return c


def search(seed, ex, lim, POP, GEN, n=300, m=1000, k=600):
    rng = np.random.default_rng(seed)
    ev = lambda D: list(ex.map(evaluate, [(d, lim, n, m, k) for d in D], chunksize=2))  # noqa: E731
    D = [random_design(rng) for _ in range(POP)]
    H = list(zip(D, ev(D)))
    S = [score(r, lim) for _, r in H]
    pop, groups = list(range(POP)), [list(range(POP))]
    for g in range(1, GEN):
        rank, crowd = do.fronts([S[i] for i in pop])
        pick = lambda: H[pop[min(rng.integers(0, POP, 2), key=lambda i: (rank[i], -crowd[i]))]][0]  # noqa: E731
        kids, b = [child(pick(), pick(), rng) for _ in range(POP)], len(H)
        H += list(zip(kids, ev(kids)))
        S += [score(r, lim) for _, r in H[b:]]
        A = pop + list(range(b, b + POP))
        rank, crowd = do.fronts([S[i] for i in A])
        pop = [A[i] for i in sorted(range(len(A)), key=lambda i: (rank[i], -crowd[i]))[:POP]]
        groups.append(pop)
        if g % 20 == 0 or g == GEN - 1:
            ok = [i for i in pop if S[i][0] == 0]
            print("seed", seed, "round", g + 1, "allowed", len(ok), "best load", round(-min((S[i][1][0] for i in ok), default=0), 2), "stop", round(min((S[i][1][1] for i in ok), default=0), 1), "price", round(min((S[i][1][2] for i in ok), default=0)), round(time.time() - T0), "s", flush=True)
    return H, S, groups


if __name__ == "__main__":
    seeds, GEN, POP, T0 = int(sys.argv[1]) if len(sys.argv) > 1 else 3, int(sys.argv[2]) if len(sys.argv) > 2 else 80, 96, time.time()
    W = {"equal": (1, 1, 1), "load first": (3, 1, 1), "stop first": (1, 3, 1), "price first": (1, 1, 3)}
    with ProcessPoolExecutor(28) as ex:
        lims = lambda b: dict(kg=b["arm_kg"] + 1e-6, push=b["push_hard_n"] + 1e-6, own=b["own_weight_rated_pct"] - 1e-6)  # noqa: E731
        b0 = evaluate((REBOT, None, 300, 1000, 600))
        print("reBot RS, search poses", {k: round(b0[k], 2) for k in KEYS if b0[k] is not None}, round(time.time() - T0, 1), "s", flush=True)
        runs, last, hist = [], {}, []
        for s in range(seeds):
            H, S, G = search(s, ex, lims(b0), POP, GEN)
            for i in G[-1]:
                if S[i][0] == 0:
                    last[json.dumps(H[i][0], sort_keys=True)] = H[i][0]
            used = sorted({i for g in (0, 4, 19, GEN - 1) if g < GEN for i in G[g]})
            runs.append(dict(groups={str(g + 1): G[g] for g in (0, 4, 19, GEN - 1) if g < GEN}, arms={i: dict(allowed=S[i][0] == 0, load=H[i][1]["load_kg"], stop=H[i][1]["stop2_mm"], price=H[i][1]["price"]) for i in used}))
        D = list(last.values())
        E = list(ex.map(evaluate, [(d, None, 1200, 4000, 3000) for d in [REBOT, *D]]))
    b, E = E[0], E[1:]
    lim = lims(b)
    ok = [i for i in range(len(D)) if broken(E[i], lim) == 0]
    f = lambda r, w: float(np.array(w) / sum(w) @ np.array([-r["load_kg"] / b["load_kg"], r["stop2_mm"] / b["stop2_mm"], r["price"] / b["price"]]))  # noqa: E731
    pick = {n: min(ok, key=lambda i: f(E[i], w)) for n, w in W.items()}
    print("measured again", len(D), "allowed", len(ok), round(time.time() - T0), "s")
    show = lambda r: {k: round(r[k], 2) for k in KEYS}  # noqa: E731
    print("reBot RS", show(b))
    for n, i in pick.items():
        print(n, show(E[i]), {k: (v.split("_", 1)[1] if isinstance(v, str) else round(v, 3)) for k, v in D[i].items() if k not in AT})
    (do.OUT / "design_direct.json").write_text(json.dumps(dict(evaluated=seeds * GEN * POP, measured=len(D), passed=len(ok), limits=lim, rebot={k: b[k] for k in KEYS}, runs=runs,
        chosen={n: dict(design=D[i], **{k: E[i][k] for k in KEYS}) for n, i in pick.items()}, good=[dict(design=D[i], **{k: E[i][k] for k in KEYS}) for i in ok]), indent=1), newline="\n")
