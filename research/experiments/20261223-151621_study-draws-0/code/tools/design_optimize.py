"""Search for the best arm: motor types, motor places, link lengths and link wall thickness (mass), scored by the design tests in simulation.

    PYTHONPATH=robotnode/src:linkmsg/src python tools/design_optimize.py      (writes docs/design-validation/optimize.json and the designs' URDFs)

The arm: the reBot B601-RS. A design x = (shoulder motor J1-J2, elbow motor J3, wrist motor J4-J6: any geared motor of robotnode/actuator_library.yaml;
J3's motor at the elbow or at the shoulder; the wrist's motors at their joints or at the elbow; upper arm and forearm length x 0.7-1.4; their wall thickness
x 0.5-2). Goals: payload up, reach up, stopping path down. Limits: the arm bends no more than today's under a load, holds its own weight within the rated
torque in at least as many poses as today's. NSGA-II (Deb 2002) against random search with the same number of simulations.

Assumed: a link's mass goes with its length and wall, its bending stiffness with its wall (a tube of the same outer shape); a moved motor's belt weighs 0.05 kg,
adds 0.1 N m of friction and loses 5 %.
"""
import json
import os
import sys
import tempfile
import xml.etree.ElementTree as ET
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
BASE = ROOT / "examples/rebot_b601_rs/model/rebot_b601_rs.urdf"
JOINTS, TIP = [f"joint{i}" for i in range(1, 7)], "gripper_end"
OUT = ROOT / "docs/design-validation"


def catalogue():
    from robotnode import actuator_library as lib

    out = {}
    for m in lib.catalog():
        p = lib.preset(m["id"], None, None)
        if m["kind"] == "stepper" or p["ratio"] <= 1 or not p["mass"] or m["id"].endswith(("48v", "j8009_2ec")):   # (steppers need a gearbox; doubles)
            continue
        out[m["id"]] = dict(name=m["name"], N=p["ratio"], eta=p["efficiency"], jref=p["armature"], fr=p["friction"], rated=float(m["rated_torque"]),
                            peak=float(m["peak_torque"]), m=p["mass"])
    return out


CAT = catalogue()
IDS = sorted(CAT, key=lambda k: CAT[k]["peak"])
BUILT = dict(shoulder="robstride_rs06", elbow="robstride_rs06", wrist="robstride_rs00", elbow_at="elbow", wrist_at="joints", lu=1.0, lf=1.0, tu=1.0, tf=1.0)
MB = {2: .621, 3: .621, 4: .31, 5: .31, 6: .31}                       # the motors in the URDF's link masses
PM = {2: (0.0, 0.0, -0.03), 3: (-.236, 0.0, -.03), 4: (.228, -.0727, -.03), 5: (.087, -.048, -.03), 6: (.0365, 0.0, .048)}   # and where, on the link before


def motor(d, j):
    """The motor type of joint j (1-6): its own (m1 .. m6, tools/design_six.py) or its group's (shoulder: 1-2, elbow: 3, wrist: 4-6)."""
    return d.get(f"m{j}") or d["shoulder" if j <= 2 else "elbow" if j == 3 else "wrist"]


def rod(m, L, r=.03):
    return np.diag([m * r * r, m * (L * L / 12 + r * r / 2), m * (L * L / 12 + r * r / 2)])


def lumps(d):
    """Per link: [(mass, centre, own inertia)]: the structure and what hangs on it."""
    cyl = lambda m: np.diag([m * .0012] * 3)  # noqa: E731
    root = ET.parse(BASE).getroot()
    L = {}
    for k, link in ((2, "link2"), (3, "link3"), (4, "link4"), (5, "link5")):
        i = next(x for x in root.findall("link") if x.get("name") == link).find("inertial")
        M, c = float(i.find("mass").get("value")), np.array([float(v) for v in i.find("origin").get("xyz").split()])
        mots = {2: [2, 3], 3: [4], 4: [5], 5: [6]}[k]
        ms = M - sum(MB[j] for j in mots)
        cs = (M * c - sum(MB[j] * np.array(PM[j]) for j in mots)) / ms
        L[link] = [ms, cs]
    s, t = {"link2": d["lu"], "link3": d["lf"]}, {"link2": d["tu"], "link3": d["tf"]}
    out = {}
    for link, (ms, cs) in L.items():
        f = s.get(link, 1.0)
        m = ms * f * t.get(link, 1.0)
        out[link] = [(m, cs * [f, 1, 1], rod(m, .232 * f if link in s else .08))]
    m = {j: CAT[motor(d, j)]["m"] for j in range(2, 7)}
    out["link2"].append((m[2], np.array(PM[2]), cyl(m[2])))
    if d["elbow_at"] == "elbow":
        out["link2"].append((m[3], np.array(PM[3]) * [d["lu"], 1, 1], cyl(m[3])))
    else:
        out["link2"] += [(m[3], np.array(PM[2]), cyl(m[3])), (.05, np.array([-.118 * d["lu"], 0, -.03]), rod(.05, .23))]
    if d["wrist_at"] == "joints":
        for j, link in ((4, "link3"), (5, "link4"), (6, "link5")):
            out[link].append((m[j], np.array(PM[j]) * [d["lf"] if j == 4 else 1, 1, 1], cyl(m[j])))
    else:
        for j in (4, 5, 6):
            out["link3"] += [(m[j], np.array([0, -.04, -.03]), cyl(m[j])), (.05, np.array([.114 * d["lf"], -.04, -.03]), rod(.05, .23))]
    return out


def urdf(d, path):
    """The design as a URDF."""
    tree = ET.parse(BASE)
    root = tree.getroot()
    for l in root.findall("link"):
        if l.get("name") in (LU := lumps(d)):
            P = LU[l.get("name")]
            M = sum(p[0] for p in P)
            c = sum(p[0] * p[1] for p in P) / M
            I = sum(p[2] + p[0] * ((q := p[1] - c) @ q * np.eye(3) - np.outer(q, q)) for p in P)
            i = l.find("inertial")
            i.find("mass").set("value", repr(float(M)))
            i.find("origin").set("xyz", " ".join(map(repr, map(float, c))))
            i.find("origin").set("rpy", "0 0 0")
            for k, (a, b) in dict(ixx=(0, 0), ixy=(0, 1), ixz=(0, 2), iyy=(1, 1), iyz=(1, 2), izz=(2, 2)).items():
                i.find("inertia").set(k, repr(float(I[a, b])))
    for name, f in (("joint3", d["lu"]), ("joint4", d["lf"])):
        o = next(j for j in root.findall("joint") if j.get("name") == name).find("origin")
        x = [float(v) for v in o.get("xyz").split()]
        o.set("xyz", f"{x[0] * f!r} {x[1]} {x[2]}")
    tree.write(path)
    return path


def drives(d):
    """Per joint: the drive's values at the joint, a belt's cost taken off where the motor has moved."""
    out = []
    for j in range(1, 7):
        v = dict(CAT[motor(d, j)])
        if (j == 3 and d["elbow_at"] == "shoulder") or (j >= 4 and d["wrist_at"] == "elbow"):
            v["fr"] += .1
            for k in ("rated", "peak", "eta"):
                v[k] *= .95
        out.append(v)
    return out


def bend(d, a=.28, L0=(.236, .228)):
    """How much the arm bends at the tool under a load there, stretched out, against today's arm (= 1): two tubes, stiffness with the wall."""
    f = lambda lu, lf, tu, tf: ((a + lf) ** 3 - a ** 3) / tf + ((a + lf + lu) ** 3 - (a + lf) ** 3) / tu  # noqa: E731
    return f(L0[0] * d["lu"], L0[1] * d["lf"], d["tu"], d["tf"]) / f(*L0, 1, 1)


def evaluate(d, n=120, seed=1):
    from robotnode.control.kinematics import Kinematics
    from robotnode.design_tests import design_metrics
    from robotnode.drive_arch import backdrive_torque

    fd, p = tempfile.mkstemp(suffix=".urdf", dir="/dev/shm" if os.path.isdir("/dev/shm") else None)
    os.close(fd)
    try:
        kin = Kinematics(urdf(d, p), JOINTS, TIP)
    finally:
        os.unlink(p)
    v = drives(d)
    col = lambda k: np.array([x[k] for x in v], float)  # noqa: E731
    r = design_metrics(kin, col("jref"), col("peak"), col("rated"), backdrive_torque(col("fr"), col("N"), col("eta"), .02), n=n, seed=seed)
    r["bend"] = bend(d)
    r["arm_kg"] = float(sum(p[0] for q in lumps(d).values() for p in q) + CAT[motor(d, 1)]["m"])
    return r


KEYS = ("payload_kg", "reach_level_m", "stop_mm")


def score(r, lim):
    """(violation, [three goals, less is better])"""
    if r["stop_mm"] is None or r["payload_kg"] <= 0:
        return 10.0, [0.0, 0.0, 1e3]
    viol = max(0, r["bend"] - 1.0001) + max(0, lim["own"] - r["own_weight_rated_pct"]) / 100
    viol += max(0, r["arm_kg"] / lim["kg"] - 1) + max(0, r["push_hard_n"] / lim["push"] - 1)
    return viol, [-r["payload_kg"], -r["reach_level_m"], r["stop_mm"]]


CONT = {"lu": (.7, 1.4), "lf": (.7, 1.4), "tu": (.5, 2.0), "tf": (.5, 2.0)}


def random_design(rng):
    return dict(shoulder=str(rng.choice(IDS)), elbow=str(rng.choice(IDS)), wrist=str(rng.choice(IDS)), elbow_at=str(rng.choice(["elbow", "shoulder"])),
                wrist_at=str(rng.choice(["joints", "elbow"])), **{k: float(rng.uniform(*b)) for k, b in CONT.items()})


def child(a, b, rng):
    c = {k: (a if rng.random() < .5 else b)[k] for k in a}
    for k, (lo, hi) in CONT.items():
        if rng.random() < .5:
            w = rng.random()
            c[k] = w * a[k] + (1 - w) * b[k]
        if rng.random() < .3:
            c[k] += rng.normal(0, .12 * (hi - lo))
        c[k] = float(np.clip(c[k], lo, hi))
    for k in ("shoulder", "elbow", "wrist"):
        if rng.random() < .2:                                   # the next motor up or down in torque, now and then any
            c[k] = IDS[int(np.clip(IDS.index(c[k]) + rng.integers(-2, 3), 0, len(IDS) - 1))] if rng.random() < .7 else str(rng.choice(IDS))
    for k, o in (("elbow_at", ("elbow", "shoulder")), ("wrist_at", ("joints", "elbow"))):
        if rng.random() < .1:
            c[k] = o[1 - o.index(c[k])]
    return c


def dominates(p, q):
    if p[0] != q[0] and (p[0] > 0 or q[0] > 0):
        return p[0] < q[0]
    return all(a <= b for a, b in zip(p[1], q[1])) and any(a < b for a, b in zip(p[1], q[1]))


def fronts(S):
    n = len(S)
    dom = np.array([[dominates(S[i], S[j]) for j in range(n)] for i in range(n)])
    cnt, rank, r = dom.sum(0), np.full(n, -1), 0
    while (rank < 0).any():
        f = np.where((cnt == 0) & (rank < 0))[0]
        rank[f] = r
        cnt = cnt - dom[f].sum(0)
        r += 1
    F = np.array([s[1] for s in S], float)
    crowd = np.zeros(n)
    for r in range(rank.max() + 1):
        f = np.where(rank == r)[0]
        for k in range(F.shape[1]):
            o = f[np.argsort(F[f, k])]
            span = np.ptp(F[f, k]) or 1
            crowd[o[0]] = crowd[o[-1]] = np.inf
            crowd[o[1:-1]] += (F[o[2:], k] - F[o[:-2], k]) / span
    return rank, crowd


def hypervolume(S, ref, n=40000):
    """The share of the box between today's arm's worst case `ref` and `ideal` that the feasible designs dominate (Monte Carlo, fixed points)."""
    lo, hi = np.array(ref[0]), np.array(ref[1])
    U = lo + (hi - lo) * np.random.default_rng(9).random((n, 3))
    hit = np.zeros(n, bool)
    for v, f in S:
        if v == 0:
            hit |= np.all(U >= np.array(f), axis=1)
    return float(hit.mean())


if __name__ == "__main__":
    # "free": the goals and the stiffness only, first tried: it wins with bigger motors (a heavier arm, harder to push by hand). The default also asks for an arm
    # no heavier and no harder to push by hand than today's.
    FREE = len(sys.argv) > 1 and sys.argv[1] == "free"
    base = evaluate(BUILT, 300)
    print("as built:", {k: round(v, 3) for k, v in base.items()})
    POP, GEN = 96, 40
    ref = ([-8.0, -1.0, 5.0], [0.0, -.5, 80.0])
    log = {}
    with ProcessPoolExecutor(min(28, os.cpu_count())) as ex:
        base120 = evaluate(BUILT)
        lim = dict(own=base120["own_weight_rated_pct"] - 1e-6, kg=99.0 if FREE else base120["arm_kg"] + 1e-6, push=1e3 if FREE else base120["push_hard_n"] + 1e-6)
        for method in ("nsga2", "random"):
            rng = np.random.default_rng(0)
            pop = [random_design(rng) for _ in range(POP)]
            res = list(ex.map(evaluate, pop, chunksize=4))
            hist = [(d, r, 0) for d, r in zip(pop, res)]
            hv = [[POP, hypervolume([score(r, lim) for _, r, _ in hist], ref)]]
            for g in range(1, GEN):
                if method == "random":
                    kids = [random_design(rng) for _ in range(POP)]
                else:
                    S = [score(r, lim) for r in res]
                    rank, crowd = fronts(S)
                    pick = lambda: min(rng.integers(0, POP, 2), key=lambda i: (rank[i], -crowd[i]))  # noqa: E731
                    kids = [child(pop[pick()], pop[pick()], rng) for _ in range(POP)]
                kr = list(ex.map(evaluate, kids, chunksize=4))
                hist += [(d, r, g) for d, r in zip(kids, kr)]
                if method == "nsga2":
                    A, R = pop + kids, res + kr
                    rank, crowd = fronts([score(r, lim) for r in R])
                    keep = sorted(range(len(A)), key=lambda i: (rank[i], -crowd[i]))[:POP]
                    pop, res = [A[i] for i in keep], [R[i] for i in keep]
                hv.append([len(hist), hypervolume([score(r, lim) for _, r, _ in hist], ref)])
            log[method] = dict(hv=hv, hist=hist)
            print(method, "simulated designs", len(hist), "hypervolume", round(hv[0][1], 3), "->", round(hv[-1][1], 3), flush=True)
        H = log["nsga2"]["hist"]
        S = [score(r, lim) for _, r, _ in H]
        ok = [i for i, s in enumerate(S) if s[0] == 0]
        front = [i for i in ok if not any(dominates(S[j], S[i]) for j in ok)]
        # designs at least as good as today's on all three, and three to look at
        b = score(base120, lim)[1]
        better = [i for i in front if all(x <= y for x, y in zip(S[i][1], b))]
        near = [i for i in front if H[i][1]["reach_level_m"] >= base120["reach_level_m"]]
        norm = lambda i: sum((x - y) / abs(y) for x, y in zip(S[i][1], b))  # noqa: E731
        chosen = {"balanced": min(better, key=norm), "payload": min(near, key=lambda i: S[i][1][0]), "reach": min((i for i in front if H[i][1]["payload_kg"] >= base120["payload_kg"] and H[i][1]["stop_mm"] <= base120["stop_mm"]), key=lambda i: S[i][1][1])}
        final = {k: dict(design=H[i][0], **{m: v for m, v in evaluate(H[i][0], 300).items()}) for k, i in chosen.items()}
    slim = lambda d, r, g: dict(g=g, ok=score(r, lim)[0] == 0, **{k: None if r[k] is None else round(r[k], 4) for k in KEYS + ("arm_kg", "bend", "tip_mass_kg", "push_hard_n")}, d={k: (round(v, 3) if isinstance(v, float) else v) for k, v in d.items()})  # noqa: E731
    json.dump(dict(base=base, base_design=BUILT, limits=dict(bend=1, **lim), motors={k: CAT[k] for k in IDS}, hv={m: log[m]["hv"] for m in log}, designs=[slim(*h) for h in H],
                   random=[slim(*h) for h in log["random"]["hist"]], front=front, better_than_today=len(better), chosen=final), open(OUT / ("optimize_free.json" if FREE else "optimize.json"), "w"))
    print("front", len(front), "better than today on all three:", len(better))
    for k, v in final.items():
        print(k, {a: (round(b, 3) if isinstance(b, float) else b) for a, b in v.items()})
