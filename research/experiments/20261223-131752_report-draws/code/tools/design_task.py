"""The arm search with a job and a budget: the design must move a workpiece and press on it over the work zone, and its motors cost money.

  variables    x as in design_optimize.py: motors (shoulder x2, elbow, wrist x3) from the catalogue, their places, link lengths and walls
  goals        P_w (load at the work distance) up, stop path down, price of the six motors down
  limits       job: P_w >= 2 kg over 0.3-0.65 m, F_w >= 20 N pushed up, outward or sideways over the same zone (peak torque: short time; down is easier, the weight helps), level reach >= 0.75 m
               body: weight, bending, sensed force (back-drivability) and own-weight holding not worse than today's arm
               budget: checked on the front, price being a goal
  weights      the front has no best arm: argmin of sum w_i f_i / f_i(today) picks one for given weights
P_w, F_w: at 90 % of the poses in the zone. NSGA-II as in design_optimize.py, three seeds.
PRICES (robotnode/actuator_library.yaml): the lowest single-piece USD price that web searches of 2026-12-22 showed (shops differ by up to 2x; driver, tax and shipping may be left out).
PYTHONPATH=robotnode/src:linkmsg/src python tools/design_task.py  ->  docs/design-validation/design_task.json"""
import json
import os
import sys
import tempfile
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
import design_optimize as do  # noqa: E402

from robotnode import actuator_library as lib  # noqa: E402

PRICE = {k: (m["price_usd"], m["price_source"]) for k, m in lib.motors().items() if m.get("price_usd")}
JOB = dict(load=2.0, force=20.0, zone=(.3, .65), far=.55, reach=.75)
do.IDS = [i for i in do.IDS if i in PRICE]                         # (AK40-10: no price found, left out)
price = lambda d: sum(PRICE[do.motor(d, j)][0] for j in range(1, 7))  # noqa: E731


def job(d, n=400, seed=3):
    from robotnode import drive_arch as da
    from robotnode.control.kinematics import Kinematics
    from robotnode.design_tests import even_poses

    fd, p = tempfile.mkstemp(suffix=".urdf", dir="/dev/shm" if os.path.isdir("/dev/shm") else None)
    os.close(fd)
    try:
        kin = Kinematics(do.urdf(d, p), do.JOINTS, do.TIP)
    finally:
        os.unlink(p)
    v = do.drives(d)
    jr, pk = (np.array([x[k] for x in v], float) for k in ("jref", "peak"))
    load, force, far, z = [], [], [], np.zeros(6)
    for q in even_poses(kin, n, seed):
        t = kin.tip_pose(q)[0]
        r = float(np.hypot(t[0], t[1]))
        if not JOB["zone"][0] <= r <= JOB["zone"][1]:
            continue
        load.append(da.dyn_payload(kin, q, jr, np.array([0, 0, 1.0]), 2.0, pk))
        far.append(r >= JOB["far"])
        g, J = kin.inverse_dynamics(q, z, z), kin.jacobian(q)[:3]
        o = np.array([t[0], t[1], 0]) / r
        force.append(min(da.push_capacity(g, J.T @ u, pk, s) for u, s in ((np.array([0, 0, 1.0]), -1.0), (o, 1.0), (np.array([-o[1], o[0], 0]), 1.0), (np.array([-o[1], o[0], 0]), -1.0))))
    load, far = np.array(load), np.array(far)
    return dict(load_kg=float(min(np.percentile(load, 10), np.percentile(load[far], 10) if far.sum() > 5 else 0)), force_n=float(np.percentile(force, 10)))


def evaluate(d, n=120, m=400):
    return {**do.evaluate(d, n), **job(d, m), "price": price(d)}


def score(r, lim):
    if r["stop_mm"] is None or r["payload_kg"] <= 0:
        return 10.0, [0.0, 1e3, 1e4]
    up, dn = lambda v, b: max(0, 1 - v / b), lambda v, b: max(0, v / b - 1)  # noqa: E731
    viol = up(r["load_kg"], JOB["load"]) + up(r["force_n"], JOB["force"]) + up(r["reach_level_m"], JOB["reach"])
    viol += dn(r["arm_kg"], lim["kg"]) + dn(r["bend"], 1.0001) + dn(r["push_hard_n"], lim["push"]) + max(0, lim["own"] - r["own_weight_rated_pct"]) / 100
    return viol, [-r["load_kg"], r["stop_mm"], r["price"]]


def search(seed, ex, lim, POP=96, GEN=60):
    rng = np.random.default_rng(seed)
    pop = [do.random_design(rng) for _ in range(POP)]
    res = list(ex.map(evaluate, pop, chunksize=4))
    hist = list(zip(pop, res))
    for _ in range(1, GEN):
        rank, crowd = do.fronts([score(r, lim) for r in res])
        pick = lambda: min(rng.integers(0, POP, 2), key=lambda i: (rank[i], -crowd[i]))  # noqa: E731
        kids = [do.child(pop[pick()], pop[pick()], rng) for _ in range(POP)]
        kr = list(ex.map(evaluate, kids, chunksize=4))
        hist += list(zip(kids, kr))
        A, R = pop + kids, res + kr
        rank, crowd = do.fronts([score(r, lim) for r in R])
        keep = sorted(range(len(A)), key=lambda i: (rank[i], -crowd[i]))[:POP]
        pop, res = [A[i] for i in keep], [R[i] for i in keep]
    return hist


if __name__ == "__main__":
    b = evaluate(do.BUILT)
    lim = dict(kg=b["arm_kg"] + 1e-6, push=b["push_hard_n"] + 1e-6, own=b["own_weight_rated_pct"] - 1e-6)
    print("today", {k: round(v, 2) for k, v in b.items()}, "violation", score(b, lim)[0])
    old = json.load(open(do.OUT / "optimize.json"))["chosen"]["balanced"]["design"]
    print("new arm of the first search", {k: round(v, 2) for k, v in evaluate(old).items()})
    with ProcessPoolExecutor(min(28, os.cpu_count())) as ex:
        runs = [search(s, ex, lim) for s in (0, 1, 2)]
        H = [h for r in runs for h in r]
        S = [score(r, lim) for _, r in H]
        ok = [i for i, s in enumerate(S) if s[0] == 0]
        front = [i for i in ok if not any(do.dominates(S[j], S[i]) for j in ok)]
        f0 = np.array(score(b, lim)[1])
        W = {"equal": (1, 1, 1), "load first": (3, 1, 1), "stop first": (1, 3, 1), "price first": (1, 1, 3)}
        pickw = lambda I, w: min(I, key=lambda i: float(np.array(w) / sum(w) @ (np.array(S[i][1]) / np.abs(f0))))  # noqa: E731
        ch = {n: pickw(front, w) for n, w in W.items()}
        per = [[pickw([i for i in ok if i // len(runs[0]) == k], w) for w in W.values()] for k in range(3)]
        big = {n: r for n, r in zip(["today", "first search"] + list(ch), ex.map(evaluate, [do.BUILT, old] + [H[i][0] for i in ch.values()], [1200] * 6, [3000] * 6))}
    print("designs", len(H), "allowed", len(ok), "front", len(front))
    for k in range(3):
        print("seed", k, [tuple(np.round(S[i][1], 2)) for i in per[k]])
    for n, r in big.items():
        print(n, {k: round(r[k], 3) for k in ("load_kg", "force_n", "stop_mm", "price", "reach_level_m", "arm_kg", "push_hard_n", "bend")}, H[ch[n]][0] if n in ch else "")
    caps = {c: (lambda I: dict(best_load=max((-S[i][1][0] for i in I), default=None), best_stop=min((S[i][1][1] for i in I), default=None), n=len(I)))([i for i in ok if S[i][1][2] <= c]) for c in (900, 1000, 1100, 1300, 1500, 2000, 3000)}
    print("by budget", caps)
    (do.OUT / "design_task.json").write_text(json.dumps(dict(job=JOB, limits=lim, prices=PRICE, today=b, front=[dict(design=H[i][0], **{k: round(float(H[i][1][k]), 4) for k in ("load_kg", "force_n", "stop_mm", "price", "reach_level_m", "arm_kg")}) for i in front],
        weights=W, chosen={n: dict(design=H[i][0]) for n, i in ch.items()}, checked=big, by_budget=caps, n=len(H), allowed=len(ok), seeds=[[list(map(float, S[i][1])) for i in p] for p in per]), indent=1), newline="\n")
