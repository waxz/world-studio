"""Independent check of the heat of case 1: MuJoCo's torques (gripper and item as real masses on the tool), a finer time step, and items DRAWN from the real list instead of their two moments. Waiting pose and way there included.
PYTHONPATH=robotnode/src:linkmsg/src python tools/study_case_check.py --job tools/study_job_light.yaml"""
from concurrent.futures import ProcessPoolExecutor

import numpy as np
import study_case as ca
import study_core as sc
import study_mujoco as mu

import exprec

S = np.linspace(0, 1, 121)
W = np.r_[.5, np.ones(119), .5] / 120
P = 10 * S ** 3 - 15 * S ** 4 + 6 * S ** 5, 30 * S ** 2 - 60 * S ** 3 + 30 * S ** 4, 60 * S - 180 * S ** 2 + 120 * S ** 3
NAMES, N, ITEMS = ("reBot", " + ".join(ca.BEST), " + ".join(ca.STOCK)), 16, 40


def leg(arm, M, sp, qa, qb, T):
    dq = qb - qa
    e = 0
    for w, a, b, c in zip(W, *P):
        q, v = qa + a * dq, b * dq / T
        e = e + T * w * (mu.motor_torque(arm, M, q, v, c * dq / T ** 2) + sp(q) + np.sign(np.round(arm.G @ v, 9)) * (arm.fr + arm.sfr)) ** 2
    return e


def check(a):
    k, Q, pairs, pose, tot, seed = a
    arm, g = sc.Arm(ca.ARMS[k], Q), np.random.default_rng(seed)
    base = arm.kin.k if isinstance(arm.kin, sc.Sprung) else arm.kin
    sp = lambda q: arm.kin.inverse_dynamics(q, sc.Z6, sc.Z6) - base.inverse_dynamics(q, sc.Z6, sc.Z6)  # noqa: E731
    stat = lambda M, q: (mu.motor_torque(arm, M, q, sc.Z6, sc.Z6) + sp(q)) ** 2  # noqa: E731
    m = ca.items()[2]
    M0, out = mu.model(arm, ca.G_KG), []
    for ia, ib, turn in pairs:
        qa, qb = Q[ia].copy(), Q[ib].copy()
        qa[0], qb[0] = qa[0] - turn / 2, qb[0] + turn / 2
        T = sc.move(arm.joint, qa, qb)[0]
        E = 0
        for item in g.choice(m, ITEMS):
            M = mu.model(arm, ca.G_KG + float(item))
            E = E + (leg(arm, M, sp, qa, qb, T) + .5 * stat(M, qa) + .5 * stat(M, qb)) / ITEMS
        E = E + leg(arm, M0, sp, qb, qa, T)
        w = 1.0 if tot == 0 else max(0.0, tot - 2 * T - 1)
        x = E + w * stat(M0, qa)
        f = pose.copy()
        f[0] = qa[0]
        Tf = sc.move(arm.joint, qa, f)[0]
        if w >= 2 * Tf:
            y = E + leg(arm, M0, sp, qa, f, Tf) + leg(arm, M0, sp, f, qa, Tf) + (w - 2 * Tf) * stat(M0, f)
            x = min((x, y), key=lambda z: (z / arm.rated ** 2).max())
        out.append(np.sqrt(x / (2 * T + 1 + w)) / arm.rated)
    return k, tot, np.array(out)


if __name__ == "__main__":
    with exprec.run("study-case-check", question="Does MuJoCo with drawn items give the same heat as the formula with two moments?", inputs=[sc.do.BASE, sc.JOBFILE], settings=dict(job=sc.JOB, arms=NAMES, stations=N, items=ITEMS)) as x:
        with ProcessPoolExecutor(8) as ex:
            Q, pairs, cool, (m1, m2, m) = ca.setup(ex)
            jobs = [(k, Q, pairs[i:i + 4], ca.cool(sc.Arm(ca.ARMS[k], Q), cool)[0], t, 100 + i) for k in NAMES for t in (0, 15) for i in range(0, N, 4)]
            R = list(ex.map(check, jobs))
        rows = []
        for k in NAMES:
            arm = sc.Arm(ca.ARMS[k], Q)
            E = ca.energies(arm, Q, pairs[:N], cool, mom=(m1, m2))
            for t in (0, 15):
                a = ca.heat(E, arm.rated, sc.JOB["cycle"]["totals_s"].index(t))[4]
                b = np.concatenate([r[2] for r in R if r[0] == k and r[1] == t])
                e = 100 * (a.max(1) / b.max(1) - 1)
                print("%-38s cycle %2d s: hottest motor, program %.3f, MuJoCo with drawn items %.3f (median) | difference of single stations: median %+.2f %%, largest %.2f %% | same verdict in %d of %d" % (k, t, np.median(a.max(1)), np.median(b.max(1)), np.median(e), np.abs(e).max(), ((a.max(1) <= 1) == (b.max(1) <= 1)).sum(), N))
                rows += [(k, t, i, a[i].max(), b[i].max()) for i in range(N)]
        x.table("heat", {n: np.array(v) for n, v in zip(("change", "cycle_s", "station", "program", "mujoco"), zip(*rows))}, about=dict(change="the arm", cycle_s="cycle time, 0 = shortest", station="number of the cycle", program="effective over rated torque, hottest motor", mujoco="the same from MuJoCo with 40 drawn items"))
