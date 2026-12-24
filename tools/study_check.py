"""Independent checks of tools/study_core.py: (1) joint torques of random motions against MuJoCo's inverse dynamics; (2) the load: put on the tool in MuJoCo, the worst motor must be at exactly its limit; (3) the RMS torque of the cycle and the
endless load, MuJoCo and four times finer time steps; (4) the stop: full changing dynamics in MuJoCo with the same controller; (5) the reduction rule and the motor mass by hand.
PYTHONPATH=robotnode/src:linkmsg/src python tools/study_check.py [best]     (best: the changes that S2 and S3 rank first)"""
import sys
from concurrent.futures import ProcessPoolExecutor

import numpy as np
import study_cases as cs
import study_core as sc
import study_mujoco as mu
import study_pairs as sp

import exprec

ARMS = {"reBot": {}, "B belt": cs.BELT, "B belt + motor 4 at the elbow": cs.BELT | dict(d=cs.AT | dict(m4_at="elbow")), "J2 DM-J8009P": dict(d=dict(m2="damiao_dm_j8009p_2ec")), "J3 N 9->13.5": dict(d=dict(m3="robstride_rs06@13.5")),
        "upper arm x 0.9, walls x 0.7": dict(d=dict(lu=.9, wu=.7, wf=.7)), "spring for 1 kg": dict(spring=dict(kg=1, fr=0.0))}
BEST = {" + ".join(k): sp.join(k) for k in (("spring",), ("wrist",), ("J2 N13.5", "J4 N12.5"), ("spring", "J4 N12.5"), ("wrist", "spring", "J4 N12.5"), ("bars", "wrist", "J4 N12.5"), ("wrist", "belt", "J4 N12.5"))}
if "final" in sys.argv:
    ARMS = {" + ".join(k): sp.join(k) for k in (("spring", "J4 J4340P", "J1 RS00"), ("wrist", "spring", "J4 J4340P", "J1 RS00"), ("J2 J8009P", "J4 J4340P", "J1 RS00"))}
if "best" in sys.argv:
    ARMS = BEST
N = 60


def check(a):
    n, Q = a
    ch = ARMS[n]
    arm, rng, out = sc.Arm(ch, Q), np.random.default_rng(5), []
    T = sc.job_tasks()
    r = np.array([t[2] for t in T])
    ok = np.flatnonzero(~np.isnan(Q).any(1))
    base = arm.kin.k if isinstance(arm.kin, sc.Sprung) else arm.kin
    spring = lambda q: arm.kin.inverse_dynamics(q, sc.Z6, sc.Z6) - base.inverse_dynamics(q, sc.Z6, sc.Z6)  # noqa: E731    (MuJoCo has no spring: its torque is added; tools/spring_model.py compared the spring itself)
    M0 = mu.model(arm)
    for i in range(200):
        q, dq, dd = Q[rng.choice(ok)], rng.normal(0, 2, 6), rng.normal(0, 8, 6)
        out.append(("inverse dynamics", i, float(np.abs(mu.inverse(M0, q, dq, dd) - arm.joint.inverse_dynamics(q, dq, dd)).max()), 0.0, "N m"))
    lim = sc.SHARE * arm.peak - arm.sfr
    o = rng.choice(np.flatnonzero(~np.isnan(Q).any(1) & (r >= sc.OUT)), N, replace=False)
    P, _ = sc.load(*sc.load_terms(arm, Q[o], 2.0), lim)
    for i, p in zip(o, P):
        M = mu.model(arm, float(p))
        J = arm.joint.jacobian(Q[i])
        u = max(np.max(np.abs(mu.motor_torque(arm, M, Q[i], sc.Z6, sc.da.tip_qdd(J, s * 2.0 * sc.rc.UP)) + spring(Q[i])) / lim) for s in (1, -1))
        out.append(("load: worst motor over its limit", int(i), float(u), 1.0, "share"))
    ML = mu.model(arm, sc.LOAD)
    pairs = sc.cycles(Q)[:20]
    for k, (c, (a_, b_, turn)) in enumerate(zip(sc.cycle_terms(arm, Q, pairs), pairs)):
        if c is None:
            continue
        qa, qb = Q[a_].copy(), Q[b_].copy()
        qa[0], qb[0] = qa[0] - turn / 2, qb[0] + turn / 2
        Tm, s = c["T"], np.linspace(0, 1, 161)
        w = np.r_[.5, np.ones(159), .5] / 160
        p0, p1, p2 = 10 * s ** 3 - 15 * s ** 4 + 6 * s ** 5, 30 * s ** 2 - 60 * s ** 3 + 30 * s ** 4, 60 * s - 180 * s ** 2 + 120 * s ** 3
        E, y = 0.0, sc.JOB["cycle"]
        for sg, Mx in ((1, ML), (-1, M0)):
            for z, u0, u1, u2 in zip(w, p0, p1, p2):
                q, dq, dd = (qa + u0 * (qb - qa)), sg * u1 * (qb - qa) / Tm, u2 * (qb - qa) / Tm ** 2
                E = E + Tm * z * (mu.motor_torque(arm, Mx, q, dq, dd) + spring(q) + np.sign(np.round(arm.G @ dq, 9)) * (arm.fr + arm.sfr)) ** 2
        for q, t, Mx in ((qa, y["hold_pick_s"], ML), (qb, y["hold_place_s"], ML), (qa, y["rest_s"], M0)):
            E = E + t * (mu.motor_torque(arm, Mx, q, sc.Z6, sc.Z6) + spring(q)) ** 2
        R = np.sqrt(E / (2 * Tm + 2.0))
        h = sc.rms(c, sc.LOAD)[0]
        j = int(np.argmax(R / arm.rated))
        out.append(("cycle: RMS torque of the hottest motor", k, float(h[j]), float(R[j]), "N m"))
        m = sc.cycle_load(c, arm.rated)[0]
        if m > 0:
            out.append(("cycle: endless load gives the rated torque", k, float(np.max(sc.rms(c, m)[0] / arm.rated)), 1.0, "share"))
    if True:
        A = sc.rc.starts(arm, sc.as_tasks(T), Q)
        way = sc.rc.stop(A, arm.K, arm.D, lim)
        for i in rng.choice(np.flatnonzero(np.isfinite(way)), N, replace=False):
            t = A["key"][i] // 10
            out.append(("stop", int(A["key"][i]), float(way[i]), mu.stop(arm, ML, Q[t], arm.Gi @ A["V"][i], lim, sc.LOAD), "mm"))
    return n, out


def catalogue():
    """The reduction rule against motors that a maker sells with two reductions of (nearly) the same rotor."""
    with exprec.run("study-check-ratio", question="Does the reduction rule give the values of a motor that is sold with another reduction?", inputs=[sc.lib.FILE]) as x:
        a, b = sc.MOTORS["damiao_dm_j4310_2ec"], sc.MOTORS["damiao_dm_j4340_2ec"]
        p = sc.lib.preset("damiao_dm_j4310_2ec", float(b["ratio"]), None)
        rows = [("reduction", a["ratio"], p["ratio"], b["ratio"])]
        q = sc.lib.preset("damiao_dm_j4340_2ec", None, None)
        for k in ("rated_torque", "peak_torque", "armature", "friction", "mass"):
            rows.append((k, sc.lib.preset("damiao_dm_j4310_2ec", None, None)[k], p[k], q[k]))
        rows.append(("rated_speed_rpm", a["rated_speed"], a["rated_speed"] * a["ratio"] / b["ratio"], b["rated_speed"]))
        for r in rows:
            print("%-16s DM-J4310 %8.4f  rule at N 40 %8.4f  DM-J4340 in the catalogue %8.4f  (rule %+.0f %%)" % (*r, 100 * (r[2] / r[3] - 1)))
        x.table("ratio", dict(value=np.array([r[0] for r in rows]), j4310=np.array([r[1] for r in rows], float), rule=np.array([r[2] for r in rows], float), j4340=np.array([r[3] for r in rows], float)), about=dict(value="value", j4310="DM-J4310", rule="the rule applied to it", j4340="DM-J4340, catalogue"))


if __name__ == "__main__" and "ratio" in sys.argv:
    catalogue()
    sys.exit()
if __name__ == "__main__":
    with exprec.run("study-check-final" if "final" in sys.argv else "study-check-best" if "best" in sys.argv else "study-check", question="Do the programs of the studies agree with MuJoCo and with second formulas?", inputs=[sc.do.BASE, sc.JOBFILE], settings=dict(arms=ARMS, samples=N)) as x:
        with ProcessPoolExecutor(8) as ex:
            Q = sc.angles(ex, sorted({sc.geometry(c) for c in ARMS.values()}))
            R = list(ex.map(check, [(n, Q[sc.geometry(c)]) for n, c in ARMS.items()]))
        rows = [(n, *r) for n, o in R for r in o]
        x.table("checks", dict(zip(("arm", "check", "sample", "program", "second", "unit"), map(np.array, zip(*rows)))), about=dict(arm="the arm", check="what is compared", sample="pose, cycle or start", program="tools/study_core.py", second="MuJoCo or the exact value", unit="unit"))
        for n, o in R:
            for c in dict.fromkeys(r[0] for r in o):
                a, b = np.array([r[2] for r in o if r[0] == c]), np.array([r[3] for r in o if r[0] == c])
                if c == "inverse dynamics":
                    print("%-32s %-44s largest difference %.1e N m" % (n, c, a.max()))
                else:
                    e = 100 * (a / b - 1)
                    print("%-32s %-44s n %3d  median %+.3f %%  5-95 %% %+.2f to %+.2f  largest %.2f %%" % (n, c, len(a), np.median(e), *np.percentile(e, [5, 95]), np.abs(e).max()))
        p = sc.lib.preset("robstride_rs06", 13.5, None)
        print("reduction by hand: RS06 9 -> 13.5: torque 36 x 1.5 x 0.9 =", 36 * 1.5 * .9, "program", p["peak_torque"], "| inertia 1.4815e-4 x 13.5^2 =", round(1.4815e-4 * 13.5 ** 2, 5), "program", p["armature"], "| mass 0.621 + 0.0023 x", p["peak_torque"], "=", round(.621 + .0023 * p["peak_torque"], 3), "program", p["mass"], "| speed", 100 / 1.5, "rpm")
        x.finding("The same mass data in both engines: this checks the programs, not the data.")
