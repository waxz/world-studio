"""Working limits of five open robot arms on one scale: load against distance, share of time a load may be held, and what three uniform changes would bring.
    python tools/study_arm_limits.py"""
import multiprocessing as mp
import sys
import xml.etree.ElementTree as ET
from collections import defaultdict

import numpy as np

import exprec
from study_open_arms import ARMS, CAD, G9, ROOT

F4 = "research/papers/cad_files/faze4/Faze4-Robotic-arm-master/URDF_FAZE4/urdf/Final_light_assembly_URDF.urdf"
# Faze4, joint side: holding torque of the motors in the list x ratio x (current in the guide / rated current) x 0.85 (moving, as for PAROL6) x 0.65 gear efficiency (measured on another printed cycloid); "rated": 0.8 of it, as for PAROL6
AT = np.array([1., 2.7 / 4, 2.2 / 2.8, .6, .6, 1.])
HOLD = np.array([1.16 * 25, 2.83 * 27, 1.26 * 15, .45 * 11.846, .45 * 11, 3.])       # joint 6: 3 N m assumed, never the limit with the load on its axis
EFF = .85 * .65
A = {k: dict(v) for k, v in ARMS.items()}
A["Faze4"] = dict(urdf=F4, tool="hvataljka", rated=list(HOLD * AT * EFF * .8), peak=list(HOLD * AT * EFF), lift=2, wrist=4, scale=14.5 / 9.104)
A["Faze4, model as published"] = dict(A["Faze4"], scale=1.)
A["Faze4, motors at rated current"] = dict(A["Faze4"], rated=list(HOLD * [1, 1, 1, .6, .6, 1] * EFF * .8), peak=list(HOLD * [1, 1, 1, .6, .6, 1] * EFF))
CLAIM = {"reBot B601-RS": 2.5, "reBot B601-DM": 1.5, "OpenArm 2.0": 4.1, "PAROL6": .5, "SO-101, 7.4 V": .5, "SO-101, 12 V": .5}
SHARES = np.round(np.arange(.4, 1.01, .05), 2)


def model(a):
    import pinocchio as pin
    t = ET.parse(ROOT / a["urdf"])
    for l in t.getroot().iter("link"):
        if l.get("name") in a.get("off", ()):
            l.find("inertial/mass").set("value", "1e-6")
            I = l.find("inertial/inertia")
            for k in I.attrib:
                I.set(k, "1e-9" if k in ("ixx", "iyy", "izz") else "0")
        elif "scale" in a and l.find("inertial/mass") is not None:
            l.find("inertial/mass").set("value", str(float(l.find("inertial/mass").get("value")) * a["scale"]))
    for j in t.getroot().iter("joint"):
        if j.get("type") == "continuous":
            j.set("type", "revolute")
            for x in j.findall("limit"):
                j.remove(x)
            ET.SubElement(j, "limit", lower="-3.1416", upper="3.1416", effort="1", velocity="1")
    return pin.buildModelFromXML(ET.tostring(t.getroot(), encoding="unicode"))


def most(limit, g, b):
    with np.errstate(divide="ignore", invalid="ignore"):
        x = np.where(np.abs(b) > 1e-9, (limit - g * np.sign(b)) / np.abs(b), np.inf)
    x = np.where(np.abs(g) > limit, 0, x)
    return x.min(1), x.argmin(1)


def study(job):
    name, a, n = job
    import pinocchio as pin
    m = model(a)
    k, off = (a["tool"], (0, 0, 0)) if isinstance(a["tool"], str) else a["tool"]
    f, nj = m.frames[m.getFrameId(k, pin.BODY)], len(a["rated"])
    at = f.placement * pin.SE3(np.eye(3), np.array(off, float))
    J = f.parentJoint
    light = m.copy()                                                      # the same arm without its wrist: everything from body a["wrist"] on
    for i in range(a["wrist"], m.njoints):
        light.inertias[i] = pin.Inertia(1e-9, np.zeros(3), np.zeros((3, 3)))
    loaded = m.copy()
    loaded.appendBodyToJoint(J, pin.Inertia(1., np.zeros(3), np.zeros((3, 3))), at)
    d, dl, dw, rng = m.createData(), loaded.createData(), light.createData(), np.random.default_rng(3)
    lo, hi = m.lowerPositionLimit, m.upperPositionLimit

    def dist(q):
        pin.forwardKinematics(m, d, q)
        return np.hypot(*(d.oMi[J].act(at.translation) - d.oMi[a["lift"]].translation)[:2])
    Q = rng.uniform(lo, hi, (n, m.nq))
    Q[:, nj:] = 0
    far = Q[np.argsort([-dist(q) for q in Q])[:20]]
    for s in np.geomspace(.3, .002, 60):
        T = np.concatenate([far, np.clip(far.repeat(12, 0) + rng.normal(0, s, (240, m.nq)), lo, hi)])
        T[:, nj:] = 0
        far = T[np.argsort([-dist(q) for q in T])[:20]]
    more = []
    for s in (.08, .15, .3, .5):
        more.append(np.clip(far.repeat(100, 0) + rng.normal(0, s, (2000, m.nq)), lo, hi))
    Q = np.concatenate([Q, far, *more])
    Q[:, nj:] = 0
    w = np.array([dist(q) for q in Q])
    g = np.array([pin.computeGeneralizedGravity(m, d, q)[:nj].copy() for q in Q])
    b = np.array([pin.computeGeneralizedGravity(loaded, dl, q)[:nj].copy() for q in Q]) - g
    gw = g - np.array([pin.computeGeneralizedGravity(light, dw, q)[:nj].copy() for q in Q])
    R, P, L, reach = np.array(a["rated"], float), np.array(a["peak"], float), a["lift"] - 1, w.max()
    curve, change, duty = [], [], []
    for s in SHARES:
        S = np.abs(w / reach - s) < (.01 if s == 1 else .02)
        c, wc = most(R, g[S], b[S])
        p, wp = most(P, g[S], b[S])
        curve.append(dict(arm=name, share=float(s), distance_m=float(s * reach), poses=int(S.sum()), rated_kg=c.min(), rated_median_kg=np.median(c), peak_kg=p.min(), peak_median_kg=np.median(p), limiting_joint=int(wp[p.argmin()]) + 1))
    for s in (.7, 1.):
        S = np.abs(w / reach - s) < (.01 if s == 1 else .02)
        G, B, W = g[S], b[S], gw[S]
        base = (most(R, G, B)[0].min(), most(P, G, B)[0].min())
        weak = int(most(P, G, B)[1][most(P, G, B)[0].argmin()])
        spring = G.copy()
        spring[:, L] *= .2
        up = np.ones(nj)
        up[weak] = 1.5
        for what, r, p in (("none", *base), ("spring carries 80 % of the own weight at the shoulder", most(R, spring, B)[0].min(), most(P, spring, B)[0].min()),
                           ("wrist and gripper 30 % lighter", most(R, G - .3 * W, B)[0].min(), most(P, G - .3 * W, B)[0].min()),
                           (f"limiting joint 50 % stronger", most(R * up, G, B)[0].min(), most(P * up, G, B)[0].min())):
            change.append(dict(arm=name, share=s, change=what, joint=weak + 1 if "limiting" in what else 0, rated_kg=r, peak_kg=p, gain_rated_kg=r - base[0], gain_peak_kg=p - base[1]))
        for load in sorted({0., CLAIM.get(name, 0.)}):
            t = np.abs(G + load * B)
            D = np.minimum(1, ((R / np.maximum(t, 1e-9)) ** 2).min(1))
            duty.append(dict(arm=name, share=s, load_kg=load, worst=D.min(), median=np.median(D), over_peak=float((t > P).any(1).mean()), worst_ratio=float((t / R).max())))
    return dict(reach=reach, mass=sum(i.mass for i in m.inertias), curve=curve, change=change, duty=duty)


def main():
    jobs = [(k, a, 6000) for k, a in A.items()]
    with exprec.run("arm-limits", question="Under which load, distance and duration does each of five open arms work, and which change helps it most?", inputs=[ROOT / a["urdf"] for a in A.values()], settings=dict(rated={k: list(map(float, a["rated"])) for k, a in A.items()}, peak={k: list(map(float, a["peak"])) for k, a in A.items()}, faze4_mass_kg=14.5)) as x:
        with mp.Pool(min(len(jobs), 9)) as pool:
            out = dict(zip(A, pool.map(study, jobs, chunksize=1)))
        x.table("arms", dict(arm=list(out), reach_m=[o["reach"] for o in out.values()], model_kg=[o["mass"] for o in out.values()]))
        for t in ("curve", "change", "duty"):
            T = defaultdict(list)
            for o in out.values():
                for r in o[t]:
                    for k, v in r.items():
                        T[k].append(v)
            x.table(t, T)
        for k, o in out.items():
            c = {r["share"]: r for r in o["curve"]}
            x.finding(f"{k}: reach {o['reach']:.3f} m; " + "; ".join(f"{int(s * 100)} %: rated {c[s]['rated_kg']:.2f}, median pose {c[s]['rated_median_kg']:.2f}, peak {c[s]['peak_kg']:.2f} kg, joint {c[s]['limiting_joint']}" for s in (.5, .7, .85, 1.)))
            for r in o["change"]:
                if r["change"] != "none":
                    x.finding(f"{k}, {int(r['share'] * 100)} %, {r['change']}{' (joint %d)' % r['joint'] if r['joint'] else ''}: rated {r['rated_kg']:.2f} ({r['gain_rated_kg']:+.2f}), peak {r['peak_kg']:.2f} ({r['gain_peak_kg']:+.2f}) kg")
            for r in o["duty"]:
                x.finding(f"{k}, {int(r['share'] * 100)} %, {r['load_kg']} kg: share of time holding, worst pose {r['worst']:.2f}, median pose {r['median']:.2f}; above peak in {r['over_peak']:.2f} of poses; largest torque / rated {r['worst_ratio']:.2f}")
        import csv
        old = {r["arm"]: r for r in csv.DictReader(open(ROOT / "research/experiments/20261224-110118_study-open-arms/raw/torque.csv", encoding="utf8"))}
        for k, r in old.items():
            c = {q["share"]: q for q in out[k]["curve"]}
            x.finding(f"check against run 110118, {k}: peak at 70 % {float(r['short_70']):.2f} / {c[.7]['peak_kg']:.2f}, at 100 % {float(r['short_100']):.2f} / {c[1.]['peak_kg']:.2f}; rated at 100 % {float(r['hold_100']):.2f} / {c[1.]['rated_kg']:.2f}")


if __name__ == "__main__":
    sys.exit(main())
