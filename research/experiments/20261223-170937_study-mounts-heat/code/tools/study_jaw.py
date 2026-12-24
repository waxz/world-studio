"""Can the arm also reach a place with a GIVEN angle of the jaws about the tool axis? R6a: any jaw angle (round parts, suction). R6b: box-like parts, the jaws at a given angle (0, 30 .. 150 deg; a half turn is the same grip).
Places and tilt of the tool as in R6 (tool down within 15 deg, 0.30 to 0.50 m, 0 to 0.70 m over the table). Angle 0: jaws across the line from the base to the place. Reach by joint ranges only; no collisions.
A mount: bend (deg) of the gripper; j6: "before" the bracket (bolted on behind motor 6), "behind" it (motor 6 turned with the gripper, so that it turns the jaws), "extra" (bracket behind motor 6 and a 7th motor at the gripper, which adds 0.05 m).
Rule, fixed before the grid was run: points: bracket 1, motor 6 behind the bracket +1, other wrist length or joint range +2, new links +2, 7th motor +3, base height 0. Fewest points with R6b (mean of the six angles) of 90 % or more; if equal, the one that reaches most of the whole job with a given jaw angle.
PYTHONPATH=robotnode/src:linkmsg/src python tools/study_jaw.py grid BASE | job | final | check --job tools/study_job_bench.yaml"""
import sys
from concurrent.futures import ProcessPoolExecutor

import numpy as np
import pinocchio as pin
import study_core as sc
import study_reach as sr

import exprec

ANG, TRY, ROUNDS, L7 = np.radians(np.arange(0, 180, 30)), 8, 5, .05
BENDS, BASES, LINKS = (0, 30, 45, 60, 75, 90), (.2, .3, .4, .5), (1.0, 1.1, 1.2, 1.3)
WRIST = {"": {}, "wrist 4-5 x 0.6": dict(d=dict(la=.6)), "wrist 5-6 x 0.6": dict(d=dict(lb=.6)), "J4, J5 +-120 deg": dict(range={4: (-120, 120), 5: (-120, 120)})}


def grid(base):
    out = {}
    for b in BENDS:
        for j6 in ("before",) if not b else ("before", "behind", "extra"):
            for f in LINKS:
                for w, c in WRIST.items():
                    if w and f != 1.0:
                        continue
                    d = (dict(lu=f, lf=f) if f != 1 else {}) | c.get("d", {})
                    pts = (b > 0) + (j6 == "behind") + 3 * (j6 == "extra") + 2 * bool(w) + 2 * (f != 1)
                    out[f"base +{base}, gripper {b} deg, J6 {j6}, links x {f}" + (", " + w if w else "")] = dict(base=base, bend=b, j6=j6, d=d, points=pts) | ({"range": c["range"]} if "range" in c else {})
    return out


def mount(k, ch):
    """Turns the gripper (and motor 6 if it is behind the bracket) of the pinocchio model k; adds the length of a 7th motor. Masses: see study_core.Arm."""
    b, j6 = ch.get("bend", 0), ch.get("j6", "before")
    if b and j6 == "behind":
        P = k.model.jointPlacements[6]
        n = np.cross([0, 0, 1.0], P.rotation @ np.array([0, 0, 1.0]))                    # normal of the arm's plane, seen from link 5 (whose z is the axis of joint 5)
        k.model.jointPlacements[6] = pin.SE3(pin.exp3(-np.radians(b) * n / np.linalg.norm(n)) @ P.rotation, P.translation)
    elif b:
        sc.turn_gripper(k, b)
        if j6 == "extra":
            f = k.model.frames[k.tip]
            f.placement = pin.SE3(f.placement.rotation, f.placement.translation * (1 + L7 / np.linalg.norm(f.placement.translation)))
    k.data = k.model.createData()
    return k


def chain(ch):
    return mount(sc.cd.model(sc.REBOT | ch.get("d", {})), ch)


def rolls(ch):
    """A joint turns the jaws about the tool axis and does nothing else."""
    return not ch.get("bend") or ch["j6"] != "before"


def free(ch, seed=None, tries=sr.TRIES, pick=None):
    k = chain(ch)
    P, A, r, z, d = sr.tasks(ch["base"], seed=seed)
    if pick is not None:
        P, A = P[pick], A[pick]
    return sr.solve(k, *sr.limits(k, ch), P, A, np.random.default_rng([5, seed or 0]), tries, turned=bool(ch.get("bend")) and ch["j6"] != "behind")


def fkR(k, Q):
    m, n = k.model, len(Q)
    R, p, ax, o = np.tile(np.eye(3), (n, 1, 1)), np.zeros((n, 3)), np.empty((n, 6, 3)), np.empty((n, 6, 3))
    for i, a in enumerate(sr.AXES):
        p = p + R @ m.jointPlacements[i + 1].translation
        R = R @ m.jointPlacements[i + 1].rotation
        ax[:, i], o[:, i] = R @ a, p
        K = np.array([[0, -a[2], a[1]], [a[2], 0, -a[0]], [-a[1], a[0], 0]])
        R = R @ (np.eye(3) + np.sin(Q[:, i])[:, None, None] * K + (1 - np.cos(Q[:, i]))[:, None, None] * (K @ K))
    f = m.frames[k.tip].placement
    p, J = p + R @ f.translation, np.empty((n, 6, 6))
    J[:, :3], J[:, 3:] = np.cross(ax, p[:, None] - o).transpose(0, 2, 1), ax.transpose(0, 2, 1)
    return p, R @ f.rotation, J


def targets(A, phi):
    """Tool frames: x along the tool axis, y (jaws open along it) across the line to the place, turned by phi about the axis."""
    y = np.array([0, 1.0, 0]) - A[:, 1:2] * A
    y /= np.linalg.norm(y, axis=1)[:, None]
    z = np.cross(A, y)
    c, s = np.cos(phi)[:, None], np.sin(phi)[:, None]
    return np.stack([A, c * y + s * z, -s * y + c * z], 2)


def solve6(k, lo, hi, P, A, phi, rng, rounds=ROUNDS, first=None):
    """Joint angles (nan: none found) for place, tool axis and jaw angle phi or phi + 180 deg; the first posture found inside the ranges."""
    sr.AXES = sr.axes(k)
    out, todo = np.full((len(P), 6), np.nan), np.arange(len(P))
    T = np.stack([targets(A, phi), targets(A, phi + np.pi)], 1)
    for rd in range(rounds):
        if not len(todo):
            break
        i = np.repeat(todo, 2 * TRY)
        Rt, Pt = T[i, np.tile(np.arange(2 * TRY) % 2, len(todo))], P[i]
        Q = rng.uniform(lo, hi, (len(i), 6))
        Q[:, 0] = rng.uniform(-.8, .8, len(Q))
        live, good = np.arange(len(Q)), np.zeros(len(Q), bool)
        for _ in range(45):
            p, R, J = fkR(k, Q[live])
            e = np.c_[Pt[live] - p, .5 * np.cross(R, Rt[live], axisa=1, axisb=1, axisc=1).sum(2)]
            tr = np.einsum("nij,nij->n", R, Rt[live])
            done = (np.abs(e).max(1) < sr.TOL) & (tr > 2.9)
            good[live[done]] = True
            if done.all():
                break
            live, J, e = live[~done], J[~done], e[~done]
            d = np.einsum("nji,nj->ni", J, np.linalg.solve(J @ J.transpose(0, 2, 1) + 1e-7 * np.eye(6), e[:, :, None])[:, :, 0])
            Q[live] += d * np.minimum(1, .5 / np.maximum(np.abs(d).max(1), 1e-12))[:, None]
        Q = (Q + np.pi) % (2 * np.pi) - np.pi
        m = (np.minimum(Q - lo, hi - Q) / (hi - lo)).min(1)
        m[~good | (m < 0)] = -1
        m = m.reshape(len(todo), -1)
        b = m.argmax(1)
        ok = m[np.arange(len(todo)), b] >= 0
        out[todo[ok]] = Q.reshape(len(todo), -1, 6)[np.arange(len(todo)), b][ok]
        todo = todo[~ok]
    return out


def jaws(ch, pick, seed=None, qf=None):
    """(places, 6 angles) reached with a given jaw angle; and with any angle."""
    k = chain(ch)
    P, A, *_ = sr.tasks(ch["base"], seed=seed)
    P, A = P[pick], A[pick]
    ok = ~np.isnan((free(ch, seed, pick=pick) if qf is None else qf)[:, 0])
    if rolls(ch):
        return np.tile(ok[:, None], (1, len(ANG))), ok
    G = np.zeros((len(P), len(ANG)), bool)
    i = np.flatnonzero(ok)
    G[i] = ~np.isnan(solve6(k, *sr.limits(k, ch), np.repeat(P[i], len(ANG), 0), np.repeat(A[i], len(ANG), 0), np.tile(ANG, len(i)), np.random.default_rng([6, seed or 0]))[:, 0]).reshape(len(i), -1)
    return G, ok | G.any(1)


def stat(G, ok):
    return dict(R6a=100 * float(ok.mean()), R6b=100 * float(G.mean()), worst=100 * float(G.mean(0).min()), best=100 * float(G.mean(0).max()), every=100 * float(G.all(1).mean()))


def one(a):
    name, ch, seed, zone = a
    _, _, r, z, d = sr.tasks(ch["base"], seed=seed)
    R6 = (d == "down") & (r <= .50)
    if zone == "R6":
        return dict(mount=name, points=ch["points"]) | stat(*jaws(ch, R6, seed))
    G, ok = jaws(ch, np.arange(len(r)), seed)
    o = dict(mount=name, points=ch["points"]) | stat(G[R6], ok[R6])
    low = R6 & (z <= .30)
    return o | dict(R6b_low=100 * float(G[low].mean()), job_any=100 * float(ok.mean()), job_given=100 * float(G.mean())) | {f"{n}_given": 100 * float(G[c].mean()) for n, c in (("down", d == "down"), ("deg45", d == "45 down"), ("forward", d == "forward"), ("far_down", (d == "down") & (r >= sc.OUT)), ("far_45", (d == "45 down") & (r >= sc.OUT)), ("far_forward", (d == "forward") & (r >= sc.OUT)))}


def table(x, name, R):
    x.table(name, {k: np.array([q[k] for q in R]) for k in R[0]}, about=dict(mount="mount and lengths", points="size of the change by the rule", R6a="tool-down places reached with any jaw angle, %", R6b="the same with a given jaw angle, mean of six angles, %", worst="the worst single angle, %", best="the best single angle, %", every="places reached with all six angles, %"))


if __name__ == "__main__":
    W = sys.argv[1]
    if W == "check":
        for n, ch in {"before": dict(base=.3, bend=90, j6="before"), "behind 60": dict(base=.3, bend=60, j6="behind"), "extra": dict(base=.3, bend=90, j6="extra")}.items():
            k = chain(ch)
            P, A, *_ = sr.tasks(ch["base"])
            P, A = P[:60], A[:60]
            Q = solve6(k, *sr.limits(k, ch), P, A, np.zeros(60), np.random.default_rng(1)) if n == "before" else free(ch)[:60]
            e = [(np.abs(k.tip_pose(q)[0] - p).max(), np.abs(np.asarray(k.tip_pose(q)[1])[:, 0] - a).max() if np.ndim(k.tip_pose(q)[1]) == 2 else -1) for q, p, a in zip(Q, P, A) if not np.isnan(q[0])]
            print(n, len(e), np.max(e, 0), "length of the hand", np.linalg.norm(k.model.frames[k.tip].placement.translation))
        sys.exit()
    if W == "grid":
        h = float(sys.argv[2])
        C = grid(h)
        with exprec.run(f"study-jaw-grid-{round(100 * h)}", question="Which mount reaches the tool-down places also with a given jaw angle?", inputs=[sc.do.BASE, sc.JOBFILE], settings=dict(job=sc.JOB, changes=C, angles_deg=np.degrees(ANG).tolist(), motor7_m=L7, rule=__doc__)) as x:
            with ProcessPoolExecutor(8) as ex:
                R = list(ex.map(one, [(k, c, None, "R6") for k, c in C.items()]))
            for q in sorted(R, key=lambda q: (q["points"], -q["R6b"])):
                if q["R6b"] >= 88 or q["points"] <= 2:
                    print("%d points  %-78s R6a %3.0f | R6b mean %3.0f (%3.0f-%3.0f), all angles %3.0f %%" % (q["points"], q["mount"], q["R6a"], q["R6b"], q["worst"], q["best"], q["every"]))
            table(x, "grid", R)
    if W in ("job", "final", "tie"):
        seed = 2027 if W == "final" else None
        G = {k: c for h in BASES for k, c in grid(h).items()}
        n = lambda h, b, j, f: f"base +{h}, gripper {b} deg, J6 {j}, links x {f}"  # noqa: E731
        N = [n(.2, 0, "before", 1.0), n(.3, 90, "before", 1.0), n(.4, 0, "before", 1.3), n(.4, 60, "before", 1.0), n(.4, 45, "before", 1.2), n(.3, 60, "behind", 1.0), n(.4, 45, "behind", 1.0), n(.3, 60, "behind", 1.1), n(.4, 45, "behind", 1.1), n(.4, 30, "behind", 1.1), n(.4, 30, "behind", 1.2),
             n(.3, 90, "extra", 1.0), n(.4, 75, "extra", 1.0), n(.4, 90, "extra", 1.0), n(.3, 75, "before", 1.3), n(.3, 60, "before", 1.3)]
        if W == "job":
            N += [k for k, c in G.items() if c["bend"] == 0 and c["d"].get("lu", 1) in (1.2, 1.3) and c["base"] in (.3, .4, .5) and k not in N]
        if W == "tie":                                                                   # all 3-point mounts that passed R6b in the grid runs
            N = [n(h, b, "before", f) for h, b, f in ((.2, 75, 1.3), (.3, 45, 1.3), (.3, 60, 1.3), (.3, 75, 1.3), (.3, 60, 1.2), (.3, 75, 1.2), (.4, 30, 1.3), (.4, 45, 1.3), (.4, 60, 1.3), (.4, 75, 1.3), (.4, 30, 1.2), (.4, 45, 1.2), (.4, 60, 1.2))]
        with exprec.run(f"study-jaw-{W}", question="What do the mounts that pass reach in the whole job, with a given jaw angle?", inputs=[sc.do.BASE, sc.JOBFILE], settings=dict(job=sc.JOB, seed=seed, changes={k: G[k] for k in N}, angles_deg=np.degrees(ANG).tolist(), motor7_m=L7)) as x:
            with ProcessPoolExecutor(8) as ex:
                R = list(ex.map(one, [(k, G[k], seed, "job") for k in N]))
            for q in R:
                print("%d p %-50s R6a %5.1f | R6b %5.1f (%3.0f-%3.0f) all %5.1f, low %3.0f | job any %3.0f, given %3.0f: down %3.0f, 45 %3.0f, forward %3.0f | far down %3.0f 45 %3.0f fwd %3.0f" % tuple(q[k] for k in ("points", "mount", "R6a", "R6b", "worst", "best", "every", "R6b_low", "job_any", "job_given", "down_given", "deg45_given", "forward_given", "far_down_given", "far_45_given", "far_forward_given")))
            table(x, "job", R)
