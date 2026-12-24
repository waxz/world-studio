"""Which places does the arm reach with the tool pointing down, 45 degrees down and forward, and which change of the arm repairs what is missing? Reach only: inside the joint ranges; collisions are not checked.
R6: places 0.30 to 0.50 m from the base axis, any height of the job (0 to 0.70 m over the table), tool down within 15 degrees: 90 % reached.
A change: base (m over the table), d: lengths lu lf la lb, range: {joint: (lowest, highest) deg}, bend: gripper mounted at this angle to the last axis (deg, in the plane of the arm; joint 6 can turn it over).
PYTHONPATH=robotnode/src:linkmsg/src python tools/study_reach.py single|sets|check --job tools/study_job_bench.yaml"""
import sys
from concurrent.futures import ProcessPoolExecutor

import numpy as np
import pinocchio as pin
import study_core as sc

import exprec

TRIES, TOL = 24, 1e-5
BASE0 = sc.JOB["places"].get("base_m", 0.0)
SINGLE = {"as sold, base at the table": dict(base=0.0)} | {f"base {h:+.1f} m": dict(base=h) for h in (.1, .2, .3, .4, .5, .6)}
B = BASE0
SINGLE |= {f"{n} x {f}": dict(d={k: f}) for k, n in (("lu", "upper arm"), ("lf", "forearm"), ("la", "wrist joint 4 to 5"), ("lb", "wrist joint 5 to 6")) for f in ((1.2, 1.4) if k in ("lu", "lf") else (.6, 1.4))}
SINGLE |= {"upper arm and forearm x 1.2": dict(d=dict(lu=1.2, lf=1.2)), "upper arm and forearm x 1.4": dict(d=dict(lu=1.4, lf=1.4))}
SINGLE |= {"joint 2 from -30 deg": dict(range={2: (-30, 180)}), "joint 3 from -30 deg": dict(range={3: (-30, 180)}), "joint 4 +-120 deg": dict(range={4: (-120, 120)}), "joint 5 +-120 deg": dict(range={5: (-120, 120)}), "all joints +-180 deg": dict(range={j: (-180, 180) for j in range(1, 7)})}
SINGLE |= {f"gripper mounted at {b} deg": dict(bend=b) for b in (30, 45, 60, 90)}
SETS = {}
for h in (.2, .3, .4, .5):
    for b in (0, 45, 60):
        for f in (1.0, 1.1, 1.2):
            SETS[f"base {h:+.1f} m, gripper {b} deg, links x {f}"] = dict(base=h, bend=b, d=dict(lu=f, lf=f))


def chain(ch):
    """Kinematics with the gripper turned at its flange (its length, 0.166 m, stays)."""
    k = sc.cd.model(sc.REBOT | ch.get("d", {}))
    if b := ch.get("bend"):
        f = k.model.frames[k.tip]
        R = pin.utils.rotate("y", np.radians(b))
        f.placement = pin.SE3(R @ f.placement.rotation, R @ f.placement.translation)
        k.data = k.model.createData()
    return k


def limits(k, ch):
    lo, hi = np.maximum(k.lower, -np.pi).copy(), np.minimum(k.upper, np.pi).copy()
    for j, (a, b) in ch.get("range", {}).items():
        lo[j - 1], hi[j - 1] = np.radians(a), np.radians(b)
    return lo, hi


def fk(k, Q):
    """Place, tool axis and Jacobian (n,6,6) of the tool for many joint angles at once."""
    m, n = k.model, len(Q)
    R, p = np.tile(np.eye(3), (n, 1, 1)), np.zeros((n, 3))
    ax, o = np.empty((n, 6, 3)), np.empty((n, 6, 3))
    for i in range(6):
        P = m.jointPlacements[i + 1]
        p = p + R @ P.translation
        R = R @ P.rotation
        a = AXES[i]
        ax[:, i], o[:, i] = R @ a, p
        K = np.array([[0, -a[2], a[1]], [a[2], 0, -a[0]], [-a[1], a[0], 0]])
        s, c = np.sin(Q[:, i])[:, None, None], np.cos(Q[:, i])[:, None, None]
        R = R @ (np.eye(3) + s * K + (1 - c) * (K @ K))
    f = m.frames[k.tip].placement
    p = p + R @ f.translation
    J = np.empty((n, 6, 6))
    J[:, :3] = np.cross(ax, p[:, None] - o).transpose(0, 2, 1)
    J[:, 3:] = ax.transpose(0, 2, 1)
    return p, R @ (f.rotation @ np.array([1.0, 0, 0])), J


AXES = None


def axes(k):
    """Joint axes in their own frames, from the joints' motion subspaces."""
    d = k.model.createData()
    return [np.asarray(k.model.joints[i].createData().S)[3:, 0].copy() if False else _axis(k.model, i, d) for i in range(1, 7)]


def _axis(m, i, d):
    v = np.zeros(m.nv)
    v[m.joints[i].idx_v] = 1
    pin.forwardKinematics(m, d, np.zeros(m.nq), v)
    return np.round(d.v[i].angular, 12)


def solve(k, lo, hi, P, A, rng, tries=TRIES):
    """For every task (place, axis) the reached posture that is farthest from the end stops, nan if none is found."""
    global AXES
    AXES = axes(k)
    n = len(P)
    P, A = np.repeat(P, tries, 0), np.repeat(A, tries, 0)
    Q = rng.uniform(lo, hi, (n * tries, 6))
    Q[:, 0] = rng.uniform(-.5, .5, len(Q))
    live = np.arange(len(Q))
    good = np.zeros(len(Q), bool)
    for _ in range(80):
        p, a, J = fk(k, Q[live])
        c, dot = np.cross(a, A[live]), np.einsum("ij,ij->i", a, A[live])
        c = np.where((dot > 0)[:, None], c, c / np.maximum(np.linalg.norm(c, axis=1), 1e-6)[:, None])
        e = np.c_[P[live] - p, c]
        done = np.abs(e).max(1) < TOL
        good[live[done]] = True
        if done.all():
            break
        live, J, e = live[~done], J[~done], e[~done]
        t = A[live]
        J[:, 3:] -= t[:, :, None] * np.einsum("ni,nij->nj", t, J[:, 3:])[:, None]
        d = np.einsum("nji,nj->ni", J, np.linalg.solve(J @ J.transpose(0, 2, 1) + 1e-9 * np.eye(6), e[:, :, None])[:, :, 0])
        Q[live] += d * np.minimum(1, .4 / np.maximum(np.abs(d).max(1), 1e-12))[:, None]
    Q = (Q + np.pi) % (2 * np.pi) - np.pi
    m = (np.minimum(Q - lo, hi - Q) / (hi - lo))[:, :5].min(1)                              # joint 6 left out: it only turns the tool about its axis (straight gripper) or turns it over
    m[~good | (Q[:, 5] < lo[5]) | (Q[:, 5] > hi[5]) | (m < 0)] = -1
    m = m.reshape(n, tries)
    b = m.argmax(1)
    out = Q.reshape(n, tries, 6)[np.arange(n), b]
    out[m[np.arange(n), b] < 0] = np.nan
    return out


def tasks(base, n=None, seed=None):
    T = sc.job_tasks(n, seed)
    P, A = np.array([t[0] for t in T]), np.array([t[1] for t in T])
    P[:, 2] += BASE0 - base
    return P, A, np.array([t[2] for t in T]), np.array([t[3] for t in T]), np.array([t[4] for t in T])


def one(a):
    name, ch, seed = a
    k = chain(ch)
    P, A, *_ = tasks(ch.get("base", B), seed=seed)
    return name, solve(k, *limits(k, ch), P, A, np.random.default_rng([5, seed or 0]))


def shares(Q, r, z, d):
    ok, o = ~np.isnan(Q[:, 0]), r >= sc.OUT
    f = lambda c: 100 * float(ok[c].mean())  # noqa: E731
    R6 = (d == "down") & (r <= .50)
    far = r[ok & (d == "down")]
    return dict(R6=f(R6), R6_low=f(R6 & (z <= .30)), all=f(ok | True), down=f(d == "down"), deg45=f(d == "45 down"), forward=f(d == "forward"), outer_down=f(o & (d == "down")), outer_45=f(o & (d == "45 down")), outer_forward=f(o & (d == "forward")),
                far_down=float(far.max()) if len(far) else 0.0, far_down_p95=float(np.percentile(far, 95)) if len(far) else 0.0)


if __name__ == "__main__":
    W = sys.argv[1]
    CH = SINGLE if W == "single" else SETS
    seed = None
    if W == "check":
        k = chain({})
        P, A, r, z, d = tasks(B, 200)
        Q = solve(k, *limits(k, {}), P, A, np.random.default_rng(5))
        old = np.array([bool(sc.rj.postures(k, p, a, np.random.default_rng([5, i]), 16)) for i, (p, a) in enumerate(zip(P, A))])
        e = [np.abs(k.tip_pose(q)[0] - p).max() for q, p in zip(Q, P) if not np.isnan(q[0])]
        print("200 tasks: reached, old solver %d, new %d, same verdict %d; largest place error by pinocchio %.1e m" % (old.sum(), (~np.isnan(Q[:, 0])).sum(), (old == ~np.isnan(Q[:, 0])).sum(), max(e)))
        sys.exit()
    with exprec.run(f"study-reach-{W}", question="Which change lets the arm reach the places where the tool must point down?", inputs=[sc.do.BASE, sc.JOBFILE], settings=dict(job=sc.JOB, changes=CH, tries=TRIES, need="R6: 90 % of the tool-down places between 0.30 and 0.50 m")) as x:
        _, _, r, z, d = tasks(B, seed=seed)
        with ProcessPoolExecutor(8) as ex:
            R = dict(ex.map(one, [(k, c, seed) for k, c in CH.items()]))
        S = [dict(change=k) | shares(Q, r, z, d) for k, Q in R.items()]
        for s in S:
            print("%-46s R6 %3.0f %% (below 0.3 m high %3.0f) | reached: all %3.0f, down %3.0f, 45 %3.0f, forward %3.0f | outer: down %3.0f, 45 %3.0f, forward %3.0f | farthest down %.2f m (95 %%: %.2f)" % (s["change"], *(s[k] for k in ("R6", "R6_low", "all", "down", "deg45", "forward", "outer_down", "outer_45", "outer_forward", "far_down", "far_down_p95"))))
        x.table("shares", {k: np.array([s[k] for s in S]) for k in S[0]}, about=dict(change="what is changed; where nothing is said the base stands at the job's height", R6="tool-down places from 0.30 to 0.50 m that are reached, %", R6_low="the same, only up to 0.30 m over the table", far_down="farthest tool-down place that is reached, m"))
        x.table("tasks", dict(task=np.arange(len(r)), radius_m=r, height_m=z, direction=d) | {f"ok_{i}": (~np.isnan(R[k][:, 0])).astype(int) for i, k in enumerate(CH)}, about=dict(task="number of the task") | {f"ok_{i}": f"1: reached with: {k}" for i, k in enumerate(CH)})
        x.finding("Reach by joint ranges only; collisions with the table, the arm itself or a bin are not checked.")
