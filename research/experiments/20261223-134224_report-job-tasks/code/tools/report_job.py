"""The base-side elbow motor on tasks that come from the JOB and not from an arm's joint angles. A task is a place and a direction of the tool: 0.30 to 0.65 m from the base axis, 0 to 0.7 m
high, the tool down, 45 degrees down or forward, each with an even spread of 15 degrees up/down and sideways (the job of tools/elbow_range.py); places and directions drawn evenly. The turn of the
tool about its own axis is free. Of all postures that reach a task, the one that is farthest from the joints' end stops is used: a rule that knows nothing of motors. The arms have the reBot's
lengths, so all of them reach the same tasks with the same joint angles. (A test of 60 tasks showed that about half are out of the reBot's reach, so 9,000 are drawn.) Fixed before the first run: TASKS, SEED, the posture rule, the directions, the percentiles.
Also: how many of the tasks does an elbow that moves only 125 degrees keep (parallelogram), against 180 (belt)?
PYTHONPATH=robotnode/src:linkmsg/src python tools/report_job.py"""
import sys
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
import elbow_range as er  # noqa: E402
import exprec  # noqa: E402
import report_core as rc  # noqa: E402

TASKS, SEED, TRIES, DIRS = 9000, 11, 16, {"down": 90, "45 down": 45, "forward": 0}
R, J4 = rc.dd.REBOT, "damiao_dm_j4340p_2ec_24v"
ARMS = {"reBot RS": (R, {}), "on the upper arm": (R | rc.BASE, {}), "base side": (R | rc.BASE, dict(ground=True)), "base side, losses": (R | rc.BASE, dict(ground=True, loss=True)),
        "base, losses, motor 4 J4340P": (R | rc.BASE | dict(m4=J4), dict(ground=True, loss=True))}
OLD, LOS = "reBot RS", "base side, losses"


def job_tasks(n=TASKS, seed=SEED):
    """n tasks: (place, tool axis, r, z, name of the direction)."""
    g, names = np.random.default_rng(seed), list(DIRS)
    out = []
    for _ in range(n):
        r, z, k = g.uniform(.30, .65), g.uniform(0, .7), names[g.integers(3)]
        u, s = np.radians(DIRS[k] + g.uniform(-15, 15)), np.radians(g.uniform(-15, 15))
        out.append((np.array([r, 0, z]), np.array([np.cos(u) * np.cos(s), np.sin(s), -np.sin(u) * np.cos(s)]), r, z, k))
    return out


def postures(kin, p, t, rng, tries=TRIES):
    """All different joint angles (joint 6 at 0) found from random starts that put the tool at p with its axis along t, inside the joint ranges."""
    lo, hi, found = np.maximum(kin.lower, -np.pi)[:5], np.minimum(kin.upper, np.pi)[:5], []
    for _ in range(tries):
        q = np.r_[rng.uniform(lo, hi), 0.0]
        q[0] = rng.uniform(-.5, .5)
        for _ in range(60):
            J = kin.jacobian(q)
            a = er.SG * J[3:, 5]
            c = np.cross(a, t)
            e = np.r_[p - kin.tip_pose(q)[0], c if a @ t > 0 else c / max(np.linalg.norm(c), 1e-6)]
            if np.abs(e).max() < 1e-5:
                q = np.r_[(q[:5] + np.pi) % (2 * np.pi) - np.pi, 0.0]
                if (q[:5] >= lo).all() and (q[:5] <= hi).all() and all(np.abs(q - x).max() > 1e-2 for x in found):
                    found.append(q)
                break
            B = J[:, :5].copy()
            B[3:] -= np.outer(t, t @ B[3:])
            d = B.T @ np.linalg.solve(B @ B.T + 1e-9 * np.eye(6), e)
            q[:5] += d * min(1, .4 / np.abs(d).max())
    return found


def margin(kin, q):
    lo, hi = np.maximum(kin.lower, -np.pi)[:5], np.minimum(kin.upper, np.pi)[:5]
    return float((np.minimum(q[:5] - lo, hi - q[:5]) / (hi - lo)).min())


def angles(a):
    part, n, seed = a
    kin, T = rc.cd.model(R), job_tasks(n, seed)
    out = []
    for i in part:
        F = postures(kin, T[i][0], T[i][1], np.random.default_rng([seed, i]))
        out.append((max(F, key=lambda q: margin(kin, q)) if F else np.full(6, np.nan), [er.bends(R) - np.degrees(q[2]) for q in F]))
    return out


def all_angles(ex, n=TASKS, seed=SEED):
    r = [x for c in ex.map(angles, [(range(i, min(i + 50, n)), n, seed) for i in range(0, n, 50)]) for x in c]
    return np.array([x[0] for x in r]), [x[1] for x in r]


def as_tasks(T):
    return [(i, None, t[0], None) for i, t in enumerate(T)]


def job(a):
    n, part, Q = a
    d, k = ARMS[n]
    arm = rc.Arm(d, **k)
    if part == "load":
        return a[:2], rc.loads(arm, Q), rc.loads(arm, Q, .85)
    A = rc.starts(arm, as_tasks(job_tasks()), Q)
    pk, s = {"s100": (1, 1), "s85": (.85, 1), "floor": (1e6, 1), "s100_half": (1, .5), "s100_double": (1, 2), "s85_half": (.85, .5), "s85_double": (.85, 2)}[part]
    return a[:2], A["key"], rc.stop(A, arm.K * s, arm.D * np.sqrt(s), arm.peak * pk)


def window(B, w):
    """The best place of an elbow window of w degrees: share of the reached tasks with any posture inside."""
    return max((float(np.mean([any(a <= x <= a + w for x in b) for b in B])), a) for a in np.arange(-20, 165 - w + 1e-9, 1.0))


if __name__ == "__main__":
    with exprec.run("report-job-tasks", question="What does the base-side elbow motor give on tasks drawn from the job, and how many of them does a 125 degree elbow keep?", inputs=[rc.do.BASE],
                    settings=dict(tasks=TASKS, seed=SEED, starts_per_task=TRIES, reach_m=(.30, .65), outer_m=(.55, .65), height_m=(0, .7), directions=DIRS, spread_deg=15, posture="farthest from the joints' end stops", load_kg=rc.LOAD, speed_m_s=1.0, step_s=rc.H, kp_joint=rc.sm.KP, kd_joint=rc.sm.KD,
                                  losses=dict(torque=.1, mass_kg=.3), arms={n: dict(design=d, **k) for n, (d, k) in ARMS.items()}, rule="counted: tasks that are reached and directions that every arm can start")) as x:
        T = job_tasks()
        SV = ("s100", "s85", "floor", "s100_half", "s100_double", "s85_half", "s85_double")
        todo = [(n, p) for p in SV[:3] + ("load",) for n in ARMS] + [(n, p) for p in SV[3:] for n in (OLD, LOS)]
        with ProcessPoolExecutor(8) as ex:
            Q, B = all_angles(ex)
            out = {r[0]: r[1:] for r in ex.map(job, [(n, p, Q) for n, p in todo])}
        r, z, kd = np.array([t[2] for t in T]), np.array([t[3] for t in T]), np.array([t[4] for t in T])
        ok = ~np.isnan(Q).any(1)
        keys = sorted(set.intersection(*(set(out[n, "s100"][0].tolist()) for n in ARMS)))
        W = {(n, p): rc.worst(*out[n, p], len(T), keys) for n, p in todo if p != "load"}
        t, tl = np.flatnonzero(~np.isnan(W[OLD, "s100"])), np.flatnonzero(ok & (r >= .55))
        print("tasks", len(T), "reached", int(ok.sum()), "= %.1f %%" % (100 * ok.mean()), "; with a start", len(t), "; starts", len(keys), "; outer: drawn", int((r >= .55).sum()), "reached", len(tl))
        for k in DIRS:
            m = kd == k
            print("  %-8s drawn %4d reached %4d (outer %3d of %3d) stop counted %4d" % (k, m.sum(), (ok & m).sum(), (ok & m & (r >= .55)).sum(), (m & (r >= .55)).sum(), (kd[t] == k).sum()))
        print("postures per reached task: mean %.2f, share with one only %.1f %%" % (np.mean([len(b) for b in B if b]), 100 * np.mean([len(b) == 1 for b in B if b])))
        Br = [b for b in B if b]
        win = [(w, *window(Br, w)) for w in (105, 115, 125, 130, 140, 150, 160, 180)]
        for w in win:
            print("elbow window %3d deg: keeps %.1f %% of the reached tasks (from %.0f deg)" % (w[0], 100 * w[1], w[2]))
        cl = lambda n, p: np.where(np.isfinite(v := W[n, p][t]), v, 1e4)  # noqa: E731
        V = {n: dict(s100=cl(n, "s100"), s85=cl(n, "s85"), floor=cl(n, "floor"), l100=out[n, "load"][0][tl], l85=out[n, "load"][1][tl]) for n in ARMS}
        for n in (OLD, LOS):
            V[n] |= {p: cl(n, p) for p in SV[3:]}
        rep = lambda i: np.concatenate([[n] * len(i) for n in ARMS])  # noqa: E731
        cat = lambda k: np.concatenate([V[n][k] for n in ARMS])  # noqa: E731
        ab = dict(arm="the arm", task="number of the job task", r_m="distance from the base axis", z_m="height", direction="tool direction before the spread")
        x.table("tasks", dict(arm=rep(t), task=np.tile(t, len(ARMS)), r_m=np.tile(r[t], len(ARMS)), z_m=np.tile(z[t], len(ARMS)), direction=np.tile(kd[t], len(ARMS)), stop_100_mm=cat("s100"), stop_85_mm=cat("s85"), stop_floor_mm=cat("floor")),
                units=dict(r_m="m", z_m="m", stop_100_mm="mm", stop_85_mm="mm", stop_floor_mm="mm"), about=ab | dict(stop_100_mm="stop from 1 m/s with 2 kg, worst direction (10000: does not stop)", stop_85_mm="the same at 85 % torque", stop_floor_mm="the same, torque unlimited"), note="Job tasks that are reached.")
        x.table("outer", dict(arm=rep(tl), task=np.tile(tl, len(ARMS)), r_m=np.tile(r[tl], len(ARMS)), z_m=np.tile(z[tl], len(ARMS)), direction=np.tile(kd[tl], len(ARMS)), load_100_kg=cat("l100"), load_85_kg=cat("l85")), units=dict(r_m="m", z_m="m", load_100_kg="kg", load_85_kg="kg"),
                about=ab | dict(load_100_kg="largest load moved at 2 m/s2", load_85_kg="the same at 85 % torque"), note="Job tasks at 0.55 to 0.65 m that are reached.")
        x.table("gains", dict(arm=np.repeat([OLD, LOS], len(t)), task=np.tile(t, 2)) | {f"{p}_mm": np.concatenate([V[OLD][p], V[LOS][p]]) for p in SV[3:]}, units={f"{p}_mm": "mm" for p in SV[3:]}, about=dict(arm="the arm", task="number of the job task") | {f"{p}_mm": "stop, joint stiffness " + ("x 0.5" if "half" in p else "x 2") + ", torque " + p[1:4].strip("_") + " %" for p in SV[3:]}, note="Damping times the root of the factor.")
        x.table("windows", dict(window_deg=np.array([w[0] for w in win]), kept_pct=np.array([100 * w[1] for w in win]), from_deg=np.array([w[2] for w in win])), units=dict(window_deg="deg", kept_pct="%", from_deg="deg"), about=dict(window_deg="range of the elbow", kept_pct="reached job tasks with a posture inside", from_deg="start of the best window, 0 = straight"))
        x.table("drawn", dict(task=np.arange(len(T)), r_m=r, z_m=z, direction=kd, reached=ok.astype(int), postures=np.array([len(b) for b in B])) | {f"q{j + 1}_rad": np.where(ok, Q[:, j], 99.0) for j in range(5)}, units=dict(r_m="m", z_m="m") | {f"q{j + 1}_rad": "rad" for j in range(5)}, about=ab | dict(reached="1: inside the joint ranges", postures="different postures found") | {f"q{j + 1}_rad": "joint angle (99: not reached)" for j in range(5)}, note="Every drawn task.")
        for m, tb, c, p, un, lab, b in (("load", "outer", "load_100_kg", "p10", "kg", "Load, 90 % of the outer tasks", "higher"), ("load_85", "outer", "load_85_kg", "p10", "kg", "Load at 85 % torque", "higher"), ("load_85_typical", "outer", "load_85_kg", "median", "kg", "Load at 85 % torque, typical", "higher"), ("stop", "tasks", "stop_100_mm", "p90", "mm", "Stop, 90 % of the tasks", "lower"),
                                     ("stop_typical", "tasks", "stop_100_mm", "median", "mm", "Stop, typical", "lower"), ("stop_85", "tasks", "stop_85_mm", "p90", "mm", "Stop at 85 % torque", "lower"), ("stop_85_typical", "tasks", "stop_85_mm", "median", "mm", "Stop at 85 % torque, typical", "lower"), ("floor", "tasks", "stop_floor_mm", "p90", "mm", "Floor of the gains", "lower"), ("floor_typical", "tasks", "stop_floor_mm", "median", "mm", "Floor of the gains, typical", "lower")):
            x.metric(m, tb, c, p, by="arm", unit=un, label=lab, better=b, reference=OLD)
        for n in ARMS:
            print("%-30s" % n, "load100/85 %.2f %.2f typ %.2f %.2f | stop100/85 %.1f %.1f typ %.1f %.1f | floor %.1f %.1f | no stop %d %d" % (*(np.percentile(V[n][k], 10) for k in ("l100", "l85")), *(np.median(V[n][k]) for k in ("l100", "l85")), *(np.percentile(V[n][k], 90) for k in ("s100", "s85")), *(np.median(V[n][k]) for k in ("s100", "s85")), np.percentile(V[n]["floor"], 90), np.median(V[n]["floor"]), (V[n]["s100"] >= 1e4).sum(), (V[n]["s85"] >= 1e4).sum()))
        C = []
        for a, b in [(n, OLD) for n in list(ARMS)[1:]] + [("base side, losses", "on the upper arm"), ("base, losses, motor 4 J4340P", LOS)]:
            ks = [("l100", 10), ("l85", 10), ("l100", 50), ("l85", 50), ("s100", 90), ("s100", 50), ("s85", 90), ("s85", 50), ("floor", 90)] + ([(p, q) for p in SV[3:] for q in (90, 50)] if (a, b) == (LOS, OLD) else [])
            for k, p in ks:
                wr = 100 * float(np.mean(V[a][k] < V[b][k] if k[0] == "l" else V[a][k] > V[b][k]))
                C.append((a, b, k, p, float(np.percentile(V[b][k], p)), float(np.percentile(V[a][k], p)), *rc.paired(V[a][k], V[b][k], p), wr))
                print("%-29s against %-17s %-11s p%d %7.2f -> %7.2f %+6.1f %% [%+.1f, %+.1f] worse in %4.1f %%" % C[-1])
        x.table("changes", dict(zip(("arm", "against", "value", "percentile", "from_value", "to_value", "change_pct", "low_pct", "high_pct", "worse_share_pct"), map(np.array, zip(*C)))), units=dict(change_pct="%", low_pct="%", high_pct="%", worse_share_pct="%"),
                about=dict(arm="the arm", against="compared with", value="l: load (kg), s: stop (mm), 100 or 85 % torque; half, double: joint stiffness; floor: unlimited torque", percentile="percentile of the tasks", from_value="value of the reference", to_value="value of the arm", change_pct="change", low_pct="95 % interval from drawing the tasks again (sampling error only)", high_pct="its upper end", worse_share_pct="share of the tasks where the arm is worse"))
        for k in DIRS:
            m, ml = kd[t] == k, kd[tl] == k
            if not ml.any():
                print(k, "no outer task reached; stop85 %+.0f %% (%d tasks)" % (rc.paired(V[LOS]["s85"][m], V[OLD]["s85"][m], 90)[0], m.sum()))
                continue
            print("%-8s load85 %+.0f %% stop85 %+.0f %% (p10, p90; %d, %d tasks)" % (k, rc.paired(V[LOS]["l85"][ml], V[OLD]["l85"][ml], 10)[0], rc.paired(V[LOS]["s85"][m], V[OLD]["s85"][m], 90)[0], ml.sum(), m.sum()))
        x.chart("bars", metric="load_85", title="Load on job tasks, 85 % torque"), x.chart("bars", metric="stop_85", title="Stop on job tasks, 85 % torque")
        x.finding("Calculated; losses assumed; ideal controller without delay; no collisions. This set of tasks was fixed before the run and decides the main claim of research/report.")
