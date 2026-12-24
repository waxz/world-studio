"""Load and stop of the arms of research/report on the SAME tool tasks (place and direction of the tool; joint angles solved for each arm), at 100 % and 85 % of the motors' peak torque and
with unlimited torque (what is left then comes from the gains alone). Questions: (1) is arm 1 better than the reBot, or only shorter? The reBot with its upper arm cut to arm 1's reach is the
control. (2) What does the base-side elbow motor give at 85 %? (3) How near are the stops to the floor of the gains? (4) What does an obvious design by hand give (base side, stronger motor 4)?
Every arm has the same stiffness and damping in its JOINTS. Rules: only tasks and directions that every arm can do; motor speeds up to 10 rad/s.
PYTHONPATH=robotnode/src:linkmsg/src python tools/report_reach.py"""
import sys
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
import design_task as dt  # noqa: E402
import exprec  # noqa: E402
import report_core as rc  # noqa: E402

POSES, SEED = 6000, 1
F1 = rc.shorter(rc.level_reach(rc.ARM1))
R, J4, R6 = rc.dd.REBOT, "damiao_dm_j4340p_2ec_24v", "robstride_rs06"
ARMS = {"reBot RS": (R, {}), "reBot, upper arm cut": (R | dict(lu=F1), {}), "arm 1": (rc.ARM1, {}), "arm 2": (rc.ARM2, {}), "on the upper arm": (R | rc.BASE, {}),
        "base side": (R | rc.BASE, dict(ground=True)), "base side, losses": (R | rc.BASE, dict(ground=True, loss=True)), "reBot, motor 4 RS06": (R | dict(m4=R6), {}),
        "base, losses, motor 4 J4340P": (R | rc.BASE | dict(m4=J4), dict(ground=True, loss=True)), "base, losses, motor 4 RS06": (R | rc.BASE | dict(m4=R6), dict(ground=True, loss=True))}
G1 = ("reBot RS", "on the upper arm", "base side", "base side, losses", "reBot, motor 4 RS06", "base, losses, motor 4 J4340P", "base, losses, motor 4 RS06")   # the reBot's lengths: every task counts
GROUPS = {"lengths as now": G1, "equal reach": ("reBot RS", "reBot, upper arm cut", "arm 1"), "strong": ("reBot RS", "arm 2")}   # (other lengths: some of the tool poses are out of the joint ranges)
PAIRS = [(g, n, "reBot RS") for g, m in GROUPS.items() for n in m[1:]] + [("equal reach", "arm 1", "reBot, upper arm cut"), ("lengths as now", "base, losses, motor 4 J4340P", "base side, losses"), ("lengths as now", "base, losses, motor 4 RS06", "base side, losses")]


def angles(n):
    d, k = ARMS[n]
    return rc.reach_tasks(rc.Arm(d, **k), rc.tasks(POSES, SEED))


def job(a):
    n, part, Q = a
    d, k = ARMS[n]
    arm, T = rc.Arm(d, **k), rc.tasks(POSES, SEED)
    if part == "load":
        return a[:2], rc.loads(arm, Q), rc.loads(arm, Q, .85)
    A = rc.starts(arm, T, Q)
    p = dict(s100=arm.peak, s85=.85 * arm.peak, floor=1e9 * np.ones(6))[part]
    return a[:2], A["key"], rc.stop(A, arm.K, arm.D, p)


if __name__ == "__main__":
    with exprec.run("report-equal-reach", question="Are the new arms still better at the same tool tasks, at equal reach and at 85 % torque, and how much of the stop comes from the gains alone?", inputs=[rc.do.BASE, rc.NEW],
                    settings=dict(poses=POSES, pose_seed=SEED, load_kg=rc.LOAD, speed_m_s=1.0, step_s=rc.H, kp_joint=rc.sm.KP, kd_joint=rc.sm.KD, torque_shares=(1, .85, "unlimited"), upper_arm_factor_equal_reach=F1, arms={n: dict(design=d, **k) for n, (d, k) in ARMS.items()},
                                  losses=dict(torque=.1, mass_kg=.3), groups=GROUPS, rule="in each group: tasks that every arm reaches, starts that every arm can make")) as x:
        T = rc.tasks(POSES, SEED)
        with ProcessPoolExecutor(8) as ex:
            Q = dict(zip(ARMS, ex.map(angles, ARMS)))
            out = {r[0]: r[1:] for r in ex.map(job, [(n, p, Q[n]) for p in ("s100", "s85", "floor", "load") for n in ARMS])}
        r, S, Lo = np.array([np.hypot(*a[2][:2]) for a in T]), {}, {}
        for g, names in GROUPS.items():
            keys = sorted(set.intersection(*(set(out[n, p][0].tolist()) for n in names for p in ("s100",))))
            W = {(n, p): rc.worst(*out[n, p], len(T), keys) for n in names for p in ("s100", "s85", "floor")}
            t = np.flatnonzero(~np.isnan(W["reBot RS", "s100"]))
            print(g, ": tasks", len(T), "reached", {n: int((~np.isnan(Q[n]).any(1)).sum()) for n in names}, "counted", len(t), "starts", len(keys), "at 0.55 to 0.65 m", int((r[t] >= .55).sum()))
            tl = np.flatnonzero(np.all([~np.isnan(Q[n]).any(1) for n in names], 0) & (r >= .55))          # (a load needs no start: every task that the group reaches)
            for n in names:
                Lo[g, n] = dict(l100=out[n, "load"][0][tl], l85=out[n, "load"][1][tl], t=tl, r=r[tl])
                S[g, n] = {p: np.where(np.isfinite(w := W[n, p][t]), w, 1e4) for p in ("s100", "s85", "floor")} | dict(t=t, r=r[t])
        NAME = {k: f"{k[1]} ({k[0]})" for k in S}
        cat = lambda k: np.concatenate([v[k] for v in S.values()])  # noqa: E731
        col = dict(arm=np.concatenate([[NAME[k]] * len(v["t"]) for k, v in S.items()]), task=cat("t"), r_m=cat("r"), stop_100_mm=cat("s100"), stop_85_mm=cat("s85"), stop_floor_mm=cat("floor"))
        u, ab = dict(r_m="m", stop_100_mm="mm", stop_85_mm="mm", stop_floor_mm="mm"), dict(arm="the arm (the group of arms that share the tasks)", task="number of the tool task", r_m="tool's distance from the base axis",
                 stop_100_mm="stop from 1 m/s with 2 kg, worst direction, full peak torque (10000: does not stop)", stop_85_mm="the same at 85 %", stop_floor_mm="the same, torque unlimited: the gains' floor")
        x.table("tasks", col, units=u, about=ab, note="The same tool tasks and directions for all arms, 0.3 to 0.65 m.")
        cl = lambda k: np.concatenate([v[k] for v in Lo.values()])  # noqa: E731
        x.table("outer", dict(arm=np.concatenate([[NAME[k]] * len(v["t"]) for k, v in Lo.items()]), task=cl("t"), r_m=cl("r"), load_100_kg=cl("l100"), load_85_kg=cl("l85")), units=dict(r_m="m", load_100_kg="kg", load_85_kg="kg"),
                about=dict(arm=ab["arm"], task=ab["task"], r_m=ab["r_m"], load_100_kg="largest load moved at 2 m/s2, full peak torque", load_85_kg="the same at 85 %"), note="Every task at 0.55 to 0.65 m that all arms of the group reach.")
        for m, tb, c, p, un, lab, b in (("load", "outer", "load_100_kg", "p10", "kg", "Load in 90 % of the outer tasks", "higher"), ("load_85", "outer", "load_85_kg", "p10", "kg", "Load at 85 % torque", "higher"), ("stop", "tasks", "stop_100_mm", "p90", "mm", "Stop, 90 % of the tasks", "lower"),
                                     ("stop_typical", "tasks", "stop_100_mm", "median", "mm", "Stop, typical task", "lower"), ("stop_85", "tasks", "stop_85_mm", "p90", "mm", "Stop at 85 % torque, 90 % of the tasks", "lower"), ("stop_85_typical", "tasks", "stop_85_mm", "median", "mm", "Stop at 85 % torque, typical", "lower"),
                                     ("floor", "tasks", "stop_floor_mm", "p90", "mm", "Floor of the gains, 90 % of the tasks", "lower"), ("floor_typical", "tasks", "stop_floor_mm", "median", "mm", "Floor of the gains, typical", "lower")):
            x.metric(m, tb, c, p, by="arm", unit=un, label=lab, better=b, reference="reBot RS (lengths as now)")
        x.table("arms", dict(arm=np.array(list(ARMS)), price_usd=np.array([float(dt.price(d)) for d, _ in ARMS.values()]), reach_m=np.array([rc.level_reach(d) for d, _ in ARMS.values()]), moving_kg=np.array([sum(p[0] for q in rc.do.lumps(d).values() for p in q) + (.3 if k.get("loss") else 0) for d, k in ARMS.values()])),
                units=dict(price_usd="USD", reach_m="m", moving_kg="kg"), about=dict(arm="the arm", price_usd="the six motors, without the parts of a linkage", reach_m="level reach", moving_kg="links 2 to 5 with their motors"))
        C = []
        for g, a, b in PAIRS:
            A_, B_ = S[g, a] | {k: Lo[g, a][k] for k in ("l100", "l85")}, S[g, b] | {k: Lo[g, b][k] for k in ("l100", "l85")}
            for k, p in (("l100", 10), ("l85", 10), ("s100", 90), ("s100", 50), ("s85", 90), ("s85", 50), ("floor", 90)):
                c = rc.paired(A_[k], B_[k], p)
                wr = 100 * float(np.mean(A_[k] > B_[k])) if k[0] != "l" else 100 * float(np.mean(A_[k] < B_[k]))
                C.append((g, a, b, k, p, *c, wr))
                print("%-15s %-30s against %-22s %-5s p%d %+6.1f %% [%+.1f, %+.1f]  worse in %4.1f %%" % C[-1])
        x.table("changes", dict(zip(("group", "arm", "against", "value", "percentile", "change_pct", "low_pct", "high_pct", "worse_share_pct"), map(np.array, zip(*C)))), units=dict(change_pct="%", low_pct="%", high_pct="%", worse_share_pct="%"),
                about=dict(group="arms that share the tasks", arm="the arm", against="compared with", value="l: load, s: stop, 100 or 85 % torque; floor: unlimited torque", percentile="percentile of the tasks", change_pct="change", low_pct="95 % interval from drawing the tasks again (sampling error only)", high_pct="its upper end", worse_share_pct="share of the tasks where the arm is worse"))
        x.chart("bars", metric="stop", title="Stop with 2 kg"), x.chart("bars", metric="load", title="Load, outer zone")
        x.finding("Calculated; ideal controller without delay; losses assumed; no collisions, no end stops. The J4340P turns at most 5.4 rad/s at 24 V: its speed limit is not in the stop.")
