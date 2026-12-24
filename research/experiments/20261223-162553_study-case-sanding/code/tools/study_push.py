"""Case 3, sanding: a steady push F along the tool axis with the tool's mass in the hand. tau = g(q) + m g J_z^T + J^T F u (the arm pushes with F u). The largest push of each task is where the first motor reaches its limit:
at 85 % of the peak torque (short) and at the rated torque (for hours). A second formula is the check: MuJoCo with the reaction force -F u on the tool.
PYTHONPATH=robotnode/src:linkmsg/src python tools/study_push.py --job tools/study_job_sanding.yaml"""
from concurrent.futures import ProcessPoolExecutor

import numpy as np
import study_case as ca
import study_core as sc

import exprec

F, M = sc.JOB["push_n"], sc.LOAD


def push(a):
    """{limit: (largest push N, motor)} of every task; nan: not reached; 0: the weight alone is too much."""
    k, ch, Q = a
    arm, T, out = sc.Arm(ch, Q), sc.job_tasks(), {}
    Q = Q.copy()
    if v := ch.get("window"):
        b = sc.bend_deg(Q, arm.d["lf"])
        Q[~((b >= v[0]) & (b <= v[1]))] = np.nan
    g, c = np.full((len(Q), 6), np.nan), np.full((len(Q), 6), np.nan)
    for i, q in enumerate(Q):
        if not np.isnan(q).any():
            J = arm.kin.jacobian(q)[:3]
            g[i], c[i] = arm.kin.inverse_dynamics(q, sc.Z6, sc.Z6) + M * sc.G0 * J[2], J.T @ T[i][1]
    for n, lim in (("short", sc.SHARE * arm.peak - arm.sfr), ("hours", arm.rated - arm.sfr)):
        with np.errstate(divide="ignore", invalid="ignore"):
            m = np.where(np.abs(c) > 1e-9, np.where(c > 0, lim - g, lim + g) / np.abs(c), np.inf)
        m = np.where(np.abs(g) > lim, 0.0, m)
        out[n] = np.where(np.isnan(g[:, 0]), np.nan, m.min(1)), m.argmin(1) + 1
    return k, out, arm.usd(), (g, c, arm.peak, arm.sfr)


if __name__ == "__main__":
    import mujoco as mj
    import study_mujoco as mu
    with exprec.run("study-case-sanding", question="Can the arm push 47.6 N along the tool axis, for a short time and for hours?", inputs=[sc.do.BASE, sc.JOBFILE, sc.lib.FILE], settings=dict(job=sc.JOB, changes=ca.ARMS)) as x:
        with ProcessPoolExecutor(8) as ex:
            Q = sc.angles(ex, [(1.0,) * 4])[(1.0,) * 4]
            R = {k: (o, u, z) for k, o, u, z in ex.map(push, [(k, c, Q) for k, c in ca.ARMS.items()])}
        T = sc.job_tasks()
        d = np.array([t[4] for t in T])
        rows, raw = [], []
        for k, (o, u, _) in R.items():
            for n in ("short", "hours"):
                v, j = o[n]
                ok = ~np.isnan(v)
                r = dict(change=k, limit=n, extra_usd=u - R["reBot"][1], p10=np.percentile(v[ok], 10), median=np.median(v[ok]), share_ok=100 * (v[ok] >= F).mean(), share_15=100 * (v[ok] >= 15).mean(), share_5=100 * (v[ok] >= 5).mean())
                r |= {f"ok_{w}": 100 * (v[ok & (d == w)] >= F).mean() for w in sc.JOB["directions_deg"]}
                r |= {f"j{i}": 100 * (j[ok] == i).mean() for i in range(1, 7)}
                rows.append(r)
                raw += [(k, n, i, v[i]) for i in np.flatnonzero(ok)]
                print("%-40s %-5s push p10 %5.1f  median %5.1f N | tasks with %.1f N %3.0f %% (down %3.0f, 45 %3.0f, forward %3.0f) | 15 N %3.0f %% | limited by J2 %.0f J3 %.0f J4 %.0f J5 %.0f %%" % (k[:40], n, r["p10"], r["median"], F, r["share_ok"], r["ok_down"], r["ok_45 down"], r["ok_forward"], r["share_15"], r["j2"], r["j3"], r["j4"], r["j5"]))
        x.table("pushes", {n: np.array(v) for n, v in zip(("change", "limit", "task", "push_n"), zip(*raw))}, units=dict(push_n="N"), about=dict(change="the arm", limit="short: 85 % of the peak torque; hours: rated torque", task="number of the job task", push_n="largest push along the tool axis"))
        x.table("summary", {k: np.array([r[k] for r in rows]) for k in rows[0]}, about=dict(change="the arm", share_ok="% of reached tasks with the push of the job"))
        # MuJoCo: the reaction of the surface on the tool, reBot
        arm = sc.Arm({})
        m, dd, a, b = mu.model(arm, M)
        worst = []
        lim = sc.SHARE * arm.peak
        v = R["reBot"][0]["short"][0]
        for i in np.flatnonzero(v > 0)[::20]:
            dd.qpos[a], dd.qvel[a], dd.qacc[a] = Q[i], 0, 0
            dd.xfrc_applied[:] = 0
            dd.xfrc_applied[b, :3] = -v[i] * T[i][1]
            mj.mj_inverse(m, dd)
            t = dd.qfrc_inverse.copy()                                                    # mj_inverse leaves applied forces out: they are taken off here
            f = np.zeros(m.nv)
            mj.mj_applyFT(m, dd, dd.xfrc_applied[b, :3], np.zeros(3), dd.xpos[b], b, f)
            worst.append(np.max(np.abs((t - f)[a]) / lim))
        print("MuJoCo: the worst motor at the largest push stands at %.6f to %.6f of its limit (%d tasks)" % (min(worst), max(worst), len(worst)))
        x.finding("Calculated. The sander's mass (1 kg), the places and the directions are assumed. No vibration.")
