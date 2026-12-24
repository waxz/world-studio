"""Explains tools/report_job.py and report_job_draws.py, on the same job tasks, 85 % torque: (1) which motor limits the load of each arm; (2) heat: the torque that holds 2 kg, RMS over the tasks, per motor;
(3) which unknown value moves the gain: one value at a time to the ends of its assumed range, all others nominal.
PYTHONPATH=robotnode/src:linkmsg/src python tools/report_job_limits.py"""
import sys
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
import exprec  # noqa: E402
import report_core as rc  # noqa: E402
import report_draws as rd  # noqa: E402
import report_job as rj  # noqa: E402

N, SEED = 3000, rj.SEED + 1
NOM = dict(rs06_peak=1, rs00_peak=1, rs06_inertia=1, rs00_inertia=1, rs06_mass=1, rs00_mass=1, loss=.1, extra_kg=.3)
CASES = [("nominal", {})] + [(k, {k: v}) for k, r in (("rs06_peak", (.9, 1.1)), ("rs00_peak", (.9, 1.1)), ("rs06_inertia", (.5, 2)), ("rs00_inertia", (.5, 5, 20)), ("rs06_mass", (.97, 1.03)), ("loss", (0, .05, .15, .2)), ("extra_kg", (.1, .6))) for v in r]


def limiting(arm, q):
    """(load, number of the motor that stops it) at 85 %: the load again with each motor alone unlimited; the one that raises it is the limit."""
    pk = .85 * arm.peak
    f = lambda p: rc.da.dyn_payload(arm.kin, q, arm.jref, rc.UP, rc.cm.ACCEL, p)  # noqa: E731
    return f(pk), int(np.argmax([f(np.where(np.arange(6) == j, 1e3, pk)) for j in range(6)])) + 1


def limits(a):
    n, Q = a
    d, k = rj.ARMS[n]
    arm = rc.Arm(d, **k)
    L = [limiting(arm, q) for q in Q]
    H = np.array([arm.kin.inverse_dynamics(q, rc.Z6, rc.Z6) + rc.LOAD * rc.cm.G0 * arm.kin.jacobian(q)[2] for q in Q])
    return n, np.array(L), H, arm.rated


def one(a):
    v, Q = NOM | a[0], a[1]
    for m, c in zip(rd.MOT, ("rs06", "rs00")):
        for k, s in (("peak", "peak"), ("m", "mass"), ("jref", "inertia")):
            rc.do.CAT[m][k] = rd.CAT0[m][k] * v[f"{c}_{s}"]
    J = rj.job_tasks(N, SEED)
    T, o, A, out = rj.as_tasks(J), np.array([t[2] >= .55 for t in J]) & ~np.isnan(Q).any(1), [], []
    for ground in (False, True):
        a = rc.Arm(rc.dd.REBOT | (rc.BASE if ground else {}), ground=ground)
        a.peak = .85 * a.peak
        if ground:
            rc.add_mass(a.joint, 1, v["extra_kg"], [-.118, 0, -.03])
            a.peak = a.peak * [1, 1, 1 - v["loss"], 1, 1, 1]
        A.append((a, rc.starts(a, T, Q), rc.loads(a, Q[o])))
    keys = np.intersect1d(A[0][1]["key"], A[1][1]["key"])
    for a, S, L in A:
        w = rc.worst(S["key"], rc.stop(S, a.K, a.D, a.peak), len(T), keys)
        out += [np.percentile(L, 10), rd.PCT(w[~np.isnan(w)], 90)]
    return out


if __name__ == "__main__":
    with exprec.run("report-job-limits", question="Which motor limits the load on job tasks, what happens to the heat, and which unknown value moves the gain most?", inputs=[rc.do.BASE], settings=dict(tasks=N, seed=SEED, nominal=NOM, cases=[f"{a} {b}" for a, b in CASES], torque_share=.85)) as x:
        J = rj.job_tasks(N, SEED)
        with ProcessPoolExecutor(8) as ex:
            Q, _ = rj.all_angles(ex, N, SEED)
            ok = ~np.isnan(Q).any(1)
            o = np.array([t[2] >= .55 for t in J])[ok]
            LI = {r[0]: r[1:] for r in ex.map(limits, [(n, Q[ok]) for n in rj.ARMS])}
            V = np.array(list(ex.map(one, [(b, Q) for _, b in CASES])))
        print("tasks", N, "reached", int(ok.sum()), "outer", int(o.sum()))
        for n, (L, H, rated) in LI.items():
            m, low = L[o, 1].astype(int), L[o, 0] <= np.percentile(L[o, 0], 20)
            print("%-30s limit (motor: %% of the outer tasks) %s | in the weakest fifth %s" % (n, {j: round(100 * float(np.mean(m == j))) for j in range(1, 7) if (m == j).any()}, {j: round(100 * float(np.mean(m[low] == j))) for j in range(1, 7) if (m[low] == j).any()}))
            print("%-30s holding 2 kg, RMS N m %s; share of the rated torque %s; tasks within the rated torque %.0f %%" % ("", np.sqrt((H ** 2).mean(0)).round(2), (np.sqrt((H ** 2).mean(0)) / rated).round(2), 100 * np.mean((np.abs(H) <= rated).all(1))))
        x.table("limit", dict(arm=np.concatenate([[n] * len(Q[ok]) for n in LI]), task=np.tile(np.flatnonzero(ok), len(LI)), outer=np.tile(o.astype(int), len(LI)), load_kg=np.concatenate([v[0][:, 0] for v in LI.values()]), motor=np.concatenate([v[0][:, 1].astype(int) for v in LI.values()]), **{f"hold{j + 1}_nm": np.concatenate([v[1][:, j] for v in LI.values()]) for j in range(6)}),
                units=dict(load_kg="kg") | {f"hold{j}_nm": "N m" for j in range(1, 7)}, about=dict(arm="the arm", task="number", outer="1: 0.55 to 0.65 m", load_kg="largest load, 85 %", motor="the motor that limits it") | {f"hold{j}_nm": f"torque of motor {j}, 2 kg at rest" for j in range(1, 7)}, note="Job tasks that are reached.")
        dl, ds = 100 * (V[:, 2] / V[:, 0] - 1), 100 * (V[:, 3] / V[:, 1] - 1)
        for (a, b), v, l_, s_ in zip(CASES, V, dl, ds):
            print("%-14s %-6s reBot %.2f kg %.0f mm | base side %.2f kg %.0f mm | load %+.1f %% stop %+.1f %%" % (a, next(iter(b.values()), ""), v[0], v[1], v[2], v[3], l_, s_))
        x.table("one_at_a_time", dict(value=np.array([a for a, _ in CASES]), setting=np.array([float(next(iter(b.values()), np.nan)) if b else 0. for _, b in CASES]), load_now_kg=V[:, 0], stop_now_mm=V[:, 1], load_base_kg=V[:, 2], stop_base_mm=V[:, 3], load_change_pct=dl, stop_change_pct=ds), units=dict(load_now_kg="kg", load_base_kg="kg", stop_now_mm="mm", stop_base_mm="mm", load_change_pct="%", stop_change_pct="%"),
                about=dict(value="the value that is changed", setting="factor, share or kg", load_now_kg="reBot", stop_now_mm="reBot", load_base_kg="base side", stop_base_mm="base side", load_change_pct="base side against reBot", stop_change_pct="the same"))
        x.metric("load", "limit", "load_kg", "p10", by="arm", unit="kg", label="Load, all job tasks", better="higher")
        x.finding("Explains the other two runs; the ranges are assumptions.")
