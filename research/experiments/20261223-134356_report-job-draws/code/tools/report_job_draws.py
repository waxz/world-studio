"""The limits of the main claim of research/report under random errors, on the JOB tasks (tools/report_job.py) and with the driver's limit fixed at 85 % of the peak: motor data (the same error for the
same motor type in both arms), torque loss 5 to 20 % and 0.1 to 0.6 kg of parts for the base side. The shares are printed for many limits, so that the choice of a limit can be checked.
PYTHONPATH=robotnode/src:linkmsg/src python tools/report_job_draws.py"""
import sys
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
import exprec  # noqa: E402
import report_core as rc  # noqa: E402
import report_draws as rd  # noqa: E402
import report_job as rj  # noqa: E402

SET = rd.SET | dict(draws=300, poses=None, pose_seed=None, tasks=2000, task_seed=rj.SEED + 1, driver_share=(.85, .85))


def job(a):
    s, Q = a
    r = np.random.default_rng(5000 + s)
    ev = lambda k: float(np.exp(r.uniform(*np.log(SET[k]))))  # noqa: E731
    f = {m: dict(peak=ev("peak"), m=ev("mass"), jref=ev("inertia_rs00" if m.endswith("00") else "inertia")) for m in rd.MOT}
    loss, kg = (float(r.uniform(*SET[k])) for k in ("loss", "extra_kg"))
    for m in rd.MOT:
        for k, v in f[m].items():
            rc.do.CAT[m][k] = rd.CAT0[m][k] * v
    J = rj.job_tasks(SET["tasks"], SET["task_seed"])
    T, outer, A, out = rj.as_tasks(J), np.array([t[2] >= .55 for t in J]) & ~np.isnan(Q).any(1), [], []
    for ground in (False, True):
        a = rc.Arm(rc.dd.REBOT | (rc.BASE if ground else {}), ground=ground)
        a.peak = a.peak * .85
        if ground:
            rc.add_mass(a.joint, 1, kg, [-.118, 0, -.03])
            a.peak = a.peak * [1, 1, 1 - loss, 1, 1, 1]
        A.append((a, rc.starts(a, T, Q), rc.loads(a, Q[outer])))
    keys = np.intersect1d(A[0][1]["key"], A[1][1]["key"])
    for a, S, L in A:
        w = rc.worst(S["key"], rc.stop(S, a.K, a.D, a.peak), len(T), keys)
        w = w[~np.isnan(w)]
        out += [rd.PCT(L, 10), rd.PCT(w, 90), rd.PCT(w, 50)]
    return [s, f[rd.MOT[0]]["peak"], f[rd.MOT[1]]["peak"], loss, kg, *out]


if __name__ == "__main__":
    with exprec.run("report-job-draws", question="In how many random draws are the limits of the main claim met on the job tasks at 85 % torque?", inputs=[rc.do.BASE], settings=SET) as x:
        with ProcessPoolExecutor(8) as ex:
            Q, _ = rj.all_angles(ex, SET["tasks"], SET["task_seed"])
            ok = ~np.isnan(Q).any(1)
            print("tasks", len(Q), "reached", int(ok.sum()), "outer reached", int((ok & np.array([t[2] >= .55 for t in rj.job_tasks(SET["tasks"], SET["task_seed"])])).sum()))
            V = np.array(list(ex.map(job, [(s, Q) for s in range(SET["draws"])], chunksize=2)))
        c = ["draw", "peak_rs06", "peak_rs00", "loss", "extra_kg", "load_now_kg", "stop_now_mm", "typical_now_mm", "load_base_kg", "stop_base_mm", "typical_base_mm"]
        D = dict(zip(c, V.T))
        D |= dict(load_change_pct=100 * (D["load_base_kg"] / D["load_now_kg"] - 1), stop_change_pct=100 * (D["stop_base_mm"] / D["stop_now_mm"] - 1), typical_change_pct=100 * (D["typical_base_mm"] / D["typical_now_mm"] - 1))
        x.table("draws", D, units={k: "kg" if k.endswith("kg") else "mm" if k.endswith("mm") else "%" for k in D if k.endswith(("kg", "mm", "pct"))}, about={k: k.replace("_", " ") for k in D}, note="now: reBot; base: base side with drawn losses. 85 % torque. 10000 mm: more than 10 % of the tasks do not stop.")
        for k in ("load_change_pct", "stop_change_pct", "typical_change_pct"):
            for p in ("p10", "median", "p90"):
                x.metric(f"{k[:-4]}_{p}", "draws", k, p, unit="%", label=f"{k[:-4].replace('_', ' ')}, {p} of the draws")
            print(k, "5, 10, 50, 90, 95 %% of the draws: %+.1f %+.1f %+.1f %+.1f %+.1f" % tuple(np.percentile(D[k], [5, 10, 50, 90, 95])))
        L, S = D["load_change_pct"], D["stop_change_pct"]
        for a in (0, 10, 15, 20, 25, 30, 35, 40, 50):
            print("load >= +%d %%: %.1f %%; and stop not longer: %.1f %%; and stop <= -10 %%: %.1f %%; and stop <= -25 %%: %.1f %%" % (a, *(100 * np.mean(m) for m in (L >= a, (L >= a) & (S <= 0), (L >= a) & (S <= -10), (L >= a) & (S <= -25)))))
        print("stop not longer %.1f %%; typical stop not longer %.1f %%; reBot moves 2 kg in %.1f %%, base side in %.1f %%; reBot does not stop (p90) in %d draws" % (100 * np.mean(S <= 0), 100 * np.mean(D["typical_change_pct"] <= 0), 100 * np.mean(D["load_now_kg"] >= 2), 100 * np.mean(D["load_base_kg"] >= 2), int((D["stop_now_mm"] >= 1e4).sum())))
        x.finding("The ranges are assumptions, not measured spreads. Errors of the model itself are not drawn.")
