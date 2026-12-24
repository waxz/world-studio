"""Why do the random poses (tools/report_reach.py) and the job tasks (tools/report_job.py) give such different gains for the base-side elbow motor? Random JOINT angles fall often on postures near a
singular one (elbow almost straight), where a small motion of the tool needs a large motion of the joints; places drawn evenly do so rarely. Measured: the smallest singular value of the 6 x 6 Jacobian
(metres and radians mixed: used only to sort postures of the same arm). Then the gain again without the postures below LIMIT, and only for job-like tool directions and heights.
PYTHONPATH=robotnode/src:linkmsg/src python tools/report_sets.py"""
import sys
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
import exprec  # noqa: E402
import report_core as rc  # noqa: E402
import report_job as rj  # noqa: E402

POSES, SEED, LIMIT, JOB_N = 6000, 1, .02, 3000


def smallest(kin, Q):
    return np.array([np.nan if np.isnan(q).any() else np.linalg.svd(kin.jacobian(q), compute_uv=False)[-1] for q in Q])


def joblike(kin, T):
    out = []
    for _, q, p, _ in T:
        t, f = rj.er.SG * kin.jacobian(q)[3:, 5], np.array([p[0], p[1], 0]) / np.hypot(*p[:2])
        u = np.degrees(np.arctan2(-t[2], t @ f))
        out.append(p[2] <= .7 and abs(t @ np.cross([0, 0, 1], f)) < np.sin(np.radians(15)) and any(abs(u - v) <= 15 for v in rj.DIRS.values()))
    return np.array(out)


def work(a):
    n, part = a
    d, k = rj.ARMS[n]
    arm, T = rc.Arm(d, **k), rc.tasks(POSES, SEED)
    Q = np.array([t[1] for t in T])
    if part == "load":
        return a, rc.loads(arm, Q, .85)
    A = rc.starts(arm, T, Q)
    return a, (A["key"], rc.stop(A, arm.K, arm.D, .85 * arm.peak))


if __name__ == "__main__":
    with exprec.run("report-task-sets", question="Why do random poses give a larger gain for the base-side elbow motor than job tasks?", inputs=[rc.do.BASE], settings=dict(poses=POSES, pose_seed=SEED, limit=LIMIT, job_tasks=JOB_N, job_seed=rj.SEED, torque_share=.85)) as x:
        kin, T = rc.cd.model(rj.R), rc.tasks(POSES, SEED)
        with ProcessPoolExecutor(8) as ex:
            O = dict(ex.map(work, [(n, p) for n in (rj.OLD, rj.LOS) for p in ("stop", "load")]))
            QJ, _ = rj.all_angles(ex, JOB_N)
        r, s, jl = np.array([np.hypot(*t[2][:2]) for t in T]), smallest(kin, [t[1] for t in T]), joblike(kin, T)
        rjob, sj = np.array([t[2] for t in rj.job_tasks(JOB_N)]), smallest(kin, QJ)
        k = np.intersect1d(O[rj.OLD, "stop"][0], O[rj.LOS, "stop"][0])
        W = {n: rc.worst(*O[n, "stop"], len(T), k) for n in (rj.OLD, rj.LOS)}
        st = ~np.isnan(W[rj.OLD])
        for lab, v in (("random poses, all", s), ("random poses, outer", s[r >= .55]), ("job tasks, all", sj[~np.isnan(sj)]), ("job tasks, outer", sj[(rjob >= .55) & ~np.isnan(sj)])):
            print("%-22s n %4d  below %.2f: %.1f %%  median %.3f" % (lab, len(v), LIMIT, 100 * np.mean(v < LIMIT), np.median(v)))
        C = []
        for lab, m in (("all", np.ones(len(T), bool)), ("without near-singular", s >= LIMIT), ("only near-singular", s < LIMIT), ("job-like", jl), ("job-like, without near-singular", jl & (s >= LIMIT))):
            a, b = m & (r >= .55), m & st
            L, S = rc.paired(O[rj.LOS, "load"][a], O[rj.OLD, "load"][a], 10), rc.paired(W[rj.LOS][b], W[rj.OLD][b], 90)
            C.append((lab, int(a.sum()), float(np.percentile(O[rj.OLD, "load"][a], 10)), *L, int(b.sum()), *S))
            print("%-32s outer %4d reBot %.2f kg, load %+.0f %% [%+.0f, %+.0f]; tasks %4d stop %+.0f %% [%+.0f, %+.0f]" % C[-1])
        x.table("poses", dict(task=np.arange(len(T)), r_m=r, singular=s, joblike=jl.astype(int), load_now_kg=O[rj.OLD, "load"], load_base_kg=O[rj.LOS, "load"], stop_now_mm=np.where(np.isfinite(W[rj.OLD]), W[rj.OLD], -1), stop_base_mm=np.where(np.isfinite(W[rj.LOS]), W[rj.LOS], -1)),
                units=dict(r_m="m", load_now_kg="kg", load_base_kg="kg", stop_now_mm="mm", stop_base_mm="mm"), about=dict(task="number", r_m="distance", singular="smallest singular value of the Jacobian", joblike="1: tool direction and height of the job", load_now_kg="reBot, 85 %", load_base_kg="base side, losses, 85 %", stop_now_mm="reBot, 85 % (-1: no start or no stop)", stop_base_mm="base side, losses"), note="Random poses.")
        x.table("job", dict(task=np.flatnonzero(~np.isnan(sj)), r_m=rjob[~np.isnan(sj)], singular=sj[~np.isnan(sj)]), units=dict(r_m="m"), about=dict(task="number", r_m="distance", singular="smallest singular value"), note="Job tasks that are reached.")
        x.table("gains", dict(zip(("tasks", "n_load", "reBot_kg", "load_pct", "load_low", "load_high", "n_stop", "stop_pct", "stop_low", "stop_high"), map(np.array, zip(*C)))), units=dict(reBot_kg="kg", load_pct="%", stop_pct="%"), about=dict(tasks="which random poses", n_load="outer tasks", n_stop="tasks with a stop", reBot_kg="load of the baseline", load_pct="base side with losses against it", stop_pct="d90, the same"))
        x.metric("singular_random", "poses", "singular", "p10", label="Smallest singular value, random poses"), x.metric("singular_job", "job", "singular", "p10", label="Smallest singular value, job tasks")
        x.finding("The filter was chosen after the job run had been seen: this run explains, it does not decide.")
