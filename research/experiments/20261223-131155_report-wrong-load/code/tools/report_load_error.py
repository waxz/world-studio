"""The stop when the controller assumes a wrong load: 2 kg in the hand, the weight term of the controller calculated for 0 to 3 kg. At the stop signal the command becomes the present position;
the offset that the position loop would already have at steady speed is not in it. PYTHONPATH=robotnode/src:linkmsg/src python tools/report_load_error.py"""
import sys
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
import exprec  # noqa: E402
import report_core as rc  # noqa: E402

POSES, SEED, KG = 3000, 1, (0, 1, 1.5, 2, 2.5, 3)
R = rc.dd.REBOT
ARMS = {"reBot RS": (R, {}), "arm 1": (rc.ARM1, {}), "base side": (R | rc.BASE, dict(ground=True)), "base side, losses": (R | rc.BASE, dict(ground=True, loss=True))}


def job(a):
    n, kg = a
    d, k = ARMS[n]
    arm, T = rc.Arm(d, **k), rc.tasks(POSES, SEED)
    A = rc.starts(arm, T, rc.reach_tasks(arm, T))
    return a, A["key"], rc.stop(A, arm.K, arm.D, arm.peak, ff=A["g0"] + kg * rc.cm.G0 * A["J"][:, 2])


if __name__ == "__main__":
    with exprec.run("report-wrong-load", question="How much longer is the stop when the controller assumes a wrong load?", inputs=[rc.do.BASE, rc.NEW],
                    settings=dict(poses=POSES, pose_seed=SEED, true_load_kg=rc.LOAD, assumed_kg=KG, speed_m_s=1.0, kp_joint=rc.sm.KP, kd_joint=rc.sm.KD, arms={n: dict(design=d, **k) for n, (d, k) in ARMS.items()})) as x:
        J, n = [(a, k) for a in ARMS for k in KG], len(rc.tasks(POSES, SEED))
        with ProcessPoolExecutor(8) as ex:
            O = list(ex.map(job, J))
        keys = sorted(set.intersection(*(set(k.tolist()) for _, k, _ in O)))
        W = [rc.worst(k, d, n, keys) for _, k, d in O]
        t = np.flatnonzero(~np.isnan(W[0]))
        name = [f"{a}, assumes {k:g} kg" for a, k in J]
        S = [np.where(np.isfinite(w[t]), w[t], 1e4) for w in W]
        print("tasks", len(t), "starts", len(keys), "not stopped", {a: int((s == 1e4).sum()) for a, s in zip(name, S) if (s == 1e4).any()})
        x.table("stops", dict(case=np.repeat(name, len(t)), task=np.tile(t, len(J)), stop_mm=np.concatenate(S)), units=dict(stop_mm="mm"), about=dict(case="arm, load in the controller's weight term; 2 kg in the hand", task="number of the tool task", stop_mm="tool's largest way in 1 s, sag included, worst direction (10000: over 1 m)"))
        x.metric("stop", "stops", "stop_mm", "p90", by="case", unit="mm", label="Stop, 90 % of the tasks", better="lower", reference="reBot RS, assumes 2 kg"), x.metric("typical", "stops", "stop_mm", "median", by="case", unit="mm", label="Stop, typical task", better="lower", reference="reBot RS, assumes 2 kg")
        for i, m in enumerate(name):
            print("%-34s p90 %6.1f  typical %6.1f" % (m, np.percentile(S[i], 90), np.median(S[i])))
        for a in list(ARMS)[1:]:
            for k in KG:
                print("%-18s assumes %.1f kg  p90 against the reBot %+.1f %% [%+.1f, %+.1f]" % (a, k, *rc.paired(S[name.index(f"{a}, assumes {k:g} kg")], S[name.index(f"reBot RS, assumes {k:g} kg")], 90)))
        x.finding("The tool sags to a new rest pose when the load is wrong; that way is counted. No integrator, no delay.")
