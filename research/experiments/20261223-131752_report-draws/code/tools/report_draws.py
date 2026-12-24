"""How sure is the gain of the base-side elbow motor when the motor data AND the assumed losses are wrong? Random errors, the same for the same motor type in both arms (ranges of
tools/motor_uncertainty.py: peak torque 0.9 to 1.1, mass 0.97 to 1.03, inertia 0.5 to 2, RS00 to 20; torque limit of the driver 0.8 to 1 of the peak), and for the linkage: torque loss 5 to 20 %,
extra mass 0.1 to 0.6 kg, both assumed and drawn evenly. Load and stop on the same tool tasks and starts.
PYTHONPATH=robotnode/src:linkmsg/src python tools/report_draws.py"""
import copy
import sys
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
import exprec  # noqa: E402
import report_core as rc  # noqa: E402

SET = dict(draws=200, poses=700, pose_seed=5, peak=(.9, 1.1), mass=(.97, 1.03), inertia=(.5, 2.0), inertia_rs00=(.5, 20.0), driver_share=(.8, 1.0), loss=(.05, .20), extra_kg=(.1, .6))
MOT, CAT0, MB0 = ("robstride_rs06", "robstride_rs00"), copy.deepcopy(rc.do.CAT), dict(rc.do.MB)
PCT = lambda x, q: float(np.percentile(np.where(np.isfinite(x), x, 1e4), q))  # noqa: E731


def job(s):
    r = np.random.default_rng(1000 + s)
    ev = lambda k: float(np.exp(r.uniform(*np.log(SET[k]))))  # noqa: E731
    f = {m: dict(peak=ev("peak"), m=ev("mass"), jref=ev("inertia_rs00" if m.endswith("00") else "inertia")) for m in MOT}
    share, loss, kg = (float(r.uniform(*SET[k])) for k in ("driver_share", "loss", "extra_kg"))
    for m in MOT:
        for k, v in f[m].items():
            rc.do.CAT[m][k] = CAT0[m][k] * v
    T, out, A = rc.tasks(SET["poses"], SET["pose_seed"]), [], []
    for ground in (False, True):
        a = rc.Arm(rc.dd.REBOT | (rc.BASE if ground else {}), ground=ground)
        a.peak = a.peak * share
        if ground:
            rc.add_mass(a.joint, 1, kg, [-.118, 0, -.03])
            a.peak = a.peak * [1, 1, 1 - loss, 1, 1, 1]
        Q = np.array([t[1] for t in T])
        A.append((a, rc.starts(a, T, Q), rc.loads(a, Q)))
    keys, r_ = np.intersect1d(A[0][1]["key"], A[1][1]["key"]), np.array([np.hypot(*t[2][:2]) for t in T])
    for a, S, L in A:
        w = rc.worst(S["key"], rc.stop(S, a.K, a.D, a.peak), len(T), keys)
        w = w[~np.isnan(w)]
        out += [PCT(L[r_ >= .55], 10), PCT(w, 90), PCT(w, 50)]
    return [s, f[MOT[0]]["peak"], f[MOT[1]]["peak"], share, loss, kg, *out]


if __name__ == "__main__":
    with exprec.run("report-draws", question="In how many random draws of the unknown values does the base-side elbow motor keep its gain in load and stop?", inputs=[rc.do.BASE], settings=SET) as x:
        with ProcessPoolExecutor(8) as ex:
            V = np.array(list(ex.map(job, range(SET["draws"]), chunksize=2)))
        c = ["draw", "peak_rs06", "peak_rs00", "driver_share", "loss", "extra_kg", "load_now_kg", "stop_now_mm", "typical_now_mm", "load_base_kg", "stop_base_mm", "typical_base_mm"]
        D = dict(zip(c, V.T))
        D |= dict(load_change_pct=100 * (D["load_base_kg"] / D["load_now_kg"] - 1), stop_change_pct=100 * (D["stop_base_mm"] / D["stop_now_mm"] - 1), typical_change_pct=100 * (D["typical_base_mm"] / D["typical_now_mm"] - 1))
        x.table("draws", D, units={k: "kg" if k.endswith("kg") else "mm" if k.endswith("mm") else "%" if k.endswith("pct") else "" for k in D if k.endswith(("kg", "mm", "pct"))}, about=dict(draw="number", peak_rs06="factor on the peak torque", peak_rs00="factor on the peak torque", driver_share="driver's limit, share of the peak", loss="torque lost in the linkage",
                extra_kg="mass of the linkage on the upper arm", load_now_kg="reBot", load_base_kg="base side", stop_now_mm="reBot", stop_base_mm="base side", typical_now_mm="reBot", typical_base_mm="base side", load_change_pct="base side against reBot", stop_change_pct="the same", typical_change_pct="the same"), note="10000 mm: more than 10 % of the tasks do not stop.")
        for k in ("load_change_pct", "stop_change_pct", "typical_change_pct"):
            for p in ("p10", "median", "p90"):
                x.metric(f"{k[:-4]}_{p}", "draws", k, p, unit="%", label=f"{k[:-4].replace('_', ' ')}, {p} of the draws")
            print(k, "5, 50, 95 %% of the draws: %+.1f %+.1f %+.1f" % tuple(np.percentile(D[k], [5, 50, 95])))
        L, S = D["load_change_pct"], D["stop_change_pct"]
        print("reBot moves 2 kg in %.0f %% of the draws, base side in %.0f %%" % (100 * np.mean(D["load_now_kg"] >= 2), 100 * np.mean(D["load_base_kg"] >= 2)))
        print("load better %.1f %%, stop better %.1f %%, load >= +20 %% and stop <= -15 %%: %.1f %%; reBot does not stop (p90) in %d draws" % (100 * np.mean(L > 0), 100 * np.mean(S < 0), 100 * np.mean((L >= 20) & (S <= -15)), int((D["stop_now_mm"] >= 1e4).sum())))
        x.finding("The ranges are assumptions, not measured spreads. Errors of the model itself (bending, play, delay, collisions) are not drawn.")
