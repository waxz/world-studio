"""Does the order of designs change when ONLY the brake model changes? The same tool tasks, load (2 kg) and six directions for each design; the stop by
  brake       the proportional brake: every joint slows down in the same proportion, as hard as the first motor's peak torque allows (no gains)
  controller  the position controller with the same gains for every arm, torque limited; also with stiffness x 4 and damping x 2
and, to find what else made the order change in tools/design_new_stop.py, the steps between the old stop (one pose, empty hand, one joint brakes: codesign's first goal) and the new one.
Two sets: "random", drawn from the ranges of tools/design_direct.py and not selected, and "good", the 214 allowed arms of that search (selected with the controller's stop).
PYTHONPATH=robotnode/src:linkmsg/src python tools/report_brakes.py"""
import json
import sys
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
import exprec  # noqa: E402
import report_core as rc  # noqa: E402

SET = dict(poses=450, pose_seed=1, random=320, design_seed=11, load_kg=2.0, min_tasks_pct=60)
GOOD = rc.do.OUT / "design_direct.json"
KEYS = ("one_pose_mm", "brake_empty_mm", "brake_mm", "controller_empty_mm", "controller_mm", "stiffer_mm")
NAMES = {"one_pose_mm": "one pose, empty, one joint brakes", "brake_empty_mm": "all tasks, empty, brake", "brake_mm": "all tasks, 2 kg, brake", "controller_empty_mm": "all tasks, empty, controller", "controller_mm": "all tasks, 2 kg, controller", "stiffer_mm": "all tasks, 2 kg, controller, stiffness x 4"}
STEPS = [("brake_mm", "controller_mm"), ("brake_empty_mm", "controller_empty_mm"), ("one_pose_mm", "brake_empty_mm"), ("brake_empty_mm", "brake_mm"), ("controller_mm", "stiffer_mm"), ("one_pose_mm", "controller_mm")]


def job(d):
    T = rc.tasks(SET["poses"], SET["pose_seed"])
    a = rc.Arm(d)
    Q = rc.reach_tasks(a, T)
    A, n = rc.starts(a, T, Q), len(T)
    share = 100 * float(np.mean(~np.isnan(Q).any(1)))
    one = rc.do.evaluate(d, 30)["stop_mm"]
    out = [share, np.inf if one is None else one]
    if not len(A["key"]):
        return out + [np.inf] * 5
    E = A | dict(M=A["M"] - rc.LOAD * np.einsum("nki,nkj->nij", A["J"], A["J"]), g=A["g0"])
    p90 = lambda w: float(np.percentile(np.where(np.isfinite(x := w[~np.isnan(w)]), x, 1e4), 90))  # noqa: E731
    for d_ in (rc.brake(E, a.peak), rc.brake(A, a.peak), rc.stop(E, a.K, a.D, a.peak), rc.stop(A, a.K, a.D, a.peak), rc.stop(A, 4 * a.K, 2 * a.D, a.peak)):
        out.append(p90(rc.worst(A["key"], d_, n)))
    return out


def rank(x):
    return np.argsort(np.argsort(x)).astype(float)


def spearman(x, y):
    return float(np.corrcoef(rank(x), rank(y))[0, 1])


if __name__ == "__main__":
    with exprec.run("report-brake-ranking", question="Does the order of designs change when only the brake model of the stop changes?", inputs=[rc.do.BASE, GOOD],
                    settings=SET | dict(kp_joint=rc.sm.KP, kd_joint=rc.sm.KD, steps=STEPS, rule="a design counts if it reaches the least share of the tasks and stops in 90 % of them with every model")) as x:
        rng = np.random.default_rng(SET["design_seed"])
        D = [("random", rc.dd.random_design(rng)) for _ in range(SET["random"])] + [("good", g["design"]) for g in json.loads(GOOD.read_text())["good"]]
        with ProcessPoolExecutor(8) as ex:
            V = np.array(list(ex.map(job, [d for _, d in D], chunksize=4)), float)
        s, share, V = np.array([k for k, _ in D]), V[:, 0], V[:, 1:]
        ok = (share >= SET["min_tasks_pct"]) & (V < 1e3).all(1)
        print("designs", {k: (int((s == k).sum()), int((ok & (s == k)).sum())) for k in ("random", "good")}, "(all, counted)")
        M6 = rc.dd.M6
        x.table("designs", dict(set=s[ok], design=np.flatnonzero(ok), **{k: V[ok, i] for i, k in enumerate(KEYS)}, reached_pct=share[ok], **{m: np.array([D[i][1][m] for i in np.flatnonzero(ok)]) for m in M6}, **{l: np.array([D[i][1][l] for i in np.flatnonzero(ok)]) for l in ("lu", "lf", "la", "lb")}),
                units=dict(reached_pct="%", **{k: "mm" for k in KEYS}), about=dict(set="random: not selected; good: the last groups of the search", design="number", reached_pct="share of the tasks the arm reaches", **NAMES, **{m: f"motor of joint {m[1]}" for m in M6}, lu="upper arm, factor", lf="forearm, factor", la="wrist link 1, factor", lb="wrist link 2, factor"),
                note="Stops: 90 % of the tasks stop within, worst of the six directions the arm can make.")
        C, rb = [], np.random.default_rng(0)
        for k in ("random", "good"):
            W = V[ok & (s == k)]
            n, col = len(W), {q: W[:, i] for i, q in enumerate(KEYS)}
            I = rb.integers(0, n, (2000, n))
            for a, b in STEPS:
                r = spearman(col[a], col[b])
                bs = np.percentile([np.corrcoef(rank(col[a][i]), rank(col[b][i]))[0, 1] for i in I], [2.5, 97.5])
                top = len(set(np.argsort(col[a])[:10]) & set(np.argsort(col[b])[:10]))
                loss = 100 * (col[b][np.argmin(col[a])] / col[b].min() - 1)
                pl = 1 + int((col[b] < col[b][np.argmin(col[a])]).sum())
                C.append((k, n, NAMES[a], NAMES[b], r, *bs, top, loss, pl))
                print("%-7s n %3d  %-34s -> %-44s rank corr %+.2f [%+.2f, %+.2f]  same in the best 10: %2d  the first's best is %5.1f %% longer than the best by the second, place %d" % C[-1])
        x.table("orders", dict(zip(("set", "designs", "model_a", "model_b", "rank_correlation", "low", "high", "same_in_best_10", "loss_pct", "place"), map(np.array, zip(*C)))), units=dict(loss_pct="%"),
                about=dict(set="which designs", designs="how many", model_a="first stop rule", model_b="second stop rule", rank_correlation="Spearman", low="95 % interval from drawing the designs again", high="its upper end", same_in_best_10="designs in both lists of the best 10", loss_pct="how much longer, by rule b, the best design of rule a stops than rule b's best", place="place of rule a's best design in rule b's order"))
        x.metric("spearman", "orders", "rank_correlation", "mean", by="set", label="Mean rank correlation of the steps", unit="")
        x.finding("The proportional brake is one possible ideal brake. Calculated; the good set was selected with the controller's stop, so its range is narrow.")
