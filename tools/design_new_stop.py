"""Two questions of a review of the talk (2026-12-22):
1  The search used the stop of one pose, empty, with a perfect brake. Is design B still the choice among the search's last groups when the stop is the new one (hold, 1 m/s, 2 kg, the
   worst of six directions, 90 % of the poses of the work zone; tools/stop_map.py)? All the last groups' arms again, the limits as in tools/design_six_check.py, the same equal weights.
   NOT a new search: only arms that the old stop had led to.
2  How much of design B's gain is its thin forearm wall (x 0.50)? B with one change taken back at a time.
PYTHONPATH=robotnode/src:linkmsg/src python tools/design_new_stop.py  ->  docs/design-validation/design_new_stop.json"""
import json
import sys
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
import contact_design as cd  # noqa: E402
import design_optimize as do  # noqa: E402
import design_task as dt  # noqa: E402
import stop_map as sp  # noqa: E402
import stop_speed as ss  # noqa: E402


def hold(d, n=700):
    from robotnode.design_tests import even_poses
    from robotnode.drive_arch import tip_qdd
    kin, v = cd.model(d), do.drives(d)
    jr, pk = np.array([x["jref"] for x in v]), np.array([x["peak"] for x in v])
    out = []
    for q in even_poses(kin, n, 1):
        J6, t = kin.jacobian(q), kin.tip_pose(q)[0]
        if not .3 <= np.hypot(t[0], t[1]) <= .65:
            continue
        J = J6[:3]
        V0 = [dq for e in sp.dirs(t).values() if np.abs(dq := tip_qdd(J6, e)).max() <= sp.QD_MAX and np.linalg.norm(J @ dq - e) < 1e-3]
        if V0:
            M, g = kin.mass_matrix(q) + np.diag(jr), kin.inverse_dynamics(q, np.zeros(6), np.zeros(6))
            out.append([float(ss.six(M + m * J.T @ J, g + m * sp.G0 * J[2], J, pk, np.array(V0))[0].max()) for m in (0.0, 2.0)])
    return np.percentile(out, 90, axis=0).tolist()


def full(d):
    r = dt.evaluate(d, 1200, 3000)
    r["hold0"], r["hold2"] = hold(d)
    return r


if __name__ == "__main__":
    O, C = json.load(open(do.OUT / "design_six.json")), json.load(open(do.OUT / "design_six_checked.json"))["chosen"]
    D = list({json.dumps(d, sort_keys=True): d for r in O["runs"] for d in r["designs"].values()}.values())
    B, CC = C["equal"]["design"], C["stop first"]["design"]
    V = {"design B": B, "B, forearm wall as now": B | dict(tf=1.0), "B, both walls as now": B | dict(tf=1.0, tu=1.0), "B, elbow motor back at the elbow": B | dict(elbow_at="elbow"),
         "B, wrist motors as now": B | dict(m4="robstride_rs00", m5="robstride_rs00", m6="robstride_rs00"), "B, lengths as now": B | dict(lu=1.0, lf=1.0), "design C": CC, "current arm": do.BUILT}
    with ProcessPoolExecutor(28) as ex:
        E = list(ex.map(full, D + list(V.values())))
    b = E[-1]
    lim = dict(kg=b["arm_kg"] + 1e-6, push=b["push_hard_n"] + 1e-6, own=b["own_weight_rated_pct"] - 1e-6)
    ok = [i for i in range(len(D)) if dt.score(E[i], lim)[0] == 0]
    w = lambda r, k: (-r["load_kg"] / b["load_kg"] + r[k] / b[k] + r["price"] / b["price"]) / 3  # noqa: E731
    K = ("load_kg", "stop_mm", "hold0", "hold2", "price", "reach_level_m", "push_hard_n", "arm_kg", "bend", "force_n", "own_weight_rated_pct")
    out = dict(measured=len(D), passed=len(ok), variants={}, best={})
    for n, r in zip(V, E[len(D):]):
        out["variants"][n] = {k: r[k] for k in K} | dict(allowed=dt.score(r, lim)[0] == 0)
        print(f"{n:34s}", {k: round(r[k], 2) for k in K}, "allowed", dt.score(r, lim)[0] == 0)
    rB = E[len(D)]
    for k in ("stop_mm", "hold2", "hold0"):
        s = sorted(ok, key=lambda i: w(E[i], k))
        rank = 1 + sum(w(E[i], k) < w(rB, k) - 1e-9 for i in ok)
        i = s[0]
        out["best"][k] = dict(design=D[i], rank_of_b=rank, **{x: E[i][x] for x in K})
        print("equal weights with", k, ": design B is number", rank, "of", len(ok), "; first:", {x: round(E[i][x], 2) for x in K}, {x: (round(y, 2) if isinstance(y, float) else y) for x, y in D[i].items()})
    h = np.array([E[i]["hold2"] for i in ok]) / b["hold2"]
    s1 = np.array([E[i]["stop_mm"] for i in ok])
    out["corr_old_new"] = float(np.corrcoef(np.argsort(np.argsort(s1)), np.argsort(np.argsort(h)))[0, 1])
    print("passed", len(ok), "of", len(D), "; shorter than the current arm with 2 kg:", int((h < 1).sum()), "; best", round(100 * (1 - h.min())), "% ; rank correlation old and new stop", round(out["corr_old_new"], 2))
    out["shorter_2kg"] = int((h < 1).sum())
    (do.OUT / "design_new_stop.json").write_text(json.dumps(out, indent=1), newline="\n")
