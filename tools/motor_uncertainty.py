"""Is the maker's motor data enough to choose an arm? Design B against the current arm with 300 random errors in the motor values.
One random factor for each motor type and value, the same for both arms where they share a type: peak torque x 0.9 .. 1.1 (the makers' +-10 % of the current), mass x 0.97 .. 1.03,
inertia x 0.5 .. 2 (RS00: to x 20, measured by others, tools/motor_check.py), friction x 0.3 .. 1.5 (an estimate for most; others measured x 0.3 .. 0.4 on RobStride). Log-uniform.
Measures: load at the work distance; the stop from 1 m/s with 2 kg (hold, worst direction, 90 % of the poses of the work zone); the force the arm feels in a hard direction.
Then one value at a time over its range: how much each measure of the current arm moves.
PYTHONPATH=robotnode/src:linkmsg/src python tools/motor_uncertainty.py  ->  docs/design-validation/motor_uncertainty.json"""
import json
import sys
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
import design_optimize as do  # noqa: E402
import design_task as dt  # noqa: E402
import motor_check as mc  # noqa: E402
import stop_map as sp  # noqa: E402
import stop_speed as ss  # noqa: E402

R = dict(peak=(.9, 1.1), m=(.97, 1.03), jref=(.5, 2.0), fr=(.3, 1.5))
mc.use("official")
BASE = {k: dict(v) for k, v in do.CAT.items()}


def measure(n, f):
    for k, v in BASE.items():
        do.CAT[k].update(v)
        for a, x in f.get(k, {}).items():
            do.CAT[k][a] = v[a] * x
    from robotnode.design_tests import even_poses
    from robotnode.drive_arch import tip_qdd
    r = dt.evaluate(mc.motors(n)[0], 120, 600)
    kin, jr, pk = sp.arm(n)
    S = []
    for q in even_poses(kin, 500, 1):
        J6, t = kin.jacobian(q), kin.tip_pose(q)[0]
        if not .3 <= np.hypot(t[0], t[1]) <= .65:
            continue
        J = J6[:3]
        V0 = [dq for e in sp.dirs(t).values() if np.abs(dq := tip_qdd(J6, e)).max() <= sp.QD_MAX and np.linalg.norm(J @ dq - e) < 1e-3]
        if V0:
            S.append(float(ss.six(kin.mass_matrix(q) + np.diag(jr) + 2 * J.T @ J, kin.inverse_dynamics(q, np.zeros(6), np.zeros(6)) + 2 * sp.G0 * J[2], J, pk, np.array(V0))[0].max()))
    return [r["load_kg"], float(np.percentile(S, 90)), r["push_hard_n"]]


def trial(s):
    rng = np.random.default_rng(s)
    f = {k: {a: float(np.exp(rng.uniform(np.log(lo), np.log(20 if a == "jref" and k == "robstride_rs00" else hi)))) for a, (lo, hi) in R.items()} for k in BASE}
    return [measure(n, f) for n in ("current arm", "design B")]


def one(a):
    k, x = a
    return measure("current arm", {i: {k: (20 if (k, x) == ("jref", R["jref"][1]) and i == "robstride_rs00" else x)} for i in BASE})


if __name__ == "__main__":
    with ProcessPoolExecutor(28) as ex:
        b = [measure(n, {}) for n in ("current arm", "design B")]
        T = np.array(list(ex.map(trial, range(300))))
        O = {k: [list(y) for y in ex.map(one, [(k, lo), (k, hi)])] for k, (lo, hi) in R.items()}
    d = T[:, 1] / T[:, 0] - 1
    print("nominal", np.round(b, 2).tolist())
    out = dict(nominal=b, single=O)
    for i, (n, better) in enumerate((("load_kg", 1), ("stop_2kg_mm", -1), ("feel_n", -1))):
        out[n] = dict(b_better_pct=float(100 * np.mean(d[:, i] * better > 0)), change_pct=np.percentile(100 * d[:, i], [5, 50, 95]).tolist(), current=np.percentile(T[:, 0, i], [5, 50, 95]).tolist(), design_b=np.percentile(T[:, 1, i], [5, 50, 95]).tolist())
        print(n, {k: np.round(v, 2).tolist() for k, v in out[n].items()})
    for k, v in O.items():
        print("current arm, only", k, R[k], np.round(v, 2).tolist())
    (do.OUT / "motor_uncertainty.json").write_text(json.dumps(out, indent=1), newline="\n")
