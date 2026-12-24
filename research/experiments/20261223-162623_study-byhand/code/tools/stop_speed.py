"""The active stop over place, load and speed: d(q, m, v), and turned round: the highest speed v_max(q, m) from which the tool stops within D_MAX.
The hold and the poses of tools/stop_map.py (worst of the six directions that the arm can move in at 1 m/s with no joint above 10 rad/s; the same directions at every
speed, so joints reach 15 rad/s at 1.5 m/s); speeds 0.1 to 1.5 m/s. D_MAX = 50 mm is an example value. Vectorised over directions and speeds.
Also: how many poses have a motor at its torque limit during the stop, and the slope of log d over log v (1: in proportion, 2: with the square).
PYTHONPATH=robotnode/src:linkmsg/src python tools/stop_speed.py  ->  docs/design-validation/stop_speed.json"""
import json
import os
import sys
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
import design_optimize as do  # noqa: E402
import stop_map as sp  # noqa: E402
import stop_minimal as sm  # noqa: E402

VS, D_MAX, N = np.round(np.arange(.1, 1.501, .1), 2), 50.0, 3000


def six(M, g, J, pk, V0, T=.6, h=5e-4):
    """stop_minimal.six for many first joint velocities (rows of V0): the ways (mm), and whether a motor reached its limit."""
    Mi, x, v, far, sat = np.linalg.inv(M), np.zeros_like(V0), V0.copy(), np.zeros(len(V0)), np.zeros(len(V0), bool)
    for _ in range(int(T / h)):
        u = -sm.KP * x - sm.KD * v + g
        sat |= (np.abs(u) > pk).any(1)
        v = v + h * (np.clip(u, -pk, pk) - g) @ Mi
        x = x + h * v
        far = np.maximum(far, np.sum((x @ J.T) ** 2, 1))
    return 1e3 * np.sqrt(far), sat


def chunk(a):
    n, k, K = a
    from robotnode.design_tests import even_poses
    from robotnode.drive_arch import tip_qdd
    kin, jr, pk = sp.arm(n)
    out = []
    for q in even_poses(kin, N, 1)[k::K]:
        J6, t = kin.jacobian(q), kin.tip_pose(q)[0]
        J = J6[:3]
        D = {}
        for e_, e in sp.dirs(t).items():
            dq = tip_qdd(J6, e)
            if np.abs(dq).max() <= sp.QD_MAX and np.linalg.norm(J @ dq - e) < 1e-3:
                D[e_] = dq
        if not D:
            continue
        M0, g0 = kin.mass_matrix(q) + np.diag(jr), kin.inverse_dynamics(q, np.zeros(6), np.zeros(6))
        V0 = np.concatenate([np.outer(VS, dq) for dq in D.values()])
        o = {}
        for m in sp.LOADS:
            d, s = six(M0 + m * J.T @ J, g0 + m * sp.G0 * J[2], J, pk, V0)
            d, s = d.reshape(len(D), -1), s.reshape(len(D), -1)
            w = d.argmax(0)
            o[m] = (d.max(0), s[w, np.arange(len(VS))], [list(D)[i] for i in w])
        out.append((q.tolist(), float(np.hypot(t[0], t[1])), float(t[2]), o))
    return out


def vmax(d):
    """The highest speed with a way within D_MAX (the way grows with the speed); 1.5 = 1.5 or more."""
    d = np.maximum.accumulate(d)
    return float(np.interp(D_MAX, np.r_[0, d], np.r_[0, VS])) if d[-1] > D_MAX else float(VS[-1])


def check(a):
    q, m, e, v = a
    sp.V = v
    return sp.check((q, m, e))


if __name__ == "__main__":
    out = dict(speeds=VS.tolist(), d_max=D_MAX)
    with ProcessPoolExecutor(min(28, os.cpu_count())) as ex:
        for n in ("current arm", "design B", "design C"):
            P = [p for c in ex.map(chunk, [(n, k, 56) for k in range(56)]) for p in c]
            Z = [p for p in P if .3 <= p[1] <= .65]
            o = {}
            for m in sp.LOADS:
                d = np.array([p[3][m][0] for p in Z])
                s = np.array([p[3][m][1] for p in Z])
                vm = np.array([vmax(x) for x in d])
                sl = np.diff(np.log(d), axis=1) / np.diff(np.log(VS))
                o[f"{m:g}"] = dict(typical=np.median(d, 0).tolist(), p90=np.percentile(d, 90, axis=0).tolist(), at_limit_pct=(100 * s.mean(0)).tolist(), slope=np.median(sl, 0).tolist(),
                                   vmax=[float(np.median(vm)), float(np.percentile(vm, 10))], cells=[[p[1], p[2], round(vmax(p[3][m][0]), 3)] for p in P])
                f = [1, 4, 9, 14]
                print(n, m, "kg; v", VS[f], "typical", np.round(o[f"{m:g}"]["typical"], 0)[f], "90 %", np.round(o[f"{m:g}"]["p90"], 0)[f], "motor at limit %", np.round(o[f"{m:g}"]["at_limit_pct"], 0)[f], "slope", np.round(o[f"{m:g}"]["slope"], 2)[[0, 4, 8, 13]], "vmax typical/90 %", np.round(o[f"{m:g}"]["vmax"], 2), flush=True)
            out[n] = o
            if n == "current arm":
                rng, S = np.random.default_rng(5), []
                for i in rng.permutation(len(P)):
                    q, r, z, D = P[i]
                    m, k = sp.LOADS[len(S) % 3], (1, 4, 9, 14)[(len(S) // 3) % 4]
                    if r >= .25:
                        S.append((q, m, D[m][2][k], float(VS[k]), float(D[m][0][k])))
                    if len(S) == 240:
                        break
                R = np.array(list(ex.map(check, [s[:4] for s in S])))
                e = 100 * (R / np.array([s[4] for s in S]) - 1)
                vv = np.array([s[3] for s in S])
                out["mujoco"] = {f"{v:g}": np.percentile(e[vv == v], [0, 10, 50, 90, 100]).tolist() for v in sorted(set(vv))}
                print("MuJoCo minus short calculation, % (min, 10, 50, 90, max), 60 each:", {k: np.round(x, 1).tolist() for k, x in out["mujoco"].items()}, flush=True)
    (do.OUT / "stop_speed.json").write_text(json.dumps(out), newline="\n")
