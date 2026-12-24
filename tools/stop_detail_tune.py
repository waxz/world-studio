"""The position controller tuned INSIDE the detailed simulation (tools/metric_agreement.py's drive: friction, delays, current loop, bits, play), for the current arm,
designs A, B and C: first one factor on the config's stiffness and one on its damping for all joints, then each joint's own (two rounds of coordinate search, steps of
1.4); the shortest stop of the worst joint among those where the arm
stands still 0.6 s after the stop, also with both gains 1.5 times larger (set before the run).
PYTHONPATH=robotnode/src:linkmsg/src python tools/stop_detail_tune.py  ->  docs/design-validation/stop_detail_tune.json"""
import json
import os
import sys
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
import design_optimize as do  # noqa: E402
import metric_agreement as ma  # noqa: E402
import payload_cases as pc  # noqa: E402

FP, FD, MARGIN, STILL = (.5, 1, 1.5, 2, 3, 4, 6, 9), (.4, .6, .8, 1, 1.25, 1.5, 1.8, 2.2, 2.7), 1.5, .05
P0, D0 = ma.KP.copy(), ma.KD.copy()


def stop(a):
    from robotnode import drive_arch as da
    from robotnode.design_tests import brake, level_pose

    d, fp, fd = a
    kin, c, arm = pc.setup(d)
    v = do.drives(d)
    B = da.backdrive_torque(*(np.array([x[k] for x in v], float) for k in ("fr", "N", "eta")), .02)
    q = level_pose(kin)
    J, R = kin.jacobian(q)[:3], float(np.hypot(*kin.tip_pose(q)[0][:2]))
    ma.KP, ma.KD = P0 * fp, D0 * fd
    far, rest, eq = 0.0, 0.0, 0.0
    for j in range(6):
        r = np.linalg.norm(J[:, j])
        if r > .1 * R:
            ma.clean(arm)
            far = max(far, ma.det_stop(arm, q, j, B, c["peak"], 1 / r))
            rest = max(rest, float(np.max(np.abs(arm.d.qvel[arm.dof]))))
            eq = max(eq, 1e3 * brake(kin, q, j, c["jref"], c["peak"], 1 / r)["path"])
    return far, rest, eq


if __name__ == "__main__":
    C, A = json.load(open(do.OUT / "design_six_checked.json"))["chosen"], json.load(open(do.OUT / "optimize.json"))["chosen"]["balanced"]["design"]
    out = {}
    with ProcessPoolExecutor(min(14, os.cpu_count())) as ex:
        for n, d in (("current arm", do.BUILT), ("design A", A), ("design B", C["equal"]["design"]), ("design C", C["stop first"]["design"])):
            K = [(p, k) for p in FP for k in FD]
            R1 = list(ex.map(stop, [(d, p, k) for p, k in K]))
            R2 = list(ex.map(stop, [(d, MARGIN * p, MARGIN * k) for p, k in K]))
            ok = [i for i in range(len(K)) if R1[i][1] < STILL and R2[i][1] < STILL]
            b = min(ok, key=lambda i: R1[i][0])
            i0 = K.index((1, 1))
            out[n] = dict(equation_mm=R1[0][2], normal_mm=R1[i0][0], normal_ok=i0 in ok, tuned_mm=R1[b][0], kp_x=K[b][0], kd_x=K[b][1], stable=len(ok), tried=len(K))
            print(n, {k: round(v, 2) if isinstance(v, float) else v for k, v in out[n].items()}, flush=True)
        J2 = {"current arm": do.BUILT, "design A": A, "design B": C["equal"]["design"], "design C": C["stop first"]["design"]}
        G = {n: (np.full(6, float(out[n]["kp_x"])), np.full(6, float(out[n]["kd_x"])), out[n]["tuned_mm"]) for n in out}
        for rnd in range(2):
            for j in range(6):
                T = []
                for n, (p, k, _) in G.items():
                    for a in (1 / 1.4, 1, 1.4):
                        for b in (1 / 1.4, 1, 1.4):
                            if (a, b) != (1, 1):
                                q, w = p.copy(), k.copy()
                                q[j], w[j] = q[j] * a, w[j] * b
                                T.append((n, q, w))
                R1 = list(ex.map(stop, [(J2[n], q, w) for n, q, w in T]))
                R2 = list(ex.map(stop, [(J2[n], MARGIN * q, MARGIN * w) for n, q, w in T]))
                for (n, q, w), x, y in zip(T, R1, R2):
                    if x[1] < STILL and y[1] < STILL and x[0] < G[n][2] - 1e-3:
                        G[n] = (q, w, x[0])
            print("round", rnd + 1, {n: round(g[2], 1) for n, g in G.items()}, flush=True)
    for n, (p, k, mm) in G.items():
        out[n] |= dict(each_joint_mm=mm, kp=(P0 * p).round(1).tolist(), kd=(D0 * k).round(2).tolist())
        print(n, round(mm, 1), out[n]["kp"], out[n]["kd"])
    (do.OUT / "stop_detail_tune.json").write_text(json.dumps(out, indent=1), newline="\n")
