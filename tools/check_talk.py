"""The talk's newer equations against the full model.
1 the wrist slide: joint 4 alone, the arm stretched out: its load by the slide's formula and by drive_arch.dyn_payload with the other joints without limit; the slowing by the full
  one-joint equation;  2 the stop slide: |J (q - q_s)| against the tool's true way for the found stops;  3 the size rule on the reBot
PYTHONPATH=robotnode/src:linkmsg/src python tools/check_talk.py"""
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
import contact_design as cd  # noqa: E402
import design_direct as dd  # noqa: E402
import design_optimize as do  # noqa: E402
import stop_map as sp  # noqa: E402
import stop_minimal as sm  # noqa: E402

R = dd.REBOT


if __name__ == "__main__":
    from robotnode.drive_arch import dyn_payload, tip_qdd
    q = np.array([0, 3.07, 2.69, .38, 0, 0])
    for f in (.8, 1.0, 1.4):
        kin = cd.model(R | dict(la=f, lb=f))
        g = kin.inverse_dynamics(q, np.zeros(6), np.zeros(6))
        r4, lim = abs(kin.jacobian(q)[2, 3]), np.array([1e6, 1e6, 1e6, 14, 1e6, 1e6])
        a, b = (14 - abs(g[3])) / (r4 * 11.81), dyn_payload(kin, q, np.array([x["jref"] for x in do.drives(R)]), np.array([0, 0, 1.0]), 2.0, lim)
        print("joint 4 alone, wrist x", f, "load slide", round(a, 2), "full", round(b, 2), "difference %", round(100 * (a / b - 1), 1))
    kin, v = cd.model(R), do.drives(R)
    jr, pk = np.array([x["jref"] for x in v]), np.array([x["peak"] for x in v])
    from robotnode.design_tests import even_poses
    e = []
    for q in even_poses(kin, 300, 5):
        J6, p = kin.jacobian(q), kin.tip_pose(q)[0]
        dq = tip_qdd(J6, np.array([0, 0, -1.0]))
        if not .3 <= np.hypot(p[0], p[1]) <= .65 or np.abs(dq).max() > 10:
            continue
        M, g, x, w = kin.mass_matrix(q) + np.diag(jr) + 2 * J6[:3].T @ J6[:3], kin.inverse_dynamics(q, np.zeros(6), np.zeros(6)) + 2 * 9.81 * J6[2], np.zeros(6), dq.copy()
        Mi, far, true = np.linalg.inv(M), 0, 0
        for i in range(800):
            w = w + 5e-4 * Mi @ (np.clip(-sm.KP * x - sm.KD * w + g, -pk, pk) - g)
            x = x + 5e-4 * w
            if i % 10 == 0:
                far, true = max(far, np.linalg.norm(J6[:3] @ x)), max(true, np.linalg.norm(kin.tip_pose(q + x)[0] - p))
        e.append(100 * (far / true - 1))
    print("stop: |J (q - q_s)| against the tool's true way, %:", np.percentile(e, [0, 10, 50, 90, 100]).round(1), len(e))
    print("room on the reBot", dd.shortest(R), "lengths", dd.LEN)
