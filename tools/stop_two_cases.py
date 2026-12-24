"""The stop metric's two cases with the same controllers, today's reBot arm and the arm of the search:
  active   an error or an emergency: the reference freezes, the tool runs on from 1 m/s (codesign_control.stop: stretched out, worst joint): mm
  passive  the arm moves down at 0.25 m/s and meets a trapped hand (75 N/mm, ISO/TS 15066 as printed in arXiv 2311.13814): the force's first peak (10 ms)
           and what is left after 0.3 s (the median of the poses, and the 90th percentile), for what the controller does 10 ms after the touch:
             goes on   no reaction: the reference keeps moving
             holds     the reference freezes where it is (the active stop)
             lets go   gravity carried only
  controllers  joint position control: soft (a tenth of the config's stiffness, damping with its root), today's, tuned for the shortest active stop
The drives' loop has 1 ms of delay, torque clipped at the peak with the gravity in it. The 10 ms to notice the touch is assumed, not measured.
PYTHONPATH=robotnode/src:linkmsg/src python tools/stop_two_cases.py  ->  docs/design-validation/stop_two_cases.json"""
import json
import os
import sys
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
import codesign_control as cc  # noqa: E402
import contact_design as cd  # noqa: E402
import design_optimize as do  # noqa: E402
from metric_layers import KD, KP  # noqa: E402

from robotnode.contact import BodyContact  # noqa: E402
from robotnode.design_tests import even_poses, level_pose  # noqa: E402

V, H, T, NOTICE, DELAY = .25, 2.5e-4, .3, .01, .001


def touch(kin, jr, pk, q, kp, kd, then):
    M, J, z = kin.mass_matrix(q) + np.diag(jr), kin.jacobian(q), np.zeros(6)
    g, a, Mi = kin.inverse_dynamics(q, z, z), J[2], np.linalg.inv(M)
    m = 1 / (a @ Mi @ a)
    dq0 = np.linalg.lstsq(J, np.array([0, 0, -V, 0, 0, 0.0]), rcond=.05)[0]
    dq0 *= -V / (a @ dq0)
    dq, x, r, v = dq0.copy(), z.copy(), z.copy(), dq0.copy()
    c, F, buf = BodyContact(m=None), [], [z] * int(round(DELAY / H))
    for i in range(int(T / H)):
        late = i * H >= NOTICE
        if late and then == "holds":
            v = z
        r = r + H * v
        buf.append(z if late and then == "lets go" else np.clip(g + kp * (r - x) + kd * (v - dq), -pk, pk) - g)
        f = c.step(float(a @ x), float(a @ dq), H, m)
        dq = dq + H * Mi @ (buf.pop(0) + a * f)
        x = x + H * dq
        F.append(f)
    F = np.array(F)
    return F[: int(.01 / H)].max(), F.max(), F[-int(.02 / H):].mean()


def run(a):
    d, kp, kd = a
    kin, v = cd.model(d), do.drives(d)
    jr, pk = np.array([x["jref"] for x in v]), np.array([x["peak"] for x in v])
    Q = [q for q in even_poses(kin, 200, 1) if np.linalg.cond(kin.jacobian(q)) < 60]
    out = {"active_mm": cc.stop(kin, jr, pk, level_pose(kin), kp, kd, DELAY), "poses": len(Q)}
    for then in ("goes on", "holds", "lets go"):
        R = np.array([touch(kin, jr, pk, q, kp, kd, then) for q in Q])
        out[then] = dict(first_n=float(np.median(R[:, 0])), peak_n=float(np.median(R[:, 1])), left_n=float(np.median(R[:, 2])), peak_p90_n=float(np.percentile(R[:, 1], 90)), left_p90_n=float(np.percentile(R[:, 2], 90)))
    return out


if __name__ == "__main__":
    cc.T = 1.0                                                                     # the soft controller stops late
    CC = json.load(open(do.OUT / "codesign_control.json"))
    J = []
    for n, e in (("today", CC[0]), ("new", next(c for c in CC if c["chosen"]))):
        kd = np.array(e["kd"])
        J += [((n, "soft"), (e["design"], .1 * KP, np.sqrt(.1) * KD)), ((n, "today's gains"), (e["design"], KP, KD)), ((n, "tuned for a short stop"), (e["design"], e["rate"] * kd, kd))]
    with ProcessPoolExecutor(min(6, os.cpu_count())) as ex:
        R = list(ex.map(run, [j[1] for j in J]))
    out = {}
    for ((n, c), _), r in zip(J, R):
        out.setdefault(n, {})[c] = r
        print(f"{n:6s}{c:24s} active {r['active_mm']:6.1f} mm |", {k: {a: round(b, 1) for a, b in r[k].items()} for k in ("goes on", "holds", "lets go")}, r["poses"])
    (do.OUT / "stop_two_cases.json").write_text(json.dumps(out, indent=1), newline="\n")
