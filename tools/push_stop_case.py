"""Study case: hand push, safe stop and hand force, each MEASURED on the simulated arm as on a test bench and compared with its definition, for today's reBot arm and
the optimized one. PYTHONPATH=robotnode/src:linkmsg/src python tools/push_stop_case.py  ->  docs/design-validation/push_stop.json

  hand push   the drives off, the weight carried; a hand pushes the tool harder and harder until a joint gives; median over poses of the easiest and hardest of 100 directions
  safe stop   the arm level and stretched out, one joint moving the tool at 1 m/s, moving down; it brakes; every joint within its peak torque; time and path, worst joint
  hand force  the tool moving at 0.25 m/s down on a trapped hand (75 N/mm, robotnode.contact): the peak force, the drives coasting"""
import json
import os
import sys
import tempfile
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
import design_optimize as do  # noqa: E402

from robotnode import drive_arch as da  # noqa: E402
from robotnode.contact import HAND, BodyContact  # noqa: E402
from robotnode.control.kinematics import Kinematics  # noqa: E402
from robotnode.design_tests import brake, even_poses, level_pose  # noqa: E402
from robotnode.drive_verify import _Arm, _bisect, sim_breakaway  # noqa: E402

G0 = 9.81


def bench_push(arm, q, B, u, guess):
    return _bisect(lambda F: not sim_breakaway(arm, q, B, force=F * u), 0.0, 2 * guess, iters=12)


def bench_stop(arm, kin, q, j, peak, w0, a, dt=1e-4):
    """The braking joint follows the ramp w0 - a t, the others hold q: a computed-torque servo, every torque cut at the drive's peak."""
    mj, m, d = arm.mj, arm.m, arm.d
    m.opt.timestep, m.opt.gravity[:] = dt, [0, 0, -G0]
    m.dof_frictionloss[:] = 0
    arm.set(q)
    n, over = len(q), 0.0
    g = kin.inverse_dynamics(q, np.zeros(n), np.zeros(n))
    s = -1.0 if g[j] >= 0 else 1.0                       # moving down
    d.qvel[arm.dof[j]] = s * w0
    ref, w, path, last = q.copy(), w0, 0.0, None
    off = np.zeros(n)
    for i in range(int(2 / dt)):
        w = max(w0 - a * i * dt, 0.0)
        qd, v = d.qpos[arm.adr].copy(), d.qvel[arm.dof].copy()
        ref[j] += s * w * dt
        want = 3e4 * (ref - qd) + 350 * (np.eye(n)[j] * s * w - v)
        want[j] += -s * a
        M = kin.mass_matrix(qd) + np.diag(arm.jref)
        tau = M @ want + kin.inverse_dynamics(qd, v, np.zeros(n))
        over = max(over, float(np.max(np.abs(tau) / peak)))
        d.qfrc_applied[:] = 0
        d.qfrc_applied[arm.dof] = np.clip(tau, -peak, peak)
        mj.mj_step(m, d)
        p = kin.tip_pose(d.qpos[arm.adr])[0]
        path += 0.0 if last is None else float(np.linalg.norm(p - last))
        last = p
        if s * d.qvel[arm.dof[j]] <= 1e-3 * w0:
            break
    return 1e3 * (i + 1) * dt, 1e3 * path, over


def bench_hit(kin, q, jref, v, dt=.002):
    M = kin.mass_matrix(q) + np.diag(jref)
    a = kin.jacobian(q)[2]
    w = np.linalg.solve(M, a)
    m = 1 / (a @ w)
    dq, x, c = -v * w * m, 0.0, BodyContact(m=None)
    for _ in range(60):
        dq = dq + dt * w * c.step(x, float(a @ dq), dt, m)
        x += dt * float(a @ dq)
    return c.peak, v * np.sqrt(HAND["k"] * m)


def run(d, n=20):
    fd, p = tempfile.mkstemp(suffix=".urdf", dir=do.BASE.parent)     # (beside the meshes; taken away again)
    os.close(fd)
    try:
        return measure(d, Path(p), n)
    finally:
        os.unlink(p)


def measure(d, p, n):
    do.urdf(d, p)
    kin, v = Kinematics(p, do.JOINTS, do.TIP), do.drives(d)
    col = lambda k: np.array([x[k] for x in v], float)  # noqa: E731
    jref, peak, B = col("jref"), col("peak"), da.backdrive_torque(col("fr"), col("N"), col("eta"), .02)
    arm = _Arm(kin, p, do.JOINTS, jref)
    arm.jref = jref
    dirs = da.sphere_dirs(100)
    R = {k: [] for k in ("easy", "easy_def", "hard", "hard_def", "hit", "hit_def")}
    for q in even_poses(kin, 300, 1)[:: 300 // n]:
        f = np.min(B / np.maximum(np.abs(dirs @ kin.jacobian(q)[:3]), 1e-12), axis=1)
        for k, i in (("easy", int(np.argmin(f))), ("hard", int(np.argmax(f)))):
            R[k + "_def"].append(float(f[i]))
            R[k].append(bench_push(arm, q, B, dirs[i], float(f[i])))
        h = bench_hit(kin, q, jref, .25)
        R["hit"].append(h[0])
        R["hit_def"].append(float(h[1]))
    ql = level_pose(kin)
    J = kin.jacobian(ql)[:3]
    best = None
    for j in range(6):
        r = np.linalg.norm(J[:, j])
        if r > .08:
            b = brake(kin, ql, j, jref, peak, 1.0 / r)
            if b["time"] and (best is None or b["path"] > best[1]["path"]):
                best = (j, b, 1.0 / r)
    j, b, w0 = best
    t, s, over = bench_stop(arm, kin, ql, j, peak, w0, w0 / b["time"])
    med = lambda k: round(float(np.median(R[k])), 3)  # noqa: E731
    worst = lambda k: round(100 * float(np.max(np.abs(np.array(R[k]) / np.array(R[k + "_def"]) - 1))), 2)  # noqa: E731
    return {"push_easy_n": [med("easy_def"), med("easy"), worst("easy")], "push_hard_n": [med("hard_def"), med("hard"), worst("hard")],
            "stop_ms": [1e3 * b["time"], t, 100 * (t / b["time"] / 1e3 - 1)], "stop_mm": [1e3 * b["path"], s, 100 * (s / b["path"] / 1e3 - 1)], "stop_joint": j + 1, "limited_by": b["limited_by"] + 1, "torque_over_peak": over,
            "hand_force_n": [med("hit_def"), med("hit"), worst("hit")], "hand_force_max_n": round(max(R["hit"]), 1)}


if __name__ == "__main__":
    d = json.loads((do.OUT / "optimize.json").read_text())["chosen"]["balanced"]["design"]
    out = {"what": "[by the definition, measured in simulation, worst difference %]", "today": run(do.BUILT), "optimized": run(d)}
    (do.OUT / "push_stop.json").write_text(json.dumps(out, indent=1), newline="\n")
    print(json.dumps(out, indent=1))
