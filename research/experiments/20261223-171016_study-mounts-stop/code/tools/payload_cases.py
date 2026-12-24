"""Payload and reach in two cases, each by equation and MEASURED in a MuJoCo time simulation:
  static hold    the arm stands still with the load: at the rated torque (for hours) or the peak torque (for seconds)
  dynamic move   the tool goes 6 cm up and 6 cm down with +-2 m/s^2 (up to 0.35 m/s), at the peak torque
The simulation: a payload body on the tool, a servo with feed-forward, torque clipped at the limit; the heaviest load (bisection) that is held (sim_hold: 2 s,
at rest within 2 mrad) or moved with the tool within 2 mm of its path all the time. The equation: at the pose (static), the least along the path (dynamic).
PYTHONPATH=robotnode/src:linkmsg/src python tools/payload_cases.py [poses]  ->  docs/design-validation/payload_cases.json"""
import json
import os
import sys
import tempfile
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
import design_optimize as do  # noqa: E402

A, HUB, DT = 2.0, .06, 2e-4
QD_MAX = 10.0       # rad/s: a straight path that asks for more goes through a singular pose; no load decides that, so it is left out and counted


def setup(d):
    from robotnode.control.kinematics import Kinematics
    from robotnode.drive_verify import _Arm

    fd, p = tempfile.mkstemp(suffix=".urdf", dir=str(do.BASE.parent))          # beside the original: the meshes' paths are relative
    os.close(fd)
    try:
        do.urdf(d, p)
        kin = Kinematics(p, do.JOINTS, do.TIP)
        v = do.drives(d)
        c = {k: np.array([x[k] for x in v], float) for k in ("jref", "peak", "rated")}
        return kin, c, _Arm(kin, Path(p), do.JOINTS, c["jref"])
    finally:
        os.unlink(p)


def path(kin, q0):
    """The joints over the move: (q, qd, qdd) every DT; tool up HUB and down again, not turning."""
    from robotnode.drive_arch import tip_qdd

    T = np.sqrt(HUB / A)
    q, z, out = q0.copy(), kin.tip_pose(q0)[0].copy(), []
    n = int(round(4 * T / DT))
    x = v = 0.0
    qd0 = np.zeros(6)
    for i in range(n):
        t = i * DT
        a = A if t < T or t >= 3 * T else -A
        J = kin.jacobian(q)
        qd = tip_qdd(J, np.array([0, 0, v]))                                     # the same least-turning rule, for a speed
        out.append((q.copy(), qd, (qd - qd0) / DT if i else tip_qdd(J, np.array([0, 0, a])), z + [0, 0, x]))
        qd0 = qd
        e = z + [0, 0, x] - kin.tip_pose(q)[0]
        q = q + DT * qd + np.linalg.lstsq(J[:3], e, rcond=.02)[0]
        x, v = x + v * DT + .5 * a * DT * DT, v + a * DT
    return out


def moved(arm, P, load, lim):
    mj, m, d = arm.mj, arm.m, arm.d
    m.opt.timestep = DT
    m.body_mass[arm.pay] = max(load, 1e-9)
    arm.set(P[0][0], P[0][1])
    M = arm.mass()
    w = 2 * np.pi * 25.0
    kp = np.diag(M) * w * w
    kd = 1.8 * np.sqrt(kp * np.diag(M))
    for q, qd, qdd, z in P:
        mj.mj_forward(m, d)
        x, v = d.qpos[arm.adr], d.qvel[arm.dof]
        if np.linalg.norm(arm.tip() - z) > 2e-3:
            return False
        tau = np.clip(arm.mass() @ qdd + d.qfrc_bias[arm.dof] + kp * (q - x) + kd * (qd - v), -lim, lim)
        d.qfrc_applied[:] = 0
        d.qfrc_applied[arm.dof] = tau
        mj.mj_step(m, d)
    return True


def one(a):
    from robotnode import drive_arch as da
    from robotnode.drive_verify import _bisect, sim_hold

    d, q = a
    kin, c, arm = setup(d)
    z = np.array([0, 0, 1.0])
    r = float(np.hypot(*kin.tip_pose(q)[0][:2]))
    out = dict(r=r)

    def hold(x, lim):
        arm.m.body_mass[arm.pay] = max(x, 1e-9)
        return sim_hold(arm, q, np.zeros(3), lim)

    for n, lim in (("static_long", c["rated"]), ("static_short", c["peak"])):
        e = da.dyn_payload(kin, q, c["jref"], z, 0.0, lim)
        out[n] = (float(e), float(_bisect(lambda x: hold(x, lim), 0.0, 1.5 * e + .5, iters=11)) if e < 40 and hold(0.0, lim) else 0.0 if e < 40 else None)
    P = path(kin, q)
    out["max_joint_speed"] = float(max(np.abs(p[1]).max() for p in P))
    if out["max_joint_speed"] > QD_MAX:
        out["dynamic"] = (None, None)
        return out
    e = min(da.dyn_payload(kin, p[0], c["jref"], z, A, c["peak"]) for p in P[::60])
    out["dynamic"] = (float(e), float(_bisect(lambda x: moved(arm, P, x, c["peak"]), 0.0, 1.5 * e + .5, iters=11)) if moved(arm, P, 0.0, c["peak"]) else 0.0)
    out["dynamic_start"] = float(da.dyn_payload(kin, q, c["jref"], z, A, c["peak"]))
    return out


def curves(d, n=4000):
    import contact_design as cd

    from robotnode import drive_arch as da
    from robotnode.design_tests import even_poses

    kin, v = cd.model(d), do.drives(d)
    jr, pk, rt = (np.array([x[k] for x in v], float) for k in ("jref", "peak", "rated"))
    z = np.array([0, 0, 1.0])
    R = np.array([(np.hypot(*kin.tip_pose(q)[0][:2]), da.dyn_payload(kin, q, jr, z, 0.0, rt), da.dyn_payload(kin, q, jr, z, 0.0, pk), da.dyn_payload(kin, q, jr, z, A, pk)) for q in even_poses(kin, n, 1)])
    b = [(lo + .025, R[(R[:, 0] >= lo) & (R[:, 0] < lo + .05), 1:]) for lo in np.arange(.3, R[:, 0].max(), .05)]
    b = [(float(x), np.percentile(y, 10, axis=0).tolist(), np.median(y, axis=0).tolist()) for x, y in b if len(y) >= 40]
    zone = R[(R[:, 0] >= .3) & (R[:, 0] <= .65), 1:]
    return dict(columns=["static_long", "static_short", "dynamic"], bins=b, zone_p10=np.percentile(zone, 10, axis=0).tolist(), zone_median=np.median(zone, axis=0).tolist())


if __name__ == "__main__":
    from robotnode.design_tests import even_poses

    import contact_design as cd

    n = int(sys.argv[1]) if len(sys.argv) > 1 else 40
    d = do.BUILT
    kin = cd.model(d)
    Q = [q for q in even_poses(kin, 400, 11) if .3 <= np.hypot(*kin.tip_pose(q)[0][:2]) <= .65 and np.linalg.cond(kin.jacobian(q)[:3]) < 25 and kin.tip_pose(q)[0][2] > .05][:n]
    with ProcessPoolExecutor(6) as ex:
        R = list(ex.map(one, [(d, q) for q in Q]))
    out = dict(poses=len(R), rows=R, curves=curves(d))
    for k in ("static_long", "static_short", "dynamic"):
        x = np.array([r[k] for r in R if r[k][1] is not None and r[k][0] is not None and r[k][0] > .05], float)
        e = 100 * (x[:, 1] / x[:, 0] - 1)
        out[k + "_difference_pct"] = dict(median=float(np.median(e)), p10=float(np.percentile(e, 10)), p90=float(np.percentile(e, 90)), n=len(x))
        print(k, out[k + "_difference_pct"], "medians, equation and simulation", np.median(x, 0).round(2))
    out["path_not_possible"] = sum(r["dynamic"][0] is None for r in R)
    print("paths through a singular pose, left out:", out["path_not_possible"], "of", len(R))
    print("zone, 90 %", [round(v, 2) for v in out["curves"]["zone_p10"]], "typical", [round(v, 2) for v in out["curves"]["zone_median"]])
    (do.OUT / "payload_cases.json").write_text(json.dumps(out, indent=1), newline="\n")
