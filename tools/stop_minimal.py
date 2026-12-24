"""The active stop made as simple as a drive does it: at the stop signal the command becomes the present position, the speed command 0, and the normal position mode
holds: tau = kp (q_stop - q) - kd dq + gravity, within the peak torque. No tuning: the same gains for every arm.
Two questions, for the current arm and designs A, B, C (worst joint, the tool from 1 m/s):
  the controller   hold (above), hold without the gravity term, damping only (kp = 0): the way, and where the tool is 1 s later
  the model        what may be left out: MuJoCo with every detail of tools/metric_agreement.py; MuJoCo with the controller and the torque limit only; a short calculation
                   with the arm's mass matrix and weight taken at the stop pose (six joints, constant); the perfect brake
PYTHONPATH=robotnode/src:linkmsg/src python tools/stop_minimal.py  ->  docs/design-validation/stop_minimal.json"""
import json
import sys
import time
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
import design_optimize as do  # noqa: E402
import metric_agreement as ma  # noqa: E402
import payload_cases as pc  # noqa: E402

from robotnode import drive_arch as da  # noqa: E402
from robotnode.design_tests import brake, level_pose  # noqa: E402

KP, KD = np.array([300, 450, 300, 60, 60, 30.0]), np.array([15, 22, 15, 3, 3, 1.5])
FULL = dict(CMD=ma.CMD, MEAS=ma.MEAS, TAU=ma.TAU, PLAY=ma.PLAY)
Z = np.zeros(6)


def six(M, g, J, kp, kd, peak, v0, grav=True, T=.6, h=5e-4):
    """The stop on the mass matrix and weight of the stop pose, both kept constant: the tool's largest way (m)."""
    Mi, x, v, far = np.linalg.inv(M), Z.copy(), v0.copy(), 0.0
    for _ in range(int(T / h)):
        v = v + h * Mi @ (np.clip(-kp * x - kd * v + (g if grav else 0), -peak, peak) - g)
        x = x + h * v
        far = max(far, float(np.linalg.norm(J @ x)))
    return far


def mujoco(arm, q, j, B, peak, w0, kp, kd, grav, detail, t=1.0):
    ma.KP, ma.KD = kp, kd
    for k, x in (FULL if detail else dict(CMD=0, MEAS=0, TAU=ma.DT, PLAY=0)).items():
        setattr(ma, k, x)
    ma.clean(arm)
    arm.set(q)
    d = arm.d
    s = -1.0 if d.qfrc_bias[arm.dof[j]] >= 0 else 1.0
    v0 = Z.copy()
    v0[j] = s * w0
    D, far = ma.begin(arm, q, B if detail else 0 * B, v0, peak=peak), 0.0
    if not detail:
        arm.m.dof_damping[:] = 0
    p0 = arm.tip().copy()
    if detail:
        D.cmd = [(q + v0 * (i - 8) * ma.DT, v0, d.qfrc_bias[arm.dof].copy()) for i in range(8)]
    for _ in range(int(t / ma.DT)):
        arm.mj.mj_forward(arm.m, d)
        ff = d.qfrc_bias[arm.dof].copy() if grav else Z
        d.qfrc_applied[:] = 0
        d.qfrc_applied[arm.dof] = D(q, Z, ff, d.qpos[arm.adr].copy(), d.qvel[arm.dof].copy())
        arm.mj.mj_step(arm.m, d)
        far = max(far, float(np.linalg.norm(arm.tip() - p0)))
    return 1e3 * far, 1e3 * float(np.linalg.norm(arm.tip() - p0)), float(np.abs(d.qvel[arm.dof]).max())


if __name__ == "__main__":
    C, A = json.load(open(do.OUT / "design_six_checked.json"))["chosen"], json.load(open(do.OUT / "optimize.json"))["chosen"]["balanced"]["design"]
    out = {}
    for n, d in (("current arm", do.BUILT), ("design A", A), ("design B", C["equal"]["design"]), ("design C", C["stop first"]["design"])):
        kin, c, arm = pc.setup(d)
        v = do.drives(d)
        B = da.backdrive_torque(*(np.array([x[k] for x in v], float) for k in ("fr", "N", "eta")), .02)
        q = level_pose(kin)
        J, R = kin.jacobian(q)[:3], float(np.hypot(*kin.tip_pose(q)[0][:2]))
        js = [j for j in range(6) if np.linalg.norm(J[:, j]) > .1 * R]
        w0 = {j: 1 / np.linalg.norm(J[:, j]) for j in js}
        M, g, pk = kin.mass_matrix(q) + np.diag(c["jref"]), kin.inverse_dynamics(q, Z, Z), c["peak"]
        sgn = {j: -1.0 if g[j] >= 0 else 1.0 for j in js}
        o = {}
        o["perfect brake"] = 1e3 * max(brake(kin, q, j, c["jref"], pk, w0[j])["path"] for j in js)
        t = time.time()
        o["short calculation, six joints"] = 1e3 * max(six(M, g, J, KP, KD, pk, np.eye(6)[j] * sgn[j] * w0[j]) for j in js)
        o["short calculation ms"] = 1e3 * (time.time() - t)
        for k, kp, kd, gr in (("hold", KP, KD, True), ("hold, no gravity term", KP, KD, False), ("damping only", 0 * KP, KD, True)):
            for det in (False, True):
                r = [mujoco(arm, q, j, B, pk, w0[j], kp, kd, gr, det) for j in js]
                o[f"{k}, {'every detail' if det else 'simple'}"] = dict(way=max(x[0] for x in r), after_1s=max(x[1] for x in r), speed=max(x[2] for x in r))
        o["torque asked at the start over the peak"] = float(max(np.max(np.abs(-KD * np.eye(6)[j] * sgn[j] * w0[j] + g) / pk) for j in js))
        out[n] = o
        print(n, "perfect", round(o["perfect brake"], 1), "short", round(o["short calculation, six joints"], 1), "in", round(o["short calculation ms"]), "ms; asked/peak", round(o["torque asked at the start over the peak"], 2))
        for k, x in o.items():
            if isinstance(x, dict):
                print("    ", f"{k:38s}", {a: round(b, 2) for a, b in x.items()})
    (do.OUT / "stop_minimal.json").write_text(json.dumps(out, indent=1), newline="\n")
