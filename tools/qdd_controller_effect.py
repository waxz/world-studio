"""How much the controller changes the force of a hit on a trapped hand: the reBot arm (QDD) moving down at 0.25 m/s on 75 N/mm, in simulation, with different controllers.
The hand: robotnode.contact, 1 ms steps. The arm: its mass matrix at the pose (a hit moves it by a few mm). The reference keeps moving down: no stop, no detection.
PYTHONPATH=robotnode/src:linkmsg/src python tools/qdd_controller_effect.py"""
import json
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
import contact_design as cd  # noqa: E402
import design_optimize as do  # noqa: E402

from robotnode.contact import BodyContact  # noqa: E402
from robotnode.design_tests import even_poses  # noqa: E402

V, H, T = .25, .0005, .1
kin, v = cd.model(do.BUILT), do.drives(do.BUILT)
JR, PK = np.array([x["jref"] for x in v]), np.array([x["peak"] for x in v])
KP, KD = np.array([300, 450, 300, 60, 60, 30.0]), np.array([15, 22, 15, 3, 3, 1.5])          # the config's position gains
CTRL = {"motors free (gravity carried)": ("free", 0, 0), "soft: 300 N/m, 40 N s/m": ("cart", 300, 40), "stiffer: 2,000 N/m, 80 N s/m": ("cart", 2000, 80), "position control": ("joint", 0, 0)}


def hit(q, kind, K, D):
    M = kin.mass_matrix(q) + np.diag(JR)
    J = kin.jacobian(q)
    a = J[2]
    Mi = np.linalg.inv(M)
    m = 1 / (a @ Mi @ a)
    dq0 = np.linalg.lstsq(J, np.array([0, 0, -V, 0, 0, 0.0]), rcond=.05)[0]
    dq0 *= -V / (a @ dq0)
    dq, x, c, F = dq0.copy(), np.zeros(6), BodyContact(m=None), []
    for i in range(int(T / H)):
        r = dq0 * i * H
        tau = np.zeros(6) if kind == "free" else KP * (r - x) + KD * (dq0 - dq) if kind == "joint" else J[:3].T @ (K * (J[:3] @ (r - x)) + D * (J[:3] @ (dq0 - dq)))
        f = c.step(float(a @ x), float(a @ dq), H, m)
        dq = dq + H * Mi @ (np.clip(tau, -PK, PK) + a * f)
        x = x + H * dq
        F.append(f)
    F = np.array(F)
    return F[: int(.01 / H)].max(), F.max(), F[-1], F


if __name__ == "__main__":
    Q = [q for q in even_poses(kin, 200, 1) if np.linalg.cond(kin.jacobian(q)) < 60]
    out = {"poses": len(Q)}
    for n, k in CTRL.items():
        R = np.array([hit(q, *k)[:3] for q in Q])
        out[n] = dict(zip(("first_10ms_n", "peak_100ms_n", "after_100ms_n"), np.round(np.median(R, 0), 1).tolist()))
        print(f"{n:32s}", out[n])
    print(len(Q), "poses")
    (do.OUT / "qdd_controller_effect.json").write_text(json.dumps(out, indent=1), newline="\n")
