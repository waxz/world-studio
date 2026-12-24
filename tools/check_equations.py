"""The equations on the slides, written out here independently, against the project's code and simulations (current arm and design B).
PYTHONPATH=robotnode/src:linkmsg/src python tools/check_equations.py  ->  docs/design-validation/check_equations.json"""
import json
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
import contact_design as cd  # noqa: E402
import design_optimize as do  # noqa: E402

from robotnode import drive_arch as da  # noqa: E402
from robotnode.design_tests import brake, even_poses, level_pose  # noqa: E402

G, Z = 9.81, np.zeros(6)
out = {}
DT = json.load(open(do.OUT / "design_task.json"))
for name, d in (("current", do.BUILT), ("B", DT["chosen"]["equal"]["design"])):
    kin, v = cd.model(d), do.drives(d)
    c = {k: np.array([x[k] for x in v], float) for k in ("jref", "peak", "fr", "N", "eta")}
    M = lambda q: kin.mass_matrix(q) + np.diag(c["jref"])  # noqa: E731
    tg = lambda q: kin.inverse_dynamics(q, Z, Z)  # noqa: E731
    rng = np.random.default_rng(5)
    e_p, e_lim, e_f, e_h, bal = [], [], [], [], []
    for q in even_poses(kin, 60, 7):
        J = kin.jacobian(q)[:3]
        # payload: the largest m_L with |M ddq + tau_g + J^T m_L (a + g)| <= tau_peak, a up and down: by bisection
        def ok(m):
            for a in (2.0, -2.0):
                acc = np.array([0, 0, a])
                tau = M(q) @ da.tip_qdd(kin.jacobian(q), acc) + tg(q) + J.T @ (m * (acc + [0, 0, G]))
                if np.any(np.abs(tau) > c["peak"]):
                    return False
            return True
        lo, hi = 0.0, 500.0
        if ok(0.0):
            for _ in range(60):
                mid = (lo + hi) / 2
                lo, hi = (mid, hi) if ok(mid) else (lo, mid)
        P = da.dyn_payload(kin, q, c["jref"], np.array([0, 0, 1.0]), 2.0, c["peak"])
        if P < 400:
            e_p.append(abs(lo - P))
        # smallest felt force: at F_s one joint's torque equals its friction, no joint's is above
        u = rng.normal(size=3)
        u /= np.linalg.norm(u)
        tf = da.backdrive_torque(c["fr"], c["N"], c["eta"], .02)
        Fs = np.min(tf / np.maximum(np.abs(J.T @ u), 1e-12))
        e_f.append(abs(np.max(np.abs(J.T @ u) * Fs / tf) - 1))
        # hit: v sqrt(k m_e) against a step-by-step hit on a spring, motors not pushing
        me = 1 / (u @ J @ np.linalg.solve(M(q), J.T @ u))
        x, w, h, F, k = 0.0, .25, 1e-5, 0.0, 75e3
        w0 = np.linalg.solve(M(q), J.T @ u) * me * w
        dq, y = w0.copy(), 0.0
        for _ in range(4000):
            f = max(k * y, 0)
            dq = dq - h * np.linalg.solve(M(q), J.T @ u) * f
            y += h * float(u @ J @ dq)
            F = max(F, f)
        e_h.append(abs(F / (.25 * np.sqrt(k * me)) - 1))
    # stop: alpha = (tau_peak - |tau_g|) / M_jj, a = r alpha, d = v^2 / (2 a), the worst joint
    q = level_pose(kin)
    J, D = kin.jacobian(q)[:3], {}
    for j in range(6):
        r = np.linalg.norm(J[:, j])
        if r > .1 * np.hypot(*kin.tip_pose(q)[0][:2]):
            al = (c["peak"][j] - abs(tg(q)[j])) / M(q)[j, j]
            b = brake(kin, q, j, c["jref"], c["peak"], 1 / r)
            D[j + 1] = dict(equation_mm=1e3 / (2 * r * al), code_mm=1e3 * b["path"], limited_by=b["limited_by"] + 1, r=r, M=float(M(q)[j, j]), tau_g=float(abs(tg(q)[j])), tau=float(c["peak"][j]))
    w = max(D, key=lambda j: D[j]["code_mm"])
    out[name] = dict(payload_max_error_kg=max(e_p), felt_force_max_error=max(e_f), hit_max_error=max(e_h), worst_stop_joint=w, stop=D)
    print(name, {k: v for k, v in out[name].items() if k != "stop"}, "\n", {j: {a: round(b, 3) for a, b in x.items()} for j, x in D.items()})
(do.OUT / "check_equations.json").write_text(json.dumps(out, indent=1), newline="\n")
