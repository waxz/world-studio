"""What a hand feels from today's reBot arm and from the optimized one: the force of a hit (free hand) and of a trapped hand, and the push that moves the arm.
The search did not know of the first two. PYTHONPATH=robotnode/src:linkmsg/src python tools/contact_design.py  ->  docs/design-validation/contact_design.json"""
import json
import os
import sys
import tempfile
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
import design_optimize as do  # noqa: E402

from robotnode import drive_arch as da  # noqa: E402
from robotnode.contact import BodyContact  # noqa: E402
from robotnode.control.kinematics import Kinematics  # noqa: E402
from robotnode.design_tests import even_poses  # noqa: E402

V, REACT, N, SEED = 0.25, 0.01, 400, 1


def model(d):
    fd, p = tempfile.mkstemp(suffix=".urdf")
    os.close(fd)
    try:
        return Kinematics(do.urdf(d, p), do.JOINTS, do.TIP)
    finally:
        os.unlink(p)


def simulated_hit(kin, q, jref, u, dt=.002):
    """The free-hand hit with robotnode.contact on the arm's own mass matrix (drives at zero torque): the equation's check."""
    M = kin.mass_matrix(q) + np.diag(jref)
    a = kin.jacobian(q)[:3].T @ u
    w = np.linalg.solve(M, a)
    m = 1 / (a @ w)
    dq, x, c = -V * w * m, 0.0, BodyContact()
    for _ in range(30):
        dq = dq + dt * w * c.step(x, float(a @ dq), dt, m)
        x += dt * float(a @ dq)
    return c.peak


def run(d):
    kin, v = model(d), do.drives(d)
    col = lambda k: np.array([x[k] for x in v], float)  # noqa: E731
    B = da.backdrive_torque(col("fr"), col("N"), col("eta"), .02)
    rng = np.random.default_rng(SEED)
    hit, sim, trap, drives, seen, push = [], [], [], [], [], []
    for i, q in enumerate(even_poses(kin, N, SEED)):
        u = rng.normal(size=3)
        u /= np.linalg.norm(u)
        J = kin.jacobian(q)[:3]
        a = J.T @ u
        m = 1 / (a @ np.linalg.solve(kin.mass_matrix(q) + np.diag(col("jref")), a))
        hit.append(float(da.impact_force(m, V)))
        if i < 40:
            sim.append(simulated_hit(kin, q, col("jref"), u) / hit[-1] - 1)
        g = kin.inverse_dynamics(q, np.zeros(6), np.zeros(6))
        th = da.detect_torque(B, col("N"), efficiency=col("eta"), load=g)
        c = da.clamp_event(kin, q, col("jref"), col("peak"), B, th, "-z", V, reaction=REACT, g=g)
        if c:
            drives.append(c["peak"])
            trap.append(V * np.sqrt(da.CONTACT["k"] * c["mass"]))     # the rule that met the measured forces (tools/validate_contact.py)
            seen.append(c["detected"])
        push.append(float(np.min(B / np.maximum(np.abs(a), 1e-9))))
    p = lambda x: [round(float(y), 2) for y in np.percentile(x, [10, 50, 90])]  # noqa: E731
    return {"hit_free_n": p(hit), "hit_trapped_n": p(trap), "trapped_max_n": round(float(max(trap)), 1), "trapped_if_the_drives_keep_pushing_n": p(drives), "not_noticed_pct": round(100 * (1 - float(np.mean(seen))), 1),
            "push_n": p(push), "sim_against_equation_pct": [round(100 * float(np.median(sim)), 2), round(100 * float(sim[int(np.argmax(np.abs(sim)))]), 2)]}


if __name__ == "__main__":
    ch = json.loads((do.OUT / "optimize.json").read_text())["chosen"]
    out = {"speed": V, "reaction_s": REACT, "poses": N, "percentiles": [10, 50, 90], "today": run(do.BUILT), "optimized": run(ch["balanced"]["design"]), "long reach": run(ch["reach"]["design"])}
    (do.OUT / "contact_design.json").write_text(json.dumps(out, indent=1), newline="\n")
    print(json.dumps(out, indent=1))
