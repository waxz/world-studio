"""The one-joint example for the slide: the reBot B601-RS stretched out level, joint 4 (RS00, 14 N m) carries the wrist and the load. r4: joint 4 to the tool, level; own: the wrist's own torque.
m_L = (tau_peak - own) / (r4 (g + a)), a = 2 m/s^2; the slowing of the tool that joint 4 alone can give with 2 kg, about its axis: (tau_peak - own - 2 g r4) / (I4 + 2 r4^2) r4.
PYTHONPATH=robotnode/src:linkmsg/src python tools/wrist_example.py  ->  docs/design-validation/wrist_example.json"""
import json
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
import contact_design as cd  # noqa: E402
import design_direct as dd  # noqa: E402
import design_optimize as do  # noqa: E402

rng, out, q = np.random.default_rng(0), {}, None
k0 = cd.model(dd.REBOT)


def cost(x):
    p, R = k0.tip_pose(x)
    return -np.hypot(p[0], p[1]) + 3 * abs(p[2] - .145) + 2 * abs(k0.jacobian(x)[3:, 5][2])


q = min((np.r_[0, rng.uniform(k0.lower[1:4], k0.upper[1:4]), 0, 0] for _ in range(20000)), key=cost)
for s in np.geomspace(.3, .001, 60):
    for _ in range(40):
        x = q.copy()
        x[1:4] = np.clip(x[1:4] + rng.normal(0, s, 3), k0.lower[1:4], k0.upper[1:4])
        q = x if cost(x) < cost(q) else q
for f in (.8, 1.0, 1.2, 1.4):
    d = dd.REBOT | dict(la=f, lb=f)
    kin, z = cd.model(d), np.zeros(6)
    r4, own = abs(kin.jacobian(q)[2, 3]), abs(kin.inverse_dynamics(q, z, z)[3])
    I4 = kin.mass_matrix(q)[3, 3] + do.drives(d)[3]["jref"]
    m = (14 - own) / (r4 * 11.81)
    a = (14 - own - 2 * 9.81 * r4) / (I4 + 2 * r4 ** 2) * r4
    out[f"{f:g}"] = dict(r4=float(r4), own=float(own), inertia=float(I4), load=float(m), slow=float(a), way_mm=float(1e3 / (2 * a)))
    print(f, {k: round(v, 3) for k, v in out[f"{f:g}"].items()})
print("q", q.round(3), "tip", k0.tip_pose(q)[0].round(3))
(do.OUT / "wrist_example.json").write_text(json.dumps(out, indent=1), newline="\n")
