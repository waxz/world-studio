"""One pendulum, two arms (Morgan et al. 2026, AthenaZero, arXiv 2609.19194): is the contact the same on a quasi-direct drive (5:1 to 10.6:1) and on a geared arm (Franka FR3)?
The paper's measured numbers: impulse J, peak force F, the arm's effective mass. A half-sine hit has J = 2 F / w and k = mu w^2, mu the reduced mass of pendulum and arm.
The pendulum is given as 1 kg; from the speeds in Fig. 5 its mass at the point of impact is about 0.57 kg: both are used. python tools/pendulum_check.py"""
import json
from pathlib import Path

import numpy as np

A = {"QDD arm (AthenaZero)": (.48, 124.1, .83), "Franka FR3": (.98, 208.3, 3.3)}
out = {}
for mp in (1.0, .57):
    mu = {n: 1 / (1 / m + 1 / mp) for n, (_, _, m) in A.items()}
    k = {n: mu[n] * (2 * F / J) ** 2 for n, (J, F, _) in A.items()}
    q, f = A["QDD arm (AthenaZero)"], A["Franka FR3"]
    mq, mf = mu["QDD arm (AthenaZero)"], mu["Franka FR3"]
    w = np.sqrt(k["Franka FR3"] / mq)
    out[str(mp)] = {"k_n_mm": {n: round(v / 1e3, 1) for n, v in k.items()}, "peak_from_franka_stiffness_and_measured_impulse": round(q[0] * w / 2, 1),
                    "peak_all_from_franka": round(f[0] * mq / mf * w / 2, 1), "measured": q[1]}
    print("pendulum", mp, "kg", out[str(mp)])
Path(__file__).resolve().parents[1].joinpath("docs/design-validation/pendulum.json").write_text(json.dumps(out, indent=1), newline="\n")
