"""Our design beside the two arms one can buy, the reBot B601-RS (where the search started) and the reBot B601-DM: the same rules for all three.
The DM: its own URDF, DM-J4340P at joints 1-3, DM-J4310 at joints 4-6. Weight: the links 2-5 with their motors, and motor 1 (as arm_kg in design_optimize.py).
PYTHONPATH=robotnode/src:linkmsg/src python tools/rebot_compare.py  ->  docs/design-validation/rebot_compare.json"""
import json
import sys
from pathlib import Path

import numpy as np
import yaml

sys.path.insert(0, str(Path(__file__).resolve().parent))
import contact_design as cd  # noqa: E402
import design_optimize as do  # noqa: E402
import design_task as dt  # noqa: E402
from qdd_compare import J10, J43P, rows  # noqa: E402

from robotnode import drive_arch as da  # noqa: E402
from robotnode.control.kinematics import Kinematics  # noqa: E402
from robotnode.design_tests import design_metrics, even_poses  # noqa: E402

G0, Z6 = 9.81, np.zeros(6)


def measure(kin, r, kg, price):
    B = da.backdrive_torque(r["fr"], r["N"], r["eta"], .02)
    m = design_metrics(kin, r["jref"], r["peak"], r["rated"], B, n=1200)
    load, far, force, felt, hit = [], [], [], [], []
    rng = np.random.default_rng(1)
    for q in even_poses(kin, 3000, 3):
        t = kin.tip_pose(q)[0]
        R = float(np.hypot(t[0], t[1]))
        J = kin.jacobian(q)[:3]
        if len(felt) < 400:
            u = rng.normal(size=3)
            u /= np.linalg.norm(u)
            Mi = np.linalg.inv(kin.mass_matrix(q) + np.diag(r["jref"]))
            felt.append(1 / (u @ J @ Mi @ J.T @ u))
            hit.append(.25 * np.sqrt(75e3 / (J[2] @ Mi @ J[2])))
        if dt.JOB["zone"][0] <= R <= dt.JOB["zone"][1]:                          # as design_task.job
            load.append(da.dyn_payload(kin, q, r["jref"], np.array([0, 0, 1.0]), 2.0, r["peak"]))
            far.append(R >= dt.JOB["far"])
            g, o = kin.inverse_dynamics(q, Z6, Z6), np.array([t[0], t[1], 0]) / R
            s = np.array([-o[1], o[0], 0])
            force.append(min(da.push_capacity(g, J.T @ u, r["peak"], e) for u, e in ((np.array([0, 0, 1.0]), -1.0), (o, 1.0), (s, 1.0), (s, -1.0))))
    load, far = np.array(load), np.array(far)
    return dict(load_kg=float(min(np.percentile(load, 10), np.percentile(load[far], 10))), force_n=float(np.percentile(force, 10)), stop_mm=m["stop_mm"], reach_level_m=m["reach_level_m"], push_easy_n=m["push_easy_n"], push_hard_n=m["push_hard_n"],
                felt_kg=float(np.median(felt)), hit_n=float(np.median(hit)), own_weight_rated_pct=m["own_weight_rated_pct"], arm_kg=kg, price=price, gear=r["N"].tolist())


if __name__ == "__main__":
    P = do.ROOT / "docs/design-validation"
    six = json.loads((P / "design_six_checked.json").read_text())
    dmc = yaml.safe_load((do.ROOT / "examples/rebot_b601_dm/rebot_b601_dm.yaml").read_text(encoding="utf-8"))["robot"]
    dm = Kinematics((do.ROOT / "examples/rebot_b601_dm" / dmc["urdf"]).resolve(), dmc["joints"], dmc["tip"])
    out = {}
    for n, d in (("ours", six["chosen"]["equal"]["design"]), ("RS", do.BUILT)):
        v = do.drives(d)
        r = {k: np.array([x[k] for x in v], float) for k in ("jref", "peak", "rated", "fr", "N", "eta")}
        kg = float(sum(p[0] for q in do.lumps(d).values() for p in q) + do.CAT[do.motor(d, 1)]["m"])
        out[n] = {**measure(cd.model(d), r, kg, dt.price(d)), "motors": [do.motor(d, j) for j in range(1, 7)]}
    r = rows([J43P] * 3 + [J10] * 3)
    kg = float(sum(dm.model.inertias[dm.order[j]].mass for j in range(1, 5)) + do.CAT[J43P]["m"])
    out["DM"] = {**measure(dm, r, kg, 3 * dt.PRICE[J43P][0] + 3 * dt.PRICE[J10][0]), "motors": [J43P] * 3 + [J10] * 3, "link_kg": [float(dm.model.inertias[dm.order[j]].mass) for j in range(6)]}
    for n, x in out.items():
        print(n, {k: round(v, 3) if isinstance(v, float) else v for k, v in x.items()})
    (P / "rebot_compare.json").write_text(json.dumps(out, indent=1), newline="\n")
