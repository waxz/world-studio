"""The four benchmarks on quasi-direct-drive arms, and on geared ones beside them: the same rules (robotnode/design_tests.py) for all.
PYTHONPATH=robotnode/src:linkmsg/src python tools/qdd_compare.py  ->  docs/design-validation/qdd_compare.json"""
import json
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
import contact_design as cd  # noqa: E402
import design_optimize as do  # noqa: E402

from robotnode import drive_arch as da  # noqa: E402
from robotnode.control.kinematics import Kinematics  # noqa: E402
from robotnode.design_tests import design_metrics, even_poses, level_pose  # noqa: E402

LIB = do.ROOT / "examples/robots"
C = do.CAT


def rows(ids):
    v = [C[i] for i in ids]
    return {k: np.array([x[k] for x in v], float) for k in ("jref", "peak", "rated", "fr", "N", "eta")}


def felt(kin, jref):
    out = []
    rng = np.random.default_rng(1)
    for q in even_poses(kin, 300, 1):
        u = rng.normal(size=3)
        u /= np.linalg.norm(u)
        a = kin.jacobian(q)[:3].T @ u
        out.append(1 / (a @ np.linalg.solve(kin.mass_matrix(q) + np.diag(jref), a)))
    return float(np.median(out))


J8, J43, J43P, J10 = "damiao_dm_j8009p_2ec", "damiao_dm_j4340_2ec", "damiao_dm_j4340p_2ec_24v", "damiao_dm_j4310_2ec"

if __name__ == "__main__":
    import yaml

    dmc = yaml.safe_load((do.ROOT / "examples/rebot_b601_dm/rebot_b601_dm.yaml").read_text(encoding="utf-8"))["robot"]
    built = do.drives(do.BUILT)
    ARMS = {"reBot RS (ours)": (cd.model(do.BUILT), {k: np.array([x[k] for x in built], float) for k in ("jref", "peak", "rated", "fr", "N", "eta")}),
            "reBot DM": (Kinematics((do.ROOT / "examples/rebot_b601_dm" / dmc["urdf"]).resolve(), dmc["joints"], dmc["tip"]), rows([J43P] * 3 + [J10] * 3)),
            "OpenArm 2.0": (Kinematics(LIB / "openarm_v2/openarm_v2_left.urdf", [f"joint{i}" for i in range(1, 8)], "ee_base_link"), rows([J8] * 2 + [J43] * 2 + [J10] * 3))}
    out = {}
    for n, (kin, r) in ARMS.items():
        B = da.backdrive_torque(r["fr"], r["N"], r["eta"], .02)
        try:
            m = design_metrics(kin, r["jref"], r["peak"], r["rated"], B, n=1200)
        except ValueError as e:
            print(n, e)
            continue
        m["felt_kg"], m["gear"] = felt(kin, r["jref"]), r["N"].tolist()
        m["friction_nm"] = np.round(B, 2).tolist()
        out[n] = m
        print(n, {k: round(v, 2) if isinstance(v, float) else v for k, v in m.items()})
    (do.OUT / "qdd_compare.json").write_text(json.dumps(out, indent=1), newline="\n")
