"""What a hand feels of the drives: the reBot arm (quasi-direct drives, 9:1 and 10:1) beside the UR5e and the Franka FR3 (about 100:1). PYTHONPATH=robotnode/src:linkmsg/src python tools/drive_compare.py"""
import json
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
import contact_design as cd  # noqa: E402
import design_optimize as do  # noqa: E402

from robotnode import drive_arch as da  # noqa: E402
from robotnode.control.kinematics import Kinematics  # noqa: E402
from robotnode.design_tests import even_poses  # noqa: E402

LIB = do.ROOT / "examples/robots"
UJ = ["shoulder_pan_joint", "shoulder_lift_joint", "elbow_joint", "wrist_1_joint", "wrist_2_joint", "wrist_3_joint"]
v = do.drives(do.BUILT)
col = lambda k: np.array([x[k] for x in v], float)  # noqa: E731
ARMS = {"reBot (QDD, 9:1 and 10:1)": (cd.model(do.BUILT), col("jref"), da.backdrive_torque(col("fr"), col("N"), col("eta"), .02)),
        # inertia: Clochiatti 2024, Table IV (motor + gear) x 101^2, wrists Porcelli 2020; friction with the power flowing back: Table VI, 0.071 / 0.113 / 0.083 N m x 101; wrists: not known, left out (nan)
        "UR5e (about 100:1)": (Kinematics(LIB / "ur5e/ur5e.urdf", UJ, "tool0"), np.array([(6.61e-5 + 10.7e-5), (4.61e-5 + 10.7e-5), (7.98e-5 + 10.7e-5), 2.07e-5, 2.07e-5, 2.07e-5]) * 101 ** 2, np.array([.071, .113, .083]) * 101)}
out = {}
for n, (kin, j, B) in ARMS.items():
    rng, full, links, push = np.random.default_rng(1), [], [], []
    for q in even_poses(kin, 300, 1):
        u = rng.normal(size=3)
        u /= np.linalg.norm(u)
        a = kin.jacobian(q)[:3].T @ u
        M = kin.mass_matrix(q)
        full.append(1 / (a @ np.linalg.solve(M + np.diag(j), a)))
        links.append(1 / (a @ np.linalg.solve(M, a)))
        push.append(np.min(B / np.maximum(np.abs(a[:len(B)]), 1e-9)))
    out[n] = {"apparent_mass_kg": float(np.median(full)), "links_only_kg": float(np.median(links)), "rotor_share": 1 - float(np.median(np.array(links) / np.array(full))), "push_n": float(np.median(push)), "friction_joint_nm": np.round(B, 2).tolist(), "rotor_kg_m2": np.round(j, 4).tolist()}
    print(n, out[n])
(do.OUT / "drive_compare.json").write_text(json.dumps(out, indent=1), newline="\n")
