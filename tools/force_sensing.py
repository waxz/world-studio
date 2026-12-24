"""Back-drivability as sensing: the smallest force at the tool that the motors can feel from their own currents, for the QDD arms and, for contrast, the UR5e.
An outside force reaches the motor only after the friction of gear and rotor. Two cases, per pose and direction (the joint that sees it first):
  no friction model     a force within the friction band looks like friction: the threshold is the back-drive torque itself (the push benchmark's number)
  with friction model   the controller subtracts the friction it knows; what stays is 30 % of it, the gear's load friction (30 % of it) and the current's
                        noise (3 x 0.01 N m at the rotor, times the ratio): drive_arch.detect_torque. The 30 % and the noise are ASSUMED, not measured.
Then the hit of stop_two_cases.py (0.25 m/s, trapped hand 75 N/mm): how long after the touch the first joint's torque passes the threshold (no filter, no bus).
PYTHONPATH=robotnode/src:linkmsg/src python tools/force_sensing.py  ->  docs/design-validation/force_sensing.json"""
import json
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
import contact_design as cd  # noqa: E402
import design_optimize as do  # noqa: E402
import yaml  # noqa: E402
from qdd_compare import J8, J10, J43, J43P, LIB, rows  # noqa: E402

from robotnode import drive_arch as da  # noqa: E402
from robotnode.control.kinematics import Kinematics  # noqa: E402
from robotnode.design_tests import even_poses  # noqa: E402

V, KH = .25, 75e3
UJ = ["shoulder_pan_joint", "shoulder_lift_joint", "elbow_joint", "wrist_1_joint", "wrist_2_joint", "wrist_3_joint"]


def own(d):
    v = do.drives(d)
    return cd.model(d), {k: np.array([x[k] for x in v], float) for k in ("jref", "fr", "N", "eta")}


def arms():
    c = yaml.safe_load((do.ROOT / "examples/rebot_b601_dm/rebot_b601_dm.yaml").read_text(encoding="utf-8"))["robot"]
    new = json.load(open(do.OUT / "optimize.json"))["chosen"]["balanced"]["design"]
    A = {"reBot RS (ours)": own(do.BUILT), "new arm": own(new),
         "reBot DM": (Kinematics((do.ROOT / "examples/rebot_b601_dm" / c["urdf"]).resolve(), c["joints"], c["tip"]), rows([J43P] * 3 + [J10] * 3)),
         "OpenArm 2.0": (Kinematics(LIB / "openarm_v2/openarm_v2_left.urdf", [f"joint{i}" for i in range(1, 8)], "ee_base_link"), rows([J8] * 2 + [J43] * 2 + [J10] * 3))}
    for n, (kin, r) in A.items():
        yield n, kin, r["jref"], da.backdrive_torque(r["fr"], r["N"], r["eta"], .02), r["N"], r["eta"]
    # as in drive_compare.py: the first three joints only (the wrists' friction is not published), no load friction
    yield "UR5e (geared)", Kinematics(LIB / "ur5e/ur5e.urdf", UJ, "tool0"), np.array([17.31e-5, 15.31e-5, 18.68e-5, 2.07e-5, 2.07e-5, 2.07e-5]) * 101 ** 2, np.array([.071, .113, .083]) * 101, np.full(3, 101.), None


if __name__ == "__main__":
    out = {}
    for n, kin, jr, B, N, eta in arms():
        k, rng, raw, mod, t = len(B), np.random.default_rng(1), [], [], []
        z = np.zeros(len(jr))
        for q in even_poses(kin, 300, 1):
            u = rng.normal(size=3)
            u /= np.linalg.norm(u)
            J = kin.jacobian(q)[:3]
            g = kin.inverse_dynamics(q, z, z)[:k]
            th = da.detect_torque(B, N) if eta is None else da.detect_torque(B, N, efficiency=eta, load=g)
            a = np.maximum(np.abs(J.T @ u)[:k], 1e-9)
            raw.append(np.min(B / a))
            mod.append(np.min(th / a))
            c = J[2]                                                            # the hit, downward
            m = 1 / (c @ np.linalg.solve(kin.mass_matrix(q) + np.diag(jr), c))
            F = np.min(th / np.maximum(np.abs(c[:k]), 1e-9))
            peak = V * np.sqrt(KH * m)
            t.append(np.arcsin(F / peak) / np.sqrt(KH / m) * 1e3 if F < peak else np.inf)
        out[n] = dict(no_model_n=float(np.median(raw)), model_n=float(np.median(mod)), model_p90_n=float(np.percentile(mod, 90)), hit_seen_ms=float(np.median(t)), hit_seen_p90_ms=float(np.percentile(t, 90)), hit_not_seen_pct=float(100 * np.mean(np.isinf(t))))
        print(n, {a: round(b, 2) for a, b in out[n].items()})
    (do.OUT / "force_sensing.json").write_text(json.dumps(out, indent=1), newline="\n")
