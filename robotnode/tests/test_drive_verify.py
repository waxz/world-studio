"""robotnode.drive_verify: the drive-architecture numbers found again in MuJoCo and by integration agree with the formulas."""
from pathlib import Path

import numpy as np
import pytest

pytest.importorskip("pinocchio")
pytest.importorskip("mujoco")

from robotnode.config import load  # noqa: E402
from robotnode.control.kinematics import Kinematics  # noqa: E402

EX = Path(__file__).resolve().parents[2] / "examples" / "robots"


def test_every_check_agrees_on_the_ur5e_with_a_geared_and_a_qdd_drive():
    from robotnode.actuator_library import preset
    from robotnode.drive_verify import ode_contact_peak, verify
    from robotnode.drive_arch import impact_force

    cfg = load(EX / "ur5e_reach.yaml")
    urdf = Path(cfg.robot.source_urdf or cfg.robot.urdf)
    joints = list(cfg.robot.joints)
    kin = Kinematics(urdf, joints, cfg.robot.tip)
    q = 0.5 * (np.asarray(kin.lower) + np.asarray(kin.upper)) + 0.15 * (np.asarray(kin.upper) - np.asarray(kin.lower))
    n = len(joints)
    for motor, ratio, rated in (("cubemars_ak80_8_kv60", None, 150.0), ("pololu_nema17_42x38_2267", 50, 150.0)):
        P = preset(motor, ratio=ratio)
        d = {"jref": [P["armature"]] * n, "friction": [P["friction"]] * n, "ratio": [P["ratio"]] * n, "efficiency": [P["efficiency"]] * n, "rated": [rated] * n}
        r = verify(kin, urdf, joints, d, [q], clamp={"speed": 0.25, "reaction": 0.01})
        bad = {k: c["worst"] for k, c in r["checks"].items() if not c["ok"]}
        assert not bad, bad
        assert {"model", "static hold", "payload", "back-drive push", "back-drive twist", "tip mass", "contact", "monitor", "clamp peak", "clamp left"} <= set(r["checks"])
        assert r["clamp_traces"] and r["clamp_traces"][0]["peak"] > 0
        assert any(x["check"] == "payload" and x["model"] > 0 for x in r["rows"])        # a real payload, not 0 = 0
    assert ode_contact_peak(3.0, 0.5, 75e3, 0.6) == pytest.approx(impact_force(3.0, 0.5), rel=1e-3)
