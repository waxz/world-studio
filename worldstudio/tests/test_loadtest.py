import numpy as np

from worldstudio.loadtest import plan


def test_plan_static_and_moving():
    q0, q1 = np.zeros(2), np.array([0.6, -0.3])
    t, q, smp = plan(q0, q1, "static", 4, 0.5, 1.0)
    assert np.allclose(q[0], q0) and np.allclose(q[-1], q1)
    assert len(smp) == 4 and np.all(np.diff(t) > 0)
    t, q, _ = plan(q0, q1, "moving", 4, 0.5, 1.0)
    assert np.allclose(q[-1], q1)


def test_payload_adds_its_weight_at_rest():
    import pytest
    from pathlib import Path

    pytest.importorskip("pinocchio")
    from robotnode.control.kinematics import Kinematics
    from worldstudio.loadtest import Payload

    urdf = Path(__file__).resolve().parents[2] / "examples/rebot_b601_rs/model/rebot_b601_rs.urdf"
    if not urdf.exists():
        pytest.skip("the reBot model is a local build product")
    joints = [f"joint{i}" for i in range(1, 7)]
    kin = Kinematics(urdf, joints, "gripper_end")
    q = np.array([0.3, 1.0, 1.4, 0.2, -0.3, 0.5])
    d = Payload(kin, 2.0).delta(0.0, q, np.zeros(6))
    J = kin.jacobian(q)[:3]
    assert np.allclose(d, J.T @ np.array([0, 0, 9.81]) * 2.0, atol=1e-6)
    assert not np.any(Payload(kin, 0.0).delta(0.0, q, np.zeros(6)))
