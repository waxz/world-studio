"""The closed-form inverse kinematics (control/ik_closed.py) and the numeric one agree: the same pose, the same joints."""

from pathlib import Path

import numpy as np
import pytest

pytest.importorskip("pinocchio")

from robotnode.config import load  # noqa: E402
from robotnode.control.kinematics import Kinematics  # noqa: E402

EXAMPLES = Path(__file__).resolve().parents[2] / "examples"
ARMS = [("rebot_b601_rs/rebot_b601_rs_mit.yaml", "parallel3"), ("parol6/parol6.yaml", "spherical"),
        ("robots/ur5e_reach.yaml", "parallel3")]


def _kin(f):
    cfg = load(EXAMPLES / f)
    return Kinematics(cfg.robot.urdf, list(cfg.robot.joints), cfg.robot.tip)


@pytest.mark.parametrize("f,layout", ARMS)
def test_closed_form_finds_the_poses_own_joints(f, layout):
    k = _kin(f)
    assert k.closed.layout == layout
    rng = np.random.default_rng(11)
    for _ in range(100):
        qt = rng.uniform(np.maximum(k.lower, -np.pi), np.minimum(k.upper, np.pi))
        p, R = k.tip_pose(qt)
        sols = k.closed.solve(p, R)
        assert any(np.allclose((s - qt + np.pi) % (2 * np.pi) - np.pi, 0, atol=1e-6) for s in sols)


@pytest.mark.parametrize("f,layout", ARMS)
def test_closed_and_numeric_give_the_same_joints(f, layout):
    """Every numeric solution is one of the closed form's; from a seed near the pose's joints both stay in its
    configuration; and where the closed form has a solution within
    the joint ranges the numeric solver finds one too (its restarts), the pose the same."""
    k = _kin(f)
    rng = np.random.default_rng(12)
    missed = 0
    for _ in range(100):
        qt = rng.uniform(k.lower, k.upper)
        p, R = k.tip_pose(qt)
        seed = np.clip(qt + rng.normal(0, 0.1, len(qt)), k.lower, k.upper)
        qc, ep, er = k.ik(p, R, seed, method="closed")
        qn, _, _ = k.ik(p, R, seed, method="numeric")
        assert ep < 1e-6 and er < 1e-6
        sols = k.closed.solve(p, R)
        same = lambda q: any(np.allclose((x - q + np.pi) % (2 * np.pi) - np.pi, 0, atol=1e-2) for x in sols)  # noqa: E731
        singular = lambda q: np.linalg.svd(k.jacobian(q), compute_uv=False).min() < 0.02  # noqa: E731
        assert same(qc) and (same(qn) or singular(qn))  # the numeric solution is one of the closed form's
        # near a pose's joints both stay in its configuration (where two lie close, by a straight elbow, either)
        assert np.max(np.abs(qc - seed)) < 0.5 and np.max(np.abs(qn - seed)) < 0.5
        far = rng.uniform(k.lower, k.upper)  # a seed far away: a solution each, maybe another configuration
        qc2, _, _ = k.ik(p, R, far, method="closed")
        try:
            qn2, _, _ = k.ik(p, R, far, method="numeric")
        except ValueError:
            missed += 1
            continue
        assert same(qc2)
        p2, R2 = k.tip_pose(qn2)
        assert np.linalg.norm(p2 - p) < 1e-4 and np.linalg.norm(R2 - R) < 2e-3
        # one of the closed form's joints, unless the pose is (nearly) singular: a straight wrist or elbow, where
        # many joint vectors give it (the two solvers may then pick different ones)
        assert same(qn2) or singular(qn2)
    assert missed <= 3


def test_auto_uses_the_closed_form_and_says_out_of_reach_alike():
    k = _kin("rebot_b601_rs/rebot_b601_rs_mit.yaml")
    q0 = np.zeros(6)
    from robotnode.control.kinematics import rpy_matrix

    R = rpy_matrix([0, 1.2, 0])  # the wrist (joints 4, 5 within +-90 deg) cannot point the tool so there
    for method in ("closed", "numeric", "auto"):
        with pytest.raises(ValueError, match="no inverse kinematics"):
            k.ik([0.247, 0.104, 0.467], R, q0, method=method)
    q, _, _ = k.ik([0.247, 0.104, 0.467], None, q0)  # the position alone: reachable
    assert np.linalg.norm(k.tip_pose(q)[0] - [0.247, 0.104, 0.467]) < 1e-3
