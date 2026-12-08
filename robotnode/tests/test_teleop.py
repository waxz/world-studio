"""The teleop controller: the tracking law, and the arm in MuJoCo following PoseTarget messages on the in-process bus."""

from pathlib import Path

import numpy as np
import pytest

from robotnode.config import load

EXAMPLES = Path(__file__).resolve().parents[1] / "examples"


def test_track_limits_and_no_overshoot():
    from robotnode.control.teleop import track

    q, v = np.zeros(2), np.zeros(2)
    goal = np.array([1.0, -0.2])
    vmax, amax, dt = 0.8, 2.0, 0.004
    qs, vs, accs = [], [], []
    for _ in range(2000):
        q, v, a = track(q, v, goal, dt, vmax, amax)
        qs.append(q.copy()), vs.append(v.copy()), accs.append(a.copy())
    qs, vs, accs = np.array(qs), np.array(vs), np.array(accs)
    np.testing.assert_allclose(q, goal)
    assert np.all(np.abs(vs) <= vmax + 1e-12)
    assert np.all(np.abs(accs) <= amax * (1 + 1e-9))  # the landing too
    assert np.all(qs[:, 0] <= goal[0] + 1e-12) and np.all(qs[:, 1] >= goal[1] - 1e-12)  # never past it


def test_track_keeps_its_limits_when_the_goal_moves():
    """Teleop moves the goal while the joints move: never faster or harder than the limits (the continuous braking
    rule overshot and snapped: an acceleration of 10x the limit, a spike in the feed-forward torque)."""
    from robotnode.control.teleop import track

    rng = np.random.default_rng(1)
    for _ in range(40):
        vmax, amax, dt = rng.uniform(0.2, 2), rng.uniform(0.5, 5), rng.choice([0.002, 0.004, 0.01])
        q, v, goal = np.zeros(3), np.zeros(3), rng.uniform(-2, 2, 3)
        for k in range(40000):
            if k in (37, 150, 400):
                goal = q + rng.uniform(-1, 1, 3) * rng.choice([1e-3, 0.1, 1.0])
            q, v, a = track(q, v, goal, dt, vmax, amax)
            assert np.all(np.abs(v) <= vmax + 1e-9) and np.all(np.abs(a) <= amax * (1 + 1e-6))
            if k > 400 and np.all(q == goal) and np.all(v == 0):
                break
        np.testing.assert_allclose(q, goal)


def _writer(cfg, bus, frame, orientation="pose"):
    from linkmsg import POSE_NAMES, PoseTarget
    from robotnode.link import _writer as w

    return w(cfg.link.target, PoseTarget, list(POSE_NAMES), {"frame": frame, "orientation": orientation, "units": "m"}, bus)


def test_teleop_follows_targets_in_mujoco():
    pytest.importorskip("mujoco")
    pin = pytest.importorskip("pinocchio")
    from robotnode.control import ControllerNode
    from robotnode.control.kinematics import rpy_matrix
    from robotnode.link import Bus
    from robotnode.runner import Runner, make_robot

    cfg = load(EXAMPLES / "ur5e_teleop.yaml")
    cfg.runner.speed = 0.0
    quiet = lambda *a: None  # noqa: E731
    bus = Bus()
    runner = Runner(cfg, make_robot(cfg, quiet), bus=bus, log=quiet)
    node = ControllerNode(cfg, bus=bus, log=quiet)
    assert node.ctrl.commands == ["teleop"]
    runner.run(duration=0.2, poll=node.poll)
    assert node.ctrl.goal is None  # no target yet: waiting, holding

    # a pose: position and orientation
    w = _writer(cfg, bus, "tool0")
    pos, R = np.array([0.4, -0.2, 0.3]), rpy_matrix([np.pi, 0.0, np.pi / 2])
    qt = pin.Quaternion(R)
    w.write(t=0.0, values=[*pos, qt.w, qt.x, qt.y, qt.z])
    runner.run(duration=4.0, poll=node.poll)
    assert float(np.linalg.norm(runner.robot.body_pos("tool0") - pos)) < 1e-3
    p, Rm = node.ctrl.kin("tool0").tip_pose(runner.robot.state()[1])
    assert np.linalg.norm(p - pos) < 1e-3 and np.linalg.norm(Rm - R) < 1e-2

    # another end-effector, the position only
    w.set_layout(meta={"frame": "wrist_2_link", "orientation": "position", "units": "m"})
    pos2 = np.array([0.35, 0.15, 0.45])
    w.write(t=0.0, values=[*pos2, 1.0, 0.0, 0.0, 0.0])
    runner.run(duration=4.0, poll=node.poll)
    p, _ = node.ctrl.kin("wrist_2_link").tip_pose(runner.robot.state()[1])
    assert np.linalg.norm(p - pos2) < 1e-3

    # out of reach: refused, said, the arm stays
    q_before = runner.robot.state()[1].copy()
    w.write(t=0.0, values=[3.0, 0.0, 0.3, 1.0, 0.0, 0.0, 0.0])
    runner.run(duration=0.5, poll=node.poll)
    assert node.ctrl.message.startswith("unreachable")
    np.testing.assert_allclose(runner.robot.state()[1], q_before, atol=1e-3)
    assert node.ctrl.targets == 2


def test_teleop_config_needs_a_tip():
    from robotnode.control import make

    cfg = load(EXAMPLES / "ur5e_teleop.yaml")
    cfg.robot.tip = ""
    with pytest.raises(ValueError, match="robot.tip"):
        make(cfg)
