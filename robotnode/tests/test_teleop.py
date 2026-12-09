"""The teleop controller: the tracking law, and the arm in MuJoCo following PoseTarget messages on the in-process bus."""

from pathlib import Path

import numpy as np
import pytest

from robotnode.config import load

EXAMPLES = Path(__file__).resolve().parents[1] / "examples"


class NullWriter:
    """A task board's writer that sends nothing (the kinematic tests: no bus, many controllers in one process)."""

    class enc:  # noqa: N801
        class layout:  # noqa: N801
            meta: dict = {}

    def set_layout(self, **kw):
        pass

    def write(self, **kw):
        return True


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

    cfg = load(EXAMPLES / "robots" / "ur5e_teleop.yaml")
    cfg.controller.kind = "teleop"  # a teleop task from the start (these tests send targets)
    cfg.runner.speed = 0.0
    quiet = lambda *a: None  # noqa: E731
    bus = Bus()
    runner = Runner(cfg, make_robot(cfg, quiet), bus=bus, log=quiet)
    node = ControllerNode(cfg, bus=bus, log=quiet)
    assert node.ctrl.commands == ["idle", "hold", "home", "teleop", "replay", "forward"]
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

    cfg = load(EXAMPLES / "robots" / "ur5e_teleop.yaml")
    cfg.controller.kind = "teleop"  # a teleop task from the start (these tests send targets)
    cfg.robot.tip = ""
    with pytest.raises(ValueError, match="robot.tip"):
        make(cfg)


def _deviation_in_mujoco(path: str):
    """The UR5e's tool tilted 45 deg about x at the same place, in MuJoCo: how far the simulated tool strays."""
    from robotnode.control import ControllerNode
    from robotnode.control.kinematics import rpy_matrix
    from robotnode.link import Bus
    from robotnode.runner import Runner, make_robot

    cfg = load(EXAMPLES / "robots" / "ur5e_teleop.yaml")
    cfg.controller.kind = "teleop"  # a teleop task from the start (these tests send targets)
    cfg.runner.speed = 0.0
    quiet = lambda *a: None  # noqa: E731
    bus = Bus()
    runner = Runner(cfg, make_robot(cfg, quiet), bus=bus, log=quiet)
    node = ControllerNode(cfg, bus=bus, log=quiet)
    runner.run(duration=0.1, poll=node.poll)
    p0, R0 = node.ctrl.kin("tool0").tip_pose(runner.robot.state()[1])
    R1 = rpy_matrix([np.pi / 4, 0.0, 0.0]) @ R0
    assert node.ctrl.set_target(p0, R1, "tool0", path)
    far = 0.0
    for _ in range(100):  # 2 s
        runner.run(duration=0.02, poll=node.poll)
        far = max(far, float(np.linalg.norm(runner.robot.body_pos("tool0") - p0)))
    _, R = node.ctrl.kin("tool0").tip_pose(runner.robot.state()[1])
    return far, float(np.linalg.norm(node.ctrl._pin().log3(R1 @ R.T))), node.ctrl


def test_line_turns_the_tool_in_place_in_mujoco():
    pytest.importorskip("mujoco")
    pytest.importorskip("pinocchio")
    far_line, ang_line, ctrl = _deviation_in_mujoco("line")
    far_joint, ang_joint, _ = _deviation_in_mujoco("joint")
    assert ang_line < 1e-3 and ang_joint < 1e-3  # both turn it
    assert far_line < 1e-3  # the line: in place, within a millimetre in the simulator
    assert far_joint > 0.02  # joint space: the tool swings (5 cm at this pose)
    assert ctrl.path == "line"


def test_line_keeps_the_joint_limits():
    """The look-ahead: on the line, the joints within max_speed, max_acc and max_jerk, braking included (a step alone
    cannot brake less hard than the line asks; the continuous planning without it reached 1.6x max_acc here)."""
    pytest.importorskip("pinocchio")
    from robotnode.control.kinematics import rpy_matrix
    from robotnode.control.teleop import Teleop

    class NoReader:
        topic = "-"

        def latest(self):
            return None

        def read(self):
            return []

    cfg = load(EXAMPLES / "robots" / "ur5e_teleop.yaml")
    cfg.controller.kind = "teleop"  # a teleop task from the start (these tests send targets)
    for dpos, rot in (([0, 0.2, 0], rpy_matrix([np.pi / 3, 0, 0])), ([0.05, -0.35, -0.15], rpy_matrix([0, 0, np.pi / 2]))):
        t = Teleop(cfg, log=lambda *a: None, reader=NoReader(), joint_reader=NoReader(), request_reader=NoReader(), board_writer=NullWriter())
        q0 = np.asarray(cfg.robot.initial, float)
        t.step(0.0, q0)
        kin = t.kin("tool0")
        p0, R0 = kin.tip_pose(q0)
        pos = p0 + np.asarray(dpos)
        assert t.set_target(pos, rot @ R0, "tool0", "line")
        k, worst_v, worst_a, worst_j = 0, 0.0, 0.0, 0.0
        while k < 3000:
            k += 1
            v0, a0 = t.v.copy(), t.a.copy()
            cmd, st = t.step(0.004 * k, t.q)
            worst_v = max(worst_v, float(np.max(np.abs(t.v))))
            worst_a = max(worst_a, float(np.max(np.abs(t.v - v0))) / 0.004)
            worst_j = max(worst_j, float(np.max(np.abs(t.a - a0))) / 0.004)
            p, _ = kin.tip_pose(cmd["q"])
            d = pos - p0
            s = np.clip(np.dot(p - p0, d) / np.dot(d, d), 0, 1)
            assert np.linalg.norm(p - (p0 + s * d)) < 1e-5  # on the line
            if st["phase"] == "hold":
                break
        assert st["phase"] == "hold"
        assert worst_v <= cfg.controller.max_speed * 1.001 and worst_a <= cfg.controller.max_acc * 1.001
        assert worst_j <= cfg.controller.max_jerk * 1.001


class _NoReader:
    topic = "-"

    def latest(self):
        return None

    def read(self):
        return []


def test_joint_planner_is_an_s_curve():
    """Joint space: every joint within max_speed, max_acc and max_jerk, on the goal at the end."""
    pytest.importorskip("pinocchio")
    from robotnode.control.kinematics import rpy_matrix
    from robotnode.control.teleop import Teleop

    cfg = load(EXAMPLES / "robots" / "ur5e_teleop.yaml")
    cfg.controller.kind = "teleop"  # a teleop task from the start (these tests send targets)
    c = cfg.controller
    t = Teleop(cfg, log=lambda *a: None, reader=_NoReader(), joint_reader=_NoReader(), request_reader=_NoReader(), board_writer=NullWriter())
    q0 = np.asarray(cfg.robot.initial, float)
    t.step(0.0, q0)
    p0, R0 = t.kin("tool0").tip_pose(q0)
    assert t.set_target(p0 + [0.05, -0.35, -0.15], rpy_matrix([0, 0, np.pi / 2]) @ R0, "tool0", "joint")
    worst = np.zeros(3)
    for k in range(1, 3000):
        a0 = t.a.copy()
        _, st = t.step(0.004 * k, t.q)
        worst = np.maximum(worst, [np.max(np.abs(t.v)) / c.max_speed, np.max(np.abs(t.a)) / c.max_acc,
                                   np.max(np.abs(t.a - a0)) / 0.004 / c.max_jerk])
        if st["phase"] == "hold":
            break
    assert st["phase"] == "hold" and np.all(worst <= 1 + 1e-6), worst
    np.testing.assert_array_equal(t.q, t.goal)


def test_joint_target_in_mujoco():
    """A JointTarget (jogging a joint) on the bus: the joints there in joint space; a pose target after it wins, and
    the same joint target sent again after that is a new one."""
    pytest.importorskip("mujoco")
    from linkmsg import JointTarget
    from robotnode.control import ControllerNode
    from robotnode.link import Bus
    from robotnode.link import _writer as link_writer
    from robotnode.runner import Runner, make_robot

    cfg = load(EXAMPLES / "robots" / "ur5e_teleop.yaml")
    cfg.controller.kind = "teleop"  # a teleop task from the start (these tests send targets)
    cfg.runner.speed = 0.0
    quiet = lambda *a: None  # noqa: E731
    bus = Bus()
    runner = Runner(cfg, make_robot(cfg, quiet), bus=bus, log=quiet)
    node = ControllerNode(cfg, bus=bus, log=quiet)
    runner.run(duration=0.1, poll=node.poll)
    jw = link_writer(cfg.link.joint_target, JointTarget, cfg.link.link_names(cfg.robot.joints), {"units": "rad"}, bus)
    q1 = np.asarray(cfg.robot.initial, float) + [0.3, 0, 0, 0, 0, -0.5]
    jw.write(t=0.0, q=q1)
    runner.run(duration=3.0, poll=node.poll)
    np.testing.assert_allclose(runner.robot.state()[1], q1, atol=2e-3)
    assert node.ctrl.target.get("joints") is not None
    import pinocchio as pin

    pw = _writer(cfg, bus, "tool0")
    p, R = node.ctrl.kin("tool0").tip_pose(np.asarray(cfg.robot.initial, float))
    qt = pin.Quaternion(R)
    pw.write(t=0.0, values=[*p, qt.w, qt.x, qt.y, qt.z])
    runner.run(duration=3.0, poll=node.poll)
    assert node.ctrl.target.get("joints") is None
    assert np.linalg.norm(node.ctrl.kin("tool0").tip_pose(runner.robot.state()[1])[0] - p) < 1e-3
    jw.write(t=0.0, q=q1)  # the same joint target again: taken (the pose came between)
    runner.run(duration=3.0, poll=node.poll)
    np.testing.assert_allclose(runner.robot.state()[1], q1, atol=2e-3)
