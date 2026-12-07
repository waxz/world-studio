"""robotnode: the planner, the link (on the in-process bus), the runner's hold, inverse kinematics, and the UR5e
reaching two points in MuJoCo (both paths) with the controller and the runner on the link."""

from pathlib import Path

import numpy as np
import pytest

from robotnode.config import from_dict, load
from robotnode.control.planner import JointMove, duration, quintic
from robotnode.link import Bus, ControllerSide, RobotSide

EXAMPLE = Path(__file__).resolve().parents[1] / "examples" / "ur5e_reach.yaml"


def _cfg(**controller):
    cfg = load(EXAMPLE)
    for k, v in controller.items():
        setattr(cfg.controller, k, v)
    cfg.runner.speed = 0.0
    return cfg


# ---- planner -------------------------------------------------------------------------------------------------------
def test_quintic_rest_to_rest_within_limits():
    s, ds, dds = quintic(np.array([0.0, 1.0]))
    assert np.allclose(s, [0, 1]) and np.allclose(ds, 0) and np.allclose(dds, 0)
    q0, q1 = np.zeros(3), np.array([1.0, -0.5, 0.2])
    mv = JointMove(q0, q1, max_speed=1.0, max_acc=3.0)
    t = np.linspace(0, mv.T, 2001)
    q, dq, ddq = (np.array(x) for x in zip(*(mv.sample(tk) for tk in t)))
    assert np.allclose(q[0], q0) and np.allclose(q[-1], q1)
    assert np.abs(dq).max() <= 1.0 + 1e-6 and np.abs(ddq).max() <= 3.0 + 1e-3
    assert np.isclose(np.abs(dq).max(), 1.0, atol=1e-3) or np.isclose(np.abs(ddq).max(), 3.0, atol=1e-2)  # tight
    assert np.allclose(np.gradient(q[:, 0], t), dq[:, 0], atol=1e-3)  # dq is q's derivative
    assert duration(0.0, 1.0, 3.0) == 1e-3


# ---- the link --------------------------------------------------------------------------------------------------------
def test_link_on_the_bus_maps_joint_names():
    """A controller that names the joints differently (link.joints) meets the robot on the link; a joint it does not
    command is NaN on the robot's side."""
    bus = Bus()
    robot = RobotSide(_cfg(), bus)
    cc = _cfg()
    cc.robot.joints = list(reversed(cc.robot.joints))[:5]  # its own order, and no shoulder_pan
    cc.link.joints = {j: j for j in cc.robot.joints}
    ctrl = ControllerSide(cc, bus, ["a"], ["move"])
    robot.publish(0.1, np.arange(6.0), np.zeros(6), np.zeros(6))
    st = ctrl.state()
    assert st.t == pytest.approx(0.1) and np.allclose(st.q, [5, 4, 3, 2, 1])
    ctrl.command(0.1, q=np.array([14.0, 13, 12, 11, 10]))
    c = robot.command()
    assert np.isnan(c.q[0]) and np.allclose(c.q[1:], [10, 11, 12, 13, 14])
    assert np.isnan(c.kp).all()  # no gains sent: the runner's
    assert ctrl.status(0.1, 0, "move") and robot.command() is None  # newest only, once


# ---- the runner ------------------------------------------------------------------------------------------------------
def test_runner_holds_without_commands():
    pytest.importorskip("mujoco")
    from robotnode.runner import Runner, make_robot

    cfg = _cfg()
    runner = Runner(cfg, make_robot(cfg, log=lambda *a: None), bus=Bus(), log=lambda *a: None)
    q0 = runner.robot.state()[1]
    runner.run(duration=1.0)
    q = runner.robot.state()[1]
    # held by the runner's gains, without feed-forward: gravity (20 N m) over kp (1000) sags the elbow 0.02 rad
    assert runner.commands == 0 and np.abs(q - q0).max() < 0.03


def test_no_contact_between_a_link_and_its_parent():
    """The UR5e's shoulder overlaps base_link_inertia (welded to the world, so MuJoCo's parent filter skips it): with
    that contact the pan joint did not move at all."""
    pytest.importorskip("mujoco")
    from robotnode.runner.mujoco import MujocoRobot

    cfg = _cfg()
    r = MujocoRobot(cfg, log=lambda *a: None)
    q = cfg.robot.initial.copy()
    q[0] = 0.3
    r.apply(q, np.zeros(6), np.zeros(6), cfg.runner.kp, cfg.runner.kd)
    for _ in range(500):
        r.step()
    assert r.state()[1][0] == pytest.approx(0.3, abs=0.01)


# ---- kinematics -----------------------------------------------------------------------------------------------------
def test_ik_round_trip():
    pytest.importorskip("pinocchio")
    from robotnode.control.kinematics import Kinematics, rotation_error

    cfg = _cfg()
    kin = Kinematics(cfg.robot.urdf, cfg.robot.joints, cfg.robot.tip)
    rng = np.random.default_rng(0)
    for _ in range(5):
        q = cfg.robot.initial + rng.uniform(-0.4, 0.4, 6)
        p, R = kin.tip_pose(q)
        q1, _, _ = kin.ik(p, R, cfg.robot.initial)
        p1, R1 = kin.tip_pose(q1)
        assert np.linalg.norm(p1 - p) < 1e-4 and np.linalg.norm(rotation_error(R, R1)) < 1e-3


# ---- the UR5e between two points ------------------------------------------------------------------------------------
@pytest.mark.parametrize("path", ["joint", "line"])
def test_ur5e_reaches_both_points(path):
    pytest.importorskip("mujoco")
    pytest.importorskip("pinocchio")
    from robotnode.control import ControllerNode
    from robotnode.runner import Runner, make_robot

    cfg = _cfg(path=path, cycles=1)
    bus, quiet = Bus(), (lambda *a: None)
    runner = Runner(cfg, make_robot(cfg, quiet), bus=bus, log=quiet)
    node = ControllerNode(cfg, bus=bus, log=quiet)
    tip = []
    runner.run(duration=None, poll=lambda: (node.poll(), tip.append(runner.robot.body_pos(cfg.robot.tip))),
               stop=lambda: node.ctrl.done)
    r = node.ctrl.reached
    assert [x["point"] for x in r] == [0, 1]
    assert max(x["pos_error"] for x in r) < 0.002 and max(x["rot_error"] for x in r) < 0.01
    # the simulator's own tool position (not the controller's kinematics) at the last point
    assert np.linalg.norm(tip[-1] - cfg.controller.points[1].pos) < 0.002
    if path == "line":  # the second move, point 1 to point 2, along y: x and z stay
        p1, p2 = (p.pos for p in cfg.controller.points)
        tip = np.array(tip)
        tip = tip[np.argmax(np.linalg.norm(tip - p1, axis=1) < 0.001):]  # from point 1 on
        between = tip[(tip[:, 1] < p1[1] - 0.01) & (tip[:, 1] > p2[1] + 0.01)]
        assert len(between) > 100 and np.abs(between[:, [0, 2]] - p1[[0, 2]]).max() < 0.003


def test_config_errors():
    with pytest.raises(ValueError, match="urdf and joints"):
        from_dict({"robot": {"joints": ["a"]}}, Path("."))
    with pytest.raises(ValueError, match="joint or line"):
        from_dict({"robot": {"urdf": "x.urdf", "joints": ["a"]}, "controller": {"path": "arc"}}, Path("."))


def test_controller_skips_a_stale_state(monkeypatch):
    """A state written more than max_age s ago (a fastmq subscriber can be handed one old message when it attaches)
    is not stepped on: a plan started from it would begin in the past."""
    import robotnode.control as control

    class Hold:
        commands, phases, done = ["a"], ["hold"], False

        def step(self, t, q):
            return {"q": q, "dq": None, "tau_ff": None, "kp": None, "kd": None}, \
                {"command": 0, "phase": "hold", "state": "running"}

    bus = Bus()
    robot = RobotSide(_cfg(), bus)
    node = control.ControllerNode(_cfg(), controller=Hold(), bus=bus, log=lambda *a: None)
    robot.publish(0.0, np.zeros(6), np.zeros(6), np.zeros(6))
    now = control.time.time
    monkeypatch.setattr(control.time, "time", lambda: now() + 1.0)
    assert not node.poll() and node.stale == 1
    monkeypatch.undo()
    robot.publish(0.004, np.zeros(6), np.zeros(6), np.zeros(6))
    assert node.poll() and node.steps == 1 and robot.command() is not None
