"""The end-effector's control modes (control/compliance.py): the maths on a model, and the arm in MuJoCo."""
from pathlib import Path

import numpy as np
import pytest

from robotnode.config import load

EXAMPLES = Path(__file__).resolve().parents[2] / "examples"


def _kin():
    pytest.importorskip("pinocchio")
    from robotnode.control.kinematics import Kinematics

    cfg = load(EXAMPLES / "robots" / "ur5e_teleop.yaml")
    return cfg, Kinematics(cfg.robot.urdf, list(cfg.robot.joints), cfg.robot.tip)


def _cmd(q, n):
    return {"q": q.copy(), "dq": np.zeros(n), "tau_ff": np.zeros(n), "kp": np.full(n, 100.0), "kd": np.full(n, 5.0)}


def test_position_mode_is_untouched():
    from robotnode.control.compliance import Compliance

    cfg, kin = _kin()
    n = len(cfg.robot.joints)
    c = Compliance(n)
    cmd = _cmd(np.zeros(n), n)
    assert c.apply(cmd, 0.0, np.zeros(n), np.zeros(n), kin, 100.0, 5.0) is cmd


def test_cartesian_impedance_at_the_reference_is_gravity_compensation():
    from robotnode.control.compliance import Compliance

    cfg, kin = _kin()
    n = len(cfg.robot.joints)
    q = np.array(cfg.robot.initial, float)
    c = Compliance(n)
    c.set({"mode": "cartesian_impedance", "ramp": 0.0}, 0.0)
    out = c.apply(_cmd(q, n), 0.0, q, np.zeros(n), kin, 100.0, 5.0)
    np.testing.assert_allclose(out["tau_ff"], kin.inverse_dynamics(q, np.zeros(n), np.zeros(n)), atol=1e-9)
    assert np.all(out["kp"] == 0) and np.all(out["kd"] == 1.0)


def test_impedance_force_is_stiffness_times_error_and_force_mode_is_the_wrench():
    from robotnode.control.compliance import Compliance

    cfg, kin = _kin()
    n = len(cfg.robot.joints)
    q = np.array(cfg.robot.initial, float)
    x0, _ = kin.tip_pose(q)
    # the reference 5 cm above where the tool is: the planner's command q_ref (by ik) against the measured q
    q_ref, _, _ = kin.ik(x0 + [0, 0, 0.05], None, q0=q)
    c = Compliance(n)
    c.set({"mode": "cartesian_impedance", "ramp": 0.0, "stiffness": [200, 200, 200, 0, 0, 0], "max_force": 100}, 0.0)
    out = c.apply(_cmd(q_ref, n), 0.0, q, np.zeros(n), kin, 100.0, 5.0)
    F = c.info["force"]
    assert F[2] == pytest.approx(200 * 0.05, rel=0.05) and abs(F[0]) < 1.0 and abs(F[3]) < 1e-6
    # force mode: z stiffness off, the wrench is the command
    c.set({"mode": "force", "axes": ["z"], "wrench": [0, 0, -7.0, 0, 0, 0]}, 0.0)
    c.apply(_cmd(q_ref, n), 0.0, q, np.zeros(n), kin, 100.0, 5.0)
    assert c.info["force"][2] == pytest.approx(-7.0, abs=1e-6)
    # the cap
    c.set({"wrench": [0, 0, -500.0, 0, 0, 0], "max_force": 30.0}, 0.0)
    c.apply(_cmd(q_ref, n), 0.0, q, np.zeros(n), kin, 100.0, 5.0)
    assert abs(c.info["force"][2]) == pytest.approx(30.0, abs=1e-6)


def test_ramp_and_checks():
    from robotnode.control.compliance import Compliance

    cfg, kin = _kin()
    n = len(cfg.robot.joints)
    q = np.array(cfg.robot.initial, float)
    c = Compliance(n)
    c.set({"mode": "joint", "kp_scale": 0.5, "ramp": 1.0}, 0.0)
    half = c.apply(_cmd(q, n), 0.5, q, np.zeros(n), kin, 100.0, 5.0)
    full = c.apply(_cmd(q, n), 2.0, q, np.zeros(n), kin, 100.0, 5.0)
    assert half["kp"][0] == pytest.approx(75.0) and full["kp"][0] == pytest.approx(50.0)
    with pytest.raises(ValueError):
        c.set({"mode": "teleport"}, 0.0)
    with pytest.raises(ValueError):
        c.set({"mode": "force", "axes": ["w"]}, 0.0)
    with pytest.raises(ValueError):
        c.set({"mode": "force", "damping": [0, 1, 1, 1, 1, 1]}, 0.0)
    assert c.mode == "joint"  # a refused setting changes nothing


def test_force_mode_moves_the_tool_along_the_wrench_in_mujoco():
    pytest.importorskip("mujoco")
    pytest.importorskip("pinocchio")
    from robotnode.control import ControllerNode
    from robotnode.link import Bus
    from robotnode.runner import Runner, make_robot

    cfg = load(EXAMPLES / "robots" / "ur5e_teleop.yaml")
    cfg.controller.kind = "teleop"
    cfg.runner.speed = 0.0
    cfg.runner.actuator = {**(cfg.runner.actuator or {}), "command": "mit"}  # (a drive that takes torque: force control)
    quiet = lambda *a: None  # noqa: E731
    bus = Bus()
    runner = Runner(cfg, make_robot(cfg, quiet), bus=bus, log=quiet)
    node = ControllerNode(cfg, bus=bus, log=quiet)
    runner.run(duration=0.3, poll=node.poll)
    z0 = float(runner.robot.body_pos(cfg.robot.tip)[2])
    tid = node.ctrl.start_task("compliance", mode="force", axes=["z"], wrench=[0, 0, 4.0, 0, 0, 0], damping=[40, 40, 40, 3, 3, 3])
    runner.run(duration=1.5, poll=node.poll)
    z1 = float(runner.robot.body_pos(cfg.robot.tip)[2])
    assert node.ctrl.comp.mode == "force" and node.ctrl.board.tasks[tid]["state"] == "running"
    assert z1 - z0 > 0.04  # 4 N / 40 N s/m = 0.1 m/s after the ramp: about 0.1 m in 1.5 s, less the ramp
    # stopping it: position control again, the arm held where it is
    node.ctrl.stop_task(tid)
    runner.run(duration=1.0, poll=node.poll)
    assert node.ctrl.comp.mode == "position" and node.ctrl.board.tasks[tid]["state"] == "stopped"
    z2 = float(runner.robot.body_pos(cfg.robot.tip)[2])
    runner.run(duration=0.5, poll=node.poll)
    assert abs(float(runner.robot.body_pos(cfg.robot.tip)[2]) - z2) < 5e-3

