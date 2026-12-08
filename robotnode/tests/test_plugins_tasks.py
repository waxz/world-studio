"""Your own planner and joint controller (plugins.py), replay tasks (control/task.py), the torque the runner reports."""

from pathlib import Path

import numpy as np
import pytest

from robotnode.config import load

EXAMPLES = Path(__file__).resolve().parents[1] / "examples"
QUINTIC = "plugins/quintic_planner.py:QuinticPlanner"
PD_GRAVITY = "plugins/pd_gravity.py:PDGravity"


def _sim(cfg, controller=True):
    from robotnode.control import ControllerNode
    from robotnode.link import Bus
    from robotnode.runner import Runner, make_robot

    cfg.runner.speed = 0.0
    if not Path(cfg.controller.record_dir or "").is_absolute():  # never into the repo: only a test's own folder
        cfg.controller.record_dir = ""
    quiet = lambda *a: None  # noqa: E731
    bus = Bus()
    runner = Runner(cfg, make_robot(cfg, quiet), bus=bus, log=quiet)
    node = ControllerNode(cfg, bus=bus, log=quiet) if controller else None
    return bus, runner, node


def test_plugin_loader(tmp_path):
    from robotnode.plugins import load as load_plugin

    cls = load_plugin(QUINTIC, EXAMPLES)
    assert cls.__name__ == "QuinticPlanner"
    with pytest.raises(FileNotFoundError):
        load_plugin("nope.py:X", tmp_path)
    with pytest.raises(ValueError):
        load_plugin(QUINTIC.replace("QuinticPlanner", "Nope"), EXAMPLES)
    cfg = load(EXAMPLES / "ur5e_teleop.yaml")
    cfg.controller.planners = {"joint": QUINTIC}
    from robotnode.config import from_dict  # noqa: F401  (the config refuses a built-in name: checked below)

    import yaml

    d = yaml.safe_load((EXAMPLES / "ur5e_teleop.yaml").read_text())
    d["controller"]["planners"] = {"line": QUINTIC}
    p = EXAMPLES / "_tmp_bad.yaml"
    try:
        p.write_text(yaml.safe_dump(d))
        with pytest.raises(ValueError, match="built-in"):
            load(p)
    finally:
        p.unlink(missing_ok=True)


def test_planner_plugin_in_mujoco():
    """The quintic example planner, chosen by a target's path: the tool there, the joints within max_speed."""
    pytest.importorskip("mujoco")
    from robotnode.control.kinematics import rpy_matrix

    cfg = load(EXAMPLES / "ur5e_teleop.yaml")
    cfg.controller.planners = {"quintic": QUINTIC}
    _, runner, node = _sim(cfg)
    runner.run(duration=0.1, poll=node.poll)
    c = node.ctrl
    assert "quintic" in c.paths
    p0, R0 = c.kin("tool0").tip_pose(runner.robot.state()[1])
    pos, R = p0 + [0.05, -0.2, -0.1], rpy_matrix([0, 0, 0.5]) @ R0
    assert c.set_target(pos, R, "tool0", "quintic")
    worst = 0.0
    for _ in range(150):  # 3 s
        runner.run(duration=0.02, poll=node.poll)
        worst = max(worst, float(np.max(np.abs(c.v))))
    assert np.linalg.norm(runner.robot.body_pos("tool0") - pos) < 1e-3
    assert worst <= cfg.controller.max_speed * 1.001
    assert c.plugins["quintic"].done and c.message == "" and "quintic" in c.plugins["quintic"].message


def test_joint_controller_plugin_in_mujoco():
    """The PD + gravity example as the runner's torque law: the arm holds, then follows a teleop target; the torque it
    reports is the one it applied (within the effort limits)."""
    pytest.importorskip("mujoco")
    cfg = load(EXAMPLES / "ur5e_teleop.yaml")
    cfg.runner.joint_controller = PD_GRAVITY
    # a torque law runs explicitly, each step: stable while kd dt / I < 2, so the joints need their drives' armature
    # (the UR5e's last wrist has 0.0002 kg m^2 of its own; without it, it spins off)
    cfg.runner.actuator = {**cfg.runner.actuator, "armature": 0.05}
    _, runner, node = _sim(cfg)
    assert runner.robot.custom is not None and not runner.robot.implicit
    q0 = np.asarray(cfg.robot.initial, float)
    runner.run(duration=0.5, poll=node.poll)
    assert np.max(np.abs(runner.robot.state()[1] - q0)) < 2e-3  # held
    c = node.ctrl
    goal = q0 + [0.3, -0.2, 0.2, 0, 0.3, 0]
    assert c.set_joint_target(goal)
    runner.run(duration=3.0, poll=node.poll)
    _, q, dq, tau = runner.robot.state()
    assert np.max(np.abs(q - goal)) < 5e-3 and np.max(np.abs(dq)) < 1e-2
    assert np.all(np.abs(tau) <= runner.robot.effort + 1e-9)
    np.testing.assert_allclose(tau, runner.robot.d.qfrc_applied[runner.robot.da])


def test_torque_reported_is_the_joints():
    """At rest, the torque the runner reports (JointState.tau) carries the arm: the gravity torque (RNEA)."""
    pytest.importorskip("mujoco")
    from robotnode.control.kinematics import Kinematics

    cfg = load(EXAMPLES / "ur5e_teleop.yaml")
    _, runner, node = _sim(cfg)
    goal = np.asarray(cfg.robot.initial, float) + [0, 0.4, -0.5, 0.3, 0, 0]
    runner.run(duration=0.1, poll=node.poll)
    node.ctrl.set_joint_target(goal)
    runner.run(duration=3.0, poll=node.poll)
    _, q, dq, tau = runner.robot.state()
    g = Kinematics(cfg.robot.urdf, list(cfg.robot.joints), "tool0").inverse_dynamics(q, np.zeros(6), np.zeros(6))
    assert np.max(np.abs(dq)) < 1e-3
    np.testing.assert_allclose(tau, g, atol=0.05 * np.max(np.abs(g)))
    assert abs(g[1]) > 10  # the shoulder carries the arm: a real check


def _replay_task(cfg, seconds=2.0, rate=100.0):
    t = np.arange(0.0, seconds + 1e-9, 1.0 / rate)
    q0 = np.asarray(cfg.robot.initial, float) + [0.2, 0, 0, 0, 0, 0]
    q = np.tile(q0, (len(t), 1))
    w = np.where(t < 0.25, t / 0.25, np.where(t > seconds - 0.25, (seconds - t) / 0.25, 1.0))  # tapered
    q[:, 0] += 0.15 * np.sin(2 * np.pi * 1.0 * t) * w
    q[:, 4] += 0.2 * np.sin(2 * np.pi * 0.5 * t) * w
    return t, q, q0


def test_replay_task_in_mujoco(tmp_path):
    """A task on the bus: to the initial state, steady, the replay, every step recorded on link.record (and saved),
    then held at the last waypoint."""
    pytest.importorskip("mujoco")
    from linkmsg import RecordSample
    from robotnode.control.task import TASK_PHASES, send_task, task_writer
    from robotnode.link import _reader

    cfg = load(EXAMPLES / "ur5e_teleop.yaml")
    cfg.controller.record_dir = str(tmp_path)
    bus, runner, node = _sim(cfg)
    rec_r = _reader(cfg.link.record, RecordSample, bus)
    runner.run(duration=0.1, poll=node.poll)
    t, q, q0 = _replay_task(cfg)
    assert send_task(task_writer(cfg, bus), 7, t, q, settle={"hold": 0.3}) == len(t)
    seen = []
    for _ in range(400):  # up to 8 s
        runner.run(duration=0.02, poll=node.poll)
        seen += rec_r.read()
        if node.ctrl.task is not None and node.ctrl.task["phase"] == "done":
            break
    task = node.ctrl.task
    assert task["id"] == 7 and task["phase"] == "done", node.ctrl.message
    phases = [TASK_PHASES[int(np.asarray(f["phase"]).ravel()[0])] for f in seen]
    assert phases[0] == "approach" and "settle" in phases and phases[-1] == "replay"
    rep = [f for f, ph in zip(seen, phases) if ph == "replay"]
    assert abs(len(rep) - 2.0 * 250) <= 3  # every control step of the 2 s
    q_cmd = np.array([f["q_cmd"] for f in rep])
    q_meas = np.array([f["q"] for f in rep])
    tau = np.array([f["tau"] for f in rep])
    assert np.max(np.abs(q_meas - q_cmd)) < 0.01 and np.all(np.isfinite(tau))
    tr = np.array([float(np.asarray(f["tr"]).ravel()[0]) for f in rep])
    expect = np.array([np.interp(x, t, q[:, 0]) for x in tr])
    np.testing.assert_allclose(q_cmd[:, 0], expect, atol=1e-9)  # the commands are the waypoints
    files = list(tmp_path.glob("*_task7_*.npz"))
    assert len(files) == 1 and len(np.load(files[0])["t"]) == task["samples"]
    runner.run(duration=0.3, poll=node.poll)
    np.testing.assert_allclose(runner.robot.state()[1], q[-1], atol=3e-3)  # held at the last waypoint


def test_task_not_steady_stops_and_a_target_stops_a_task():
    pytest.importorskip("mujoco")
    from robotnode.control.task import send_task, task_writer

    cfg = load(EXAMPLES / "ur5e_teleop.yaml")
    bus, runner, node = _sim(cfg)
    runner.run(duration=0.1, poll=node.poll)
    t, q, _ = _replay_task(cfg)
    send_task(task_writer(cfg, bus), 1, t, q, settle={"tol_q": 1e-9, "timeout": 0.5})  # never steady enough
    runner.run(duration=3.0, poll=node.poll)
    assert node.ctrl.task["phase"] == "stopped" and node.ctrl.task.get("error")
    assert "not steady" in node.ctrl.message
    send_task(task_writer(cfg, bus), 2, t, q)
    runner.run(duration=0.5, poll=node.poll)
    assert node.ctrl.task["id"] == 2 and node.ctrl.task["phase"] in ("approach", "settle", "replay")
    node.ctrl.set_joint_target(np.asarray(cfg.robot.initial, float))  # a target from the code: no stop
    from linkmsg import JointTarget
    from robotnode.link import _writer

    jw = _writer(cfg.link.joint_target, JointTarget, cfg.link.link_names(cfg.robot.joints), {"units": "rad"}, bus)
    jw.write(t=0.0, q=np.asarray(cfg.robot.initial, float))
    runner.run(duration=0.1, poll=node.poll)
    assert node.ctrl.task["phase"] == "stopped" and "joint target" in node.ctrl.task["why"]
