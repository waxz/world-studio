"""Your own control laws (controller.compliance), and a replay and a record on an MIT drive."""
from pathlib import Path

import numpy as np
import pytest

from robotnode.config import load

EXAMPLES = Path(__file__).resolve().parents[1] / "examples"
PLUGINS = EXAMPLES / "robots" / "plugins"


def _node(cfg):
    from robotnode.control import ControllerNode
    from robotnode.link import Bus
    from robotnode.runner import Runner, make_robot

    cfg.controller.kind, cfg.runner.speed = "teleop", 0.0
    quiet = lambda *a: None  # noqa: E731
    bus = Bus()
    return Runner(cfg, make_robot(cfg, quiet), bus=bus, log=quiet), ControllerNode(cfg, bus=bus, log=quiet), bus


def test_a_law_is_a_mode_and_admittance_gives_way():
    pytest.importorskip("mujoco")
    pytest.importorskip("pinocchio")
    cfg = load(EXAMPLES / "robots" / "ur5e_teleop.yaml")
    cfg.controller.compliance = {"admittance": f"{PLUGINS}/admittance.py:Admittance"}
    runner, node, _ = _node(cfg)
    runner.run(duration=0.3, poll=node.poll)
    p0 = runner.robot.body_pos(cfg.robot.tip).copy()
    tid = node.ctrl.start_task("compliance", mode="admittance", stiffness=0.0, deadband=1.0)
    runner.run(duration=0.5, poll=node.poll)
    assert node.ctrl.comp.mode == "admittance" and node.ctrl.board.tasks[tid]["state"] == "running"
    # a push of 20 N down on the tool: the arm yields along it
    runner.robot.set_wrenches({cfg.robot.tip: (np.array([0, 0, -20.0]), np.zeros(3))})
    runner.run(duration=2.0, poll=node.poll)
    p1 = runner.robot.body_pos(cfg.robot.tip)
    assert p1[2] < p0[2] - 0.005  # it gave way downwards
    assert node.ctrl.comp.info["force"][2] < -3  # and estimated the push
    # an unknown mode is refused
    node.ctrl.start_task("compliance", mode="nope")
    assert node.ctrl.comp.mode == "admittance"


def test_sine_wrench_pushes_with_the_mit_command():
    pytest.importorskip("mujoco")
    pytest.importorskip("pinocchio")
    cfg = load(EXAMPLES / "robots" / "ur5e_teleop.yaml")
    cfg.controller.compliance = {"sine_wrench": f"{PLUGINS}/sine_wrench.py:SineWrench"}
    runner, node, _ = _node(cfg)
    runner.run(duration=0.3, poll=node.poll)
    z0 = float(runner.robot.body_pos(cfg.robot.tip)[2])
    node.ctrl.start_task("compliance", mode="sine_wrench", amplitude=10.0, frequency=1.0, axis=2, stiffness=50.0, ramp=0.1)
    zs = []
    for _k in range(20):
        runner.run(duration=0.1, poll=node.poll)
        zs.append(float(runner.robot.body_pos(cfg.robot.tip)[2]))
    assert max(zs) - min(zs) > 0.01 and node.ctrl.comp.mode == "sine_wrench"


def test_replay_and_record_on_an_mit_drive_keep_the_whole_command():
    pytest.importorskip("mujoco")
    from linkmsg import RecordSignals

    from robotnode.link import _reader
    from robotnode.tasks import TaskClient

    cfg = load(EXAMPLES.parents[1] / "examples" / "rebot_b601_rs" / "rebot_b601_rs_mit.yaml")
    cfg.controller.record_dir = ""
    cfg.controller.planners, cfg.controller.compliance = {}, {}
    runner, node, bus = _node(cfg)
    rg = _reader(cfg.link.record + "_signals", RecordSignals, bus)
    c = TaskClient(cfg, bus)
    runner.run(0.5, poll=node.poll)
    q0 = np.array(cfg.robot.initial, float)
    t = np.linspace(0.0, 1.0, 11)
    q = q0 + np.outer(np.sin(t * np.pi / 2), [0.2, 0.0, 0.0, 0.0, 0.0, 0.0])
    tid = c.start_replay(t, q, initial=q0, settle={"hold": 0.1}, feedforward=True, kp=cfg.controller.kp.tolist(), kd=cfg.controller.kd.tolist())
    runner.run(6.0, poll=node.poll)
    G = rg.read()
    assert len(G) > 100
    names = list(G[-1].layout.names)
    last = np.asarray(G[-1]["values"], float).ravel()
    kp = [last[names.index(f"kp.{j}")] for j in cfg.robot.joints]
    assert np.allclose(kp, cfg.controller.kp)
    assert node.ctrl.board.tasks[tid]["state"] == "done"
    assert abs(runner.robot.state()[1][0] - q[-1][0]) < 0.02  # the MIT drive reached the end


def test_a_new_compliance_task_replaces_the_running_one_and_keeps_its_own_mode():
    pytest.importorskip("mujoco")
    pytest.importorskip("pinocchio")
    cfg = load(EXAMPLES / "robots" / "ur5e_teleop.yaml")
    runner, node, _ = _node(cfg)
    runner.run(duration=0.2, poll=node.poll)
    a = node.ctrl.start_task("compliance", mode="cartesian_impedance")
    runner.run(duration=0.2, poll=node.poll)
    b = node.ctrl.start_task("compliance", mode="force", axes=["z"], wrench=[0, 0, 2.0, 0, 0, 0])
    runner.run(duration=0.2, poll=node.poll)
    assert node.ctrl.comp.mode == "force" and node.ctrl.comp_task == b
    assert node.ctrl.board.tasks[a]["state"] == "done" and node.ctrl.board.tasks[b]["state"] == "running"
