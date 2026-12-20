"""Your own control laws (controller.compliance), and a replay and a record on an MIT drive."""
from pathlib import Path

import numpy as np
import pytest

from robotnode.config import load

EXAMPLES = Path(__file__).resolve().parents[2] / "examples"
PLUGINS = EXAMPLES / "robots" / "plugins"


def _node(cfg):
    from robotnode.control import ControllerNode
    from robotnode.link import Bus
    from robotnode.runner import Runner, make_robot

    cfg.controller.kind, cfg.runner.speed = "teleop", 0.0
    cfg.runner.actuator = {**(cfg.runner.actuator or {}), "command": "mit"}  # (the UR5e's drive, said to take the whole MIT command)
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

    cfg = load(EXAMPLES / "rebot_b601_rs" / "rebot_b601_rs_mit.yaml")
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


def test_a_pd_drive_takes_position_modes_only_and_an_mit_drive_all():
    from robotnode.actuator import command_support

    pd = command_support({"kind": "pd_dc_motor"}, {"admittance": "pd", "sine_wrench": "mit"})
    assert pd["command"] == "pd" and {m: v["ok"] for m, v in pd["modes"].items()} == {
        "position": True, "joint": False, "cartesian_impedance": False, "force": False, "admittance": True, "sine_wrench": False}
    assert "kp, kd and feed-forward torque" in pd["modes"]["force"]["why"]
    mit = command_support({"kind": "mit"}, {"sine_wrench": "mit"})
    assert mit["command"] == "mit" and all(v["ok"] for v in mit["modes"].values())
    assert command_support({"kind": "implicit", "command": "mit"})["command"] == "mit"  # said so: the real drive takes torque


def test_the_controller_refuses_a_mode_the_drive_cannot_take():
    pytest.importorskip("mujoco")
    pytest.importorskip("pinocchio")
    cfg = load(EXAMPLES / "robots" / "ur5e_teleop.yaml")
    cfg.controller.compliance = {"admittance": f"{PLUGINS}/admittance.py:Admittance", "sine_wrench": f"{PLUGINS}/sine_wrench.py:SineWrench"}
    runner, node, _ = _node(cfg)
    cfg.runner.actuator = {k: v for k, v in (cfg.runner.actuator or {}).items() if k != "command"}  # a PD drive
    runner.run(duration=0.2, poll=node.poll)
    for mode in ("force", "cartesian_impedance", "joint", "sine_wrench"):
        node.ctrl.start_task("compliance", mode=mode)
        runner.run(duration=0.1, poll=node.poll)
        assert node.ctrl.comp.mode == "position", mode
    node.ctrl.start_task("compliance", mode="admittance")  # a position-based law: a PD drive follows it
    runner.run(duration=0.1, poll=node.poll)
    assert node.ctrl.comp.mode == "admittance"


def test_an_explicit_drive_of_light_wrist_joints_does_not_shake_in_the_compliance_modes():
    """PAROL6 MIT: the Cartesian damping and the joint damping the modes ask for (1 N m s/rad and 40 N s/m) are far above what the wrist
    links' inertia bears at 2 ms with the drive's delays: the controller holds them to kd dt / J < the limit. The joint mode takes its base gains
    from the actuator file (the config sets no controller.kp, kd)."""
    pytest.importorskip("mujoco")
    pytest.importorskip("pinocchio")
    import numpy as np

    from robotnode.control import ControllerNode
    from robotnode.link import Bus
    from robotnode.runner import Runner, make_robot

    cfg = load(EXAMPLES / "parol6_mit" / "parol6_mit.yaml")
    cfg.runner.speed = 0.0
    quiet = lambda *a: None  # noqa: E731
    bus = Bus()
    runner = Runner(cfg, make_robot(cfg, quiet), bus=bus, log=quiet)
    node = ControllerNode(cfg, bus=bus, log=quiet)
    runner.run(duration=0.5, poll=node.poll)
    node.ctrl.start_task("teleop")
    kdmax, kpmax = node.ctrl.comp.guard(np.asarray(cfg.robot.initial, float))
    assert kdmax[5] < 0.1 and kdmax[0] > 1.0 and kpmax[5] < kpmax[0]
    for mode in ("joint", "cartesian_impedance"):
        node.ctrl.start_task("compliance", mode=mode)
        runner.run(duration=1.5, poll=node.poll)
        assert node.ctrl.comp.mode == mode, node.ctrl.message
        dq = []
        for _ in range(20):
            runner.run(duration=0.05, poll=node.poll)
            dq.append(runner.robot.state()[2])
        assert float(np.abs(dq).max()) < 0.05, mode   # held, not shaking
