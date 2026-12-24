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


@pytest.mark.parametrize("name", ["rebot_balancer_mit", "rebot_rs_mit", "rebot_dm_mit"])
def test_the_rebot_mit_project_runs_every_mode(name):
    """examples/rebot_mit: gains the command can carry and the step allows, still in position, joint MIT and impedance, sinking under a force."""
    pytest.importorskip("mujoco")
    pytest.importorskip("pinocchio")
    from robotnode.actuator import command_support

    cfg = load(EXAMPLES / "rebot_mit" / f"{name}.yaml")
    assert all(m["ok"] for m in command_support(cfg.runner.actuator)["modes"].values())
    runner, node, _ = _node(cfg)
    a = cfg.runner.actuator
    assert all(np.all(np.asarray(a[k]) <= np.asarray(a["mit_ranges"][k])) for k in ("kp", "kd"))
    runner.run(duration=0.5, poll=node.poll)
    node.ctrl.start_task("teleop")
    runner.run(duration=0.2, poll=node.poll)
    kin = node.ctrl.kin(node.ctrl.tip)
    p0 = kin.tip_pose(runner.robot.state()[1])[0]
    for mode, kw in (("joint", {}), ("cartesian_impedance", {}), ("force", {"axes": ["z"], "wrench": [0, 0, -4.0, 0, 0, 0]})):
        node.ctrl.start_task("compliance", mode=mode, **kw)
        runner.run(duration=0.8, poll=node.poll)
        _, q, dq, *_ = runner.robot.state()
        move = kin.tip_pose(q)[0] - p0
        assert node.ctrl.comp.active and node.ctrl.comp.mode == mode
        if mode == "force":
            assert move[2] < -0.005
        else:
            assert np.max(np.abs(dq)) < 0.02 and np.linalg.norm(move) < 0.002


def _peak(runner, node, s):
    """The largest torque of each joint over s seconds (node None: no controller), as a share of the most the drive gives."""
    peak = 0.0
    for _ in range(int(s / 0.004)):
        runner.run(duration=0.004, poll=None if node is None else node.poll)
        peak = np.maximum(peak, np.abs(runner.robot.state()[3]))
    return peak / np.asarray(runner.robot.effort)


def test_the_arm_does_not_sag_while_no_controller_commands_it():
    pytest.importorskip("mujoco")
    pytest.importorskip("pinocchio")
    cfg = load(EXAMPLES / "rebot_mit" / "rebot_dm_mit.yaml")
    runner, node, _ = _node(cfg)
    peak = _peak(runner, None, 0.5)   # it swung to 1.4 times the holding torque (2.1 on the shoulder), 0.05 rad low
    _, q, _, tau = runner.robot.state()
    assert np.max(np.abs(q - cfg.robot.initial)) < 0.003
    assert np.all(peak <= 1.05 * np.abs(tau) / runner.robot.effort + 0.01)


@pytest.mark.parametrize("then", ["position", "joint", "home"])
def test_leaving_a_force_with_the_tool_moved_does_not_kick(then):
    """The arm sank under a force; position control, another mode or a move home starts from where it is, not from the old reference."""
    pytest.importorskip("mujoco")
    pytest.importorskip("pinocchio")
    runner, node, _ = _node(load(EXAMPLES / "rebot_mit" / "rebot_rs_mit.yaml"))
    runner.run(duration=0.1, poll=node.poll)
    tid = node.ctrl.start_task("compliance", mode="force", axes=["z"], wrench=[0, 0, -8.0, 0, 0, 0])
    runner.run(duration=1.0, poll=node.poll)
    q = runner.robot.state()[1]
    assert np.max(np.abs(q - node.ctrl.q)) > 0.15   # well off the reference
    if then == "position":
        node.ctrl.stop_task(tid)
    else:
        node.ctrl.start_task(*(("compliance",) if then == "joint" else ("home",)), **({"mode": "joint"} if then == "joint" else {}))
    assert np.max(_peak(runner, node, 0.3)) < 0.6   # it was 1: all the drive gives
    if then != "home":
        assert np.max(np.abs(runner.robot.state()[1] - q)) < 0.1   # and stays about there


def test_two_programs_start_with_the_same_robot(tmp_path, monkeypatch):
    """The stripped URDF in the cache is written whole or not at all: another program reading it meanwhile never finds it empty."""
    pytest.importorskip("mujoco")
    import xml.etree.ElementTree as ET

    from robotnode.urdf import mujoco as mj

    monkeypatch.setattr(mj, "CACHE", tmp_path)
    urdf = load(EXAMPLES / "rebot_mit" / "rebot_rs_mit.yaml").robot.urdf
    mj.load_urdf(urdf)
    kept = next(tmp_path.glob("*/robot.urdf"))
    whole, seen, write = kept.read_bytes(), [], ET.ElementTree.write

    def slow_write(tree, file, *a, **k):
        open(file, "w").close()   # what a write begins with: the file is there, and empty
        seen.append(kept.read_bytes())
        write(tree, file, *a, **k)

    monkeypatch.setattr(ET.ElementTree, "write", slow_write)
    mj.load_urdf(urdf)
    assert seen == [whole] and kept.read_bytes() == whole and not list(tmp_path.glob("*/*.tmp"))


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


def test_the_bearing_loads_follow_from_statics():
    """Two bearings share a moment by their span (45 N m over 70 mm: 643 N each, over 18 mm: 2500 N) and a shear by their distance from the load."""
    from robotnode.joint_loads import bearing_loads, bearings_of, split

    assert bearing_loads([0, 0, 0], [45, 0, 0], [0, 0, 1], 0.07) == pytest.approx((45 / 0.07,) * 2)
    assert bearing_loads([0, 0, 0], [45, 0, 0], [0, 0, 1], 0.018) == pytest.approx((2500.0, 2500.0))
    assert bearing_loads([100, 0, 0], [0, 0, 0], [0, 0, 1], 0.07) == pytest.approx((50.0, 50.0))
    near, far = bearing_loads([100, 0, 0], [0, 0, 0], [0, 0, 1], 0.07, 0.05)   # both on one side of the load: the near one takes more
    assert far - near == pytest.approx(100.0)
    s = split([1, 2, 3], [4, 5, 6], [0, 0, 2])   # the axis torque is along the axis, the rest overturns
    assert s["torque"] == pytest.approx(6) and s["axial"] == pytest.approx(3) and float(np.linalg.norm(s["Mo"])) == pytest.approx(np.hypot(4, 5))
    assert bearings_of({"default": {"span": 0.05}, "b": {"span": 0.1}}, ["a", "b"])["b"]["span"] == 0.1
    with pytest.raises(ValueError):
        bearings_of({"nope": {}}, ["a"])
    with pytest.raises(ValueError):
        bearings_of({"default": {"spam": 1}}, ["a"])


def test_a_mujoco_joint_loads_sensor_reads_the_axis_torque_the_drive_gives():
    """runner.joint_loads adds a force/torque sensor per joint: along the axis it is the joint's torque (the state's), across it the bearings' load."""
    pytest.importorskip("mujoco")
    import numpy as np

    from robotnode.joint_loads import JointLoads
    from robotnode.link import Bus
    from robotnode.runner import Runner, make_robot

    cfg = load(EXAMPLES / "parol6_mit" / "parol6_mit.yaml")
    assert cfg.runner.joint_loads and len([s for s in cfg.sensors if s.name.startswith("jl_")]) == len(cfg.robot.joints)
    cfg.runner.speed = 0.0
    quiet = lambda *a: None  # noqa: E731
    runner = Runner(cfg, make_robot(cfg, quiet), bus=Bus(), log=quiet)
    runner.run(duration=1.0)
    jl = JointLoads(cfg)
    jl.update(dict(zip(cfg.sensor_channels(), runner.robot.sensors())))
    tau = runner.robot.state()[3]
    st = jl.state()["joints"]
    fr = runner.robot.m.dof_frictionloss[runner.robot.da]   # standing still, the joint's dry friction carries part of the load the axis feels
    for row, t, f in zip(st, tau, fr):
        assert row["now"]["torque"] == pytest.approx(abs(t), abs=0.03 + f)
    assert st[0]["now"]["axial"] == pytest.approx(9.81 * runner.robot.m.body_subtreemass[runner.robot.m.body("robot/shoulder_link").id], rel=0.05)
    assert st[0]["rated"]["moment"] == pytest.approx(1500 * 0.05)
    jl.reset()
    assert jl.state()["worst"] is None


def test_the_joint_loads_are_off_unless_asked():
    cfg = load(EXAMPLES / "ur5e" / "ur5e.yaml") if (EXAMPLES / "ur5e" / "ur5e.yaml").exists() else load(EXAMPLES / "parol6" / "parol6.yaml")
    assert not cfg.runner.joint_loads and not any(s.name.startswith("jl_") for s in cfg.sensors)


def test_the_collision_scan_says_what_it_is_doing():
    """The first start of a model scans poses for minutes with the runner silent: near_pairs logs the start and the progress."""
    pytest.importorskip("pinocchio")
    from robotnode.model import RobotModel

    cfg = load(EXAMPLES / "parol6_mit" / "parol6_mit.yaml")
    model = RobotModel.load(cfg.robot.urdf, list(cfg.robot.joints))
    lines = []
    model.near_pairs(samples=20, cache=False, log=lines.append)
    assert "first start" in lines[0] and any("scan 50 %" in x for x in lines)
