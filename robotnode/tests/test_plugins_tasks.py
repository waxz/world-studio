"""Your own planner and joint controller (plugins.py), replay tasks (control/task.py), the torque the runner reports."""

from pathlib import Path

import numpy as np
import pytest

from robotnode.config import load

EXAMPLES = Path(__file__).resolve().parents[2] / "examples"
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

    cls = load_plugin(QUINTIC, EXAMPLES / "robots")
    assert cls.__name__ == "QuinticPlanner"
    with pytest.raises(FileNotFoundError):
        load_plugin("nope.py:X", tmp_path)
    with pytest.raises(ValueError):
        load_plugin(QUINTIC.replace("QuinticPlanner", "Nope"), EXAMPLES / "robots")
    cfg = load(EXAMPLES / "robots" / "ur5e_teleop.yaml")
    cfg.controller.kind = "teleop"  # a teleop task from the start (these tests send targets)
    cfg.controller.planners = {"joint": QUINTIC}
    from robotnode.config import from_dict  # noqa: F401  (the config refuses a built-in name: checked below)

    import yaml

    d = yaml.safe_load((EXAMPLES / "robots" / "ur5e_teleop.yaml").read_text())
    d["controller"]["planners"] = {"line": QUINTIC}
    p = EXAMPLES / "robots" / "_tmp_bad.yaml"  # (beside the config: its relative paths)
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

    cfg = load(EXAMPLES / "robots" / "ur5e_teleop.yaml")
    cfg.controller.kind = "teleop"  # a teleop task from the start (these tests send targets)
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
    cfg = load(EXAMPLES / "robots" / "ur5e_teleop.yaml")
    cfg.controller.kind = "teleop"  # a teleop task from the start (these tests send targets)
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

    cfg = load(EXAMPLES / "robots" / "ur5e_teleop.yaml")
    cfg.controller.kind = "teleop"  # a teleop task from the start (these tests send targets)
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


def _board(bus, cfg, node="controller"):
    from linkmsg import TaskStatus
    from robotnode.link import _reader

    return _reader(f"{cfg.link.tasks}_{node}", TaskStatus, bus)


def _table(reader, table={}):  # noqa: B006  (the last table seen, kept between calls)
    for f in reader.read():
        table[id(reader)] = {x["id"]: x for x in (f.layout.meta or {}).get("tasks", [])}
    return table.get(id(reader), {})


def test_replay_task_in_mujoco(tmp_path):
    """A replay task: its waypoints, then its request; to the initial state, steady, the replay, every step recorded
    on link.record (and saved), held at the last waypoint; its row in the controller's table says done."""
    pytest.importorskip("mujoco")
    from linkmsg import RecordSample
    from robotnode.control.task import TASK_PHASES
    from robotnode.link import _reader
    from robotnode.tasks import TaskClient

    cfg = load(EXAMPLES / "robots" / "ur5e_teleop.yaml")
    cfg.controller.kind = "teleop"  # a teleop task from the start (these tests send targets)
    cfg.controller.record_dir = str(tmp_path)
    bus, runner, node = _sim(cfg)
    rec_r = _reader(cfg.link.record, RecordSample, bus)
    board = _board(bus, cfg)
    runner.run(duration=0.1, poll=node.poll)
    t, q, q0 = _replay_task(cfg)
    tid = TaskClient(cfg, bus).start_replay(t, q, tid=7, settle={"hold": 0.3})
    assert tid == 7
    seen = []
    for _ in range(400):  # up to 8 s
        runner.run(duration=0.02, poll=node.poll)
        seen += rec_r.read()
        if _table(board).get(7, {}).get("state") == "done":
            break
    row = _table(board)[7]
    assert row["state"] == "done" and row["kind"] == "replay" and row["progress"] == 1.0, row
    assert node.ctrl.control is None  # holding at the end
    phases = [TASK_PHASES[int(np.asarray(f["phase"]).ravel()[0])] for f in seen]
    assert phases[0] == "approach" and "settle" in phases and phases[-1] == "replay"
    rep = [f for f, ph in zip(seen, phases) if ph == "replay"]
    assert abs(len(rep) - 2.0 * 250) <= 3  # every control step of the 2 s
    q_cmd = np.array([f["q_cmd"] for f in rep])
    q_meas = np.array([f["q"] for f in rep])
    assert np.max(np.abs(q_meas - q_cmd)) < 0.01 and np.all(np.isfinite(np.array([f["tau"] for f in rep])))
    tr = np.array([float(np.asarray(f["tr"]).ravel()[0]) for f in rep])
    np.testing.assert_allclose(q_cmd[:, 0], np.interp(tr, t, q[:, 0]), atol=1e-9)  # the commands are the waypoints
    files = list(tmp_path.glob("*_task7_*.npz"))
    assert len(files) == 1 and row["result"]["file"] == str(files[0]) and row["result"]["samples"] == len(seen)
    runner.run(duration=0.3, poll=node.poll)
    np.testing.assert_allclose(runner.robot.state()[1], q[-1], atol=3e-3)


def test_tasks_exclusive_concurrent_and_stopped():
    """home, then hold preempting a replay; record beside them; a replay never steady ends in error; stop."""
    pytest.importorskip("mujoco")
    from robotnode.tasks import TaskClient

    cfg = load(EXAMPLES / "robots" / "ur5e_teleop.yaml")
    cfg.controller.kind = "task"  # no teleop task from the start
    bus, runner, node = _sim(cfg)
    board = _board(bus, cfg)
    client = TaskClient(cfg, bus)
    runner.run(duration=0.1, poll=node.poll)
    home = np.asarray(cfg.robot.initial, float) + [0.3, -0.2, 0.2, 0, 0, 0]
    rec = client.start("record", duration=1.0)
    h = client.start("home", q=home)
    runner.run(duration=3.0, poll=node.poll)
    tab = _table(board)
    assert tab[h]["state"] == "done" and tab[h]["exclusive"]
    np.testing.assert_allclose(runner.robot.state()[1], home, atol=3e-3)
    assert tab[rec]["state"] == "done" and abs(tab[rec]["result"]["samples"] - 250) <= 2  # 1 s at 250 Hz
    # a replay that never settles: an error, said
    t, q, _ = _replay_task(cfg)
    bad = client.start_replay(t, q, settle={"tol_q": 1e-9, "timeout": 0.5})
    runner.run(duration=2.0, poll=node.poll)
    tab = _table(board)
    assert tab[bad]["state"] == "error" and "not steady" in tab[bad]["message"]
    # a replay preempted by hold; hold stopped
    r = client.start_replay(t, q)
    runner.run(duration=0.5, poll=node.poll)
    assert _table(board)[r]["state"] == "running"
    hold = client.start("hold")
    runner.run(duration=0.3, poll=node.poll)
    tab = _table(board)
    assert tab[r]["state"] == "stopped" and f"preempted by task {hold}" in tab[r]["message"]
    client.stop(hold)
    runner.run(duration=0.5, poll=node.poll)
    assert _table(board)[hold]["state"] == "stopped" and node.ctrl.control is None
    assert np.max(np.abs(runner.robot.state()[2])) < 1e-2  # at rest
    # targets: only a teleop task's
    from linkmsg import JointTarget
    from robotnode.link import _writer

    jw = _writer(cfg.link.joint_target, JointTarget, cfg.link.link_names(cfg.robot.joints), {"units": "rad"}, bus)
    before = runner.robot.state()[1].copy()
    jw.write(t=0.0, q=before + 0.2)
    runner.run(duration=0.5, poll=node.poll)
    assert "no teleop task" in node.ctrl.message
    np.testing.assert_allclose(runner.robot.state()[1], before, atol=2e-3)
    tele = client.start("teleop")
    runner.run(duration=0.05, poll=node.poll)
    jw.write(t=0.0, q=before + 0.2)
    runner.run(duration=2.5, poll=node.poll)
    np.testing.assert_allclose(runner.robot.state()[1], before + 0.2, atol=3e-3)
    assert _table(board)[tele]["state"] == "running"
    unknown = client.start.__func__  # an unknown kind is refused by the client before it is sent
    with pytest.raises(ValueError):
        unknown(client, "dance")


def test_disturb_task_in_mujoco():
    """The runner's disturb task: a downward force on the tool for 1 s bends the arm and loads the shoulder; when it
    ends, the arm comes back."""
    pytest.importorskip("mujoco")
    from robotnode.tasks import TaskClient

    cfg = load(EXAMPLES / "robots" / "ur5e_teleop.yaml")
    cfg.controller.kind = "teleop"  # a teleop task from the start (these tests send targets)
    bus, runner, node = _sim(cfg)
    board = _board(bus, cfg, "runner")
    client = TaskClient(cfg, bus)
    runner.run(duration=0.5, poll=node.poll)
    p0 = runner.robot.body_pos("wrist_3_link")
    tau0 = runner.robot.state()[3].copy()
    d = client.start("disturb", link="wrist_3_link", force=[0, 0, -50], duration=1.0, ramp=0.05)
    runner.run(duration=0.8, poll=node.poll)
    dz = runner.robot.body_pos("wrist_3_link")[2] - p0[2]
    dtau = runner.robot.state()[3] - tau0
    assert _table(board)[d]["state"] == "running"
    assert dz < -1e-4  # pushed down
    assert abs(dtau[1]) > 5.0  # the shoulder carries the 50 N
    runner.run(duration=1.5, poll=node.poll)
    assert _table(board)[d]["state"] == "done"
    assert abs(runner.robot.body_pos("wrist_3_link")[2] - p0[2]) < 1e-3  # back
    # a sideways force on the wrist's flange, 0.1 m out from its origin, twists the last joint; at the origin on its axis it does not
    runner.run(duration=0.5, poll=node.poll)
    tau1 = runner.robot.state()[3].copy()
    o, R, _ = runner.robot.link_frame("wrist_3_link")
    side = R[:, 0] * 20.0   # along the flange's own x: square to the wrist's axis
    a = client.start("disturb", link="wrist_3_link", force=side.tolist(), point=[0, 0, 0], duration=0.6, ramp=0.05)
    runner.run(duration=0.4, poll=node.poll)
    t_axis = abs((runner.robot.state()[3] - tau1)[5])
    runner.run(duration=1.2, poll=node.poll)
    b = client.start("disturb", link="wrist_3_link", force=side.tolist(), point=[0, 0.1, 0], duration=0.6, ramp=0.05)
    runner.run(duration=0.4, poll=node.poll)
    t_off = abs((runner.robot.state()[3] - tau1)[5])
    assert _table(board)[a]["state"] == "done" and "from its origin" in _table(board)[b]["message"]
    assert t_off > 1.0 and t_off > 5 * t_axis   # 20 N x 0.1 m = 2 N m on the last joint
    runner.run(duration=1.2, poll=node.poll)
    # the same push in the link's own frame (its x axis): the same torque, and the board says the frame
    c = client.start("disturb", link="wrist_3_link", force=[20.0, 0, 0], point=[0, 0.1, 0], frame="link", duration=0.6, ramp=0.05)
    runner.run(duration=0.4, poll=node.poll)
    t_link = abs((runner.robot.state()[3] - tau1)[5])
    assert "link frame" in _table(board)[c]["message"]
    assert abs(t_link - t_off) < 0.1 * t_off
    runner.run(duration=1.2, poll=node.poll)
    wrong = client.start("disturb", link="wrist_3_link", force=[0, 0, 1], frame="tool")
    runner.run(duration=0.05, poll=node.poll)
    assert _table(board)[wrong]["state"] == "error" and "world or link" in _table(board)[wrong]["message"]
    bad = client.start("disturb", link="nope", force=[0, 0, 1])
    runner.run(duration=0.05, poll=node.poll)
    tab = _table(board)
    assert tab[bad]["state"] == "error" and "no body" in tab[bad]["message"]


def test_reset_task_puts_the_joints_back_and_clears_a_collision_hold():
    """The runner's reset task: the joints back at the initial pose at rest; a tripped collision hold is cleared."""
    pytest.importorskip("mujoco")
    from robotnode.tasks import TaskClient

    cfg = load(EXAMPLES / "robots" / "ur5e_teleop.yaml")
    bus, runner, node = _sim(cfg)
    board = _board(bus, cfg, "runner")
    client = TaskClient(cfg, bus)
    runner.run(duration=0.3, poll=node.poll)
    init = np.asarray(cfg.robot.initial, float)
    runner.robot.set_state(init + 0.3)  # somewhere else, and a hold as if the check had tripped
    runner.tripped, runner.hold_q = True, init + 0.3
    r = client.start("reset")
    runner.run(duration=0.05, poll=node.poll)
    assert _table(board)[r]["state"] == "done"
    assert not runner.tripped
    np.testing.assert_allclose(runner.robot.state()[1], init, atol=0.02)
    bad = client.start("reset", q=[0.0])  # the wrong number of angles
    runner.run(duration=0.05, poll=node.poll)
    assert _table(board)[bad]["state"] == "error"


def test_after_a_reset_the_arm_stays_there():
    """The controller still commands the old pose when the runner puts the joints back: the arm must not spring back to it, and a hold with
    here: goes on from the new pose."""
    pytest.importorskip("mujoco")
    from robotnode.tasks import TaskClient

    cfg = load(EXAMPLES / "robots" / "ur5e_teleop.yaml")
    bus, runner, node = _sim(cfg)
    client, init = TaskClient(cfg, bus), np.asarray(cfg.robot.initial, float)
    runner.run(duration=0.2, poll=node.poll)
    away = init + np.array([0.4, -0.3, 0.3, 0, 0, 0])
    client.start("home", q=away.tolist())
    runner.run(duration=4.0, poll=node.poll)
    np.testing.assert_allclose(runner.robot.state()[1], away, atol=0.02)
    client.start("reset")
    for _ in range(4):
        runner.run(duration=0.1, poll=node.poll)
        np.testing.assert_allclose(runner.robot.state()[1], init, atol=0.04)   # (it sags a little: no gravity compensation yet)
    client.start("hold", here="initial")
    runner.run(duration=1.0, poll=node.poll)
    assert runner.put_back is None   # the commands are obeyed again
    np.testing.assert_allclose(runner.robot.state()[1], init, atol=0.005)


def test_a_long_disturbance_can_be_stopped():
    pytest.importorskip("mujoco")
    from robotnode.tasks import TaskClient

    cfg = load(EXAMPLES / "robots" / "ur5e_teleop.yaml")
    bus, runner, node = _sim(cfg)
    board = _board(bus, cfg, "runner")
    client = TaskClient(cfg, bus)
    runner.run(duration=0.3, poll=node.poll)
    a = client.start("disturb", link="wrist_3_link", force=[0, 0, -10], duration=100.0)
    b = client.start("disturb", link="wrist_3_link", force=[0, 0, -10], duration=100.0)
    runner.run(duration=0.3, poll=node.poll)
    assert _table(board)[a]["state"] == "running"
    client.stop(a)
    client.stop(b)
    runner.run(duration=0.3, poll=node.poll)
    tab = _table(board)
    assert tab[a]["state"] == "stopped" and tab[b]["state"] == "stopped", (tab[a], tab[b])
    assert not runner.disturb
