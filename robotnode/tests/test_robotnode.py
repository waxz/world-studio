"""robotnode: the planner, the link (on the in-process bus), the runner's hold, inverse kinematics, and the UR5e
reaching two points in MuJoCo (both paths) with the controller and the runner on the link."""

from pathlib import Path

import numpy as np
import pytest

from robotnode.config import from_dict, load
from robotnode.control.planner import JointMove, duration, quintic
from robotnode.link import Bus, ControllerSide, RobotSide

EXAMPLES = Path(__file__).resolve().parents[2] / "examples"

EXAMPLE = Path(__file__).resolve().parents[2] / "examples" / "robots" / "ur5e_reach.yaml"


def _cfg(**controller):
    cfg = load(EXAMPLE)
    for k, v in controller.items():
        setattr(cfg.controller, k, v)
    cfg.runner.speed = 0.0
    cfg.world.objects = []  # the robot alone (the example's table would stop the arm on its way into itself)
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
    cfg.runner.collision.simulator = True  # self-contacts on: the parent pairs must still be excluded
    r = MujocoRobot(cfg, log=lambda *a: None)
    q = cfg.robot.initial.copy()
    q[0] = 0.3
    r.apply(q, np.zeros(6), np.zeros(6), r.kp, r.kd)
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


# ---- the actuator and the collision options ------------------------------------------------------------------------
def test_actuator_file_and_inline():
    cfg = _cfg()
    assert cfg.runner.actuator["kind"] == "implicit" and cfg.runner.actuator["kp"][0] == 2000  # ur5e_actuator.yaml
    assert cfg.runner.collision.check == "coal" and not cfg.runner.collision.simulator
    c = from_dict({"robot": {"urdf": "x.urdf", "joints": ["a", "b"]},
                   "runner": {"actuator": {"kind": "pd_dc_motor", "kp": {"*": 50, "b": 80}}}}, Path("."))
    assert c.runner.actuator["kp"] == {"*": 50, "b": 80} and c.runner.kp is None
    assert np.isnan(c.controller.kp).all()  # none sent: the runner's actuator gains


@pytest.mark.parametrize("act,dt,ok", [({"kind": "pd_dc_motor", "armature": 0.05}, 0.002, True),
                                       ({"kind": "pd_dc_motor", "saturation": [300, 300, 300, 56, 56, 56],
                                         "delay_steps": 1, "armature": 0.05}, 0.002, True),
                                       ({"kind": "pd_dc_motor"}, 0.002, False)])
def test_explicit_actuator(act, dt, ok):
    """dryrun's DCMotorPD in MuJoCo: with the drives' armature the reach is as exact as the implicit servo; without
    it a light wrist's explicit damping (kd dt / I = 39) is unstable, the torque chatters, and the runner says so."""
    pytest.importorskip("mujoco")
    pytest.importorskip("pinocchio")
    from robotnode.control import ControllerNode
    from robotnode.runner import Runner, make_robot

    cfg = _cfg(cycles=1)
    cfg.runner.actuator.update(act)
    cfg.runner.dt = dt
    cfg.runner.collision.check = "none"
    logs = []
    bus = Bus()
    runner = Runner(cfg, make_robot(cfg, logs.append), bus=bus, log=logs.append)
    node = ControllerNode(cfg, bus=bus, log=lambda *a: None)
    runner.run(duration=None, poll=node.poll, stop=lambda: node.ctrl.done)
    worst = max(x["pos_error"] for x in node.ctrl.reached)
    warned = any("explicit PD" in str(x) for x in logs)
    assert (worst < 0.001 and not warned) if ok else (worst > 0.002 and warned)


def _colliding_pose(cfg):
    from robotnode.model import Guard, RobotModel

    model = RobotModel.load(cfg.robot.urdf, cfg.robot.joints)
    guard = Guard(model, model.near_pairs(), 0.005, start=cfg.robot.initial)
    rng = np.random.default_rng(3)
    for _ in range(2000):  # near the start: the elbow folded far enough that the forearm meets the upper arm
        q = cfg.robot.initial.copy()
        q[2] = rng.uniform(2.6, 3.1)
        q[3] = rng.uniform(-3, 0)
        if guard.check(q):
            return q
    raise AssertionError("no colliding pose found")


def test_coal_check_holds_the_robot():
    """A command into the robot's own body: the Coal check (URDF shapes) hits on the way and, on_hit hold, the runner
    holds the arm where it is and ignores the commands; MuJoCo's own self-contacts are off."""
    pytest.importorskip("mujoco")
    pytest.importorskip("pinocchio")
    from robotnode.runner import Runner, make_robot

    cfg = _cfg()
    target = _colliding_pose(cfg)
    bus = Bus()
    logs = []
    runner = Runner(cfg, make_robot(cfg, logs.append), bus=bus, log=logs.append)
    ctrl = ControllerSide(cfg, bus, ["a"], ["move"])

    def poll():
        if ctrl.state() is not None:
            ctrl.command(0.0, q=target)

    runner.run(duration=2.0, poll=poll)
    q = runner.robot.state()[1]
    assert runner.tripped and runner.hits and runner.robot.contacts() == []
    assert runner.guard.check(q) is not None or np.abs(q - target).max() > 0.05  # stopped short, held
    held = q.copy()
    runner.run(duration=0.5, poll=poll)
    assert np.abs(runner.robot.state()[1] - held).max() < 0.01
    assert any("holding where it is" in str(x) for x in logs)


def test_simulator_self_contacts_option():
    """simulator: true, the pose that collides: MuJoCo reports the robot's own bodies touching; false, none."""
    pytest.importorskip("mujoco")
    pytest.importorskip("pinocchio")
    import mujoco

    from robotnode.runner.mujoco import MujocoRobot

    cfg = _cfg()
    q = _colliding_pose(cfg)
    found = {}
    for on in (True, False):
        cfg.runner.collision.simulator = on
        r = MujocoRobot(cfg, log=lambda *a: None)
        r.d.qpos[r.qa] = q
        mujoco.mj_forward(r.m, r.d)
        found[on] = r.contacts()
    assert found[True] and not found[False]


def test_config_errors():
    with pytest.raises(ValueError, match="urdf and joints"):
        from_dict({"robot": {"joints": ["a"]}}, Path("."))
    with pytest.raises(ValueError, match="joint, line"):
        from_dict({"robot": {"urdf": "x.urdf", "joints": ["a"]}, "controller": {"path": "arc"}}, Path("."))
    with pytest.raises(ValueError, match="unknown self"):
        from_dict({"robot": {"urdf": "x.urdf", "joints": ["a"]}, "runner": {"collision": {"self": False}}}, Path("."))
    with pytest.raises(ValueError, match="none or coal"):
        from_dict({"robot": {"urdf": "x.urdf", "joints": ["a"]}, "runner": {"collision": {"check": "fcl"}}}, Path("."))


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


def test_isaac_runner_reaches_both_points():
    """The same config in Isaac Sim (PhysX): `local` with --runner isaac, in a process of its own (Isaac Sim's app
    owns its process). Runs where Isaac Sim is installed (Isaac's Python, OMNI_KIT_ACCEPT_EULA=YES)."""
    import importlib.util
    import os
    import re
    import subprocess
    import sys

    if importlib.util.find_spec("isaacsim") is None or importlib.util.find_spec("pinocchio") is None:
        pytest.skip("Isaac Sim and Pinocchio")
    src = str(Path(__file__).resolve().parents[1] / "src")
    env = {**os.environ, "OMNI_KIT_ACCEPT_EULA": "YES",
           "PYTHONPATH": os.pathsep.join([src, os.environ.get("PYTHONPATH", "")])}
    r = subprocess.run([sys.executable, "-m", "robotnode", "selftest", str(EXAMPLE), "--backend", "isaac"], env=env,
                       capture_output=True, text=True, timeout=900, cwd=src)
    assert r.returncode == 0, r.stdout[-2000:] + r.stderr[-2000:]
    m = re.search(r"\[local\] tool0 in isaac: ([0-9.]+) mm", r.stdout)
    assert m and float(m.group(1)) < 0.5, r.stdout[-2000:]  # PhysX's own tool frame, not the controller's kinematics
    assert "4 points reached" in r.stdout


ISAAC_CONTACTS = r"""
import json, os, sys, numpy as np
from robotnode.runner.isaac import app
app()
from robotnode.config import load
from robotnode.runner.isaac import IsaacRobot
cfg = load(sys.argv[1]); cfg.runner.kind = "isaac"
out = {}
for on in (True, False):
    cfg.runner.collision.simulator = on
    r = IsaacRobot(cfg, log=lambda *a: None)
    full = r._full(np.array(json.loads(sys.argv[2])) + r.shift)
    r.av.set_dof_positions(full, r.idx); r.av.set_dof_velocities(np.zeros_like(full), r.idx)
    r.av.set_dof_position_targets(full, r.idx)
    r.step()
    out[str(on)] = sorted([a, b] for a, b, d in r.contacts() if d > 0)
print("CONTACTS " + json.dumps(out), flush=True)
sys.stdout.flush(); os._exit(0)
"""


def test_isaac_self_contacts():
    """Isaac's self-contacts, at a pose where Coal finds the shoulder in the forearm: on, PhysX reports that pair (a
    filter dryrun's rule puts on base_link_inertia-shoulder, a pair a joint already joins, made PhysX drop every
    shoulder contact; the runner leaves such pairs to the joint); off, nothing."""
    import importlib.util
    import json
    import os
    import subprocess
    import sys

    if importlib.util.find_spec("isaacsim") is None or importlib.util.find_spec("pinocchio") is None:
        pytest.skip("Isaac Sim and Pinocchio")
    cfg = _cfg()
    q = _colliding_pose(cfg)
    src = str(Path(__file__).resolve().parents[1] / "src")
    env = {**os.environ, "OMNI_KIT_ACCEPT_EULA": "YES",
           "PYTHONPATH": os.pathsep.join([src, os.environ.get("PYTHONPATH", "")])}
    r = subprocess.run([sys.executable, "-c", ISAAC_CONTACTS, str(EXAMPLE), json.dumps(q.tolist())], env=env,
                       capture_output=True, text=True, timeout=900, cwd=src)
    line = next((x for x in r.stdout.splitlines() if x.startswith("CONTACTS ")), None)
    assert line, r.stdout[-2000:] + r.stderr[-2000:]
    found = json.loads(line[len("CONTACTS "):])
    assert ["forearm_link", "shoulder_link"] in found["True"], found
    assert found["False"] == []


ISAAC_PUSH = r"""
import json, os, sys, numpy as np
from robotnode.runner.isaac import app
app()
from robotnode.config import load
from robotnode.runner import make_robot
cfg = load(sys.argv[1]); cfg.runner.kind = "isaac"
r = make_robot(cfg, log=lambda *a: None)
q0 = np.array(cfg.robot.initial, float); z = np.zeros_like(q0)
def run(sec):
    for _ in range(int(sec / r.dt)):
        r.apply(q0, z, z, r.kp, r.kd); r.step()
    return r.body_pos("tool0").copy(), r.state()[1].copy()
p0, qa = run(1.5)
r.set_wrenches({"wrist_3_link": (np.array([0, 0, -30.0]), np.zeros(3))})
p1, _ = run(1.5)
r.set_wrenches({"wrist_3_link": (np.zeros(3), np.array([0, 0, 3.0]))})
_, qc = run(1.5)
r.set_wrenches({})
p3, _ = run(1.5)
try:
    r.set_wrenches({"no_such_link": (np.zeros(3), np.zeros(3))}); unknown = False
except KeyError:
    unknown = True
print("PUSH " + json.dumps({"dz": (p1 - p0)[2], "turn": float(np.degrees(qc - qa)[5]),
      "back": float(np.linalg.norm(p3 - p0)), "unknown": unknown}), flush=True)
sys.stdout.flush(); os._exit(0)
"""


def test_isaac_disturbance():
    """The disturb task's force in Isaac (the tensor API, applied again every step): 30 N down on the wrist sinks tool0
    about as much as in MuJoCo (12 mm); 3 N m about z turns wrist 3 (MuJoCo -1.7°); released, the arm comes back."""
    import importlib.util
    import json
    import os
    import subprocess
    import sys

    if importlib.util.find_spec("isaacsim") is None or importlib.util.find_spec("pinocchio") is None:
        pytest.skip("Isaac Sim and Pinocchio")
    src = str(Path(__file__).resolve().parents[1] / "src")
    env = {**os.environ, "OMNI_KIT_ACCEPT_EULA": "YES",
           "PYTHONPATH": os.pathsep.join([src, os.environ.get("PYTHONPATH", "")])}
    r = subprocess.run([sys.executable, "-c", ISAAC_PUSH, str(EXAMPLE)], env=env, capture_output=True, text=True,
                       timeout=900, cwd=src)
    line = next((x for x in r.stdout.splitlines() if x.startswith("PUSH ")), None)
    assert line, r.stdout[-2000:] + r.stderr[-2000:]
    out = json.loads(line[5:])
    assert -0.016 < out["dz"] < -0.009, out
    assert -2.0 < out["turn"] < -1.4, out  # as MuJoCo: -1.72°
    assert out["back"] < 1e-4 and out["unknown"], out


def test_a_restarted_runner_is_not_driven_back_to_the_old_pose():
    """The runner stopped, the arm moved 1 rad, the runner started again (its clock from 0): the controller goes on from where the arm is,
    at once. It used to wait until the new clock passed the old one, then command the old pose in one step."""
    from robotnode.control import ControllerNode
    from robotnode.link import Bus
    from robotnode.runner import Runner

    cfg = load(EXAMPLES / "robots" / "ur5e_teleop.yaml")
    n = len(cfg.robot.joints)

    class Drive:   # goes where it is told, at once
        names, dt = cfg.robot.joints, 0.004

        def __init__(self, q):
            self.q, self.t, self.kp, self.kd, self.cmd = np.array(q, float), 0.0, np.full(n, 5.0), np.full(n, 0.3), None

        def state(self):
            return self.t, self.q.copy(), np.zeros(n), np.zeros(n)

        def apply(self, q, *rest):
            self.cmd = np.array(q, float)

        def step(self):
            self.t += self.dt

    bus, quiet = Bus(), lambda *a: None
    cfg.runner.command_timeout = 5.0
    node = ControllerNode(cfg, bus=bus, log=quiet)
    q0 = np.asarray(cfg.robot.initial, float)
    robot = Drive(q0)
    run = Runner(cfg, robot, bus=bus, log=quiet)
    for _ in range(300):
        run.tick()
        node.poll()
    q1 = q0.copy()
    q1[1] += 1.0
    robot = Drive(q1)
    run, steps, far = Runner(cfg, robot, bus=bus, log=quiet), node.steps, 0.0
    for _ in range(600):   # past the old clock
        run.tick()
        node.poll()
        far = max(far, float(np.max(np.abs(robot.cmd - q1))))
    assert far < 1e-6 and node.steps > steps + 250


def test_a_malformed_request_ends_neither_the_controller_nor_the_runner():
    from robotnode.control.task import task_from
    from robotnode.control.teleop import Teleop
    from robotnode.link import Bus
    from robotnode.runner import Runner, make_robot
    from robotnode.tasks import TaskClient

    pytest.importorskip("mujoco")
    cfg = load(EXAMPLES / "robots" / "ur5e_teleop.yaml")
    cfg.runner.speed = 0.0
    bus, said = Bus(), []
    run = Runner(cfg, make_robot(cfg, said.append), bus=bus, log=said.append)
    c = TaskClient(cfg, bus=bus)
    c.start("disturb", force=[0, 0, 1], update="abc")
    c.start("disturb", force=[0, 0, 1], duration=[1, 2])
    c.start("disturb", force=[0, 0, 1], ramp="x")
    c.start("reset", q={"a": 1})
    for _ in range(5):
        run.tick()
    assert sum("refused" in str(x) for x in said) == 4 and not run.disturb
    # a replay: its waypoints as numbers that make sense, inside the arm's ranges and speeds
    n = len(cfg.robot.joints)
    q0 = np.zeros(n)
    pts = [(k * 0.1, q0 + 0.01 * k, np.full(n, np.nan), np.full(n, np.nan)) for k in range(5)]
    for meta in ({"initial": [float("nan")] * n}, {"kd": -5}, {"kp": float("nan")}):
        with pytest.raises(ValueError):
            task_from(1, meta, pts, n)
    ctrl = Teleop(cfg, bus=Bus(), log=lambda *a: None)
    kin = ctrl.kin(ctrl.tip)
    ctrl._check_replay(task_from(1, {}, pts, n), kin)
    for bad, meta in (([(p[0], p[1] + 7.0, *p[2:]) for p in pts], {}), ([(p[0], p[1] * 100, *p[2:]) for p in pts], {}), (pts, {"initial": [0.5] * n})):
        with pytest.raises(ValueError):
            ctrl._check_replay(task_from(1, meta, bad, n), kin)


def test_a_belt_speed_that_is_no_number_is_refused():
    pytest.importorskip("mujoco")
    from robotnode.flow.line import LineNode
    from robotnode.link import Bus
    from robotnode.project import load_project

    node = LineNode(load_project(EXAMPLES / "conveyor_line"), bus=Bus(), log=lambda *a: None)
    try:
        belt = next(u.id for u in node.flow.order if "belt" in u.motors)
        for key in ("speed", "catch_up"):
            with pytest.raises(ValueError, match="finite"):
                node.flow.command({"element": belt, key: float("nan")})
        assert np.isfinite(node.flow.units[belt].motors["belt"].set)
    finally:
        node.close()


def test_a_second_ctrl_c_does_not_cut_the_disabling_of_the_motors_short():
    """HardwareRobot.close(), on motors that take a moment to disable: Ctrl-C pressed again meanwhile left the rest enabled, and the
    close() at exit did nothing more."""
    import os
    import signal

    from robotnode.runner.hardware import HardwareRobot

    if not hasattr(signal, "SIGHUP"):
        pytest.skip("POSIX signals")

    class Driver:
        on = {0, 1, 2, 3}

        def disable(self, m):
            os.kill(os.getpid(), signal.SIGINT)
            self.on.discard(m)

    r = HardwareRobot.__new__(HardwareRobot)
    r.log, r.drv, r.motor, r._closed, r._signals = lambda *a: None, Driver(), [0, 1, 2, 3], False, {}
    before = signal.getsignal(signal.SIGINT), signal.getsignal(signal.SIGTERM)
    r._catch_signals()
    r.close()
    assert not r.drv.on and (signal.getsignal(signal.SIGINT), signal.getsignal(signal.SIGTERM)) == before
