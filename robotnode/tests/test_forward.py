"""A forward task (control/forward.py): your own joint commands, checked by the controller and passed on to the
runner. MuJoCo, the in-process bus, JointStream as the client."""

import time
from pathlib import Path

import numpy as np
import pytest

from robotnode.config import load

EXAMPLES = Path(__file__).resolve().parents[1] / "examples"


@pytest.fixture
def cell():
    pytest.importorskip("mujoco")
    from robotnode.control import ControllerNode
    from robotnode.link import Bus
    from robotnode.runner import Runner, make_robot

    cfg = load(EXAMPLES / "robots" / "ur5e_teleop.yaml")
    cfg.runner.speed = 0.0
    cfg.controller.max_speed = 1.0
    cfg.world.objects = []
    logs = []
    bus = Bus()
    runner = Runner(cfg, make_robot(cfg, logs.append), bus=bus, log=logs.append)
    node = ControllerNode(cfg, bus=bus, log=logs.append)
    runner.run(duration=0.05, poll=node.poll)
    return cfg, bus, runner, node, logs


def _run(runner, node, seconds, send=None):
    """The robot's time in small slices, the stream sending before each (a program at its own rate)."""
    for _ in range(max(1, round(seconds / 0.01))):
        if send is not None:
            send()
        runner.run(duration=0.01, poll=node.poll)


def test_forward_follows_guards_and_stops(cell):
    from robotnode.link import JointStream

    cfg, bus, runner, node, logs = cell
    q0 = np.asarray(cfg.robot.initial, float)
    s = JointStream(cfg, bus=bus, timeout=0.5)
    _run(runner, node, 0.05)
    assert node.ctrl.control["kind"] == "forward"
    board = node.ctrl.board.tasks[s.tid]
    assert board["phase"] == "wait"  # no frame yet: held

    # followed: a small step, sent every slice
    q1 = q0 + [0.05, 0, 0, 0, 0, 0]
    _run(runner, node, 0.6, lambda: s.send(q1))
    np.testing.assert_allclose(runner.robot.state()[1], q1, atol=3e-3)
    assert board["phase"] == "move"

    # a jump of 1 rad: rate-limited to max_speed (1 rad/s): 0.1 s later the command is 0.1 rad on
    q2 = q1 + [1.0, 0, 0, 0, 0, 0]
    _run(runner, node, 0.1, lambda: s.send(q2))
    moved = node.ctrl.q[0] - q1[0]
    assert 0.07 < moved <= 0.1 + 1e-6, moved
    assert "rate-limited" in node.ctrl.forward.message()

    # outside the range: clipped (elbow +-pi)
    q3 = q1.copy()
    q3[2] = 4.0
    _run(runner, node, 0.2, lambda: s.send(q3))
    assert node.ctrl.q[2] <= np.pi + 1e-9
    assert "clipped to the range: elbow_joint" in node.ctrl.forward.message()

    # a frame without every angle: refused
    bad = q1.copy()
    bad[1] = np.nan
    s.send(bad)
    _run(runner, node, 0.02)
    assert node.ctrl.forward.refused == 1

    # the stream stops: held where the last command left it
    time.sleep(0.6)
    held = node.ctrl.q.copy()
    _run(runner, node, 0.2)
    np.testing.assert_allclose(node.ctrl.q, held)
    assert board["phase"] == "wait"

    # stopped: the task ends, the arm rests
    tid = s.tid
    s.stop()
    _run(runner, node, 0.3)
    assert node.ctrl.control is None and node.ctrl.board.tasks[tid]["state"] == "stopped"


def test_forward_params_are_checked(cell):
    from robotnode.link import JointStream

    cfg, bus, runner, node, logs = cell
    s = JointStream(cfg, bus=bus, timeout=0)
    _run(runner, node, 0.03)
    assert node.ctrl.board.tasks[s.tid]["state"] == "error" and "timeout" in node.ctrl.board.tasks[s.tid]["message"]
    assert node.ctrl.control is None and node.ctrl.forward is None  # nothing taken over


def test_cli_names():
    """The explicit commands parse; the old names map to them."""
    from robotnode.cli import OLD_NAMES, _parser

    a = _parser().parse_args(["runner", "x.yaml", "--backend", "hardware"])
    assert (a.command, a.backend) == ("runner", "hardware")
    a = _parser().parse_args(["selftest", "x.yaml", "--runner", "isaac"])   # the old flag
    assert a.backend == "isaac"
    a = _parser().parse_args(["target", "x.yaml", "0.4", "0.1", "0.4", "--path", "line"])
    assert a.pose == [0.4, 0.1, 0.4] and a.path == "line"
    assert _parser().parse_args(["target", "x.yaml", "--target", "0.4", "0.1", "0.4"]).target == [0.4, 0.1, 0.4]
    a = _parser().parse_args(["stream", "x.yaml", "--csv", "j.csv"])
    assert a.timeout == 0.1 and a.rate == 250.0
    with pytest.raises(SystemExit):
        _parser().parse_args(["selftest", "x.yaml", "--backend", "hardware"])  # the selftest never drives motors
    assert OLD_NAMES == {"sim": "runner", "control": "controller", "local": "selftest"}
