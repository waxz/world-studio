"""The hardware runner (robotnode/runner/hardware.py) on motor-driver's fake Damiao adapter (a pseudo-terminal with
rigid rotors behind it, python/tests/fake_damiao.py): the real motorlab driver and its serial code, no motors."""

from __future__ import annotations

import sys
import time
from pathlib import Path

import numpy as np
import pytest

from robotnode.config import load
from robotnode.link import Bus, ControllerSide

REPO = Path("~/dev/motor-driver").expanduser()
EXAMPLE = Path(__file__).resolve().parents[1] / "examples" / "robots" / "ur5e_reach.yaml"


@pytest.fixture
def fake():
    from robotnode.runner.hardware import import_motorlab

    try:
        import_motorlab()
    except ImportError as e:
        pytest.skip(str(e))
    if not (REPO / "python/tests/fake_damiao.py").exists():
        pytest.skip("no motor-driver repo (its fake Damiao adapter)")
    sys.path.insert(0, str(REPO / "python/tests"))
    try:
        from fake_damiao import FakeDamiao
    finally:
        sys.path.pop(0)
    with FakeDamiao({i: ("DM4310", 0x10 + i) for i in range(1, 7)}) as f:
        yield f


def _cfg(fake, **hw):
    cfg = load(EXAMPLE)
    cfg.runner.kind, cfg.runner.dt = "hardware", 0.004
    cfg.runner.hardware = {"driver": {"driver": "damiao", "port": fake.port, "baud": 921600,
                                      "motors": [{"name": f"J{i}", "type": "DM4310", "id": i, "master": 0x10 + i}
                                                 for i in range(1, 7)]},
                           "kp": 5.0, "kd": 0.3, "max_torque": 8.0, **hw}
    return cfg


def _loop(runner, seconds, each=None):
    end = time.monotonic() + seconds
    while time.monotonic() < end:
        if each is not None:
            each()
        runner.tick()
        time.sleep(runner.robot.dt)


def test_holds_follows_and_disables(fake):
    """Enabled and holding at the start, each motor's watchdog set; a command on the link moves a joint there; close
    disables every motor."""
    from robotnode.runner import Runner, make_robot

    cfg, logs = _cfg(fake), []
    bus = Bus()
    robot = make_robot(cfg, log=logs.append)
    try:
        assert all(m.enabled and m.mode == 1 for m in fake.motors.values())   # MIT mode
        assert all(m.regs.get(9) == 10000 for m in fake.motors.values())       # 0.5 s in 50 us units
        runner = Runner(cfg, robot, bus=bus, log=logs.append)
        _loop(runner, 0.3)
        t, q, dq, tau = robot.state()
        assert t > 0.25 and np.max(np.abs(q)) < 0.02
        ctrl = ControllerSide(cfg, bus)
        target = np.array([0.3, -0.2, 0, 0, 0, 0])
        _loop(runner, 1.5, lambda: ctrl.command(0.0, q=target))
        st = ctrl.state()
        assert st is not None and np.allclose(st.q, target, atol=0.03), st.q
        assert np.allclose([fake.motors[1].q, fake.motors[2].q], [0.3, -0.2], atol=0.03)
        assert robot.stopped is None
    finally:
        robot.close()
    assert not any(m.enabled for m in fake.motors.values())
    assert any("every motor disabled" in str(x) for x in logs)


def test_sign_offset_and_joint_map(fake):
    """joint = sign x motor + offset; joints mapped to motors by name."""
    from robotnode.runner.hardware import HardwareRobot

    names = load(EXAMPLE).robot.joints
    jm = dict(zip(names, ["J6", "J5", "J4", "J3", "J2", "J1"]))
    r = HardwareRobot(_cfg(fake, joints=jm, sign=[-1, 1, 1, 1, 1, 1], offset={names[0]: 0.5}), log=lambda *a: None)
    try:
        assert r.motor_names[0] == "J6"
        q0 = r.state()[1]
        assert q0[0] == pytest.approx(0.5, abs=0.01)
        r.apply(np.array([0.7, 0, 0, 0, 0, 0]) + 0 * q0, np.zeros(6), np.zeros(6), r.kp, r.kd)
        end = time.monotonic() + 1.5
        while time.monotonic() < end:
            r.step()
            time.sleep(r.dt)
        assert r.state()[1][0] == pytest.approx(0.7, abs=0.03)
        assert fake.motors[6].q == pytest.approx(-0.2, abs=0.03)   # motor = (joint - offset) x sign
    finally:
        r.close()


def test_refuses_outside_range_and_bad_maps(fake):
    from robotnode.runner.hardware import HardwareRobot

    names = load(EXAMPLE).robot.joints
    with pytest.raises(RuntimeError, match="outside its range"):
        HardwareRobot(_cfg(fake, range={names[0]: [0.5, 1.0]}), log=lambda *a: None)
    assert not any(m.enabled for m in fake.motors.values())   # disabled again
    with pytest.raises(ValueError, match="joints"):
        HardwareRobot(_cfg(fake, joints={names[0]: "J1"}), log=lambda *a: None)
    with pytest.raises(ValueError, match="unknown"):
        HardwareRobot(_cfg(fake, gains=1), log=lambda *a: None)


def test_hard_stop_disables_every_motor(fake):
    """A joint far too fast (the guard's hard_factor x max_velocity): every motor disabled, the state still read."""
    from robotnode.runner.hardware import HardwareRobot

    logs = []
    r = HardwareRobot(_cfg(fake, max_velocity=0.5), log=logs.append)
    try:
        q = r.state()[1]
        r.apply(q, np.zeros(6), np.zeros(6), r.kp, r.kd)
        r.step()
        fake.motors[3].dq = 5.0   # knocked: 10x its max speed
        for _ in range(5):
            r.step()
            time.sleep(r.dt)
        assert r.stopped and r.stopped.startswith(r.names[2])   # J3: the third joint
        assert not any(m.enabled for m in fake.motors.values())
        assert any("HARD STOP" in str(x) for x in logs)
        r.step()   # stopped: it reads on
        assert np.isfinite(r.state()[1]).all()
    finally:
        r.close()


def test_cell_leaves_a_hardware_robot_standalone():
    """robotnode cell: a robot on real motors is not simulated in the cell by default; it runs standalone (hardware)."""
    from robotnode import cell
    from robotnode.project import load_project

    project = load_project(Path(__file__).resolve().parents[1] / "examples" / "two_arm_cell")
    cfgs = project.configs()
    cfgs[1].runner.kind = "hardware"
    project.configs = lambda: cfgs
    project.cell = {"line": True}
    p = cell.plan(project)
    assert p["cell"] == [cfgs[0].robot.name] and p["standalone"] == {cfgs[1].robot.name: "hardware"}


def test_a_stalled_loop_trips_the_motors_watchdog(fake):
    """The loop stops commanding (a freeze): each motor disables itself after motor_timeout; the next step sees it and
    stops hard, saying why."""
    from robotnode.runner.hardware import HardwareRobot

    logs = []
    r = HardwareRobot(_cfg(fake, motor_timeout=0.3), log=logs.append)
    try:
        q = r.state()[1]
        r.apply(q, np.zeros(6), np.zeros(6), r.kp, r.kd)
        r.step()
        time.sleep(0.5)
        assert not any(m.enabled for m in fake.motors.values())
        r.step()
        assert r.stopped and "watchdog" in r.stopped
    finally:
        r.close()
    with pytest.raises(ValueError, match="motor_timeout"):
        HardwareRobot(_cfg(fake, motor_timeout=0.05), log=lambda *a: None)


def _runner_process(fake, tmp_path):
    """robotnode runner on the fake adapter, in a process of its own: (process, its output lines so far)."""
    import os
    import subprocess
    import threading

    import yaml

    root = Path(__file__).resolve().parents[2]
    d = yaml.safe_load(EXAMPLE.read_text())
    d["robot"]["urdf"] = str((EXAMPLE.parent / d["robot"]["urdf"]).resolve())
    if isinstance(d["runner"].get("actuator"), str):
        d["runner"]["actuator"] = str((EXAMPLE.parent / d["runner"]["actuator"]).resolve())
    d["runner"].update(kind="hardware", dt=0.004, hardware=_cfg(fake).runner.hardware)
    (tmp_path / "hw.yaml").write_text(yaml.safe_dump(d))
    env = dict(os.environ, STUDIO_LINK_NS=f"hwtest{os.getpid()}", PYTHONUNBUFFERED="1",
               PYTHONPATH=os.pathsep.join([str(root / "robotnode/src"), str(root / "linkmsg/src"), *sys.path]))
    p = subprocess.Popen([sys.executable, "-m", "robotnode", "runner", str(tmp_path / "hw.yaml")], env=env,
                         stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)
    lines = []
    threading.Thread(target=lambda: lines.extend(iter(p.stdout.readline, "")), daemon=True).start()
    end = time.monotonic() + 20
    while not any("[runner]" in x and "hardware" in x for x in lines):
        assert p.poll() is None and time.monotonic() < end, "".join(lines)
        time.sleep(0.05)
    time.sleep(0.5)
    assert all(m.enabled for m in fake.motors.values())
    return p, lines


def _clean_link():
    import os

    for f in Path("/dev/shm").glob(f"*hwtest{os.getpid()}*"):
        f.unlink()


def test_sigterm_disables_every_motor(fake, tmp_path):
    import signal

    p, lines = _runner_process(fake, tmp_path)
    try:
        p.send_signal(signal.SIGTERM)
        assert p.wait(10) == 0
        assert not any(m.enabled for m in fake.motors.values())
        assert any("every motor disabled" in x for x in lines)
    finally:
        p.kill()
        _clean_link()


def test_sigkill_leaves_it_to_the_motors_watchdog(fake, tmp_path):
    """SIGKILL cannot be caught: nothing disables the motors but their own watchdog, motor_timeout (0.5 s) later."""
    p, lines = _runner_process(fake, tmp_path)
    try:
        p.kill()
        p.wait(10)
        t0 = time.monotonic()
        while any(m.enabled for m in fake.motors.values()) and time.monotonic() - t0 < 2.0:
            time.sleep(0.01)
        assert not any(m.enabled for m in fake.motors.values())
        assert time.monotonic() - t0 < 0.8
        assert all(m.comm_lost for m in fake.motors.values())
    finally:
        _clean_link()
