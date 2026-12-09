"""What a record task keeps (channels), the robot's sensors (MuJoCo, link.sensors), replay designs kept in the config."""

from pathlib import Path

import numpy as np
import pytest

from robotnode.config import load

EXAMPLES = Path(__file__).resolve().parents[1] / "examples"


def test_record_channels_and_sensors():
    """A record task keeping position, torque, target and sensors (not velocity, not the command): the RecordSample's
    left-out fields NaN; RecordSignals with the joints' goal and the flange's F/T, which reads the 30 N pushed on the
    tool while the push lasts."""
    pytest.importorskip("mujoco")
    from linkmsg import RecordSample, RecordSignals

    from robotnode.control import ControllerNode
    from robotnode.link import Bus, _reader
    from robotnode.runner import Runner, make_robot
    from robotnode.tasks import TaskClient

    cfg = load(EXAMPLES / "robots" / "ur5e_teleop.yaml")
    cfg.controller.record_dir, cfg.runner.speed = "", 0.0
    assert [s.name for s in cfg.sensors] == ["wrist_ft", "tool_imu"] and len(cfg.sensor_channels()) == 12
    quiet = lambda *a: None  # noqa: E731
    bus = Bus()
    runner = Runner(cfg, make_robot(cfg, quiet), bus=bus, log=quiet)
    node = ControllerNode(cfg, bus=bus, log=quiet)
    rs, rg = _reader(cfg.link.record, RecordSample, bus), _reader(cfg.link.record + "_signals", RecordSignals, bus)
    c = TaskClient(cfg, bus)
    runner.run(0.3, poll=node.poll)
    c.start("record", duration=1.0, channels=["position", "torque", "target", "sensors"])
    c.start("disturb", link="tool0", force=[0, 0, -30], duration=0.5, ramp=0.05)
    runner.run(1.2, poll=node.poll)
    S, G = rs.read(), rg.read()
    assert len(S) == len(G) == 251
    last = S[-1]
    assert np.all(np.isfinite(last["q"])) and np.all(np.isfinite(last["tau"]))
    assert np.all(np.isnan(last["dq"])) and np.all(np.isnan(last["q_cmd"]))
    names = list(G[0].layout.names)
    V = np.array([np.asarray(g["values"]).ravel() for g in G])
    assert np.all(np.isfinite(V[:, [names.index(f"goal.{j}") for j in cfg.robot.joints]]))
    F = np.linalg.norm(V[:, [names.index(f"wrist_ft.f{a}") for a in "xyz"]], axis=1)
    assert np.all(np.isfinite(F)) and F[75] == pytest.approx(30.0, abs=0.5) and F[-1] < 0.5
    with pytest.raises(ValueError, match="channels"):
        from robotnode.control.task import channels_from

        channels_from(["position", "colour"])


def test_replay_design_kept_in_the_config(tmp_path):
    """A design saved by name into a config (the rest of the file kept), read back, generated the same way."""
    from robotnode.replay import design_from, generate, save_design

    f = tmp_path / "ur5e.yaml"
    text = (EXAMPLES / "robots" / "ur5e_teleop.yaml").read_text()
    text = text.replace("../../examples/robots", str(EXAMPLES.parents[1] / "examples" / "robots"))
    text = text.replace("ur5e_actuator.yaml", str(EXAMPLES / "robots" / "ur5e_actuator.yaml"))
    f.write_text(text)
    cfg = load(f)
    t0, q0, _ = generate(design_from(cfg, "wave_wrists"), list(cfg.robot.joints))
    d = {"duration": 2.0, "rate": 50, "initial": np.zeros(6), "joints": {"elbow_joint": {"kind": "sine", "amp": 0.1, "freq": 0.5}}}
    reps = save_design(f, "sine_e", d)
    assert set(reps) == {"wave_wrists", "sine_e"} and "# The UR5e's tasks" in f.read_text()
    cfg2 = load(f)
    t, q, ini = generate(design_from(cfg2, "sine_e"), list(cfg2.robot.joints))
    assert q.shape == (101, 6) and np.max(q[:, 2]) == pytest.approx(0.1, abs=1e-6)
    t1, q1, _ = generate(design_from(cfg2, "wave_wrists"), list(cfg2.robot.joints))
    np.testing.assert_allclose(q1, q0)  # the other design untouched
    save_design(f, "sine_e", None)
    assert set(load(f).replays) == {"wave_wrists"}
    with pytest.raises(KeyError):
        design_from(load(f), "sine_e")
    # a design naming a CSV file beside the config
    (tmp_path / "wave.csv").write_text("t," + ",".join(cfg.robot.joints) + "\n0,0,0,0,0,0,0\n1,0,0,10,0,0,0\n")
    t, q, _ = generate({"csv": "wave.csv", "degrees": True}, list(cfg.robot.joints), base=tmp_path)
    assert q[-1, 2] == pytest.approx(np.radians(10))
