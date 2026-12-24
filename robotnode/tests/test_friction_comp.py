"""controller.friction_comp: the drives' friction fed forward and an integrator at rest, so the tool comes back to a pose within
0.1 mm (PAROL6's stated repeatability) instead of stopping anywhere in the friction / kp dead band."""
from pathlib import Path

import numpy as np
import pytest

from robotnode.config import load
from test_plugins_tasks import _sim

EXAMPLES = Path(__file__).resolve().parents[2] / "examples"


def _returns(name, comp, n=4):
    """The tool's distances (m) from one pose, sent back there n times, each from a pose 60 mm away."""
    from robotnode.tasks import TaskClient

    cfg = load(EXAMPLES / name)
    cfg.controller.kind = "teleop"
    cfg.controller.friction_comp = comp
    bus, runner, node = _sim(cfg)
    client = TaskClient(cfg, bus)
    kin = node.ctrl.kin(node.ctrl.tip)
    runner.run(duration=1.0, poll=node.poll)
    client.start("teleop")
    runner.run(duration=0.5, poll=node.poll)
    p0, R0 = kin.tip_pose(runner.robot.state()[1])
    out = []
    for d in ([1, 0, 0], [0, 1, 0], [0, 0, 1], [-1, -1, 0])[:n]:
        d = np.asarray(d, float)
        assert node.ctrl.set_target(p0 + 0.06 * d / np.linalg.norm(d), R0)
        runner.run(duration=2.0, poll=node.poll)
        node.ctrl.set_target(p0, R0)
        runner.run(duration=2.5, poll=node.poll)
        out.append(np.linalg.norm(kin.tip_pose(runner.robot.state()[1])[0] - p0))
    return np.array(out)


@pytest.mark.parametrize("name, bound", [("parol6_pd/parol6_pd.yaml", 1e-4), ("rebot_b601_rs/rebot_b601_rs_mit.yaml", 1.5e-4)])
def test_the_tool_comes_back_within_a_tenth_of_a_millimetre(name, bound):
    pytest.importorskip("mujoco")
    with_comp = _returns(name, True)
    assert with_comp.max() < bound, with_comp   # (the reBot: 0.08 mm ISO repeatability, 0.1 mm from the target)
    if name.startswith("parol6"):   # without it the friction holds the tool short, by a millimetre and more
        assert _returns(name, False, 2).max() > 3 * with_comp.max()


def test_the_push_test_gives_what_the_springs_predict():
    """robotnode.push_test: under a push the tool gives what the springs predict (impedance F / K, position J kp^-1 J^T F), comes back
    when let go; a free arm keeps moving; a PD drive refuses the impedance modes and says so."""
    pytest.importorskip("mujoco")
    from robotnode.push_test import push_test

    r = push_test(load(EXAMPLES / "rebot_b601_rs" / "rebot_b601_rs_mit.yaml"), force=8.0, direction=(1, 0, 0), push=1.5, after=1.5)
    imp, pos, free = (r["modes"][m]["summary"] for m in ("impedance", "position", "free"))
    assert abs(imp["give_mm"] - imp["predicted_mm"]) < 0.05 * imp["predicted_mm"]   # 8 N / 300 N/m = 26.7 mm
    assert abs(pos["give_mm"] - pos["predicted_mm"]) < 0.15 * pos["predicted_mm"]
    assert abs(imp["left_after_mm"]) < 0.5 and abs(pos["left_after_mm"]) < 0.5
    assert free["moved"] and free["give_mm"] > 10 * imp["give_mm"]
    pd = push_test(load(EXAMPLES / "parol6_pd" / "parol6_pd.yaml"), force=5.0, modes=("position", "impedance"), push=0.5, after=0.5)
    assert "PD drive" in pd["modes"]["impedance"]["refused"] and pd["modes"]["position"]["summary"]["give_mm"] > 0


def test_disturb_profiles():
    """runner.base.disturb_gain: step and S-curve ramp to 1 and back; the S-curve eases (no jump in its rate); a sine swings +-1 and the
    0-to-F sine stays at or above 0; all end at 0."""
    from robotnode.runner.base import disturb_gain

    t = np.linspace(0, 2, 2001)
    g = {p: np.array([disturb_gain(p, e, 2.0, 0.2, 2.0) for e in t]) for p in ("step", "smooth", "sine", "sine_pos")}
    for p in ("step", "smooth"):
        assert g[p][0] == 0 and abs(g[p][1000] - 1) < 1e-12 and g[p][-1] == 0
    assert np.max(np.abs(np.diff(g["smooth"][:250], 2))) < np.max(np.abs(np.diff(g["step"][:250], 2)))   # no kink at the ramp's ends
    assert g["sine"].min() < -0.99 and g["sine"].max() > 0.99 and abs(g["sine"][-1]) < 1e-9
    assert g["sine_pos"].min() >= 0 and g["sine_pos"].max() > 0.99 and g["sine_pos"][-1] == 0


def test_the_push_test_takes_a_sine_and_records_the_motion():
    """push_test with a sine push: the tool swings about where it stood (the mean give near 0, a swing of about F / K); q and the tool's
    place recorded every step (the 3D playback)."""
    pytest.importorskip("mujoco")
    from robotnode.push_test import push_test

    r = push_test(load(EXAMPLES / "rebot_b601_rs" / "rebot_b601_rs_mit.yaml"), force=6.0, direction=(1, 0, 0), modes=("impedance",),
                  push=2.0, after=0.5, profile="sine", freq=1.0, ramp=0.2)
    m = r["modes"]["impedance"]
    assert len(m["q"]) == len(r["t"]) == len(m["tool_xyz"]) and len(m["q"][0]) == len(r["joints"])
    s = m["summary"]
    assert abs(s["give_mm"]) < 0.3 * s["swing_mm"] and 10 < s["swing_mm"] < 30   # 6 N / 300 N/m = 20 mm, less the damping's share at 1 Hz
    with pytest.raises(ValueError, match="profile"):
        push_test(load(EXAMPLES / "rebot_b601_rs" / "rebot_b601_rs_mit.yaml"), profile="square")


def test_the_benchmark_runs_a_test_the_same_twice():
    """robotnode.benchmark: a bench's metrics carry a unit and which way is better; fixed seeds: the same config, the same numbers;
    the fingerprint has the settings that decide them."""
    pytest.importorskip("mujoco")
    from robotnode.benchmark import run

    cfg = load(EXAMPLES / "rebot_b601_rs" / "rebot_b601_rs_mit.yaml")
    a, b = run(cfg, "ik"), run(cfg, "ik")
    assert a["metrics"]["closed_found"]["value"] == b["metrics"]["closed_found"]["value"] == 50
    assert a["metrics"]["gap_mm"]["better"] == "lower" and a["metrics"]["gap_mm"]["value"] < 0.1
    t = run(cfg, "tracking")
    # the benchmark's conditions (an unknown 0.1 kg at the tool, 14-bit encoders): a millimetre or two, not the ideal model's nanometres
    assert 0.3 < t["metrics"]["line_steady_mm"]["value"] < 5 and "controller.friction_comp" in t["fingerprint"]
    assert t["conditions"] == {"payload_kg": 0.1, "delay": 0.001, "noise": 1e-4, "noise_dq": 0.01, "encoder_bits": 14}
    with pytest.raises(ValueError, match="bench"):
        run(cfg, "nope")


def test_the_benchmarks_imperfections_keep_the_arm_where_it_stood():
    """benchmark.imperfect: the tool's unknown mass changes the model, and MuJoCo's mj_setConst puts the arm at its zero pose on the way:
    the arm stays where it stood and still moves; an ideal arm sags under the unknown mass by what its gains allow, and the controller sees
    rounded angles while true_state keeps the true ones."""
    pytest.importorskip("mujoco")
    import numpy as np

    from robotnode.benchmark import _sim

    cfg = load(EXAMPLES / "rebot_b601_rs" / "rebot_b601_rs.yaml")
    runner, node = _sim(cfg)
    ctrl = node.ctrl
    kin = ctrl.kin(ctrl.tip)
    q_true = runner.robot.true_state()[1]
    assert np.abs(q_true - np.asarray(cfg.robot.initial, float)).max() < 0.05        # not thrown to the zero pose
    t, q, dq, tau = runner.robot.state()
    q_seen = runner._reading(t, q, dq, tau)[1]                                   # what the controller is sent: rounded, noisy
    step = 2 * np.pi / 2 ** 14
    assert np.allclose(q_seen / step, np.round(q_seen / step)) and 0 < np.abs(q_seen - q_true).max() < 3 * step
    p0, R0 = kin.tip_pose(q_true)
    assert ctrl.set_target(p0 + [0, 0, 0.05], R0)
    runner.run(duration=2.5, poll=node.poll)
    moved = kin.tip_pose(runner.robot.true_state()[1])[0] - p0
    assert 0.04 < moved[2] < 0.06 and 0.0003 < np.linalg.norm(moved - [0, 0, 0.05]) < 0.005   # there, short by the unknown mass's sag


def test_the_sensor_model_reads_late_noisy_and_rounded():
    """runner.sensor (runner/sensor.py): the controller's reading is the newest one at least `delay` old, with seeded noise, rounded to the
    encoder's count; the config refuses a wrong one; a runner publishes the reading, the physics keeps the true state."""
    import numpy as np

    from robotnode.runner.sensor import SensorModel, describe, parse

    s = SensorModel({"delay": 0.004})
    for k in range(10):                      # a ramp: q = t, one reading every 2 ms
        t = 0.002 * k
        s.push(t, [t], [1.0], [0.0])
    assert s.read(0.018, [0.018], [1.0], [0.0])[1][0] == pytest.approx(0.014)   # 4 ms late
    h = SensorModel({"delay": 0.0005})                                               # less than a step: interpolated, not a whole step
    for k in range(10):
        h.push(0.002 * k, [0.002 * k], [1.0], [0.0])
    assert h.read(0.018, [0.018], [1.0], [0.0])[1][0] == pytest.approx(0.0175)
    e = SensorModel({"encoder_bits": 10, "noise": 0.01, "seed": 3})
    a = [e.read(0, [0.3], [0], [0])[1][0] for _ in range(200)]
    step = 2 * np.pi / 1024
    assert np.allclose(np.array(a) / step, np.round(np.array(a) / step)) and 0.005 < np.std(a) < 0.015
    b = SensorModel({"encoder_bits": 10, "noise": 0.01, "seed": 3})
    assert [b.read(0, [0.3], [0], [0])[1][0] for _ in range(200)] == a        # seeded: the same noise
    assert describe(parse({"delay": 0.002, "encoder_bits": 14})) == "2 ms late, 14-bit encoders"
    for bad, msg in (({"lag": 1}, "unknown lag"), ({"delay": -1}, "0 or more"), ({"encoder_bits": 2.5}, "whole number"), ({"delay": 2}, "at most")):
        with pytest.raises(ValueError, match=msg):
            parse(bad)

    pytest.importorskip("mujoco")
    import copy

    from robotnode.link import Bus
    from robotnode.runner import Runner, make_robot

    cfg = copy.deepcopy(load(EXAMPLES / "rebot_b601_rs" / "rebot_b601_rs.yaml"))
    cfg.runner.sensor = parse({"delay": 0.01, "encoder_bits": 12})
    cfg.runner.speed = 0.0
    seen = []
    runner = Runner(cfg, make_robot(cfg, lambda *a: None), bus=Bus(), log=lambda *a: None)
    runner.side.publish = lambda t, q, dq, tau: seen.append(np.array(q))
    runner.run(duration=0.05)
    true = runner.robot.state()[1]
    step = 2 * np.pi / 4096
    assert np.allclose(seen[-1] / step, np.round(seen[-1] / step)) and not np.allclose(seen[-1], true, atol=1e-9)


def test_a_stepper_holds_by_its_detent_not_by_a_gain():
    """actuator kind stepper: the joint's stiffness is torque x 50 pole pairs x ratio (not the controller's gains), the target rounded to
    the microstep, no feed-forward torque; under the benchmark's conditions the PAROL6 on its steppers comes back far tighter than as a
    servo (the real arm's 0.1 mm), and a push barely moves it."""
    pytest.importorskip("mujoco")
    import numpy as np

    from robotnode.actuator import ActuatorSpec, actuator_arrays
    from robotnode.benchmark import run

    joints = ["a", "b"]
    a = actuator_arrays(ActuatorSpec(kind="stepper", motor_torque=0.5, current=1.0, ratio=[10, 20], efficiency=1.0, microsteps=8),
                        joints, np.ones(2), np.ones(2), EXAMPLES)
    assert np.allclose(a["kp"], [0.5 * 10 * 50 * 10, 0.5 * 20 * 50 * 20]) and np.allclose(a["step"], 2 * np.pi / (1600 * np.array([10, 20])))
    with pytest.raises(ValueError, match="ratio"):
        actuator_arrays(ActuatorSpec(kind="stepper", effort_limit=1.0), joints, np.ones(2), np.ones(2), EXAMPLES)
    cfg = load(EXAMPLES / "parol6_stepper" / "parol6_stepper.yaml")
    rep = run(cfg, "repeatability")["metrics"]
    assert rep["rp_mm"]["value"] < 0.1 and rep["returns"]["value"] >= 10
    push = run(cfg, "push_step")["metrics"]
    assert push["pos_give_mm"]["value"] < 1.0


def test_backlash_and_microstep_error_are_measured_not_simulated():
    """The stepper drive asks only for the microstep (StepperTarget); backlash and microstep_error move where the links are measured
    (GeometryErrors): the error nil at the full steps, at most microstep_error x a full step between them; the link half the play off,
    on the side the torque pushes it to, kept while the torque is small; backlash on any drive kind, microstep_error a stepper's only."""
    import numpy as np

    from robotnode.actuator import ActuatorSpec, StepperTarget, actuator_arrays
    from robotnode.geometry_errors import GeometryErrors, describe

    joints = ["a"]
    spec = dict(kind="stepper", motor_torque=0.5, current=1.0, ratio=10, efficiency=1.0, microsteps=16)
    a = actuator_arrays(ActuatorSpec(**spec), joints, np.ones(1), np.ones(1), EXAMPLES)
    s = StepperTarget(a, 0.002)
    assert s(np.array([0.0123]))[0] == pytest.approx(np.round(0.0123 / a["step"][0]) * a["step"][0])
    assert not GeometryErrors(a).active and describe(a) == ""
    e = GeometryErrors(actuator_arrays(ActuatorSpec(**spec, microstep_error=0.05), joints, np.ones(1), np.ones(1), EXAMPLES))
    full = a["full_step"][0]
    assert e.offset([3 * full], [0.0])[0] == pytest.approx(0.0, abs=1e-12)                 # nil at a full step
    errs = [e.offset([k * a["step"][0]], [0.0])[0] for k in range(64)]
    assert max(map(abs, errs)) == pytest.approx(0.05 * full, rel=0.05)
    b = GeometryErrors(actuator_arrays(ActuatorSpec(**spec, backlash=0.002), joints, np.ones(1), np.ones(1), EXAMPLES))
    b.observe(0.0, [0.1], [0.0], [5.0])                                                    # holding up: the link on the low side
    assert b.apply((0.0, [0.1], [0.0], [5.0]))[1][0] == pytest.approx(0.1 - 0.001)
    b.observe(0.0, [0.1], [0.0], [0.0])                                                    # no torque: it stays there
    assert b.apply((0.0, [0.1], [0.0], [-5.0]))[1][0] == pytest.approx(0.1 - 0.001)       # (measuring does not move it)
    b.observe(0.0, [0.1], [0.0], [-5.0])
    assert b.apply((0.0, [0.1], [0.0], [0.0]))[1][0] == pytest.approx(0.1 + 0.001)
    servo = actuator_arrays(ActuatorSpec(kind="implicit", backlash=0.001), joints, np.ones(1), np.ones(1), EXAMPLES)
    assert GeometryErrors(servo).active and "backlash" in describe(servo)
    with pytest.raises(ValueError, match="kind stepper"):
        actuator_arrays(ActuatorSpec(kind="implicit", microstep_error=0.05), joints, np.ones(1), np.ones(1), EXAMPLES)
    with pytest.raises(ValueError, match="0 to 0.1 rad"):
        actuator_arrays(ActuatorSpec(**spec, backlash=0.5), joints, np.ones(1), np.ones(1), EXAMPLES)


def test_the_drives_report_through_the_actuators_sensor_and_the_benchmark_replaces_it():
    """The actuator's sensor: (the hardware's) is what the runner reads through; runner.sensor overrides it key by key; the benchmark's
    conditions replace every key (a design's own encoder does not leak into a comparison)."""
    import copy
    from robotnode.benchmark import _conditioned, conditions
    from robotnode.config import load
    from robotnode.link import Bus
    from robotnode.runner import Runner, make_robot

    cfg = load(EXAMPLES / "parol6_stepper" / "parol6_stepper.yaml")
    cfg.runner.kind = "mujoco"
    quiet = lambda *a: None  # noqa: E731
    c = copy.deepcopy(cfg)
    c.runner.actuator = {**c.runner.actuator, "sensor": {"encoder_bits": 12, "delay": 0.002}}
    c.runner.sensor = {"delay": 0.0005}
    r = Runner(c, make_robot(c, quiet), bus=Bus(), log=quiet)
    assert r.sensor.delay == pytest.approx(0.0005) and r.sensor.step == pytest.approx(2 * 3.141592653589793 / 4096)
    ideal = _conditioned(c, conditions({"delay": 0, "noise": 0, "noise_dq": 0, "encoder_bits": 0}))
    assert Runner(ideal, make_robot(ideal, quiet), bus=Bus(), log=quiet).sensor is None


def test_the_design_tests():
    """robotnode/design_tests.py: a stop on a one-link arm against the hand calculation, with the weight, with a friction, and limited by the joint that
    holds; a mass moved toward the base lowers the tip's mass and raises the payload; the bench gives every metric."""
    import copy

    import numpy as np

    from robotnode.benchmark import run
    from robotnode.control.kinematics import Kinematics
    from robotnode.design_tests import add_mass, brake, design_metrics, level_pose

    cfg = load(EXAMPLES / "parol6_stepper" / "parol6_stepper.yaml")
    kin = Kinematics(cfg.robot.urdf, list(cfg.robot.joints), cfg.robot.tip)
    n, peak = 6, np.array([3.0, 9.0, 6.0, 1.5, 1.5, 1.5])
    q = level_pose(kin)
    M, g = kin.mass_matrix(q), kin.inverse_dynamics(q, np.zeros(n), np.zeros(n))
    big = np.full(n, 1e3)
    lim = big.copy(); lim[1] = 9.0
    b = brake(kin, q, 1, np.zeros(n), lim, 0.5)
    assert b["limited_by"] == 1 and b["time"] == pytest.approx(0.5 * M[1, 1] / (9.0 - abs(g[1])), rel=1e-6)
    assert brake(kin, q, 1, np.zeros(n), lim, 0.5, friction=5.0)["time"] == pytest.approx(0.5 * M[1, 1] / (14.0 - abs(g[1])), rel=1e-6)
    weak = big.copy(); weak[2] = abs(g[2]) + 0.05                        # the elbow can hardly hold still: it limits the shoulder's braking
    assert brake(kin, q, 1, np.zeros(n), weak, 0.5)["limited_by"] == 2
    lim[1] = 0.5 * abs(g[1])
    assert brake(kin, q, 1, np.zeros(n), lim, 0.5)["time"] is None        # the weight is more than the brake
    B = np.full(n, 0.2)
    a = design_metrics(kin, np.zeros(n), peak, peak * 0.8, B, n=60)
    moved = Kinematics(cfg.robot.urdf, list(cfg.robot.joints), cfg.robot.tip)
    at = moved.model.jointPlacements[moved.order[5]].translation           # 0.15 kg from the last joint's place on link 5 to the elbow axis
    add_mass(moved, 4, -0.15, at); add_mass(moved, 2, 0.15, [0, 0, 0])
    c = design_metrics(moved, np.zeros(n), peak, peak * 0.8, B, n=60)
    assert c["payload_kg"] > a["payload_kg"] and c["tip_mass_kg"] < a["tip_mass_kg"]
    assert moved.model.inertias[moved.order[4]].mass == pytest.approx(kin.model.inertias[kin.order[4]].mass - 0.15)
    r = run(copy.deepcopy(cfg), "design")
    assert r["conditions"] == {} and r["metrics"]["payload_kg"]["value"] > 0 and r["metrics"]["stop_mm"]["value"] > 0


def _held_arm(**act):
    """The reference reBot's runner alone, its drives with the given values (N m, ...) in place of the file's."""
    from pathlib import Path

    from robotnode.config import load
    from robotnode.link import Bus
    from robotnode.runner import Runner, make_robot

    cfg = load(Path(__file__).resolve().parents[2] / "examples/rebot_reference/rebot_reference.yaml")
    cfg.controller.record_dir, cfg.runner.speed, cfg.runner.collision.check = "", 0.0, "none"
    if act:
        import robotnode.runner.mujoco as rm

        new = {**rm.actuator(cfg), **{k: np.broadcast_to(np.asarray(v, float), 6).copy() for k, v in act.items()}}
        keep, rm.actuator = rm.actuator, lambda c: new
        try:
            robot = make_robot(cfg, lambda *a: None)
        finally:
            rm.actuator = keep
    else:
        robot = make_robot(cfg, lambda *a: None)
    bus = Bus()
    return cfg, bus, Runner(cfg, robot, bus=bus, log=lambda *a: None)


def test_static_and_dynamic_friction():
    """friction: what drags on a turning joint; friction_static: what first turns it (none: the same; never less)."""
    from pathlib import Path

    from robotnode.actuator import ActuatorSpec
    from robotnode.actuator import actuator_arrays as arrays

    actuator_arrays = lambda d, joints: arrays(ActuatorSpec(**d), joints, np.full(2, 10.0), np.full(2, 5.0), Path("."))  # noqa: E731
    base = {"kind": "implicit", "kp": 100, "kd": 5, "friction": 0.3}
    a = actuator_arrays(base, ["a", "b"])
    np.testing.assert_allclose(a["friction_static"], 0.3)
    assert np.all(np.isnan(a["friction_stated"]))
    a = actuator_arrays({**base, "friction_static": {"a": 0.5}}, ["a", "b"])
    np.testing.assert_allclose(a["friction_static"], [0.5, 0.3])
    with pytest.raises(ValueError, match="friction_static"):
        actuator_arrays({**base, "friction_static": 0.2}, ["a", "b"])


def test_mujoco_switches_from_static_to_dynamic_friction_with_the_speed():
    pytest.importorskip("mujoco")
    _, _, run = _held_arm(friction=0.4, friction_static=1.0)
    r = run.robot
    loss = lambda: r.m.dof_frictionloss[r.da]  # noqa: E731
    np.testing.assert_allclose(loss(), 1.0)
    r.d.qvel[r.da] = [0, 0.01, 0.1, 0, 0, -1.0]
    r._stribeck()
    np.testing.assert_allclose(loss(), [1.0, 0.4 + 0.6 * np.exp(-1), 0.4, 1.0, 1.0, 0.4], atol=1e-6)
    r.set_friction([2.0] * 6)                                     # a push with its own friction, and back
    np.testing.assert_allclose(loss(), 2.0)
    r.set_friction(None)
    np.testing.assert_allclose(loss(), 1.0)


def test_a_steered_push_finds_the_friction():
    """disturb with a rate, floating: nothing moves below friction / lever arm, the right joint gives above it; let go at `release`, the friction put back."""
    pytest.importorskip("mujoco")
    from robotnode.tasks import TaskClient

    cfg, bus, run = _held_arm()
    client, r = TaskClient(cfg, bus), run.robot
    own = r.m.dof_frictionloss[r.da].copy()
    run.run(duration=0.2)
    link = r.m.body(int(r.m.jnt_bodyid[r.m.dof_jntid[r.da[-1]]])).name.split("/")[-1]   # the last joint's
    o, R, com = r.link_frame(link)
    u = np.array([0.0, 1.0, 0.0])
    B = np.array([1.0, 1.0, 1.0, 5.0, 5.0, 5.0])
    lever = np.abs(r.push_torque(link, com, u))
    need = float(np.min(B / np.maximum(lever, 1e-9)))
    kw = dict(link=link, rate=2 * need, friction=B.tolist(), float=True, release=0.05)
    t = client.start("disturb", force=(0.9 * need * u).tolist(), **kw)
    run.run(duration=1.5)
    np.testing.assert_allclose(r.m.dof_frictionloss[r.da], B)
    res = run.disturb[t]
    assert res["moved"] is None and np.linalg.norm(res["now"]) == pytest.approx(0.9 * need)
    client.start("disturb", update=t, force=(2 * need * u).tolist(), rate=0.3 * need)
    run.run(duration=4.0)
    assert t not in run.disturb and res["moved"][1] == int(np.argmin(B / np.maximum(lever, 1e-9))) + 1
    assert need < res["moved"][0] < 1.15 * need
    np.testing.assert_allclose(r.m.dof_frictionloss[r.da], own)
