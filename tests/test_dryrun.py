"""The dry-run workflow in the studio (studio/dryrun, with the dryrun package): the actuator, commands and model on
their own, then a small arm through the
MuJoCo worker: a command within the limits passes, one beyond a limit is caught, a fast swing hits the torque limit,
and MuJoCo agrees with Pinocchio's inverse dynamics on the simulated motion."""

import sys
from pathlib import Path

import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).parent))
from _env import MUJOCO_PY  # noqa: E402

pytest.importorskip("pinocchio")

import studio  # noqa: E402,F401  (puts the dryrun package of this repository on the path)
from dryrun import commands, sequence  # noqa: E402
from dryrun.actuator import DCMotorPD, frames  # noqa: E402
from dryrun.spec import CommandSpec, DryRunSpec, per_joint  # noqa: E402
from dryrun.analysis.model import RobotModel  # noqa: E402

needs_mujoco = pytest.mark.skipif(not MUJOCO_PY.exists(), reason=f"no MuJoCo venv at {MUJOCO_PY}")

# a two-link arm swinging in the vertical plane (axis y), a heavy fixed base link, box collision shapes
ARM = """<robot name="arm">
  <link name="base"><inertial><mass value="5"/><inertia ixx="0.1" iyy="0.1" izz="0.1" ixy="0" ixz="0" iyz="0"/></inertial>
    <collision><origin xyz="0 0 0.05"/><geometry><box size="0.2 0.2 0.1"/></geometry></collision></link>
  <link name="l1"><inertial><origin xyz="0 0 -0.2"/><mass value="2"/>
    <inertia ixx="0.03" iyy="0.03" izz="0.001" ixy="0" ixz="0" iyz="0"/></inertial>
    <collision><origin xyz="0 0 -0.2"/><geometry><box size="0.05 0.05 0.3"/></geometry></collision></link>
  <link name="l2"><inertial><origin xyz="0 0 -0.15"/><mass value="1"/>
    <inertia ixx="0.008" iyy="0.008" izz="0.0005" ixy="0" ixz="0" iyz="0"/></inertial>
    <collision><origin xyz="0 0 -0.15"/><geometry><box size="0.04 0.04 0.2"/></geometry></collision></link>
  <joint name="j1" type="revolute"><parent link="base"/><child link="l1"/><origin xyz="0 0 -0.05"/><axis xyz="0 1 0"/>
    <limit lower="-1.0" upper="1.0" effort="30" velocity="6"/></joint>
  <joint name="j2" type="revolute"><parent link="l1"/><child link="l2"/><origin xyz="0 0 -0.4"/><axis xyz="0 1 0"/>
    <limit lower="-9.42" upper="9.42" effort="15" velocity="8"/></joint>
</robot>"""


@pytest.fixture(scope="module")
def arm(tmp_path_factory):
    p = tmp_path_factory.mktemp("arm") / "arm.urdf"
    p.write_text(ARM)
    return p


# ---- step 4: the actuator ----------------------------------------------------------------------------------------
def test_actuator_clip_and_delay():
    m = DCMotorPD(kp=[100.0], kd=[0.0], effort_limit=[50.0], saturation=[80.0], velocity_limit=[10.0], delay_steps=2)
    pd, clip, tau = m(np.array([1.0]), np.array([0.0]), np.array([0.0]))
    assert pd[0] == 100.0 and clip[0] == 50.0 and tau[0] == 50.0  # the first value fills the delay
    # at 5 rad/s the torque-speed line gives 80 (1 - 0.5) = 40 forward, the effort limit backward
    _, clip, tau = m(np.array([1.0]), np.array([0.0]), np.array([5.0]))
    assert clip[0] == pytest.approx(40.0) and tau[0] == 50.0
    _, clip, tau = m(np.array([-1.0]), np.array([0.0]), np.array([5.0]))
    assert clip[0] == -50.0 and tau[0] == 50.0
    _, _, tau = m(np.array([0.0]), np.array([0.0]), np.array([0.0]))
    assert tau[0] == pytest.approx(40.0)  # two steps late


def test_bias_frames():
    off, shift = frames([0.1], "released")
    assert off[0] == -0.1 and shift[0] == 0.1  # the simulated angle is the encoder's + bias
    off, shift = frames([0.1], "q_plus_bias")
    assert off[0] == 0.1 and shift[0] == 0.0


def test_per_joint_patterns():
    names = ["LF_HAA", "LF_KFE", "RH_KFE"]
    assert per_joint({"*": 1.0, "*_KFE": 2.0, "RH_KFE": 3.0}, names).tolist() == [1.0, 2.0, 3.0]
    assert per_joint(0.5, names).tolist() == [0.5] * 3
    with pytest.raises(ValueError):
        per_joint([1.0, 2.0], names)


# ---- steps 1, 2, 5 -----------------------------------------------------------------------------------------------
def test_model(arm):
    m = RobotModel.load(arm)
    assert m.names == ["j1", "j2"]
    assert m.mass() == pytest.approx(8.0)  # the fixed root link's 5 kg counts (computeTotalMass leaves it out)
    assert [j.placeholder for j in m.joints] == [False, True]
    # hanging straight down, gravity needs no torque; at 90 degrees, both links' weight times their reach
    assert np.allclose(m.gravity(np.zeros(2)), 0.0, atol=1e-9)
    tau = m.gravity(np.array([np.pi / 2, 0.0]))
    assert abs(tau[0]) == pytest.approx(9.81 * (2 * 0.2 + 1 * (0.4 + 0.15)), rel=1e-6)
    # the links are joined by joints: no pair left to check but base / l2
    assert m.pair_names() and all({a.split("_")[0], b.split("_")[0]} == {"base", "l2"} for a, b in m.pair_names())


def _frames(m, **kw):
    return commands.Frames(m.lower, m.upper, gravity=lambda q: m.gravity(q), **kw)


def test_commands_and_start(arm):
    m = RobotModel.load(arm)
    # `joints` is the old name of `from`
    spec = DryRunSpec(robot={"urdf": str(arm)}, initial={"joints": {"j1": 0.2}, "start": "ramp", "ramp": 1.0, "hold": 0.5})
    assert spec.initial.from_ == {"j1": 0.2} and spec.initial.pose == "first_target"
    q0 = commands.initial_pose(spec, m.names, m.lower, m.upper)
    assert q0.tolist() == [0.2, 0.0]
    c = commands.build(CommandSpec(name="c", kind="chirp", f0=1, f1=3, duration=2.0, offset=0.1, amplitude={"j2": 0.3}),
                       spec, m.names, _frames(m))
    assert c.n_pre == 600 and len(c.t) == 600 + 800
    assert c.t[0] == pytest.approx(-1.5) and c.t[c.n_pre] == 0.0
    assert np.allclose(c.targets[0], q0) and np.allclose(c.targets[c.n_pre:, 0], 0.1)
    assert np.abs(c.targets[c.n_pre:, 1] - 0.1).max() == pytest.approx(0.3, abs=1e-3)
    p = commands.build(CommandSpec(name="p", kind="pace_chirp", duration=1.0, bias=[0, 0.5], scale=[1, 2],
                                   directions=[1, -1]), spec, m.names, _frames(m))
    assert np.allclose(p.targets[p.n_pre:, 1], -(np.sin(2 * np.pi * (0.1 * p.t[p.n_pre:] + 4.95 * p.t[p.n_pre:] ** 2)) + 0.5) * 2)


def test_start_pose_apart_from_the_first_target(arm, tmp_path):
    """The joints are held at a pose of their own (here a recording's first row), and the command then starts at its
    own first target: a step at t = 0, as in PACE's real recording. settle: the hold targets carry the pose's weight."""
    m = RobotModel.load(arm)
    np.savez(tmp_path / "rec.npz", dof_pos=np.array([[0.3, -0.2], [0.31, -0.2]]), joints=np.array(["j1", "j2"]))
    spec = DryRunSpec(robot={"urdf": str(arm)}, dt=0.01, initial={
        "pose": {"file": str(tmp_path / "rec.npz"), "key": "dof_pos", "row": 0}, "start": "placed", "hold": 0.5})
    hold = CommandSpec(name="h", kind="hold", duration=1.0, offset=0.0)
    c = commands.build(hold, spec, m.names, _frames(m, kp=100.0))
    assert c.start.tolist() == [0.3, -0.2] and c.pose.tolist() == [0.3, -0.2] and c.n_pre == 50
    assert np.allclose(c.targets[:50], [0.3, -0.2]) and np.allclose(c.targets[50:], 0.0)  # the step at t = 0
    settled = commands.build(CommandSpec(**{**hold.model_dump(), "initial": {"hold_target": "settle"}}), spec, m.names,
                             _frames(m, kp=100.0))
    g = m.gravity(np.array([0.3, -0.2]))
    assert np.allclose(settled.targets[0], np.array([0.3, -0.2]) + g / 100.0) and abs(g[0]) > 1.0
    # a command's own start over the spec's: a ramp from zero to a pose given per joint
    own = commands.build(CommandSpec(name="o", kind="hold", duration=1.0, offset=0.0,
                                     initial={"pose": {"j1": 0.5}, "start": "ramp", "from": "zero", "ramp": 0.2,
                                              "hold": 0.1}), spec, m.names, _frames(m))
    assert own.start.tolist() == [0.0, 0.0] and own.n_pre == 30
    assert np.allclose(own.targets[0], 0.0) and np.allclose(own.targets[20:30], [0.5, 0.0])
    # the encoder bias: a pose in the recorded frame gets the target that puts the joint there
    fr = _frames(m, shift=np.array([0.05, 0.0]), enc_offset=np.array([-0.05, 0.0]))
    assert np.allclose(commands.build(hold, spec, m.names, fr).targets[0], [0.3, -0.2])
    fr = _frames(m, shift=np.zeros(2), enc_offset=np.array([0.05, 0.0]))
    assert np.allclose(commands.build(hold, spec, m.names, fr).targets[0], [0.35, -0.2])


def test_wave_shapes():
    """A ramp to the crest, then oscillations that carry on without a jump; sweep and chirp phases; a step."""
    from dryrun import waves

    dt = 0.001
    sh = waves.build({"start": 0.2, "segments": [{"ramp": 1.0, "to": 1.0}, {"sine": 2.0, "frequency": 1.0},
                                                {"hold": 0.5}, {"step": -1.0}, {"chirp": 1.0, "f0": 1.0, "f1": 3.0}]}, dt)
    t, w = sh.t, sh.w
    assert len(t) == 4500 and w[0] == pytest.approx(0.2) and w[500] == pytest.approx(0.6)
    k = int(1.0 / dt)
    assert w[k] == pytest.approx(1.0) and w[k + 250] == pytest.approx(0.0, abs=1e-9)  # the sine starts at its crest
    assert w[k + 500] == pytest.approx(-1.0) and sh.freq[k] == 1.0 and np.isnan(sh.freq[0])
    assert np.allclose(w[3000:3500], 1.0)  # the hold keeps where the sine ended: two cycles from its crest
    tau = t[3500:] - 3.5
    assert np.allclose(w[3500:], np.sin(-np.pi / 2 + 2 * np.pi * (tau + tau ** 2)))  # from the step's -1, falling
    jumps = np.abs(np.diff(w))
    assert jumps[3499] == pytest.approx(2.0) and np.delete(jumps, 3499).max() < 2 * np.pi * 3 * dt  # only the step
    sw = waves.build({"segments": [{"sweep": [[0, 1.0], [2.0, 3.0]]}]}, dt)
    li = waves.build({"segments": [{"chirp": 2.0, "f0": 1.0, "f1": 3.0}]}, dt)
    assert np.allclose(sw.w, li.w) and np.allclose(sw.freq, li.freq)
    ex = waves.build({"segments": [{"chirp": 2.0, "f0": 1.0, "f1": 4.0, "law": "exponential"}]}, dt)
    assert ex.freq[1000] == pytest.approx(2.0, rel=1e-3)
    with pytest.raises(ValueError, match="exactly one"):
        waves.build({"segments": [{"sine": 1.0, "ramp": 1.0}]}, dt)


def test_wave_command_and_fit(arm, tmp_path):
    """A wave command maps one shape to every joint (centre + sign amplitude w); `studio curve fit` finds the centre,
    amplitude, sign and a shape that reproduces the targets, and refuses joints that do not share one shape."""
    from studio.cli import main
    from dryrun.analysis import curve

    m = RobotModel.load(arm)
    spec = DryRunSpec(robot={"urdf": str(arm)}, dt=0.0025, initial={"start": "placed", "hold": 0.0})
    shape = {"start": 0.0, "segments": [{"ramp": 1.5, "to": 1.0}, {"sweep": [[0, 0.3], [3.0, 1.2], [5.0, 2.0]]},
                                        {"sine": 3.0, "frequency": 2.0}]}
    c = commands.build(CommandSpec(name="w", kind="wave", shape=shape, centre={"j1": 0.3, "j2": -1.0},
                                   amplitude={"j1": 0.2, "j2": 0.5}, sign=[1, -1]), spec, m.names, _frames(m))
    x = c.targets
    assert c.n_pre == 0 and len(x) == int(9.5 / 0.0025)
    assert x[:, 0].max() == pytest.approx(0.5, abs=1e-6) and x[:, 1].min() == pytest.approx(-1.5, abs=1e-6)
    assert x[600, 0] == pytest.approx(0.5) and x[600, 1] == pytest.approx(-1.5)  # the crest, opposite ways
    res = curve.fit(x, 0.0025, m.names)
    cmd = res["command"]
    assert cmd["centre"] == {"j1": pytest.approx(0.3), "j2": pytest.approx(-1.0)}
    assert cmd["sign"] == {"j1": 1.0, "j2": -1.0} and cmd["amplitude"]["j2"] == pytest.approx(0.5)
    assert [next(iter(s)) for s in cmd["shape"]["segments"]] == ["ramp", "sweep", "sine"]
    assert np.degrees(res["max"]).max() < 0.3 and np.degrees(res["rms"]).max() < 0.05
    bad = x.copy()
    bad[:, 1] = np.sin(np.arange(len(x)) * 0.01)
    with pytest.raises(ValueError, match="do not share one shape"):
        curve.fit(bad, 0.0025, m.names)
    # the CLI writes a command the spec takes back
    np.savez(tmp_path / "rec.npz", des_dof_pos=x, joints=np.array(m.names))
    out = tmp_path / "cmd.yaml"
    assert main(["curve", "fit", str(tmp_path / "rec.npz"), "-o", str(out), "--html", str(tmp_path / "f.html")]) == 0
    import yaml

    again = commands.build(CommandSpec(**yaml.safe_load(out.read_text())[0]), spec, m.names, _frames(m))
    assert np.degrees(np.abs(again.targets - x)).max() < 0.3 and (tmp_path / "f.html").stat().st_size > 10000


# ---- step 6: through the MuJoCo worker ---------------------------------------------------------------------------
@needs_mujoco
def test_dryrun_in_mujoco(arm, tmp_path):
    from studio.config import AppConfig, SimulatorConfig
    from studio.dryrun.run import DryRun
    from dryrun.spec import load
    from studio.worker_client import WorkerClient

    (tmp_path / "spec.yaml").write_text(f"""
name: arm
robot: {{urdf: {arm}, base_height: 1.0}}
dt: 0.002
actuator: {{kp: 60.0, kd: 1.0, armature: 0.01, damping: 0.5, friction: 0.05}}
initial: {{joints: zero, start: ramp, ramp: 0.5, hold: 0.2}}
controls: true
commands:
  - {{name: gentle, kind: sine, frequency: 0.5, duration: 2.0, offset: 0.0, amplitude: 0.2, expect: []}}
""")
    spec = load(tmp_path / "spec.yaml")
    dr = DryRun(spec, log=lambda *a: None)
    dr.prepare(spec.controls)
    dr.precheck()
    cfg = AppConfig(simulators={"mujoco": SimulatorConfig(python=str(MUJOCO_PY)), "isaac": SimulatorConfig()})
    with WorkerClient.from_config(cfg, "mujoco") as client:
        dr.simulate(client)
    by = {o.cmd.name: o for o in dr.outcomes}
    assert {"gentle", "control_negative", "control_beyond_limit_j1", "control_stall_j1"} <= set(by)
    for o in dr.outcomes:
        assert o.error is None, o.error
        v = o.checks["verdict"]
        assert v["pass"], (o.cmd.name, o.checks["findings"])
        # the simulator and Pinocchio read the same model: the inverse dynamics agree
        assert np.nanmax(o.checks["cross"]["rms"]) < 1e-6, o.cmd.name
    info = by["gentle"].sim["info"]
    assert info["mass"] == pytest.approx(8.0)  # the compiled model's mass
    out = dr.save(tmp_path / "out")
    assert out.exists() and (tmp_path / "out" / "gentle.npz").exists()
    from dryrun.analysis.report import write

    html = write(dr, tmp_path / "out" / "report.html", cdn=True)
    assert "control_stall_j1" in html.read_text()


# ---- Isaac: Isaac Lab's actuator and the dry-run in Isaac Sim ----------------------------------------------------
import os  # noqa: E402
import subprocess  # noqa: E402

ISAAC_PY = Path(os.environ.get("STUDIO_TEST_ISAAC_PYTHON", "~/.venv-isaac/bin/python")).expanduser()
needs_isaac_physx = pytest.mark.skipif(not (ISAAC_PY.exists() and os.environ.get("STUDIO_TEST_ISAAC_PHYSX")),
                                       reason="Isaac Sim tests: set STUDIO_TEST_ISAAC_PHYSX=1 (and the EULA)")

LAB_CHECK = """
import sys, numpy as np, torch
sys.path[:0] = [sys.argv[1], sys.argv[1] + "/dryrun/src"]
from isaaclab.actuators import DCMotor, DCMotorCfg
from isaaclab.utils.types import ArticulationActions
from dryrun.actuator import DCMotorPD
cfg = DCMotorCfg(joint_names_expr=[".*"], saturation_effort=140.0, actuator_effort_limit=89.0,
                 actuator_velocity_limit=8.5, stiffness=85.0, damping=0.6)
lab = DCMotor(cfg, joint_names=["a", "b", "c"], joint_ids=slice(None), num_envs=1, device="cpu", stiffness=85.0,
              damping=0.6)
mine = DCMotorPD([85.0] * 3, [0.6] * 3, [89.0] * 3, [140.0] * 3, [8.5] * 3)
rng, worst = np.random.default_rng(0), 0.0
for _ in range(500):
    tgt, q, dq = rng.uniform(-3, 3, 3), rng.uniform(-3, 3, 3), rng.uniform(-25, 25, 3)
    a = ArticulationActions(joint_positions=torch.tensor(tgt[None]), joint_velocities=torch.zeros(1, 3),
                            joint_efforts=torch.zeros(1, 3))
    out = lab.compute(a, torch.tensor(q[None]), torch.tensor(dq[None])).joint_efforts.numpy()[0]
    mine.reset()
    worst = max(worst, float(np.abs(out - mine(tgt, q, dq)[1]).max()))
print(worst)
"""


@pytest.mark.skipif(not ISAAC_PY.exists(), reason=f"no Isaac venv at {ISAAC_PY}")
def test_actuator_is_isaac_labs_dc_motor():
    """The explicit actuator is Isaac Lab's DCMotor (beyond the no-load speed too), in the venv that has Isaac Lab."""
    r = subprocess.run([str(ISAAC_PY), "-c", LAB_CHECK, str(Path(__file__).parents[1])], capture_output=True,
                       text=True, timeout=300, env={**os.environ, "OMNI_KIT_ACCEPT_EULA": "YES"})
    if "No module named 'isaaclab'" in r.stderr:
        pytest.skip("Isaac Lab is not installed in the Isaac venv")
    assert r.returncode == 0, r.stderr[-2000:]
    assert float(r.stdout.strip().splitlines()[-1]) < 1e-4  # float32 in Isaac Lab


@needs_isaac_physx
@pytest.mark.parametrize("kind", ["pd_dc_motor", "implicit"])
def test_dryrun_in_isaac(arm, tmp_path, kind):
    from studio.config import AppConfig, SimulatorConfig
    from studio.dryrun.run import DryRun
    from dryrun.spec import load
    from studio.worker_client import WorkerClient

    (tmp_path / "spec.yaml").write_text(f"""
name: arm
simulator: isaac
robot: {{urdf: {arm}, base_height: 1.0}}
dt: 0.002
actuator: {{kind: {kind}, kp: 60.0, kd: 1.0, armature: 0.01, damping: 0.5, friction: 0.05}}
initial: {{joints: zero, start: ramp, ramp: 0.5, hold: 0.2}}
controls: true
commands:
  - {{name: gentle, kind: sine, frequency: 0.5, duration: 2.0, offset: 0.0, amplitude: 0.2, expect: []}}
""")
    spec = load(tmp_path / "spec.yaml")
    dr = DryRun(spec, log=lambda *a: None)
    dr.prepare(True)
    dr.precheck()
    cfg = AppConfig(simulators={"mujoco": SimulatorConfig(), "isaac": SimulatorConfig(python=str(ISAAC_PY),
                                                                                       accept_eula=True)})
    with WorkerClient.from_config(cfg, "isaac") as client:
        dr.simulate(client)
    by = {o.cmd.name: o for o in dr.outcomes}
    for o in dr.outcomes:
        assert o.error is None, o.error
        if kind == "implicit" and o.cmd.name.startswith("control_torque"):
            continue  # an implicit drive's torque is not reported: the torque check reads Isaac Lab's estimate
        assert o.checks["verdict"]["pass"], (o.cmd.name, o.checks["findings"])
    info = by["gentle"].sim["info"]
    assert info["mass"] == pytest.approx(8.0, abs=1e-3)  # the USD's masses: the URDF's
    # away from the stops the residual is the joint friction PhysX keeps in its solver (0.05 N m here)
    assert np.nanmax(by["gentle"].checks["cross"]["rms"]) < 0.2


# ---- the run loop through the studio: the emulator, the GIF (the loop itself: dryrun/tests) ----------------------
# ---- a hardware run on the emulator --------------------------------------------------------------------------------
@needs_mujoco
def test_hardware_run_on_the_emulator(tmp_path):
    import json

    from studio.config import AppConfig, SimulatorConfig
    from studio.dryrun.run import main_hardware, main_run

    sys.path.insert(0, str(Path(__file__).parent))
    from test_dryrun import ARM

    (tmp_path / "arm.urdf").write_text(ARM)
    (tmp_path / "spec.yaml").write_text("""
name: arm
robot: {urdf: arm.urdf, base_height: 1.0}
dt: 0.004
actuator: {kp: 60.0, kd: 1.0, armature: 0.01, damping: 0.5, friction: 0.05}
initial: {from: zero, start: ramp, ramp: 0.3, hold: 0.1, max_speed: 2.0}
finish: {pose: initial, time: 0.3}
safety: {max_tracking_error: 0.6}
hardware: {driver: emulator, damping: 2.0}
commands:
  - {name: square, kind: wave, shape: {segments: [{square: 1.0, frequency: 1.0, rise: 0.1}]}, centre: 0.2, amplitude: 0.1}
  - {name: too_far, kind: step, duration: 1.0, offset: 0.2, to: {j1: 0.2, j2: 1.4}, at: 0.3}
""")
    cfg = AppConfig(simulators={"mujoco": SimulatorConfig(python=str(MUJOCO_PY)), "isaac": SimulatorConfig()})
    spec = str(tmp_path / "spec.yaml")
    log = []
    # the gate: no dry-run yet
    assert main_hardware(spec, str(tmp_path / "hw"), cfg, yes=True, log=log.append, report=False) == 2
    assert any("no simulator run" in m for m in log)
    main_run(spec, str(tmp_path / "sim"), cfg, report=False, log=lambda *a: None)
    sim = json.loads((tmp_path / "sim" / "result.json").read_text())
    trip = {r["name"]: r["trips"] for r in sim["commands"]}
    assert not trip["square"] and trip["too_far"][0]["kind"] in ("tracking", "target_step")  # would stop
    log.clear()
    assert main_hardware(spec, str(tmp_path / "hw"), cfg, yes=True, after=str(tmp_path / "sim"), log=log.append,
                         report=False) == 2
    assert any("too_far" in m and "would stop" in m for m in log)
    # forced: square runs on the robot, too_far is stopped by the monitor and damped
    log.clear()
    assert main_hardware(spec, str(tmp_path / "hw"), cfg, yes=True, force=True, log=log.append, report=True) == 1
    res = json.loads((tmp_path / "hw" / "result.json").read_text())
    by = {r["name"]: r for r in res["commands"]}
    assert res["on"] == "hardware" and by["square"]["abort"] is None and not by["square"]["trips"]
    assert by["too_far"]["abort"] in ("tracking", "target_step")
    tm = by["square"]["timing"]
    assert abs(tm["period_mean_ms"] - 4.0) < 0.2 and np.max(tm["tracking_max"]) < 0.3
    d = np.load(tmp_path / "hw" / "square.npz")
    assert {"target", "dq_target", "tau_ff", "kp", "kd", "q", "dq", "tau", "wall", "phase"} <= set(d.files)
    assert (tmp_path / "hw" / "report.html").exists()


def test_gif_writer(tmp_path):
    from PIL import Image

    from studio.dryrun.render import angles, write_gif

    img = np.full((5, 40, 60, 3), 200, np.uint8)
    img[:, 10:20, 10:20] = [30, 30, 30]
    labels = [(f"t = {k:.1f}", sequence.PHASES[p], "") for k, p in zip(range(5), [4, 4, 7, 7, 5])]
    path = write_gif(tmp_path / "x.gif", img, labels, 25.0, "test")
    with Image.open(path) as g:
        assert g.n_frames == 5 and g.size == (60, 84) and g.info["duration"] == 40
    # a robot's measured angles are moved into the simulator's frame
    assert angles({"q": np.zeros((3, 2))}, [0.1, -0.1])[0].tolist() == [0.1, -0.1]
    assert angles({"q": np.zeros((3, 2)), "q_sim": np.ones((3, 2))}, 0.5)[0].tolist() == [1.0, 1.0]


def test_player_streams_an_exported_run():
    """studio/dryrun/player.py: the recorded angles at the simulator's time, from its first state; looped."""
    from studio.dryrun.player import Player

    class Link:
        sent, states = [], []

        @staticmethod
        def topic(robot, kind):
            return f"{robot}_{kind}"

        class Reader:
            def __init__(self, name):
                pass

            def latest(self, timeout=0.0):
                return Link.states.pop(0) if Link.states else None

            def close(self):
                pass

        class Writer:
            def __init__(self, name):
                pass

            def send(self, msg):
                Link.sent.append(msg)
                return True

            def close(self):
                pass

    t = np.arange(0, 1.0001, 0.01)
    traj = {"time": t - 0.5, "q": np.column_stack([t, -t]), "joints": ["a", "b"], "phase": np.full(len(t), 4)}
    p = Player("arm", traj, loop=True, link=Link, verbose=False)
    for st in (10.0, 10.25, 11.5):  # the first state starts the playback; 1.5 s in is 0.5 s into the second loop
        Link.states.append({"t": st, "joints": {}})
        assert p.tick()
    q = [m["q"] for m in Link.sent]
    assert q[0] == {"a": 0.0, "b": 0.0} and abs(q[1]["a"] - 0.25) < 1e-9 and abs(q[2]["a"] - 0.5) < 1e-9
    assert Link.sent[1]["dq"]["a"] == pytest.approx(1.0) and not p.tick()


def test_dryrun_view_reaches_a_studio_robot(monkeypatch):
    """dryrun's live view (dryrun/view.py) writes what an external robot element reads: the same topic name, sizes
    and message, through real fastmq shared memory."""
    pytest.importorskip("fastmq")
    from dryrun import view
    from studio import robot_link as rl

    assert (view.MAX_SIZE, view.CAPACITY) == (rl.MAX_SIZE, rl.CAPACITY)
    monkeypatch.setenv("STUDIO_LINK_NS", f"t{os.getpid()}")
    assert view.topic("anymal") == rl.topic("anymal", "command")
    r = rl.Reader(rl.topic("anymal", "command"))
    v = view.View("anymal", ["LF_HAA", "LF_HFE"], every=0.0)
    try:
        v.tick(0.5, [0.1, -0.2])
        m = r.receive(timeout=1.0)
        assert m["q"] == {"LF_HAA": 0.1, "LF_HFE": -0.2} and m["dq"] == {"LF_HAA": 0.0, "LF_HFE": 0.0}
        assert m["t"] == 0.5 and m["grip"] is False
    finally:
        r.close()
        import fastmq

        fastmq.unlink(view.topic("anymal"))


def test_link_config(tmp_path):
    """studio/dryrun/link.py: the config both dryrun link controllers read: robots, topics, joint names, runs."""
    from studio.dryrun.link import load

    (tmp_path / "link.yaml").write_text("""
robots:
  - robot: anymal
    run: {spec: ../specs/a.yaml, on: isaac, only: walk, live: 2}
  - robot: arm
    topic: my_arm
    joints: {shoulder_pan_joint: pan}
    prefix: arm_
""")
    a, b = load(tmp_path / "link.yaml", ns="t")
    assert a.topic == "t_anymal_dryrun" and a.name_of("LF_HAA") == "LF_HAA" and b.topic == "my_arm" and b.run is None
    assert b.name_of("shoulder_pan_joint") == "pan" and b.name_of("elbow_joint") == "arm_elbow_joint"
    r = a.run  # `on:` is YAML 1.1's true: read as "on"; paths relative to the file
    assert r.on == "isaac" and r.only == ["walk"] and r.live == 2.0 and r.spec == (tmp_path.parent / "specs" / "a.yaml")
    for bad, why in (("robots: [{topic: x}]", "needs a robot"), ("robots: [{robot: a}, {robot: a}]", "twice"),
                     ("robots: [{robot: a, run: {spec: s.yaml, on: gazebo}}]", "run.on"),
                     ("robots: [{robot: a, speed: 1}]", "unknown speed")):
        (tmp_path / "bad.yaml").write_text(bad)
        with pytest.raises(ValueError, match=why):
            load(tmp_path / "bad.yaml")


def test_link_commands(tmp_path):
    """What the external controller studio:dryrun runs per robot: a simulator paced for the view; the robot only when
    Start is its operator's go (run.yes and the entry's autostart: false), after the simulator run."""
    from studio.dryrun.link import Link, Run, command

    spec = tmp_path / "s.yaml"
    sim = command(Link("arm", "t_arm", run=Run(spec=spec, on="isaac", only=["a", "b"], live=0.5, out=tmp_path / "o")))
    assert sim[1:] == ["-m", "studio.cli", "dryrun", str(spec), "--studio-topic", "t_arm", "-o", str(tmp_path / "o"),
                       "--only", "a", "--only", "b", "--simulator", "isaac", "--live", "0.5"]
    hw = Link("arm", "t_arm", run=Run(spec=spec, on="hardware", after=tmp_path / "sim", yes=True, out=tmp_path / "h"))
    with pytest.raises(ValueError, match="autostart: false"):
        command(hw, autostart=True)
    assert command(hw, autostart=False)[-5:] == ["--on", "hardware", "--yes", "--after", str(tmp_path / "sim")]
    hw.run.yes = False
    with pytest.raises(ValueError, match="run.yes"):
        command(hw, autostart=False)


class _FakeReader:
    """A fastmq topic of the test: its messages and whether its writer is there."""
    topics: dict = {}

    def __init__(self, name):
        self.name = name
        _FakeReader.topics.setdefault(name, {"msgs": [], "connected": False})

    @property
    def connected(self):
        return self.topics[self.name]["connected"]

    def latest(self):
        msgs = self.topics[self.name]["msgs"]
        out = msgs[-1] if msgs else None
        msgs.clear()
        return out

    def close(self):
        pass


def test_dryrun_link_controller(tmp_path, monkeypatch):
    """studio:dryrun_link.py, by its config: per robot, dryrun's messages on its topic, the joints renamed, the robot
    moved and linked; the run's state in the log; a robot of the config not in the project, and joints that do not
    match, said."""
    import importlib.util
    from types import SimpleNamespace

    from studio import robot_link as rl
    from studio.project import CONTROLLER_EXAMPLES

    monkeypatch.setattr(rl, "Reader", _FakeReader)
    _FakeReader.topics = {}
    (tmp_path / "link.yaml").write_text("robots:\n  - {robot: arm, topic: t_arm, prefix: arm_, joints: {j3: tool}}\n"
                                        "  - {robot: ghost, topic: t_ghost}\n")
    spec = importlib.util.spec_from_file_location("dryrun_link", CONTROLLER_EXAMPLES / "dryrun_link.py")
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)

    class Robot:
        names = ["arm_j1", "arm_j2", "tool", "arm_j4"]

        def __init__(self):
            self.q, self.status, self.links, self.connected = {}, {}, [], False

        def follow(self, q, status=None):
            self.q.update(q)
            self.status = dict(status or {})

        def link(self, name, connected):
            self.links.append((name, connected))

    arm, lines = Robot(), []
    io = SimpleNamespace(memory={}, params={}, config_path=str(tmp_path / "link.yaml"), robots=lambda: ["arm"],
                         robot=lambda rid: arm,
                         **{lv: (lambda lv: lambda text: lines.append((lv, text)))(lv)
                            for lv in ("debug", "info", "warn", "error")})
    mod.reset(io)
    assert ("error", "dryrun link: no robot 'ghost' with control: external in the project") in lines
    topic = _FakeReader.topics["t_arm"]
    st = {"source": "dryrun", "id": "chirp", "op": "on mujoco", "message": "", "t": 1.0}
    for state, msg, live in (("record", "", True), ("record", "would stop: arm_j1 at its limit", True),
                             ("done", "would stop: arm_j1 at its limit", True), ("done", "", False)):
        topic["connected"] = live
        if live:
            topic["msgs"].append({"q": {"j1": 0.1, "j2": 0.2, "j3": 0.3, "j9": 9.0}, "status": {**st, "state": state,
                                                                                               "message": msg}})
        mod.step(io)
    assert arm.q == {"arm_j1": 0.1, "arm_j2": 0.2, "tool": 0.3}  # renamed; j9 is not the robot's
    assert arm.links[-2:] == [("dryrun (t_arm)", True), ("dryrun (t_arm)", False)]
    assert lines[1:] == [("info", "arm: waiting for dryrun on t_arm"),
                         ("warn", "arm: not a joint of the robot: j9 (dryrun's names; set joints or prefix)"),
                         ("info", "arm: not moved by dryrun: arm_j4"),
                         ("info", "arm: dryrun linked"), ("info", "arm: chirp on mujoco"), ("debug", "arm: chirp: record"),
                         ("warn", "arm: chirp: would stop: arm_j1 at its limit"), ("info", "arm: chirp done at t = 1.00 s"),
                         ("info", "arm: dryrun gone; the robot holds its last pose")]


def test_anymal_dryrun_project_links_its_robots():
    """examples/anymal_dryrun: two external robots, the inner link and the external runner sharing one config, the
    runner waiting for Start; the worker gets the config's path."""
    import yaml

    from studio.dryrun.link import load
    from studio.project import Project, worker_payload

    root = Path(__file__).resolve().parents[1] / "examples" / "anymal_dryrun"
    p = Project.model_validate(yaml.safe_load((root / "project.yaml").read_text()))
    inner, ext = p.controllers
    assert (inner.use, inner.type, ext.use, ext.type, ext.autostart) == ("studio:dryrun_link.py", "inner", "studio:dryrun",
                                                                         "external", False)
    assert inner.config == ext.config == "dryrun_link.yaml"
    links = load(root / inner.config)
    robots = {e.id for e in p.elements if getattr(e, "control", "") == "external"}
    assert {x.robot for x in links} == robots == {"anymal", "arm"} and all(x.run and x.run.spec.exists() for x in links)
    from studio import library as lib

    payload = worker_payload(p, root, library=lib.library_dirs(project_dir=root))
    assert list(payload["controller_configs"].values()) == [str(root / "dryrun_link.yaml")]


def test_external_controller_waits_for_start(tmp_path):
    """An external entry with autostart: false is made, left stopped until Start; its config's path in its
    environment (STUDIO_CONTROLLER_CONFIG)."""
    from studio.external import ExternalControllers
    from studio.project import Project

    path = tmp_path / "project.yaml"
    path.write_text("name: x\n")
    p = Project.model_validate({"name": "x", "simulator": "mujoco", "controllers": [
        {"use": "sleep 30", "type": "external", "autostart": False, "config": "link.yaml"}]})
    ext = ExternalControllers(ask=False)
    try:
        ext.sync(p, path)
        proc = ext.procs["sleep 30"]
        assert proc.state == "stopped" and proc.proc is None
        assert proc.env["STUDIO_CONTROLLER_CONFIG"] == str(tmp_path / "link.yaml")
        assert proc.env["STUDIO_CONTROLLER_AUTOSTART"] == "0"
        ext.sync(p, path)  # a sync (an edit, a rebuild) does not start it
        assert ext.procs["sleep 30"] is proc and proc.state == "stopped"
        ext.action("sleep 30", "start")
        assert proc.state == "running"
    finally:
        ext.close()
