"""The dry-run workflow (studio/dryrun): the actuator, commands and model on their own, then a small arm through the
MuJoCo worker: a command within the limits passes, one beyond a limit is caught, a fast swing hits the torque limit,
and MuJoCo agrees with Pinocchio's inverse dynamics on the simulated motion."""

import sys
from pathlib import Path

import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).parent))
from _env import MUJOCO_PY  # noqa: E402

pytest.importorskip("pinocchio")

from studio.dryrun import commands  # noqa: E402
from studio.dryrun.actuator import DCMotorPD, frames  # noqa: E402
from studio.dryrun.model import RobotModel  # noqa: E402
from studio.dryrun.spec import CommandSpec, DryRunSpec, per_joint  # noqa: E402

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


def test_commands_and_start(arm):
    m = RobotModel.load(arm)
    spec = DryRunSpec(robot={"urdf": str(arm)}, initial={"joints": {"j1": 0.2}, "start": "ramp", "ramp": 1.0, "hold": 0.5})
    q0 = commands.initial_pose(spec, m.names, m.lower, m.upper)
    assert q0.tolist() == [0.2, 0.0]
    c = commands.build(CommandSpec(name="c", kind="chirp", f0=1, f1=3, duration=2.0, offset=0.1, amplitude={"j2": 0.3}),
                       spec, m.names, q0)
    assert c.n_pre == 600 and len(c.t) == 600 + 800
    assert c.t[0] == pytest.approx(-1.5) and c.t[c.n_pre] == 0.0
    assert np.allclose(c.targets[0], q0) and np.allclose(c.targets[c.n_pre:, 0], 0.1)
    assert np.abs(c.targets[c.n_pre:, 1] - 0.1).max() == pytest.approx(0.3, abs=1e-3)
    p = commands.build(CommandSpec(name="p", kind="pace_chirp", duration=1.0, bias=[0, 0.5], scale=[1, 2],
                                   directions=[1, -1]), spec, m.names, q0)
    assert np.allclose(p.targets[p.n_pre:, 1], -(np.sin(2 * np.pi * (0.1 * p.t[p.n_pre:] + 4.95 * p.t[p.n_pre:] ** 2)) + 0.5) * 2)


# ---- step 6: through the MuJoCo worker ---------------------------------------------------------------------------
@needs_mujoco
def test_dryrun_in_mujoco(arm, tmp_path):
    from studio.config import AppConfig, SimulatorConfig
    from studio.dryrun.run import DryRun
    from studio.dryrun.spec import load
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
    from studio.dryrun.report import write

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
sys.path.insert(0, sys.argv[1])
from isaaclab.actuators import DCMotor, DCMotorCfg
from isaaclab.utils.types import ArticulationActions
from studio.dryrun.actuator import DCMotorPD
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
    from studio.dryrun.spec import load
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
