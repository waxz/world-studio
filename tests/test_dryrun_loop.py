"""The run loop shared by the simulators and the real robot (studio/dryrun/sequence.py), its safety monitor, the
command modes and shapes, the hardware adapter's calibration, and a whole hardware run on the emulator (MuJoCo in
real time behind the TCP protocol), stopped by the monitor when a command goes wrong."""

import sys
from pathlib import Path

import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).parent))
from _env import MUJOCO_PY  # noqa: E402

from studio.dryrun import sequence, waves  # noqa: E402
from studio.dryrun.safety import Monitor  # noqa: E402

needs_mujoco = pytest.mark.skipif(not MUJOCO_PY.exists(), reason=f"no MuJoCo venv at {MUJOCO_PY}")


# ---- shapes ------------------------------------------------------------------------------------------------------
def test_edges_and_moves():
    dt = 0.001
    sq = waves.build({"segments": [{"square": 2.0, "frequency": 1.0, "duty": 0.25}]}, dt)
    assert np.mean(sq.w > 0) == pytest.approx(0.25, abs=0.01) and set(np.unique(sq.w)) == {-1.0, 1.0}
    slew = waves.build({"segments": [{"square": 2.0, "frequency": 1.0, "rise": 0.1}]}, dt)
    assert np.max(np.abs(np.diff(slew.w))) == pytest.approx(2 / 0.1 * dt)  # a full swing in `rise` s
    a = waves.build({"segments": [{"prbs": 1.0, "bit": 0.05, "seed": 7}]}, dt)
    b = waves.build({"segments": [{"prbs": 1.0, "bit": 0.05, "seed": 7}]}, dt)
    assert np.array_equal(a.w, b.w) and 5 < np.sum(np.diff(a.w) != 0) < 20
    tri = waves.build({"segments": [{"triangle": 1.0, "frequency": 1.0}]}, dt)
    assert tri.w.max() == pytest.approx(1, abs=1e-3) and np.ptp(np.abs(np.diff(tri.w))) < 1e-6  # constant speed
    for prof in ("linear", "cosine", "minjerk", "trapezoid"):
        p = waves.profile(np.linspace(0, 1, 101), prof)
        assert p[0] == pytest.approx(0) and p[-1] == pytest.approx(1) and np.all(np.diff(p) >= -1e-12), prof
    mv = waves.build({"start": 0.0, "segments": [{"move": 1.0, "to": 2.0}]}, dt)
    assert mv.w[-1] == pytest.approx(2.0, abs=1e-3) and np.diff(mv.w)[0] < 1e-6  # minjerk: starts at rest


def test_move_time_from_max_speed():
    m = sequence.move(np.zeros(2), np.array([1.0, 0.2]), 0.01, ramp=0.5, max_speed=0.5, profile="linear")
    assert len(m) == 200  # 1 rad at 0.5 rad/s: 2 s, longer than the ramp
    assert len(sequence.move(np.zeros(2), np.ones(2), 0.01, jump=True)) == 0


# ---- the loop on a toy backend -------------------------------------------------------------------------------------
class Toy:
    """Joints that follow their target with a lag; or stick (a joint that cannot move)."""

    def __init__(self, n=2, q0=0.0, lag=0.2, stuck=False):
        self.q, self.dq = np.full(n, q0, float), np.zeros(n)
        self.lag, self.stuck = lag, stuck
        self.sent, self.damped = [], None

    def state(self):
        return {"q": self.q.copy(), "q_enc": self.q.copy(), "dq": self.dq.copy(), "tau": np.zeros_like(self.q)}

    def apply(self, c):
        self.sent.append(c)
        if not self.stuck:
            new = self.q + self.lag * (np.asarray(c["q"]) - self.q)
            self.dq, self.q = (new - self.q) / 0.01, new
        return {"applied": np.asarray(c["q"])}

    def damp(self, kd):
        self.damped = np.asarray(kd)


def _plan(n_rec=50, q=0.3, **kw):
    p = {"dt": 0.01, "joints": ["a", "b"], "start": np.zeros(2), "pose": np.full(2, q), "kp": np.full(2, 50.0),
         "kd": np.ones(2), "approach": {"to": np.full(2, q), "ramp": 0.5, "max_speed": None, "profile": "cosine"},
         "hold": 0.2, "settle": None, "confirm": False,
         "record": {"q": np.full((n_rec, 2), q) + np.linspace(0, 0.1, n_rec)[:, None], "dq": np.zeros((n_rec, 2)),
                    "tau": np.zeros((n_rec, 2)), "kp": np.full((n_rec, 2), 50.0), "kd": np.ones((n_rec, 2))},
         "finish": {"to": np.zeros(2), "time": 0.3, "hold": 0.1}, "safety": {}}
    p.update(kw)
    return p


def test_loop_phases_and_recording():
    b = Toy()
    out = sequence.run(b, _plan(settle={"position": 0.01, "speed": 0.05, "time": 0.1, "timeout": 2.0}), log=lambda *a: None)
    ph = [sequence.PHASES[i] for i in out["phase"].astype(int)]
    order = [p for i, p in enumerate(ph) if i == 0 or ph[i - 1] != p]
    assert order == ["approach", "hold", "settle", "record", "finish"]
    assert ph.count("record") == 50 and out["completed"] and out["abort"] is None
    assert out["k0"] == ph.index("record")
    assert any(e["event"] == "settled" for e in out["events"])
    # sample k is the state before step k; the targets recorded are the ones sent
    assert np.allclose(out["target"], [c["q"] for c in b.sent])
    q, tg = out["q"], out["target"]
    assert np.allclose(q[1:], q[:-1] + 0.2 * (tg[:-1] - q[:-1]))  # the state after each command, a step later
    assert out["applied"].shape == out["target"].shape  # the backend's extras are recorded too
    # the approach starts from the measured angles: here 0, the pose 0.3, cosine
    assert out["target"][0] == pytest.approx([0, 0]) and np.all(np.diff(out["target"][:50, 0]) >= 0)


def test_stop_path_brings_the_joints_to_rest():
    dt = 0.002
    t = np.arange(0, 1.0, dt)
    q = np.stack([0.4 * np.sin(2 * np.pi * 2 * t), np.full_like(t, 0.3)], 1)  # ends near the crossing at full speed
    v = (q[-1] - q[-2]) / dt
    acc = np.abs(np.diff(q, 2, axis=0)).max() / dt ** 2
    qs, vs, fade = sequence.stop_path(q, dt, 0.0, acc)
    assert vs[-1] == pytest.approx(np.zeros(2), abs=1e-9) and fade[-1] == pytest.approx(0.0)
    assert qs[0] - q[-1] == pytest.approx(v * dt, abs=1e-3)  # goes on from the command, no jump in speed
    assert qs[-1, 0] - q[-1, 0] == pytest.approx(v[0] * len(qs) * dt / 2, rel=0.01)  # speed x time / 2
    assert abs(qs[-1, 0] - q[-1, 0]) < 0.4  # no further than the command's own swing
    assert np.abs(np.diff(np.vstack([q[-1:], qs]), 2, axis=0)).max() / dt ** 2 <= 1.01 * acc
    assert np.all(qs[:, 1] == 0.3)  # a joint at rest stays
    lo = np.array([-1.0, -1.0])
    qc, vc, _ = sequence.stop_path(q, dt, 0.0, acc, lower=lo, upper=np.array([q[-1, 0] + 0.05, 1.0]))
    assert qc[:, 0].max() <= q[-1, 0] + 0.05 + 1e-12  # kept inside the limits


def test_stop_and_release_after_the_command():
    b = Toy()
    rec = np.full((50, 2), 0.3) + np.linspace(0, 0.5, 50)[:, None]  # still moving at the end: 1 rad/s
    p = _plan(record={"q": rec, "dq": np.zeros((50, 2)), "tau": np.ones((50, 2)), "kp": np.full((50, 2), 80.0),
                      "kd": np.full((50, 2), 2.0)},
              stop={"time": 0.0, "max_accel": 10.0, "hold": 0.1, "release": 0.2}, damping=3.0)
    out = sequence.run(b, p, log=lambda *a: None)
    ph = [sequence.PHASES[i] for i in out["phase"].astype(int)]
    order = [x for i, x in enumerate(ph) if i == 0 or ph[i - 1] != x]
    assert order == ["approach", "hold", "record", "stop", "finish", "release"]
    stop = out["phase"] == sequence.PHASES.index("stop")
    assert out["tau_ff"][stop][0] == pytest.approx(np.ones(2), abs=0.01) and out["tau_ff"][stop][-1] == pytest.approx(0)
    assert out["kp"][stop][-1] == pytest.approx(50.0) and out["dq_target"][stop][-1] == pytest.approx(0)
    rel = out["phase"] == sequence.PHASES.index("release")
    assert out["kp"][rel][-1] == pytest.approx(0) and out["kd"][rel][-1] == pytest.approx(3.0)
    assert out["completed"] and out["abort"] is None
    assert any(e["event"] == "stopped" for e in out["events"])
    # off: the command, then the finish, as before
    out = sequence.run(Toy(), _plan(stop=None), log=lambda *a: None)
    assert sequence.PHASES.index("stop") not in out["phase"]


def test_collection_is_the_command_alone():
    from studio.dryrun.run import collection

    ph = np.array([0, 0, 1, 4, 4, 4, 7, 5])
    arrays = {"phase": ph, "time": np.arange(8) - 3.0, "q": np.arange(16.0).reshape(8, 2), "joints": np.array(["a", "b"]),
              "start": np.zeros(2)}
    c = collection(arrays)
    assert c["time"].tolist() == [0.0, 1.0, 2.0] and c["q"].shape == (3, 2) and c["joints"].tolist() == ["a", "b"]
    assert np.all(c["phase"] == 4) and c["start"].shape == (2,)


def test_settle_timeout_stops_on_the_robot_only():
    plan = _plan(settle={"position": 0.01, "speed": 0.05, "time": 0.1, "timeout": 0.3})
    sim = sequence.run(Toy(stuck=True), plan, log=lambda *a: None)
    assert sim["completed"] and any(e["event"] == "settle_timeout" for e in sim["events"])
    b = Toy(stuck=True)
    hw = sequence.run(b, plan, log=lambda *a: None, hardware=True)
    assert hw["abort"] == "settle_timeout" and not hw["completed"] and b.damped is not None


def test_monitor_stops_and_damps():
    plan = _plan(safety={"max_tracking_error": 0.05, "enforce": True}, damping=[3.0, 3.0])
    b = Toy(stuck=True)
    out = sequence.run(b, plan, log=lambda *a: None)
    assert out["abort"] == "tracking" and np.allclose(b.damped, 3.0)
    assert sequence.PHASES[int(out["phase"][-1])] == "aborted" and len(b.sent) == len(out["phase"]) - 1
    # not enforced (the simulator): the same trip, kept, and the run goes on
    out = sequence.run(Toy(stuck=True), {**plan, "safety": {"max_tracking_error": 0.05}}, log=lambda *a: None)
    assert out["completed"] and out["trips"][0]["kind"] == "tracking"


def test_monitor_kinds():
    m = Monitor({"lower": [-1, -np.inf], "upper": [1, np.inf], "position_margin": 0.05, "max_speed": 2.0,
                 "max_torque": 10.0, "max_target_step": 0.1, "watchdog": 0.01}, ["a", "b"], 0.01)
    st = {"q_enc": np.array([0.97, 0.0]), "dq": np.array([0.0, 3.0]), "tau": np.array([11.0, 0.0]), "age": 0.02}
    m.check(0, 0.0, "record", st, {"q": np.array([0.9, 0.0]), "kp": 0.0})
    trips = m.check(1, 0.01, "record", st, {"q": np.array([1.2, 0.0]), "kp": 0.0})
    kinds = {t["kind"] for t in m.trips}
    assert kinds == {"joint_limit", "speed", "torque", "watchdog", "command_limit", "target_step"}
    assert {t["kind"] for t in trips} == {"command_limit", "target_step"}  # once each


def test_confirm_waits_for_the_operator():
    calls = []

    def ready():
        calls.append(1)
        return len(calls) > 5

    out = sequence.run(Toy(), _plan(confirm=True), ready=ready, log=lambda *a: None)
    ph = [sequence.PHASES[i] for i in out["phase"].astype(int)]
    assert ph.count("ready") == 5 and ph.index("ready") < ph.index("record")


# ---- command modes -------------------------------------------------------------------------------------------------
def test_modes():
    from studio.dryrun import commands
    from studio.dryrun.spec import CommandSpec, DryRunSpec

    spec = DryRunSpec(name="t", robot={"urdf": "x.urdf"}, joints=["a", "b"], dt=0.01,
                      initial={"from": {"a": 0.1, "b": 0.2}, "start": "placed", "hold": 0.1}, commands=[])
    fr = commands.Frames(np.full(2, -3.0), np.full(2, 3.0), kp=np.array([50.0, 50.0]), kd=np.array([1.0, 1.0]))
    shape = {"segments": [{"hold": 1.0}]}
    v = commands.build(CommandSpec(name="v", kind="wave", mode="velocity", shape=shape, centre=0.5, amplitude=0.0),
                       spec, ["a", "b"], fr)
    body = v.t >= 0
    assert np.allclose(v.dq_targets[body], 0.5)
    assert v.targets[body][0] == pytest.approx([0.1, 0.2])  # from the pose held (`from`: speeds are no pose)
    assert v.targets[body][-1] == pytest.approx(np.array([0.1, 0.2]) + 0.5 * 0.99)
    t = commands.build(CommandSpec(name="t", kind="wave", mode="torque", shape=shape, centre=2.0, amplitude=0.0),
                       spec, ["a", "b"], fr)
    assert np.allclose(t.tau_ff[t.t >= 0], 2.0) and np.all(t.kp[t.t >= 0] == 0) and np.all(t.kp[t.t < 0] == 50)
    g = commands.build(CommandSpec(name="g", kind="wave", mode="torque", shape=shape, gains={"kp": 5.0, "kd": {"a": 0.3, "b": 0.4}}),
                       spec, ["a", "b"], fr)
    assert np.allclose(g.kp[g.t >= 0], 5.0) and np.allclose(g.kd[g.t >= 0], [0.3, 0.4])
    f = commands.build(CommandSpec(name="f", kind="sine", frequency=1.0, duration=1.0, amplitude=0.1, feedforward=True),
                       spec, ["a", "b"], fr)
    assert np.max(f.dq_targets) == pytest.approx(0.1 * 2 * np.pi, rel=0.01)
    p = commands.plan(f, spec, ["a", "b"], fr, hardware=True)
    assert p["approach"]["max_speed"] == 0.5 and not p["approach"]["jump"]  # the robot: always a move
    assert commands.plan(f, spec, ["a", "b"], fr)["approach"]["jump"]  # placed in the simulator


# ---- the hardware adapter ------------------------------------------------------------------------------------------
class FakeRobot:
    """A robot with its joints in another order, other names, a sign and an offset."""

    def __init__(self):
        self.q = np.array([10.5, -0.2, 0.3])  # c (not in the spec: index 0 is "x"), b, a
        self.cmds = []

    def connect(self):
        return {"joints": ["x", "rb", "ra"], "rate": 100.0}

    def read(self):
        return {"t": 1.0, "q": self.q, "dq": np.array([0, 1.0, 2.0]), "tau": np.array([0, 3.0, 4.0])}

    def command(self, q, dq, kp, kd, tau):
        self.cmds.append((q, dq, kp, kd, tau))

    def damp(self, kd):
        self.cmds.append(("damp", kd))

    def close(self):
        pass


def test_hardware_calibration():
    from studio.dryrun.hardware import DriverError, HardwareBackend

    with pytest.raises(DriverError, match="not in the spec"):
        HardwareBackend(FakeRobot(), ["a", "b"], 0.01, {"a": "ra", "b": "rb"})
    r = FakeRobot()
    b = HardwareBackend(r, ["a", "b", "c"], 0.01, {"a": "ra", "b": "rb", "c": 0}, sign=[1, -1, 1],
                        offset=[0.0, 0.1, 10.0], log=lambda *a: None)
    st = b.state()
    assert st["q"] == pytest.approx([0.3, 0.3, 0.5])  # model = (robot - offset) * sign
    assert st["dq"] == pytest.approx([2.0, -1.0, 0.0]) and st["tau"] == pytest.approx([4.0, -3.0, 0.0])
    b.apply({"q": np.array([0.3, 0.3, 0.5]), "dq": np.zeros(3), "tau": np.array([1.0, 1.0, 0.0]),
             "kp": np.array([1.0, 2.0, 3.0]), "kd": 0.5})
    q, dq, kp, kd, tau = r.cmds[-1]
    assert q == pytest.approx(r.q) and kp == pytest.approx([3.0, 2.0, 1.0]) and tau == pytest.approx([0.0, -1.0, 1.0])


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
    assert any("no simulator dry-run" in m for m in log)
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
