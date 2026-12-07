"""The run loop shared by the simulators and the real robot (sequence.py), its safety monitor, the stop after a
command, the recording, the command modes and shapes, and the hardware adapter's calibration. numpy only: no
simulator, no robot (robot_studio's tests run it on the emulator)."""

import numpy as np
import pytest

from dryrun import sequence, waves
from dryrun.safety import Monitor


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
    from dryrun.record import collection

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
    from dryrun import commands
    from dryrun.spec import CommandSpec, DryRunSpec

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
    from dryrun.backends import DriverError, HardwareBackend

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


# ---- the studio's live view (view.py) ----------------------------------------------------------------------------
class FakePub:
    def __init__(self):
        self.msgs = []

    def publish(self, data, timeout=0):
        import json

        self.msgs.append(json.loads(data))
        return True


def _with_view(monkeypatch, robot="arm", every=0.0):
    from dryrun import view

    pub = FakePub()
    monkeypatch.setitem(view._views, (robot, ""), view.View(robot, ["a", "b"], every=every, pub=pub))
    return pub


def test_view_sends_the_urdf_angles(monkeypatch):
    pub = _with_view(monkeypatch)
    out = sequence.run(Toy(), _plan(view={"robot": "arm", "shift": [0.1, -0.2]}), log=lambda *a: None)
    n = len(out["phase"])
    assert len(pub.msgs) == n + 1  # every tick (every = 0) and the state after the last one, each once
    m = pub.msgs[5]
    assert set(m) == {"t", "q", "dq", "grip", "ack", "status"} and m["dq"] == {"a": 0.0, "b": 0.0} and m["grip"] is False
    # dryrun's state, as a robot program's status (the studio's robot panel; studio:dryrun_link.py logs it)
    assert m["status"] == {"source": "dryrun", "id": "", "op": "on mujoco", "state": "approach", "message": "",
                           "t": 0.05}
    states = [x["status"]["state"] for x in pub.msgs]
    assert states[-1] == "done" and "record" in states and states.index("record") > states.index("approach")
    # no q_sim (a robot): the measured angle moved into the URDF's frame
    assert [m["q"]["a"], m["q"]["b"]] == pytest.approx(out["q"][5] + [0.1, -0.2])
    assert m["t"] == pytest.approx(5 * 0.01)


def test_view_drops_frames_but_not_the_last(monkeypatch):
    pub = _with_view(monkeypatch, every=10.0)
    b = Toy()
    sequence.run(b, _plan(view={"robot": "arm"}), log=lambda *a: None)
    assert len(pub.msgs) == 2  # the first tick, then the final state
    assert [pub.msgs[-1]["q"]["a"], pub.msgs[-1]["q"]["b"]] == pytest.approx(b.q)


def test_live_paces_the_run(monkeypatch):
    _with_view(monkeypatch)
    plan = _plan(view={"robot": "arm", "live": 10.0})
    out = sequence.run(Toy(), plan, log=lambda *a: None)
    due = (len(out["phase"]) - 1) * 0.01 / 10.0
    assert out["wall_total"] >= 0.95 * due
    fast = sequence.run(Toy(), _plan(), log=lambda *a: None)
    assert fast["wall_total"] < 0.5 * due


def test_no_fastmq_no_view(monkeypatch):
    import sys

    from dryrun import view

    monkeypatch.setitem(sys.modules, "fastmq", None)  # import fastmq raises ImportError
    monkeypatch.setattr(view, "_views", {})
    said = []
    out = sequence.run(Toy(), _plan(view={"robot": "arm"}), log=said.append)
    assert out["completed"] and any("fastmq is not installed" in s for s in said)


# ---- the collision guard in the monitor --------------------------------------------------------------------------
class FakeGuard:
    """Trips when the first joint's URDF angle is above `at`."""

    def __init__(self, at):
        self.at, self.seen = at, []

    def check(self, q):
        self.seen.append(np.asarray(q, float).copy())
        return ("l1_0", "base_0", -0.001, 0.01) if q[0] > self.at else None


def test_monitor_collision_guard():
    g = FakeGuard(0.35)
    mon = Monitor({"urdf_offset": [0.05, 0.0]}, ["a", "b"], 0.01, guard=g)
    st = {"q_enc": np.array([0.3, 0.0]), "dq": np.zeros(2)}
    assert mon.check(0, 0.0, "record", st, {"q": np.array([0.3, 0.0]), "kp": 1.0}) == []
    # the URDF angle is the controller's less urdf_offset: 0.25 here, and the target 0.25
    assert g.seen[-2][0] == pytest.approx(0.25) and g.seen[-1][0] == pytest.approx(0.25)
    out = mon.check(1, 0.01, "record", st, {"q": np.array([0.45, 0.0]), "kp": 1.0})  # the target is beyond
    assert [t["kind"] for t in out] == ["collision"] and "commanded to" in out[0]["text"] and out[0]["limit"] == 0.01
    st2 = {**st, "q_sim": np.array([0.5, 0.0])}  # a simulator's own angle is used as it is
    assert mon.check(2, 0.02, "record", st2, {"q": np.array([0.3, 0.0]), "kp": 1.0}) == []  # once per run
    assert mon.config()["collision_guard"] is True


def test_guard_stops_the_run():
    plan = _plan(safety={"enforce": True})
    out = sequence.run(Toy(), plan, log=lambda *a: None, guard=FakeGuard(0.32))
    assert out["abort"] == "collision" and out["trips"][0]["kind"] == "collision"
    assert sequence.PHASES[int(out["phase"][-1])] == "aborted"


def test_view_says_why_the_run_stopped(monkeypatch):
    """The studio sees the trip: in a simulator "would stop" and the run goes on to done; on the robot the run ends
    in error with the trip's text."""
    for enforce, end in ((False, "done"), (True, "error")):
        pub = _with_view(monkeypatch)
        plan = _plan(name="sway", safety={"enforce": enforce}, view={"robot": "arm", "on": "hardware" if enforce else "isaac"})
        sequence.run(Toy(), plan, log=lambda *a: None, guard=FakeGuard(0.32))
        s = pub.msgs[-1]["status"]
        assert s["id"] == "sway" and s["state"] == end and "l1_0" in s["message"]
        assert s["op"] == ("on the robot" if enforce else "on isaac") and s["message"].startswith("would stop") != enforce


def test_view_on_a_named_topic(monkeypatch):
    """--studio-topic: the view on that fastmq topic (a studio's dryrun link reads it), one publisher per topic."""
    from dryrun import view

    made = []

    class FakeView(view.View):
        def __init__(self, robot, joints, ns=None, every=view.EVERY, pub=None, name=None):
            made.append(name)
            super().__init__(robot, joints, ns, every, pub=FakePub(), name=name)

    monkeypatch.setattr(view, "View", FakeView)
    monkeypatch.setattr(view, "_views", {})
    a = view.get({"robot": "arm", "topic": "t_arm"}, ["a"])
    assert view.get({"robot": "arm", "topic": "t_arm"}, ["a"]) is a
    view.get({"robot": "arm"}, ["a"])
    assert made == ["t_arm", None]
