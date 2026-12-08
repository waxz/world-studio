"""worldstudio: verify on the UR5e example, the link (Live, Driver) on robotnode's in-process bus, and the page (viser)
built and stepped without a browser."""

import sys
import time
from pathlib import Path

import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "src"))  # the package, uninstalled

import worldstudio  # noqa: E402,F401  (the sibling packages on the path)
from robotnode.config import load  # noqa: E402
from robotnode.link import Bus, ControllerSide, RobotSide  # noqa: E402

EXAMPLE = Path(worldstudio.__file__).resolve().parents[3] / "robotnode" / "examples" / "ur5e_reach.yaml"


def _cfg():
    return load(str(EXAMPLE))


# ---- verify ----------------------------------------------------------------------------------------------------------
def test_verify_ur5e():
    from worldstudio.verify import verify

    rep = verify(_cfg())
    assert rep.errors == 0, rep.text()
    mass = next(f for f in rep.findings if f.check == "mass")
    assert "21.700 kg" in mass.message  # the URDF's link masses: 21.70 kg
    world_plan = [f for f in rep.findings if f.check == "plan" and "world" in f.message]
    assert world_plan and world_plan[0].level == "ok"


def test_verify_flags_an_object_in_the_way():
    from worldstudio.verify import WorldShapes, verify

    cfg = _cfg()
    table = next(o for o in cfg.world.objects if o.name == "table")
    table.pos = [table.pos[0], table.pos[1], 0.5]  # up through the arm at its initial pose
    rep = verify(cfg)
    world = next(f for f in rep.findings if f.check == "world")
    assert world.level == "error" and "table" in world.message, rep.text()
    shapes = WorldShapes(cfg, rep.model)
    assert min(d for a, b, d in shapes.distances(np.asarray(cfg.robot.initial)) if b == "table") <= 0


# ---- the link ----------------------------------------------------------------------------------------------------------
def test_live_follows_state_and_status():
    from worldstudio.live import Live

    cfg, bus = _cfg(), Bus()
    robot = RobotSide(cfg, bus)
    ctrl = ControllerSide(cfg, bus, ["point 1", "point 2"], ["move", "hold"])
    live = Live(cfg, bus=bus)
    q = np.array([0.1, -1.2, 1.0, -1.5, -1.6, 0.2])
    for k in range(5):
        robot.publish(0.004 * k, q + 0.01 * k, np.zeros(6), np.zeros(6))
    ctrl.status(0.016, 1, "hold", "running")
    assert live.poll() == 5
    s = live.snapshot()
    assert s["frames"] == 5 and s["t"] == pytest.approx(0.016)
    np.testing.assert_allclose(s["q"], q + 0.04)
    assert s["status"]["command"] == "point 2" and s["status"]["phase"] == "hold"
    assert s["status"]["state"] == "running" and s["rate"] == 5.0


def test_driver_moves_toward_the_target_at_max_speed():
    from worldstudio.live import Driver, Live

    cfg, bus = _cfg(), Bus()
    robot = RobotSide(cfg, bus)
    live = Live(cfg, bus=bus)
    q0 = np.asarray(cfg.robot.initial, float)
    robot.publish(0.0, q0, np.zeros(6), np.zeros(6))
    live.poll()
    drv = Driver(cfg, bus, max_speed=1.0)
    target = q0 + np.array([1.0, 0, 0, 0, 0, -0.5])
    first = drv.step(target, live)
    np.testing.assert_allclose(first, q0)  # the first command: where the robot is
    time.sleep(0.05)
    q = drv.step(target, live)
    moved = q - q0
    assert 0 < moved[0] <= 0.1 + 1e-9 and moved[5] == pytest.approx(-moved[0])  # at most 1 rad/s, each joint
    assert np.all(moved[1:5] == 0)
    cmd = None
    while (c := robot.command()) is not None:
        cmd = c
    assert cmd is not None
    np.testing.assert_allclose(cmd.q, q)
    drv.close()


# ---- the studio's state and actions (app.py) -------------------------------------------------------------------------
@pytest.fixture
def world_app():
    pytest.importorskip("viser")
    from worldstudio.app import WorldApp
    from worldstudio.live import Live

    cfg, bus = _cfg(), Bus()
    robot = RobotSide(cfg, bus)
    app = WorldApp(cfg, live=Live(cfg, bus=bus), bus=bus, log=lambda *a: None)
    try:
        yield app, robot
    finally:
        app.stop()


def test_app_follows_then_sliders(world_app):
    from worldstudio.app import FOLLOW, SLIDERS

    app, robot = world_app
    assert app.model.mass() == pytest.approx(21.70, abs=0.01) and app.mode == FOLLOW
    q = np.asarray(app.cfg.robot.initial, float) + 0.1
    robot.publish(1.0, q, np.zeros(6), np.zeros(6))
    app.live.poll()
    app.step()
    np.testing.assert_allclose(app.q_shown, q)
    s = app.state()
    assert s["link"]["frames"] == 1 and s["clearance"]["world"] is not None and s["tip"]["frame"] == "tool0"
    app.action("joint", {"name": "shoulder_pan_joint", "value": 0.5})  # a slider: the pose from the sliders
    robot.publish(1.1, q + 0.2, np.zeros(6), np.zeros(6))
    app.live.poll()
    app.step()
    assert app.mode == SLIDERS and app.q_shown[0] == pytest.approx(0.5) and app.q_shown[1] == pytest.approx(q[1])
    app.action("mode", {"mode": "follow"})
    app.step()
    np.testing.assert_allclose(app.q_shown, q + 0.2)


def test_app_designs_the_world(world_app):
    app, _ = world_app
    n = len(app.cfg.world.objects)
    name = app.action("world_add", {"shape": "cylinder"})["name"]
    assert len(app.cfg.world.objects) == n + 1 and app.dirty and app.selection == {"kind": "object", "name": name}
    assert name in app.scene.objects and app.scene.gizmo[0] == name
    app.action("world_update", {"name": name, "fields": {"name": "pillar", "pos": [0.3, 0.3, 0.2], "shape": "box"}})
    o = next(o for o in app.cfg.world.objects if o.name == "pillar")
    assert o.shape == "box" and len(o.size) == 3 and app.selection["name"] == "pillar"
    with pytest.raises(ValueError):
        app.action("world_update", {"name": "pillar", "fields": {"name": "table"}})  # taken
    app._dragged_object("pillar", np.array([0.1, 0.2, 0.3]), np.array([0.0, 0.0, 0.5]))  # the gizmo
    o = next(o for o in app.cfg.world.objects if o.name == "pillar")
    np.testing.assert_allclose(o.pos, [0.1, 0.2, 0.3])
    np.testing.assert_allclose(o.rpy, [0, 0, 0.5])
    app.action("world_remove", {"name": "pillar"})
    assert len(app.cfg.world.objects) == n and app.selection is None


def test_app_ik_and_target(world_app):
    app, _ = world_app
    p, _ = app.kin.tip_pose(app.q_shown)
    r = app.action("ik", {"pos": (p + [0, 0, -0.05]).tolist(), "rpy": None})
    assert r["error_mm"] < 0.01
    np.testing.assert_allclose(app.kin.tip_pose(app.q_sliders)[0], p + [0, 0, -0.05], atol=1e-5)
    app.action("target", {"on": True, "orientation": False})
    assert app.scene.target is not None
    app._dragged_target(p + [0.02, 0, 0], np.array([1.0, 0, 0, 0]))
    np.testing.assert_allclose(app.kin.tip_pose(app.q_sliders)[0], p + [0.02, 0, 0], atol=1e-5)
    app.action("target", {"on": False})
    assert app.scene.target is None


def test_save_world_keeps_the_rest(tmp_path):
    from worldstudio.app import save_world

    text = EXAMPLE.read_text()
    f = tmp_path / "c.yaml"
    f.write_text(text)
    cfg = _cfg()
    cfg.world.objects[0].pos = np.array([0.5, 0.1, 0.18])
    save_world(f, cfg.world)
    out = f.read_text()
    before, after = text.split("\nworld:")[0], out.split("\nworld:")[0]
    assert before == after  # everything above the world: block, comments too
    import yaml

    w = yaml.safe_load(out)["world"]
    assert w["objects"][0]["pos"] == [0.5, 0.1, 0.18] and w["ground"] is True
    assert yaml.safe_load(out)["controller"] == yaml.safe_load(text)["controller"]  # below it too


# ---- the web server (web.py) -----------------------------------------------------------------------------------------
def test_web_guards_and_sign_in(world_app):
    import urllib.error
    import urllib.request

    from worldstudio.web import WorldWeb

    app, _ = world_app
    web = WorldWeb(app, port=0, allowed_hosts=["studio.test"], access_key="k-1")
    web.start()
    url = web.url

    def req(path, data=None, headers=None):
        r = urllib.request.Request(url + path, data=data, headers=headers or {}, method="POST" if data is not None else "GET")
        try:
            with urllib.request.urlopen(r, timeout=5) as resp:
                return resp.status, resp.read()
        except urllib.error.HTTPError as e:
            return e.code, e.read()

    try:
        assert req("/")[0] == 200 and b"studio-token" in req("/")[1]  # this machine: no sign-in
        assert req("/api/initial", b"{}")[0] == 403  # no page token
        ok = req("/api/initial", b"{}", {"X-Studio-Token": web.token, "Content-Type": "application/json"})
        assert ok[0] == 200 and json_ok(ok[1])
        assert req("/api/state", headers={"Host": "evil.example"})[0] == 403  # an unknown domain
        assert req("/api/state", headers={"Host": "studio.test"})[0] == 401  # a known one: signed in only
        assert req("/login", b"key=wrong", {"Host": "studio.test"})[0] == 401
        assert req("/api/nothing", b"{}", {"X-Studio-Token": web.token})[0] == 400
    finally:
        web.stop()


def json_ok(body: bytes) -> bool:
    import json

    return json.loads(body).get("ok") is True


def test_viser_port_refuses_a_websocket_not_through_the_page(world_app):
    import asyncio

    import websockets

    from worldstudio.web import WorldWeb

    app, _ = world_app
    web = WorldWeb(app, port=0)

    async def attempt():
        import viser

        # viser's own client protocol (so viser's version check passes): only the missing proxy mark is wrong
        async with websockets.connect(f"ws://127.0.0.1:{app.viser_port}", open_timeout=5,
                                      subprotocols=[f"viser-v{viser.__version__}"]) as ws:
            try:
                await asyncio.wait_for(ws.recv(), 5)
            except websockets.ConnectionClosed as e:
                return e.rcvd.code if e.rcvd else None
            return "open"

    try:
        assert asyncio.run(attempt()) == 1008
    finally:
        web.httpd.server_close()


# ---- teleoperation (teleop.py) ---------------------------------------------------------------------------------------
TELEOP = EXAMPLE.parent / "ur5e_teleop.yaml", EXAMPLE.parent / "crx10ia_teleop.yaml"


@pytest.fixture
def two_robots():
    pytest.importorskip("viser")
    from worldstudio.app import WorldApp
    from worldstudio.live import Live

    bus = Bus()
    ur, crx = load(str(TELEOP[0])), load(str(TELEOP[1]))
    app = WorldApp(ur, live=Live(ur, bus=bus), bus=bus, log=lambda *a: None, extras=[(crx, Live(crx, bus=bus))])
    try:
        yield app, bus, ur, crx
    finally:
        app.stop()


def test_teleop_sends_targets_a_controller_follows(two_robots):
    from robotnode.control.teleop import Teleop

    app, bus, ur, crx = two_robots
    s = app.state()["teleop"]
    assert [r["name"] for r in s["robots"]] == ["ur5e", "crx10ia"] and s["selected"] == "ur5e"
    crx_frames = s["robots"][1]["frames"]
    assert "ee_link" in crx_frames and "J6_link" in crx_frames and "base_link" not in crx_frames  # only what moves
    assert "crx10ia" in app.scene.extra

    ctrl = Teleop(crx, bus=bus, log=lambda *a: None)  # the CRX's controller, on the same bus
    app.action("teleop_select", {"robot": "crx10ia"})
    app.action("teleop_select", {"frame": "J6_link"})
    app.action("teleop_target", {"pos": [0.55, 0.25, 1.1], "rpy": None, "orientation": False})
    ctrl.step(0.0, np.asarray(crx.robot.initial, float))
    assert ctrl.target["frame"] == "J6_link" and ctrl.target["R"] is None
    np.testing.assert_allclose(ctrl.kin("J6_link").tip_pose(ctrl.goal)[0], [0.55, 0.25, 1.1], atol=1e-4)

    app.action("teleop_jog", {"axis": "z", "step": -0.05})  # from the target
    ctrl.step(0.004, np.asarray(crx.robot.initial, float))
    np.testing.assert_allclose(ctrl.target["pos"], [0.55, 0.25, 1.05], atol=1e-9)
    assert ctrl.targets == 2

    app.action("teleop_gizmo", {"on": True})
    assert "crx10ia" in app.scene.teleop_targets
    app.teleop._dragged("crx10ia", np.array([0.5, 0.3, 1.0]), np.array([1.0, 0, 0, 0]))  # within 20 ms of the jog
    app.teleop.step()  # the loop's next tick sends it
    ctrl.step(0.008, np.asarray(crx.robot.initial, float))
    np.testing.assert_allclose(ctrl.target["pos"], [0.5, 0.3, 1.0], atol=1e-9)
    # the UR5e's controller got none of it
    ur_ctrl = Teleop(ur, bus=bus, log=lambda *a: None)
    ur_ctrl.step(0.0, np.asarray(ur.robot.initial, float))
    assert ur_ctrl.goal is None


def test_teleop_history_and_trail(two_robots):
    app, bus, ur, _ = two_robots
    robot = RobotSide(ur, bus)
    ctrl = ControllerSide(ur, bus, ["teleop"], ["wait", "move", "hold"])
    q0 = np.asarray(ur.robot.initial, float)
    for k in range(100):  # 0.4 s at 250 Hz: states and the commands that went with them
        q = q0 + 0.001 * k
        ctrl.command(0.004 * k, q, dq=np.full(6, 0.25), tau_ff=np.arange(6.0))
        robot.publish(0.004 * k, q, np.full(6, 0.25), np.ones(6))
    app.live.poll()
    app.step()
    r = app.action("teleop_history", {"window": 10})
    assert r["robot"] == "ur5e"
    assert 19 <= len(r["states"]) <= 21 and 19 <= len(r["cmds"]) <= 21  # thinned to 50 Hz
    row = r["cmds"][-1]
    assert len(row) == 1 + 3 * 6 and row[1 + 2 * 6:] == [0.0, 1.0, 2.0, 3.0, 4.0, 5.0]  # tau_ff
    assert len(app.teleop.robot.trail) >= 19  # the tool's path
    ev = app.teleop.event()
    assert len(ev["states"]) >= 19 and ev["tool"] is not None
    assert app.teleop.event()["states"] == []  # each sample once


def test_teleop_planner_goes_with_the_target(two_robots):
    from robotnode.control.teleop import Teleop

    app, bus, ur, _ = two_robots
    ctrl = Teleop(ur, bus=bus, log=lambda *a: None)
    q0 = np.asarray(ur.robot.initial, float)
    assert app.state()["teleop"]["robots"][0]["path"] == "line"  # the example's default
    app.action("teleop_from_tool", {})
    ctrl.step(0.0, q0)
    assert ctrl.target["path"] == "line" and ctrl.cart is not None
    app.action("teleop_planner", {"path": "joint"})  # the same target again, by the other planner
    ctrl.step(0.004, q0)
    assert ctrl.target["path"] == "joint" and ctrl.cart is None and ctrl.targets == 2
    with pytest.raises(ValueError):
        app.action("teleop_planner", {"path": "spline"})


def test_teleop_joint_jog_and_errors(two_robots):
    from robotnode.control.teleop import Teleop

    app, bus, ur, _ = two_robots
    robot = RobotSide(ur, bus)
    q0 = np.asarray(ur.robot.initial, float)
    robot.publish(0.0, q0, np.zeros(6), np.zeros(6))
    app.live.poll()
    ctrl = Teleop(ur, bus=bus, log=lambda *a: None)
    ctrl.step(0.0, q0)

    # the errors: the tool at the target's position, turned 2 degrees from it
    t = app.teleop.robot.tool(q0)
    rpy = np.asarray(t["rpy"]) + [np.radians(2.0), 0, 0]
    app.action("teleop_target", {"pos": t["pos"].tolist(), "rpy": rpy.tolist(), "orientation": True})
    e = app.state()["teleop"]["error"]
    assert e["pos_mm"] < 1e-6 and abs(e["rot_deg"] - 2.0) < 1e-3
    app.action("teleop_orientation", {"on": False})
    assert app.state()["teleop"]["error"]["rot_deg"] is None  # the orientation does not count

    # a joint jog: a joint target from where the joints are, the pose target over
    app.action("teleop_joint_jog", {"joint": "wrist_3_joint", "step": np.radians(5.0)})
    s = app.state()["teleop"]
    assert s["target"] is None and s["joint_goal"][5] == pytest.approx(q0[5] + np.radians(5.0), abs=1e-6)
    ctrl.step(0.004, q0)
    assert ctrl.target.get("joints") is not None
    np.testing.assert_allclose(ctrl.goal, q0 + [0, 0, 0, 0, 0, np.radians(5.0)])
    app.action("teleop_joint_jog", {"joint": "wrist_3_joint", "step": np.radians(5.0)})  # from the target: 10 deg
    ctrl.step(0.008, q0)
    assert ctrl.goal[5] == pytest.approx(q0[5] + np.radians(10.0))
    assert app.state()["teleop"]["error"]["joint_max"] == pytest.approx(np.radians(10.0), abs=1e-6)
    app.action("teleop_joint_set", {"values": {"elbow_joint": 99.0}})  # clipped to its range
    assert app.state()["teleop"]["joint_goal"][2] == pytest.approx(np.pi, abs=1e-6)
    with pytest.raises(ValueError):
        app.action("teleop_joint_jog", {"joint": "nope", "step": 0.1})
    # a pose again: the joint target is over
    app.action("teleop_from_tool", {})
    assert app.state()["teleop"]["joint_goal"] is None


# ---- replay tasks (replay.py) ----------------------------------------------------------------------------------------
def test_replay_generators_checks_and_csv():
    from worldstudio import replay as R

    joints = ["a", "b", "c"]
    design = {"duration": 4.0, "rate": 100, "taper": 0.5, "initial": [0.1, 0.2, 0.3],
              "joints": {"a": {"kind": "sine", "amp": 0.2, "freq": 0.5},
                         "b": {"kind": "keyframes", "keys": [[1.0, 0.5], [3.0, 0.2]]},
                         "c": {"kind": "square", "amp": 0.1, "freq": 0.5, "rise": 0.3}}}
    t, q, initial = R.generate(design, joints)
    assert len(t) == 401 and q.shape == (401, 3)
    np.testing.assert_allclose(q[0], initial, atol=1e-12)  # tapered: starts at the initial state
    np.testing.assert_allclose(q[-1], [0.1, 0.2, 0.3], atol=1e-9)  # and ends at rest where it began (b: its last key)
    assert np.isclose(q[np.searchsorted(t, 1.0), 1], 0.5)  # the keyframe
    assert np.max(np.abs(q[:, 0] - 0.1)) > 0.15  # the sine is there
    lim = {"lower": [-3, -3, -3], "upper": [3, 3, 0.35], "max_speed": 0.1, "max_acc": 100}
    issues = R.check(t, q, initial, lim, joints)
    assert any(i["joint"] == "c" and i["level"] == "error" for i in issues)  # over c's range
    assert any("speed" in i["message"] for i in issues)
    for kind in ("hold", "chirp", "triangle"):
        R.generate({**design, "joints": {"a": {"kind": kind, "amp": 0.1}}}, joints)
    with pytest.raises(ValueError):
        R.generate({**design, "joints": {"a": {"kind": "nope"}}}, joints)
    imp = R.parse_csv("t,b,a,c\n0,10,0,0\n0.5,12,1,0\n1,10,0,0\n", joints, degrees=True)
    t2, q2, _ = R.generate({**design, "imported": imp}, joints)
    np.testing.assert_allclose(q2[1], np.radians([1, 12, 0]))  # columns by name
    with pytest.raises(ValueError, match="no column"):
        R.parse_csv("t,a\n0,1\n1,2\n2,3\n", joints, degrees=False)


def test_replay_send_record_export(two_robots):
    """The Replay tab's run: the task reaches robotnode's task inbox whole; what a controller records on link.record
    comes back as a recording, plotted and exported."""
    import io as _io
    import json as _json

    from robotnode.control.task import TaskInbox, Recorder

    app, bus, ur, _ = two_robots
    robot = RobotSide(ur, bus)
    q0 = np.asarray(ur.robot.initial, float)
    robot.publish(0.0, q0, np.zeros(6), np.zeros(6))
    app.live.poll()
    inbox = TaskInbox(ur, bus)
    design = {"duration": 2.0, "rate": 50, "taper": 0.5, "initial": q0.tolist(),
              "joints": {"shoulder_pan_joint": {"kind": "sine", "amp": 0.1, "freq": 0.5}}}
    prev = app.action("replay_preview", {"robot": "ur5e", "design": design})
    assert prev["count"] == 101 and prev["issues"] == []
    tid = app.action("replay_run", {"robot": "ur5e", "design": design})["id"]
    got = None
    for _ in range(100):
        got = inbox.poll()
        if got:
            break
        time.sleep(0.01)
    task, _ = got
    assert task["id"] == tid and len(task["t"]) == 101
    np.testing.assert_allclose(task["initial"], q0)
    # a controller recording three replay steps
    rec = Recorder(ur, bus)
    task.update(phase="replay", t0=1.0)
    for k in range(3):
        cmd = {"q": q0 + 0.01 * k, "dq": np.zeros(6), "tau_ff": np.ones(6) * k}
        meas = type("S", (), {"q": q0 + 0.009 * k, "dq": np.zeros(6), "tau": np.full(6, 2.0)})()
        rec.write(task, 1.0 + 0.004 * k, "replay", meas, cmd)
    app.step()
    s = app.state()["replay"]["robots"]["ur5e"]["recordings"]
    assert s[0]["id"] == tid and s[0]["replay"] == 3 and s[0]["torque"]
    d = app.action("replay_data", {"robot": "ur5e", "id": tid})
    assert d["samples"] == 3 and d["tau"][2][0] == 2.0 and d["tau_ff"][2][0] == 2.0
    body, ctype, name = app.export({"robot": "ur5e", "id": str(tid), "format": "csv"})
    lines = body.decode().strip().split("\n")
    assert len(lines) == 4 and lines[0].startswith("t,tr,phase,q.shoulder_pan_joint") and name.endswith(".csv")
    doc = _json.loads(app.export({"robot": "ur5e", "id": str(tid), "format": "json"})[0])
    assert doc["joints"][0] == "shoulder_pan_joint" and len(doc["q"]) == 3
    npz = np.load(_io.BytesIO(app.export({"robot": "ur5e", "id": str(tid), "format": "npz"})[0]))
    assert npz["q_cmd"].shape == (3, 6)
    app.action("replay_ghost", {"robot": "ur5e", "q": q0.tolist()})
    assert "ur5e" in app.scene._ghosts
