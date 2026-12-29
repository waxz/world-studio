"""worldstudio: verify on the UR5e example, the link (Live, Driver) on robotnode's in-process bus, and the page (viser)
built and stepped without a browser."""

import os
import re
import sys
import time
from pathlib import Path

import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "src"))  # the package, uninstalled

import worldstudio  # noqa: E402,F401  (the sibling packages on the path)
from robotnode.config import load  # noqa: E402
from robotnode.link import Bus, ControllerSide, RobotSide  # noqa: E402

EXAMPLE = Path(worldstudio.__file__).resolve().parents[3] / "examples" / "robots" / "ur5e_reach.yaml"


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


def test_app_shows_the_robot_and_a_preview(world_app):
    """The robot in 3D is as its runner says; a slider sets a preview (a see-through copy) and leaves the robot alone;
    preview_go sends the robot there (a home task)."""
    from worldstudio.app import FOLLOW, SLIDERS

    app, robot = world_app
    rv = app.cur
    assert app.model.mass() == pytest.approx(21.70, abs=0.01) and rv.offline and app.mode == SLIDERS  # no state yet
    q = np.asarray(app.cfg.robot.initial, float) + 0.1
    robot.publish(1.0, q, np.zeros(6), np.zeros(6))
    app.live.poll()
    app.step()
    np.testing.assert_allclose(rv.q_shown, q)
    assert not rv.offline and app.mode == FOLLOW
    s = app.state()
    assert s["link"]["frames"] == 1 and s["clearance"]["world"] is not None and s["tip"]["frame"] == "tool0"
    app.action("joint", {"name": "shoulder_pan_joint", "value": 0.5})  # the preview
    robot.publish(1.1, q + 0.2, np.zeros(6), np.zeros(6))
    app.live.poll()
    app.step()
    np.testing.assert_allclose(rv.q_shown, q + 0.2)  # the robot still as it is
    assert rv.preview and app.q_shown[0] == pytest.approx(0.5) and app.q_shown[1] == pytest.approx(q[1])
    assert app.scene._ghosts[("ur5e", "preview")]["urdf"].show_visual
    out = app.action("preview_go", {})  # the robot there: a home task to the preview's joints
    req = app.tasks.robots["ur5e"].requested[out["id"]]
    assert req["kind"] == "home" and req["params"]["q"][0] == pytest.approx(0.5)
    assert not rv.preview and not app.scene._ghosts[("ur5e", "preview")]["urdf"].show_visual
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
    assert app._dragged_object("pillar", np.array([0.32, 0.2, 0.3]), np.zeros(3)) == [0.3, 0.2, 0.3]   # by the grid's steps
    app.action("undo", {})                                  # the whole drag is one step
    np.testing.assert_allclose(next(o for o in app.cfg.world.objects if o.name == "pillar").pos, [0.3, 0.3, 0.2])
    app.action("redo", {})
    app.action("world_remove", {"name": "pillar"})
    assert len(app.cfg.world.objects) == n and app.selection is None


def test_play_mode_clicks_work_devices_and_choose_nothing(world_app):
    app, _ = world_app
    assert app.state()["mode"] == "play"                    # the default
    app.action("set_mode", {"mode": "edit"})
    app._picked("object", app.cfg.world.objects[0].name) if app.cfg.world.objects else None
    app.action("set_mode", {"mode": "play"})
    assert app.state()["mode"] == "play"
    app.selection = None
    sent = []
    app.line = type("L", (), {"send": lambda self, k, d: sent.append((k, d))})()
    app._picked("asset", "anything")                       # play: a click chooses nothing
    app._picked_robot(next(iter(app.robots)), "x")
    assert app.selection is None
    app._pressed("panel_1", "start")                        # play: the first click presses (edit would choose the panel)
    assert sent == [("command", {"element": "panel_1", "press": "start"})]
    app.action("set_mode", {"mode": "edit"})
    sent.clear()
    app._pressed("panel_1", "start")
    assert not sent                                         # edit: the first click only chooses
    with pytest.raises(ValueError):
        app.action("set_mode", {"mode": "fly"})
    app.line = None


def test_edit_moves_a_robot_and_play_drives_it(world_app):
    app, _ = world_app
    n = app.selected
    was, rv = list(app.robots[n].cfg.robot.base_pos), app.robots[n]
    app.action("teleop_gizmo", {"on": True})                # play: the teleop frame, no arrows at the base
    assert n in app.scene.teleop_targets and app.scene.base_handle is None
    app.action("set_mode", {"mode": "edit"})                # edit: the other way round
    assert n not in app.scene.teleop_targets and app.scene.base_handle[0] == n
    app.action("teleop_select", {"frame": app.teleop.robot.frames[-1]})
    assert n not in app.scene.teleop_targets
    app._dragged_base(n, [0.3, -0.2, 0.1])                  # dragged: the base goes, the handle is not pushed back
    h = app.scene.base_handle[1]
    assert rv.cfg.robot.base_pos == [0.3, -0.2, 0.1] and rv.moved and app.dirty
    np.testing.assert_allclose(app.scene.robots[n]["base"].position, [0.3, -0.2, 0.1])
    np.testing.assert_allclose(h.position, was)
    app.action("robot_base", {"robot": n, "pos": [0.5, 0, 0]})   # typed: the handle follows
    np.testing.assert_allclose(h.position, [0.5, 0, 0])
    app._last_drag = (None, 0.0)
    steps = len(app._undo)
    app._dragged_base(n, [0.57, 0.0, 0.0])                  # by the grid's steps (5 cm); the axis not dragged stays
    app._dragged_base(n, [0.62, 0.0, 0.0])
    assert rv.cfg.robot.base_pos == [0.6, 0.0, 0.0] and len(app._undo) == steps + 1
    app.action("undo", {})                                  # one step back: the whole drag
    assert rv.cfg.robot.base_pos == [0.5, 0, 0]
    np.testing.assert_allclose(app.scene.robots[n]["base"].position, [0.5, 0, 0])
    app.action("redo", {})
    assert rv.cfg.robot.base_pos == [0.6, 0.0, 0.0]
    if app.cfg.world.objects:                               # an object chosen has its own arrows; the robot chosen again takes over
        app._picked("object", app.cfg.world.objects[0].name)
        assert app.scene.base_handle is None and app.scene.gizmo is not None
        app.action("robot_select", {"robot": n})
        assert app.scene.base_handle[0] == n and app.scene.gizmo is None
    app._picked_robot(n, f"/robots/{n}/model/no_link")      # the robot itself: its card, with where it stands
    assert app.selection == {"kind": "robot", "name": n, "robot": n} and app.scene.base_handle[0] == n
    app.action("select", {"kind": "robot", "name": n})
    assert app.state()["selection"]["kind"] == "robot"
    app.action("robot_base", {"robot": n, "pos": was})
    app.action("set_mode", {"mode": "play"})
    assert app.scene.base_handle is None and n in app.scene.teleop_targets
    app.action("teleop_gizmo", {"on": False})
    app.selection, app.dirty, rv.moved = None, False, False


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
def test_web_guards_and_sign_in(world_app, monkeypatch):
    import json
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
        assert json.loads(req("/api/config")[1])["stale"] is False
        monkeypatch.setattr("worldstudio.web.STARTED_FROM", 1)   # its files changed after it started: the page asks for a restart
        assert json.loads(req("/api/config")[1])["stale"] is True
    finally:
        web.stop()


def test_a_page_that_hangs_up_is_no_error_and_a_real_one_is_told(world_app, capfd):
    import json
    import socket
    import struct
    import threading
    import urllib.error
    import urllib.request

    from worldstudio.debug import DEBUG
    from worldstudio.web import WorldWeb

    app, _ = world_app
    web = WorldWeb(app, port=0)
    web.start()
    host, port = web.url.split("//")[1].split(":")
    done, go, real, state = [], threading.Event(), app.action, app.state

    def action(name, data):
        if name == "slow":
            go.wait(5)
            done.append(name)
            return {"big": "x" * 5_000_000}   # more than the socket's buffer: the write meets the closed connection
        if name == "plc":
            raise BrokenPipeError("the PLC hung up")   # an action's own broken connection: that is an error
        return real(name, data)

    def ask(name, body=b"{}", n=None):
        s = socket.create_connection((host, int(port)), timeout=5)
        s.sendall(f"POST /api/{name} HTTP/1.1\r\nHost: {host}:{port}\r\nX-Studio-Token: {web.token}\r\nContent-Length: {n or len(body)}\r\n\r\n".encode() + body)
        return s

    def hang_up(s):
        s.setsockopt(socket.SOL_SOCKET, socket.SO_LINGER, struct.pack("ii", 1, 0))   # a reset, as a killed tab
        s.close()

    def req(path, data=None):
        r = urllib.request.Request(web.url + path, data=data, headers={"X-Studio-Token": web.token})
        try:
            with urllib.request.urlopen(r, timeout=5) as resp:
                return resp.status, json.loads(resp.read())
        except urllib.error.HTTPError as e:
            return e.code, json.loads(e.read())

    app.action = action
    n = DEBUG.total
    try:
        a, b, c = ask("slow"), ask("slow"), ask("slow", b"{", 500)   # two wait for their answer, one is still sending
        time.sleep(0.3)
        for s in (a, b, c):
            hang_up(s)
        go.set()
        t0 = time.time()
        while len(done) < 2 and time.time() - t0 < 5:
            time.sleep(0.02)
        time.sleep(0.5)
        out = "".join(capfd.readouterr())
        assert done == ["slow", "slow"] and DEBUG.total == n and "Traceback" not in out and "Exception" not in out, out
        code, r = req("/api/plc", b"{}")
        assert code == 500 and not r["ok"] and "PLC" in r["error"] and DEBUG.total == n + 1
        app.state = lambda: 1 / 0   # a read that fails: an answer, not a dropped connection
        code, r = req("/api/state")
        assert code == 500 and "ZeroDivisionError" in r["error"] and DEBUG.total == n + 2
        app.state = state
        assert req("/api/state")[0] == 200
    finally:
        app.action, app.state = real, state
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
    for c in (ur, crx):  # never into the repo (the examples save recordings in examples/recordings)
        c.controller.record_dir = ""
    app = WorldApp(ur, live=Live(ur, bus=bus), bus=bus, log=lambda *a: None, extras=[(crx, Live(crx, bus=bus))])
    try:
        yield app, bus, ur, crx
    finally:
        app.stop()


def _start(app, ctrl, robot, q, kind="teleop", t=0.0, **params):
    """A task from the studio (tasks_start) taken by a robotnode controller on the same bus; the studio reads its
    table. The task's id."""
    app.action("tasks_select", {"robot": robot})
    tid = app.action("tasks_start", {"robot": robot, "kind": kind, "params": params})["id"]
    ctrl.step(t, q)
    app.tasks.poll()
    return tid


def test_teleop_sends_targets_a_controller_follows(two_robots):
    from robotnode.control.teleop import Teleop

    app, bus, ur, crx = two_robots
    s = app.state()["teleop"]
    assert [r["name"] for r in s["robots"]] == ["ur5e", "crx10ia"] and s["selected"] == "ur5e"
    crx_frames = s["robots"][1]["frames"]
    assert "ee_link" in crx_frames and "J6_link" in crx_frames and "base_link" not in crx_frames  # only what moves
    assert set(app.scene.robots) == {"ur5e", "crx10ia"}

    ctrl = Teleop(crx, bus=bus, log=lambda *a: None)  # the CRX's controller (kind task), on the same bus
    q_crx = np.asarray(crx.robot.initial, float)
    app.action("robot_select", {"robot": "crx10ia"})  # one robot for every tab
    assert app.selected == app.tasks.selected == app.monitor.selected == app.teleop.selected == "crx10ia"
    assert app.state()["robot"]["name"] == "crx10ia" and app.state()["teleop"]["selected"] == "crx10ia"
    # a teleop command while the robot holds: a teleop task is started first, then the target sent
    app.action("teleop_select", {"frame": "J6_link"})
    tid = app.action("teleop_target", {"pos": [0.55, 0.25, 1.1], "rpy": None, "orientation": False})["started"]
    assert app.tasks.control("crx10ia")["id"] == tid  # asked for: pending until the controller says
    ctrl.step(0.0, q_crx)
    app.tasks.poll()
    assert ctrl.control["kind"] == "teleop" and ctrl.control["id"] == tid
    assert app.tasks.control("crx10ia")["state"] == "running"
    out = app.action("teleop_target", {"pos": [0.55, 0.25, 1.1], "rpy": None, "orientation": False})
    assert "started" not in out  # it runs: not another one
    ctrl.step(0.004, q_crx)
    assert ctrl.target["frame"] == "J6_link" and ctrl.target["R"] is None
    np.testing.assert_allclose(ctrl.kin("J6_link").tip_pose(ctrl.goal)[0], [0.55, 0.25, 1.1], atol=1e-4)

    app.action("teleop_jog", {"axis": "z", "step": -0.05})  # from the target
    ctrl.step(0.008, q_crx)
    np.testing.assert_allclose(ctrl.target["pos"], [0.55, 0.25, 1.05], atol=1e-9)

    app.action("teleop_gizmo", {"on": True})
    assert "crx10ia" in app.scene.teleop_targets
    app.teleop._dragged("crx10ia", np.array([0.5, 0.3, 1.0]), np.array([1.0, 0, 0, 0]))  # within 20 ms of the jog
    app.teleop.step()  # the loop's next tick sends it
    ctrl.step(0.012, q_crx)
    np.testing.assert_allclose(ctrl.target["pos"], [0.5, 0.3, 1.0], atol=1e-9)
    # stopped from the studio: the arm held, targets no longer taken
    app.action("tasks_stop", {"robot": "crx10ia", "id": tid})
    ctrl.step(0.016, q_crx)
    app.tasks.poll()
    assert ctrl.control is None and app.tasks.control("crx10ia") is None
    row = next(x for x in app.state()["tasks"]["robots"]["crx10ia"]["tasks"] if x["id"] == tid)
    assert row["state"] == "stopped" and row["node"] == "controller"
    # the UR5e's controller got none of it
    ur_ctrl = Teleop(ur, bus=bus, log=lambda *a: None)
    ur_ctrl.step(0.0, np.asarray(ur.robot.initial, float))
    assert ur_ctrl.control is None and ur_ctrl.targets == 0
    # while it homes, a teleop command is refused (not a teleop task over the home)
    _start(app, ctrl, "crx10ia", q_crx, kind="home", t=0.02)
    with pytest.raises(RuntimeError, match="runs a home task"):
        app.action("teleop_jog", {"axis": "z", "step": 0.01})


def test_monitor_history_and_trail(two_robots):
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
    r = app.action("monitor_history", {"robot": "ur5e", "window": 10})
    assert r["robot"] == "ur5e"
    assert 19 <= len(r["states"]) <= 21 and 19 <= len(r["cmds"]) <= 21  # thinned to 50 Hz
    row = r["cmds"][-1]
    assert len(row) == 1 + 3 * 6 and row[1 + 2 * 6:] == [0.0, 1.0, 2.0, 3.0, 4.0, 5.0]  # tau_ff
    assert len(app.teleop.robot.trail) >= 19  # the tool's path
    ev = app.monitor.event()
    assert len(ev["states"]) >= 19 and ev["link"] is not None
    assert app.monitor.event()["states"] == []  # each sample once
    assert app.teleop.event()["tool"] is not None


def test_teleop_planner_goes_with_the_target(two_robots):
    from robotnode.control.teleop import Teleop

    app, bus, ur, _ = two_robots
    ctrl = Teleop(ur, bus=bus, log=lambda *a: None)
    q0 = np.asarray(ur.robot.initial, float)
    assert app.state()["teleop"]["robots"][0]["path"] == "line"  # the example's default
    _start(app, ctrl, "ur5e", q0)
    app.action("teleop_from_tool", {})
    ctrl.step(0.004, q0)
    assert ctrl.target["path"] == "line" and ctrl.cart is not None
    app.action("teleop_planner", {"path": "joint"})  # the same target again, by the other planner
    ctrl.step(0.008, q0)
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
    _start(app, ctrl, "ur5e", q0)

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


def test_replay_task_record_slice_export(two_robots):
    """A replay task from the Tasks tab: its waypoints and request reach the controller, which starts it; what it
    records comes back to the Monitor: plotted, sliced, the slice saved and exported; stopped from the studio."""
    import io as _io
    import json as _json

    from robotnode.control.teleop import Teleop

    app, bus, ur, _ = two_robots
    robot = RobotSide(ur, bus)
    q0 = np.asarray(ur.robot.initial, float)
    robot.publish(0.0, q0, np.zeros(6), np.zeros(6))
    app.live.poll()
    ctrl = Teleop(ur, bus=bus, log=lambda *a: None)
    ctrl.step(0.0, q0)
    design = {"duration": 2.0, "rate": 50, "taper": 0.5, "initial": q0.tolist(),
              "joints": {"shoulder_pan_joint": {"kind": "sine", "amp": 0.1, "freq": 0.5}}}
    prev = app.action("replay_preview", {"robot": "ur5e", "design": design})
    assert prev["count"] == 101 and prev["issues"] == []
    State = type("S", (), {})
    st = State()
    st.q, st.dq, st.tau = q0.copy(), np.zeros(6), np.full(6, 2.0)
    ctrl.observe(st)  # what the robot measures (ControllerNode's observe)
    tid = app.action("tasks_start", {"robot": "ur5e", "kind": "replay", "design": design})["id"]
    for _ in range(200):  # the waypoints go in a thread, then the request (the controller's time held at 0.996 s)
        ctrl.step(0.996, q0)
        if ctrl.control is not None:
            break
        time.sleep(0.01)
    assert ctrl.control["id"] == tid and ctrl.task["id"] == tid and len(ctrl.task["t"]) == 101
    app.tasks.poll()
    assert app.tasks.control("ur5e")["kind"] == "replay"
    # the controller records each step (from the one it started on: at the initial state already, settling)
    for k in range(30):
        ctrl.observe(st)
        ctrl.step(1.0 + 0.004 * k, q0)
    app.step()
    recs = app.state()["monitor"]["robots"]["ur5e"]["recordings"]
    rec = next(x for x in recs if x["id"] == str(tid))
    assert rec["samples"] == 31 and rec["torque"] and rec["kind"] == "replay"
    d = app.action("monitor_data", {"robot": "ur5e", "id": str(tid)})
    assert d["samples"] == 31 and d["tau"][5][0] == 2.0 and abs(d["x"][-1] - 30 * 0.004) < 1e-9
    assert app.action("monitor_slice", {"robot": "ur5e", "id": str(tid), "t0": 0.02, "t1": 0.06})["slice"] == [0.02, 0.06]
    body, _, name = app.export({"robot": "ur5e", "id": str(tid), "format": "csv"})
    lines = body.decode().strip().split("\n")
    assert len(lines) == 1 + 11 and lines[0].startswith("x,t,tr,phase,q.shoulder_pan_joint")  # 0.02 .. 0.06 s
    assert len(app.export({"robot": "ur5e", "id": str(tid), "format": "csv", "all": "1"})[0].decode().strip().split("\n")) == 32
    # the data picked: some columns of some joints (the Control tab's Record card)
    pick = app.export({"robot": "ur5e", "id": str(tid), "format": "csv", "all": "1", "cols": "q,tau", "joints": "elbow_joint,wrist_1_joint", "signals": ""})[0]
    pl = pick.decode().strip().split("\n")
    assert pl[0] == "x,t,tr,phase,q.elbow_joint,q.wrist_1_joint,tau.elbow_joint,tau.wrist_1_joint" and len(pl) == 32
    pj = _json.loads(app.export({"robot": "ur5e", "id": str(tid), "format": "json", "cols": "dq_cmd", "joints": "elbow_joint", "signals": ""})[0])
    assert pj["joints"] == ["elbow_joint"] and "q" not in pj and len(pj["dq_cmd"][0]) == 1
    with pytest.raises(ValueError):
        app.export({"robot": "ur5e", "id": str(tid), "format": "csv", "cols": "", "signals": ""})
    nid = app.action("monitor_save_slice", {"robot": "ur5e", "id": str(tid)})["id"]
    d2 = app.action("monitor_data", {"robot": "ur5e", "id": nid})
    assert d2["samples"] == 11 and d2["x"][0] == 0.0
    doc = _json.loads(app.export({"robot": "ur5e", "id": nid, "format": "json"})[0])
    assert doc["joints"][0] == "shoulder_pan_joint" and len(doc["q"]) == 11
    npz = np.load(_io.BytesIO(app.export({"robot": "ur5e", "id": nid, "format": "npz"})[0]))
    assert npz["q_cmd"].shape == (11, 6)
    app.action("monitor_rename", {"robot": "ur5e", "id": nid, "name": "the middle"})
    app.action("monitor_delete", {"robot": "ur5e", "id": nid})
    assert all(x["id"] != nid for x in app.state()["monitor"]["robots"]["ur5e"]["recordings"])
    # stopped from the studio
    app.action("tasks_stop", {"robot": "ur5e", "id": tid})
    ctrl.step(2.0, q0)
    app.tasks.poll()
    row = next(x for x in app.state()["tasks"]["robots"]["ur5e"]["tasks"] if x["id"] == tid)
    assert row["state"] == "stopped" and row["result"]["samples"] == 31
    app.action("replay_ghost", {"robot": "ur5e", "q": q0.tolist()})
    assert "ur5e" in app.scene._ghosts


def test_tasks_alongside_and_refused(two_robots):
    """A record and a disturb task from the studio: each node takes its own kind; an unknown kind is refused."""
    from robotnode.control.teleop import Teleop
    from robotnode.tasks import RequestInbox

    app, bus, ur, _ = two_robots
    ctrl = Teleop(ur, bus=bus, log=lambda *a: None)
    runner_inbox = RequestInbox(ur, bus)  # what the runner would read
    q0 = np.asarray(ur.robot.initial, float)
    rec = _start(app, ctrl, "ur5e", q0, "record", duration=0.02)
    dist = app.action("tasks_start", {"robot": "ur5e", "kind": "disturb", "params": {"link": "tool0",
                                                                                      "force": [0, 0, -5]}})["id"]
    reqs = runner_inbox.poll()
    assert [r["kind"] for r in reqs] == ["record", "disturb"] and reqs[1]["params"]["force"] == [0, 0, -5]
    for k in range(10):
        ctrl.step(0.004 * (k + 1), q0)
    app.tasks.poll()
    rows = {x["id"]: x for x in app.state()["tasks"]["robots"]["ur5e"]["tasks"]}
    assert rows[rec]["state"] == "done" and rows[rec]["kind"] == "record"
    # the runner's: no runner here (the controller left it alone): shown as asked, then as unanswered
    assert rows[dist]["state"] == "pending" and rows[dist]["phase"] == "asked" and rows[dist]["node"] == "runner"
    app.tasks.robots["ur5e"].requested[dist]["since"] -= 10
    row = next(x for x in app.tasks.robots["ur5e"].table() if x["id"] == dist)
    assert row["state"] == "error" and "is it running" in row["message"]
    with pytest.raises(ValueError):
        app.action("tasks_start", {"robot": "ur5e", "kind": "dance"})


def test_disturbance_arrow(two_robots):
    """A disturb task running on the runner: an arrow at its link in the 3D view, gone when it ends."""
    from robotnode.tasks import TaskBoard

    app, bus, ur, _ = two_robots
    robot = RobotSide(ur, bus)
    robot.publish(0.0, np.asarray(ur.robot.initial, float), np.zeros(6), np.zeros(6))
    app.live.poll()
    board = TaskBoard(ur, "runner", bus)  # what the runner would publish
    board.add({"id": 5, "kind": "disturb", "params": {"link": "wrist_3_link", "force": [0, 0, -20]}}, 0.0)
    board.publish(0.0)
    app.tasks.poll()
    assert ("ur5e", 5) in app.scene._arrows
    board.end(5, 1.0, "done", "done")
    board.publish(1.0)
    app.tasks.poll()
    assert ("ur5e", 5) not in app.scene._arrows


def test_project_robots_world_and_save(tmp_path):
    """A project: every robot in one world (a change seen by all); a robot moved and the world saved into the project
    file; a robot's actions go to the robot chosen (robot_select), the other left as it is."""
    pytest.importorskip("viser")
    from robotnode.project import load_project
    from worldstudio.app import WorldApp

    ex = EXAMPLE.parents[1]  # (the workspace: robots/, the project folders)
    f = tmp_path / "cell.yaml"
    f.write_text("# a test cell\nproject: {name: test cell}\n"
                 f"robots:\n  - {ex / 'robots' / 'ur5e_teleop.yaml'}\n  - {{config: {ex / 'robots' / 'crx10ia_teleop.yaml'}, base_pos: [0, 1.4, -0.75]}}\n"
                 "world:\n  ground: true\n  objects:\n    - {name: box, shape: box, size: [0.2, 0.2, 0.2], pos: [0.6, 0, 0.1]}\n")
    project = load_project(f)
    ur, crx = project.configs()
    for c in (ur, crx):
        c.controller.record_dir = ""
    app = WorldApp(ur, None, bus=Bus(), log=lambda *a: None, extras=[(crx, None)], project=project)
    try:
        s = app.state()
        assert [r["name"] for r in s["robots"]] == ["ur5e", "crx10ia"] and s["project"]["name"] == "test cell"
        assert s["project"]["robots"][1]["placed"] and not s["project"]["robots"][0]["placed"]
        assert set(app.scene.robots) == {"ur5e", "crx10ia"}
        app.action("world_add", {"shape": "sphere"})  # the one world: both robots see it
        assert len(app.robots["ur5e"].cfg.world.objects) == len(app.robots["crx10ia"].cfg.world.objects) == 2
        assert app.robots["crx10ia"].cfg.world is app.world
        # the CRX chosen: its joints move, the UR5e's stay
        app.action("robot_select", {"robot": "crx10ia"})
        assert app.state()["robot"]["name"] == "crx10ia" and app.tasks.selected == "crx10ia"
        app.action("joint", {"name": "J1", "value": 0.3})
        assert app.robots["crx10ia"].q_sliders[0] == pytest.approx(0.3)
        np.testing.assert_allclose(app.robots["ur5e"].q_shown, ur.robot.initial)
        with pytest.raises(ValueError, match="no joint shoulder_pan_joint"):
            app.action("joint", {"name": "shoulder_pan_joint", "value": 0.1})
        app.action("joint", {"robot": "ur5e", "name": "shoulder_pan_joint", "value": 0.2})  # named: that robot's
        assert app.robots["ur5e"].q_sliders[0] == pytest.approx(0.2) and app.selected == "crx10ia"
        app.action("select", {"kind": "joint", "name": "elbow_joint", "robot": "ur5e"})  # its joint: the robot too
        assert app.selected == "ur5e" and app.selection == {"kind": "joint", "name": "elbow_joint", "robot": "ur5e"}
        # moved in the cell, saved: the project file keeps its comments, the robots' places and the world
        app.action("robot_base", {"robot": "crx10ia", "pos": [0.0, 1.6, -0.75]})
        np.testing.assert_allclose(app.scene.robots["crx10ia"]["base"].position, [0.0, 1.6, -0.75])
        assert app.dirty and app.state()["robots"][1]["moved"]
        app.action("save", {})
        assert not app.dirty and f.read_text().startswith("# a test cell\n")
        q = load_project(f)
        assert q.robots[1].base_pos == [0.0, 1.6, -0.75] and q.robots[0].base_pos is None
        assert {o.name for o in q.world.objects} == {"box", "sphere_1"}
        app.action("reload", {})
        assert app.robots["crx10ia"].cfg.robot.base_pos == [0.0, 1.6, -0.75] and not app.robots["crx10ia"].moved
    finally:
        app.stop()


def test_replay_designs_and_recorded_signals(tmp_path):
    """The replay editor's designs kept in the robot's config (save, load, delete); a record task's target and
    sensors in the studio's recording, its export and its plots' data."""
    pytest.importorskip("viser")
    pytest.importorskip("mujoco")
    from robotnode.control import ControllerNode
    from robotnode.runner import Runner, make_robot
    from worldstudio.app import WorldApp
    from worldstudio.live import Live

    ex = EXAMPLE.parents[1]  # (the workspace: robots/, the project folders)
    f = tmp_path / "ur5e.yaml"
    f.write_text((ex / "robots" / "ur5e_teleop.yaml").read_text()
                 .replace("urdf: ur5e/", f"urdf: {ex / 'robots' / 'ur5e'}/")
                 .replace("ur5e_actuator.yaml", str(ex / "robots" / "ur5e_actuator.yaml"))
                 .replace("plugins/quintic_planner.py", str(ex / "robots" / "plugins" / "quintic_planner.py")))
    cfg = load(str(f))
    cfg.controller.record_dir, cfg.runner.speed = "", 0.0
    bus = Bus()
    quiet = lambda *a: None  # noqa: E731
    runner = Runner(cfg, make_robot(cfg, quiet), bus=bus, log=quiet)
    node = ControllerNode(cfg, bus=bus, log=quiet)
    app = WorldApp(cfg, live=Live(cfg, bus=bus), bus=bus, log=quiet)
    try:
        assert set(app.state()["robot"]["replays"]) == {"wave_wrists"}
        d = app.action("replay_load", {"name": "wave_wrists"})["design"]
        assert d["joints"]["wrist_3_joint"]["kind"] == "chirp"
        app.action("replay_save", {"name": "mine", "design": {**d, "robot": "ur5e", "duration": 2.0}})
        assert set(load(str(f)).replays) == {"wave_wrists", "mine"} and load(str(f)).replays["mine"]["duration"] == 2.0
        app.action("replay_delete", {"name": "mine"})
        assert set(load(str(f)).replays) == {"wave_wrists"} and set(app.state()["robot"]["replays"]) == {"wave_wrists"}
        # a record task with the sensors, the studio's recording of it
        runner.run(0.2, poll=node.poll)
        tid = app.action("tasks_start", {"kind": "record", "params": {"duration": 0.4, "channels": ["position", "sensors"]}})["id"]
        runner.run(0.6, poll=node.poll)
        app.live.poll()
        app.step()
        rec = next(x for x in app.state()["monitor"]["robots"]["ur5e"]["recordings"] if x["id"] == str(tid))
        assert rec["channels"] == ["position", "sensors"] and rec["samples"] == 101
        data = app.action("monitor_data", {"id": str(tid)})
        assert set(data["signals"]) == set(cfg.sensor_channels())  # only what came: no target, no goal
        assert all(v is not None for v in data["signals"]["tool_imu.az"])
        body, ctype, name = app.export({"robot": "ur5e", "id": str(tid), "format": "csv"})
        head = body.decode().splitlines()[0].split(",")
        assert "wrist_ft.fz" in head and "tool_imu.gx" in head
    finally:
        app.stop()


def test_assets_placed_edited_saved(tmp_path):
    """The asset library in the studio: a project's assets drawn (parts and beams), one added, its numbers changed,
    moved by its gizmo, removed; Save writes the assets: block (the project file keeps the rest); the beams follow the
    sensor values the runners send."""
    pytest.importorskip("viser")
    from robotnode.project import load_project
    from worldstudio.app import WorldApp

    ex = EXAMPLE.parents[1]  # (the workspace: robots/, the project folders)
    f = tmp_path / "cell.yaml"
    f.write_text("# my cell\nproject: {name: c}\n"
                 f"robots:\n  - {ex / 'robots' / 'ur5e_teleop.yaml'}\n"
                 "world:\n  ground: true\n  assets:\n    - {name: eye, asset: ir_sensor, pos: [1, 0, 0]}\n")
    project = load_project(f)
    (ur,) = project.configs()
    ur.controller.record_dir = ""
    app = WorldApp(ur, None, bus=Bus(), log=lambda *a: None, project=project)
    try:
        s = app.state()
        assert [a["name"] for a in s["world"]["assets"]] == ["eye"] and s["world"]["assets"][0]["sensors"][0]["channels"] == ["eye.blocked", "eye.distance"]
        assert len(s["world"]["library"]) >= 12 and "eye" in app.scene.asset_nodes and "eye" in app.scene.beam_nodes
        name = app.action("asset_add", {"asset": "belt_conveyor", "pos": [0.2, -0.8, 0]})["name"]
        assert name == "belt_conveyor_1" and app.selection == {"kind": "asset", "name": name} and app.scene.gizmo[0] == name
        app.action("asset_update", {"name": name, "fields": {"params": {"length": 1.5, "width": 0.6}}})  # width: the library's
        a = next(x for x in app.world.assets if x.name == name)
        assert a.params == {"length": 1.5}
        with pytest.raises(ValueError, match="no parameter"):
            app.action("asset_update", {"name": name, "fields": {"params": {"colour": 1}}})
        app._dragged_object(name, np.array([0.3, -0.9, 0.0]), np.array([0.0, 0.0, 0.5]))
        a = next(x for x in app.world.assets if x.name == name)
        np.testing.assert_allclose(a.pos, [0.3, -0.9, 0]) and np.testing.assert_allclose(a.rpy, [0, 0, 0.5])
        app.cur.sensor_values = {"eye.blocked": 1.0, "eye.distance": 0.3}  # as a runner would send
        app.scene.set_beam_states(app.sensor_values())
        assert "True" in app.scene._beam_sig
        app.action("save", {})
        text = f.read_text()
        assert text.startswith("# my cell\n") and "asset: belt_conveyor" in text and "length: 1.5" in text
        q = load_project(f)
        assert [x.name for x in q.world.assets] == ["eye", name] and q.world.assets[1].params == {"length": 1.5}
        app.action("asset_remove", {"name": name})
        assert [x.name for x in app.world.assets] == ["eye"] and name not in app.scene.asset_nodes
    finally:
        app.stop()


def test_layout_tools_undo_and_the_line(tmp_path):
    """The Layout tab: a DXF on the floor, a sketch, the library placed by clicks and typed points (snapped to a
    conveyor's end; a sensor across a conveyor; along a line; a curve), undo and redo, walls from the sketch, Save with
    the layout; the choices as drop-downs; robotnode line's parcels drawn where it says."""
    pytest.importorskip("viser")
    pytest.importorskip("ezdxf")
    pytest.importorskip("mujoco")
    import base64

    from robotnode.flow.line import LineNode
    from robotnode.project import load_project
    from worldstudio.app import WorldApp

    ex = EXAMPLE.parents[1]  # (the workspace: robots/, the project folders)
    f = tmp_path / "p.yaml"
    f.write_text(f"project: {{name: t}}\nrobots:\n  - {ex / 'robots' / 'ur5e_teleop.yaml'}\nworld:\n  ground: true\n"
                 "  assets:\n    - {name: src, asset: parcel_source, pos: [1, 1, 0]}\n"
                 "line: {name: ln}\n")
    project = load_project(f)
    (ur,) = project.configs()
    ur.controller.record_dir = ""
    bus = Bus()
    app = WorldApp(ur, None, bus=bus, log=lambda *a: None, project=project)
    pt = lambda x, y: {"point": [x, y], "snap": "test", "raw": [x, y], "radius": 0.05}  # noqa: E731
    try:
        dxf = EXAMPLE.parents[1] / "factory_layout" / "plan.dxf"
        app.action("layout_upload", {"name": "plan.dxf", "data": base64.b64encode(dxf.read_bytes()).decode()})
        d = app.state()["layout"]["drawings"][0]
        assert d["segments"] == 133 and d["size"] == pytest.approx([24.0, 14.0], abs=0.1) and (tmp_path / "drawings" / "plan.dxf").exists()
        app.action("layout_tool", {"mode": "line"})
        for p in ([0, 3], [4, 3], [4, 5]):
            app.layout.point(pt(*p))
        assert app.project.layout["sketches"][0]["lines"] == [[0, 3, 4, 3], [4, 3, 4, 5]]
        app.action("layout_tool", {"mode": "place", "asset": "belt_conveyor"})
        for t in ("1,1", "@2,0", "1.5<90"):
            app.action("layout_input", {"text": t})
        belts = [a for a in app.world.assets if a.asset == "belt_conveyor"]
        assert [a.params["length"] for a in belts] == [2.0, 1.5] and belts[1].rpy[2] == pytest.approx(np.pi / 2)
        assert app.layout.snap([3.02, 1.01], 0.05)["point"] == [3.0, 1.0]  # a conveyor's end
        app.action("layout_tool", {"mode": "place", "asset": "ir_sensor"})
        app.layout.point(pt(2.0, 1.1))  # on the belt: across it, at the belt's axis
        eye = app.world.assets[-1]
        np.testing.assert_allclose(eye.pos[:2], [2.0, 1.0])
        app.action("layout_tool", {"mode": "along", "asset": "roller_conveyor"})
        app.layout.point(pt(2.0, 3.02))
        assert app.world.assets[-1].params == {"length": 4.0} and list(app.world.assets[-1].pos[:2]) == [0, 3]
        app.action("layout_tool", {"mode": "place", "asset": "curved_belt_90"})
        for p in ([6, 1], [7, 1], [6, 2]):
            app.layout.point(pt(*p))
        assert app.world.assets[-1].params == {"radius": 1.0, "start_deg": 0.0, "end_deg": 90.0}
        app.action("layout_stop", {})
        n = len(app.world.assets)
        app.action("undo", {})
        assert len(app.world.assets) == n - 1
        app.action("redo", {})
        assert len(app.world.assets) == n
        walls = app.action("walls_from_sketch", {})["walls"]
        assert walls == 2 and sum(o.name.startswith("wall") for o in app.world.objects) == 2
        app._picked("asset", "src")  # a click in play mode works the device: it chooses nothing
        assert app.selection is None
        app.ui_mode = "edit"
        app._picked("asset", "src")  # a click on it in the 3D view
        assert app.selection == {"kind": "asset", "name": "src"}
        dup = app.action("asset_duplicate", {"name": "src"})["name"]
        np.testing.assert_allclose(next(a for a in app.world.assets if a.name == dup).pos[:2], [1.3, 1.3])
        lib = {x["name"]: x for x in app.state()["world"]["library"]}
        assert lib["wheel_sorter"]["choices"]["open_side"] == ["none", "left", "right", "both"]
        assert lib["laser_banner"]["choices"]["mount"] == ["side", "top"] and lib["pusher_diverter"]["choices"]["side"] == [1.0, -1.0]
        app.action("save", {})
        q = load_project(f)
        assert len(q.layout["sketches"][0]["lines"]) == 2 and q.layout["drawings"][0]["file"] == "drawings/plan.dxf" and q.line == {"name": "ln"}
        # the line: a node on the same bus; its parcels drawn where it says, its commands taken
        q.world = app.world
        node = LineNode(q, bus=bus, log=lambda *a: None)
        node.speed = 0.0
        node.run(4.0)
        app.step()
        assert app.line.up and app.state()["line"]["units"]["src"]["spawned"] >= 1
        on = [k for k, (o, _, _) in app.line.bodies.items() if o]
        k = app.scene.parcel_index[on[0]]  # the parcels: one batched mesh, a parcel off the line parked below
        assert on and app.scene._parcel_pos[k][2] > -1 and app.scene.parcel_batch is not None
        app.action("line_command", {"params": {"element": "src", "on": False}})
        node.run(0.1)
        assert node.flow.units["src"].on is False
        node.close()
    finally:
        app.stop()


def test_fieldbus_tab(tmp_path):
    """The Fieldbus tab on the example cell: its channel's images (offsets, IEC addresses), no finding, the PLC's side
    generated (structured text and its tests), the I/O map, a whole-line config written beside the project."""
    pytest.importorskip("viser")
    import shutil

    from robotnode.project import load_project
    from worldstudio.app import WorldApp

    ex = EXAMPLE.parents[1]  # (the workspace: robots/, the project folders)
    for f in ("project.yaml", "cell_fieldbus.yaml", "cell_plc.py", "cell_plc_tcp.py"):
        shutil.copy(ex / "two_arm_cell" / f, tmp_path / f)
    p = tmp_path / "project.yaml"
    p.write_text(p.read_text().replace("  - ../robots/ur5e_teleop.yaml", f"  - {ex / 'robots' / 'ur5e_teleop.yaml'}")
                 .replace("config: ../robots/crx10ia_teleop.yaml", f"config: {ex / 'robots' / 'crx10ia_teleop.yaml'}"))
    # the example ships for a real PLC (PLCSIM) on the port: the stand-in's line is commented; this test needs a program to edit
    assert "# plc: {plc: cell_plc_tcp.py}" in p.read_text()
    p.write_text(p.read_text().replace("# plc: {plc", "plc: {plc"))
    project = load_project(p)
    cfgs = project.configs()
    for c in cfgs:
        c.controller.record_dir = ""
    app = WorldApp(cfgs[0], None, bus=Bus(), log=lambda *a: None, extras=[(cfgs[1], None)], project=project)
    try:
        F = app.state()["fieldbus"]
        assert [c["name"] for c in F["channels"]] == ["plc", "demo"]
        ch = F["channels"][0]
        assert ch["name"] == "plc" and ch["port"] == 5101 and ch["program"] == "cell_plc_tcp.py"
        rows = {f["path"]: f for f in ch["inputs"]["fields"]}
        assert rows["eye_1/blocked"]["address"] == "%IX0.1" and rows["eye_1/count"]["address"] == "%ID5"
        assert {f["address"] for f in ch["outputs"]["fields"]} >= {"%QX0.0", "%QD1"}
        assert not [i for i in F["issues"] if i[0] == "error"] and F["whole"]["devices"] >= 11
        st = app.action("fieldbus_generate", {"channel": "plc", "generator": "ax", "namespace": "Cell.Io"})
        assert st["name"] == "plc.st" and "NAMESPACE Cell.Io" in st["text"]
        assert app.action("fieldbus_generate", {"channel": "plc", "generator": "ax_tests"})["name"] == "plc_test.st"
        tia = {g: app.action("fieldbus_generate", {"channel": "plc", "generator": g}) for g in ("tia_udt", "tia_scl", "tia_tests")}
        assert [t["name"] for t in tia.values()] == ["plc.udt", "plc.scl", "plc_test.scl"]
        assert 'TYPE "Fieldbus_plc_Inputs"' in tia["tia_udt"]["text"] and 'FUNCTION_BLOCK "Fieldbus_plc_Client"' in tia["tia_scl"]["text"]
        assert "%IX0.0" in app.action("fieldbus_report", {})["html"]
        app.action("fieldbus_write_config", {"name": "all.yaml"})
        assert "channels:" in (tmp_path / "all.yaml").read_text()
        with pytest.raises(ValueError, match="exists"):
            app.action("fieldbus_write_config", {"name": "all.yaml"})
        # the editor: load, change (unsaved: previewed, generated), save (the config and line: fieldbus: to match)
        ed = app.action("fieldbus_load", {})
        assert ed["file"] == "cell_fieldbus.yaml" and ed["generators"] and ed["model"]["channels"][0]["program"] == "cell_plc_tcp.py"
        m = ed["model"]
        m["channels"][0]["port"] = 5111
        m["channels"][0]["inputs"] = [d for d in m["channels"][0]["inputs"] if d["from"] != "bin_out"]
        pv = app.action("fieldbus_preview", {"model": m})
        assert pv["error"] is None and pv["channels"][0]["port"] == 5111 and "bin_out" not in pv["text"]
        assert "port: 5111" in pv["text"] and not [i for i in pv["issues"] if i[0] == "error"]
        g = app.action("fieldbus_generate", {"channel": "plc", "generator": "ax", "model": m})
        assert "bin_out" not in g["text"] and "eye_1" in g["text"]
        assert app.action("fieldbus_preview", {"model": {**m, "channels": m["channels"] * 2}})["error"]
        out = app.action("fieldbus_save", {"model": m, "file": "cell_fieldbus.yaml"})
        assert out["wired"] is False and "port: 5111" in (tmp_path / "cell_fieldbus.yaml").read_text()
        assert app.state()["fieldbus"]["channels"][0]["port"] == 5111
        m["channels"][0]["program"] = ""
        assert app.action("fieldbus_save", {"model": m, "file": "cell_fieldbus.yaml"})["wired"] is True
        assert "plc" not in app.project.line["fieldbus"] and load_project(p).line["fieldbus"] == {"config": "cell_fieldbus.yaml"}
    finally:
        app.stop()


def test_line_client_reads_the_compact_line():
    """The studio's LineClient on robotnode line's topics (the in-process bus): the bodies' short channels back to
    names and poses, the compact scene expanded, the line's pace in its snapshot; a speed request reaches the line."""
    pytest.importorskip("mujoco")
    from robotnode.flow.line import LineNode
    from robotnode.link import Bus
    from robotnode.project import load_project
    from worldstudio.line import LineClient

    bus = Bus()
    node = LineNode(load_project(Path(__file__).resolve().parents[2] / "examples/long_line_plc"), bus=bus,
                    log=lambda *a: None)
    node.speed = 0.0
    node.perf.window = 0.2  # (the pace measured over 0.2 s of wall time: the test is quick)
    client = LineClient(node.opts, bus)
    try:
        node.run(5.0)
        assert client.poll()
        names = [p["name"] for p in node.scene["parcels"]]
        assert set(client.bodies) >= set(names) and len(client.state["scene"]["parcels"]) == 300
        on = [n for n in names if client.bodies[n][0]]
        assert on, "parcels on the line"
        k = names.index(on[0])
        assert client.bodies[on[0]][1] == pytest.approx(list(node.d.xpos[node.parcel_ids[k]]), abs=0.2)
        snap = client.snapshot()
        assert snap["up"] and snap["perf"]["steps_s"] > 0 and snap["perf"]["parcels"] >= 1
        client.send("speed", {"speed": 3.0})
        node.run(0.02)
        assert node.speed == 3.0
    finally:
        client.close()
        node.close()


def _mini_workspace(dest, ex, projects):
    """A small copy of the examples workspace in dest: the named projects copied, robots/ with its configs and plugins copied and
    its robot models (the big mesh folders) linked to the repository's."""
    import shutil

    dest.mkdir(parents=True, exist_ok=True)
    for name in projects:
        shutil.copytree(ex / name, dest / name, ignore=shutil.ignore_patterns("recordings", "__pycache__", "logs", "drawings"))
    (dest / "robots").mkdir(exist_ok=True)
    for f in (ex / "robots").iterdir():
        t = dest / "robots" / f.name
        if f.is_dir() and f.name != "plugins":
            t.symlink_to(f, target_is_directory=True)
        elif f.is_dir():
            shutil.copytree(f, t, ignore=shutil.ignore_patterns("__pycache__"))
        else:
            shutil.copy(f, t)
    return dest


def test_workspace_projects_and_switching(tmp_path):
    """A workspace (workspace.py): its project folders found; the studio (studio.py) opens one, then another (a new
    app behind the page), a project without robots (parcels and belts), a new one; its nodes planned (nodes.py)."""
    pytest.importorskip("viser")
    import shutil

    from worldstudio import workspace as ws
    from worldstudio.nodes import plan
    from worldstudio.studio import Studio
    from robotnode.project import load_project

    repo = Path(__file__).resolve().parents[2]
    ex = repo / "examples"
    w = _mini_workspace(tmp_path / "examples", ex, ["two_arm_cell", "long_line_plc"])  # (the robots' models: the repo's, linked)
    found = {p["rel"]: p for p in ws.scan([w])}
    assert {"two_arm_cell", "long_line_plc"} <= set(found)
    assert found["two_arm_cell"]["robots"] == 2 and found["two_arm_cell"]["cell"] and found["long_line_plc"]["robots"] == 0
    t = ws.resolve(w / "long_line_plc")
    assert t.workspaces == [w.resolve()] and t.project == (w / "long_line_plc/project.yaml").resolve()
    assert [s["name"] for s in plan(load_project(w / "long_line_plc"))] == ["line", "gateway", "plc loop"]
    p = {s["name"]: s for s in plan(load_project(w / "two_arm_cell"))}
    # the cell's PLC is a real one on the fieldbus (PLCSIM): no stand-in node "plc plc" is planned, the controllers start by hand
    assert list(p) == ["cell", "gateway", "controller ur5e", "controller crx10ia", "belt demo"]
    assert [n for n, s in p.items() if not s["auto"]] == ["controller ur5e", "controller crx10ia", "belt demo"] and p["belt demo"]["task"]
    assert p["belt demo"]["argv"][:2] == ["-m", "robotnode.fieldbus.demo_client"] and "--stats" in p["gateway"]["argv"]

    class Web:  # the page's server: the studio puts the open project's app here
        app = None

    studio = Studio([w], log=lambda *a: None, no_link=True, run_nodes=False)
    studio.web = Web()
    app = studio.start(t.project)
    studio.web.app = app
    try:
        st = app.state()
        assert st["robot"] is None and st["robots"] == [] and st["studio"]["current"].endswith("long_line_plc/project.yaml")
        assert len(st["world"]["assets"]) == 12 and app.live_state()["selected"] is None
        events = app.subscribe()
        out = app.action("workspace_open", {"path": str(w / "two_arm_cell")})
        seen = []
        while not events.empty():  # (the live events come too)
            seen.append(events.get_nowait()["type"])
        assert out["name"] == "two-arm cell" and "reload" in seen
        assert studio.app is studio.web.app is not app and [r["name"] for r in studio.app.state()["robots"]] == ["ur5e", "crx10ia"]
        lst = studio.app.action("workspace_list", {})
        assert lst["current"].endswith("two_arm_cell/project.yaml") and len(lst["projects"]) == 2
        studio.app.action("workspace_new", {"name": "My Cell"})
        assert (w / "my_cell/project.yaml").is_file() and studio.app.project.name == "My Cell" and studio.app.state()["robot"] is None
        with pytest.raises(PermissionError):
            studio.app.action("workspace_open", {"path": str(ex / "long_line_plc")})  # not in the workspace
        assert ws.remembered([w]) == (w / "my_cell/project.yaml").resolve()
    finally:
        studio.close()


def test_layout_plan_editor_side(tmp_path):
    """The plan editor's server side (layout.py): a drawing cropped (the crop's corner at its place), the plan's
    geometry, points from the plan (a line chain: U, C, Esc, repeat), ortho and polar snaps, the view in a project
    without robots."""
    pytest.importorskip("viser")
    import base64
    import shutil

    from robotnode.project import load_project
    from worldstudio.app import WorldApp

    repo = Path(__file__).resolve().parents[2]
    (tmp_path / "ll").mkdir()
    import yaml

    doc = yaml.safe_load((repo / "examples/long_line_plc/project.yaml").read_text())
    doc.pop("layout", None)  # (the drawings and sketches the example was saved with: the test draws its own)
    (tmp_path / "ll/project.yaml").write_text(yaml.safe_dump(doc, sort_keys=False))
    app = WorldApp(None, project=load_project(tmp_path / "ll"), log=lambda *a: None)
    try:
        dxf = repo / "examples/factory_layout/plan.dxf"
        k = app.action("layout_upload", {"name": "plan.dxf", "data": base64.b64encode(dxf.read_bytes()).decode()})["index"]
        whole = app.action("layout_drawing_preview", {"index": k})
        bx0, by0, bx1, by1 = whole["bounds"]
        crop = [bx0 + 1, by0 + 1, bx0 + 6, by0 + 4]
        app.action("layout_drawing", {"index": k, "fields": {"crop": crop, "pos": [-2.0, 20.0]}})
        segs = app.layout.drawing_segments(k).reshape(-1, 2)
        assert len(segs) and (segs >= np.array([-2.0, 20.0]) - 1e-6).all()  # inside the crop, its corner at -2, 20
        assert (segs <= np.array([3.0, 23.0]) + 1e-6).all()
        assert app.state()["layout"]["drawings"][k]["crop"] == pytest.approx(crop)
        plan = app.action("layout_plan", {})
        assert len(plan["assets"]) == 12 and plan["drawings"][0]["segments"] and plan["extent"][3] > 22.0
        south = next(a for a in plan["assets"] if a["name"] == "south")
        assert south["ends"] == [[0.0, 0.0], [40.0, 0.0]] and south["outlines"]
        v0 = app.state()["layout"]["versions"]["sketches"]
        # a line chain from the plan: two segments, U takes one back, C closes a triangle
        app.action("layout_tool", {"mode": "line"})
        for x, y in ((0, -3), (4, -3), (4, -6)):
            app.action("layout_point", {"x": x, "y": y, "snap": "grid"})
        app.action("layout_undo_point", {})
        assert app.layout.sk["lines"] == [[0.0, -3.0, 4.0, -3.0]]
        app.action("layout_point", {"x": 4, "y": -6})
        app.action("layout_close", {})
        assert len(app.layout.sk["lines"]) == 3 and app.layout.sk["lines"][-1][2:] == [0.0, -3.0]
        assert app.state()["layout"]["versions"]["sketches"] != v0  # the plan editor reads the sketches again
        # a typed length towards the pointer
        app.action("layout_point", {"x": 10, "y": 10})
        app.action("layout_input", {"text": "2", "toward": [10, 15]})
        assert app.layout.sk["lines"][-1] == pytest.approx([10, 10, 10, 12])
        # ortho and polar on the server's snap (a click in the 3D view)
        app.action("layout_snaps", {"ortho": True})
        assert app.layout.snap([13.0, 12.4], 0.05)["point"][1] == pytest.approx(12.0)
        app.action("layout_snaps", {"ortho": False, "snaps": ["polar", "grid"]})
        hit = app.layout.snap([11.0, 13.02], 0.05)
        assert hit["snap"].startswith("polar 45") and hit["point"][0] - 10 == pytest.approx(hit["point"][1] - 12)
        # Esc: the piece, then the tool; Enter with no tool: the last one again
        assert app.action("layout_cancel", {})["tool"]["mode"] == "line"
        assert app.action("layout_cancel", {})["tool"] is None
        assert app.action("layout_repeat", {})["tool"]["mode"] == "line"
        app.action("layout_stop", {})
        for v in ("top", "iso"):
            app.action("view", {"view": v, "robot": "*"})
        app.action("view", {"view": "front"})  # no robots: the plan's extent
        # the sketches edited in the browser: sent all at once, against the version they were read at
        plan = app.action("layout_plan", {"parts": ["sketches"]})
        assert set(plan) >= {"sketches", "versions", "active"} and "drawings" not in plan and "assets" not in plan
        base = plan["versions"]["sketches"]
        two = [{**plan["sketches"][0]}, {"name": "mezzanine", "z": 3.5, "visible": True, "lines": [[0, 0, 5, 0], [5, 0, 5, 2]], "arcs": [[2, 2, 1, 0, 0]]}]
        r = app.action("layout_sketches", {"sketches": two, "active": 1, "base": base})
        assert r["active"] == 1 and r["versions"]["sketches"] != base and app.layout.z() == 3.5
        st = app.state()["layout"]
        assert [x["name"] for x in st["sketches"]] == ["sketch", "mezzanine"] and st["sketches"][1]["lines"] == 2
        with pytest.raises(Exception, match="changed meanwhile"):  # an old base: refused, nothing lost
            app.action("layout_sketches", {"sketches": two[:1], "active": 0, "base": base})
        assert len(app.layout.data["sketches"]) == 2
        # a sending whose answer was lost: the same again changes nothing, an edit on top of it is taken, another page's change still refuses
        def send(sk, base, **kw):
            return app.action("layout_sketches", {"sketches": sk, "active": 1, "base": base, **kw})["versions"]["sketches"]

        old, steps = r["versions"]["sketches"], len(app._undo)
        v = send(two, old, id="p-1")
        assert send(two, old, id="p-1") == v and len(app._undo) == steps + 1
        assert send(two, old, id="p-2", after=["p-1"]) == v + 1
        with pytest.raises(Exception, match="changed meanwhile"):
            send(two, old, id="q-1", after=["p-1"])
        app.action("undo", {})
        app.action("undo", {})
        # walls from the active sketch stand on its height; equipment placed goes there too
        n = len(app.world.objects)
        app.action("walls_from_sketch", {"height": 1.0})
        walls = app.world.objects[n:]
        assert len(walls) == 2 and all(w.pos[2] == pytest.approx(3.5 + 0.5) for w in walls)
        app.action("layout_tool", {"mode": "place", "asset": "belt_conveyor"})
        app.action("layout_point", {"x": 0, "y": 8})
        app.action("layout_point", {"x": 3, "y": 8})
        assert app.world.assets[-1].pos[2] == pytest.approx(3.5, abs=0.2)
        app.action("layout_stop", {})
        # one undo step for the whole set
        app.action("undo", {})
        app.action("undo", {})
        app.action("undo", {})
        assert len(app.layout.data["sketches"]) == 1
        # bad sketches refused
        with pytest.raises(Exception):
            app.action("layout_sketches", {"sketches": [{"name": "a", "lines": [[0, 0, 1]]}], "active": 0})
    finally:
        app.stop()


def test_layout_rect_corners():
    from worldstudio.layout import rect_corners

    c = np.array(rect_corners("rect", [[0, 0], [2, 1]], 0))
    assert sorted(map(tuple, c.round(6))) == [(0, 0), (0, 1), (2, 0), (2, 1)]
    c = np.array(rect_corners("rect", [[0, 0], [0, 2]], 45))  # turned: the corners on the 45° axes
    assert np.allclose(c[0], [0, 0]) and np.allclose(c[2], [0, 2])
    assert np.allclose(np.linalg.norm(c[1] - c[0]), np.linalg.norm(c[3] - c[2]))
    c = np.array(rect_corners("rect3", [[0, 0], [3, 0], [1, 2]], 0))  # a side, then its width
    assert np.allclose(c, [[0, 0], [3, 0], [3, 2], [0, 2]])


def test_dxf_fast_paths_and_cache(tmp_path):
    ezdxf = pytest.importorskip("ezdxf")
    from worldstudio.cad import dxf

    doc = ezdxf.new()
    blk = doc.blocks.new("B")
    blk.add_line((0, 0), (1, 0))
    blk.add_circle((0, 0), 0.5)
    m = doc.modelspace()
    m.add_line((0, 0), (10, 0))
    m.add_lwpolyline([(0, 0), (0, 5), (5, 5)])
    m.add_arc((0, 0), 2, 0, 90)
    for k in range(20):
        m.add_blockref("B", (k * 3, 10), dxfattribs={"rotation": 90 * (k % 4), "xscale": 2, "yscale": 2})
    f = tmp_path / "t.dxf"
    doc.saveas(f)
    a = dxf.read(f, units="m", origin="drawing")
    dxf._CACHE.clear()
    b = dxf.read(f, units="m", origin="drawing")  # from the cache on disk (drawings/.cache)
    assert b is not a
    sa, sb = np.asarray(a.segments), np.asarray(b.segments)
    assert sa.shape == sb.shape and np.allclose(sa, sb)
    seg = sa.reshape(-1, 4)
    # a block reference turned 90° and scaled 2: its line from (k*3, 10) up 2 m
    assert any(np.allclose(s, [3, 10, 3, 12]) or np.allclose(s, [3, 12, 3, 10]) for s in seg)
    assert seg[:, [0, 2]].max() <= 57 + 1.0 + 1e-6


def test_dxf_entities_it_cannot_draw_are_left_out(tmp_path):
    """XLINEs (029WH20260514.dwg had proxy entities, 20230718.dwg XLINEs: ezdxf has no extrusion for them, and the whole read
    failed) and 3D meshes in a POLYLINE: left out and said, the rest drawn."""
    ezdxf = pytest.importorskip("ezdxf")
    from worldstudio.cad import dxf

    doc = ezdxf.new()
    m = doc.modelspace()
    m.add_line((0, 0), (10, 0))
    m.add_circle((5, 5), 1)
    m.add_xline((0, 0), (1, 1))
    mesh = m.add_polyface()
    mesh.append_face([(0, 0, 0), (1, 0, 0), (1, 1, 1)])
    blk = doc.blocks.new("B")
    blk.add_xline((0, 0), (0, 1))
    blk.add_line((0, 0), (1, 0))
    m.add_blockref("B", (20, 0))
    f = tmp_path / "t.dxf"
    doc.saveas(f)
    d = dxf.read(f, units="m", origin="drawing")
    seg = np.asarray(d.segments).reshape(-1, 4)
    assert len(seg) > 10 and seg[:, [0, 2]].max() == pytest.approx(21.0)   # the line, the circle, the block's line
    said = " | ".join(d.warnings)
    assert "XLINE" in said and "POLYFACE" in said


def test_dxf_import_cancelled(tmp_path):
    """The page's Cancel: dxf.cancel(id) from another request; the import with that id stops (here: cancelled before it began,
    as when the cancel comes first), another id's read is not touched, and the id is forgotten after."""
    ezdxf = pytest.importorskip("ezdxf")
    from worldstudio.cad import dxf

    doc = ezdxf.new()
    doc.modelspace().add_line((0, 0), (1, 0))
    f = tmp_path / "c.dxf"
    doc.saveas(f)
    dxf._CACHE.clear()
    dxf.cancel("u1")
    with pytest.raises(dxf.Cancelled), dxf.importing("u1"):
        dxf.read(f, units="m")
    assert "u1" not in dxf._CANCELLED
    with dxf.importing("u2"):
        assert len(np.asarray(dxf.read(f, units="m").segments)) == 1


def test_upload_that_fails_says_so_and_leaves_nothing(tmp_path):
    pytest.importorskip("ezdxf")
    from types import SimpleNamespace

    from worldstudio.layout import Layout

    L = Layout.__new__(Layout)   # (only what add_drawing uses)
    L.base = lambda: tmp_path
    L.data = {"drawings": []}
    L.drawings = []
    L.app = SimpleNamespace(_snapshot=lambda: None, dirty=False)
    L.read_drawings = lambda: setattr(L, "drawings", [ValueError("x.dxf: not a drawing") for _ in L.data["drawings"]])
    with pytest.raises(ValueError, match="x.dxf: not a drawing") as e:
        L.add_drawing("x.dxf", b"0\nEOF\n")
    assert str(e.value).count("x.dxf") == 1                           # the name said once
    assert L.data["drawings"] == [] and not (tmp_path / "drawings" / "x.dxf").exists()   # not kept in the project's folder


@pytest.mark.skipif(os.name != "posix", reason="the stand-in converter is a shell script")
def test_dwg_converters(tmp_path, monkeypatch):
    """A DWG: its version from its first bytes; no converter: said so; LibreDWG's dwg2dxf when ODA is missing (a
    stand-in script here), with a warning in the drawing; a converter that hangs: stopped after CONVERT_S."""
    ezdxf = pytest.importorskip("ezdxf")
    from ezdxf.addons import odafc

    from worldstudio.cad import dxf

    doc = ezdxf.new()
    doc.modelspace().add_line((0, 0), (4, 0))
    doc.modelspace().add_line((4, 0), (4, 3))
    ref = tmp_path / "ref.dxf"
    doc.saveas(ref)
    dwg = tmp_path / "plan.dwg"
    dwg.write_bytes(b"AC1018" + bytes(64))
    assert dxf.dwg_version(dwg) == "2004"
    with pytest.raises(ValueError, match="not a DWG"):
        dxf.dwg_version(ref)

    monkeypatch.setattr(odafc, "is_installed", lambda: False)
    monkeypatch.setattr(dxf, "libredwg_path", lambda: None)
    with pytest.raises(ValueError, match="none is installed"):
        dxf.read(dwg)

    fake = tmp_path / "dwg2dxf"   # dwg2dxf -y -o OUT IN: the reference DXF copied to OUT
    fake.write_text(f'#!/bin/sh\ncp "{ref}" "$3"\n')
    fake.chmod(0o755)
    monkeypatch.setattr(dxf, "libredwg_path", lambda: str(fake))
    d = dxf.read(dwg, units="m", origin="drawing")
    assert len(d.segments) == 2 and d.size == pytest.approx((4.0, 3.0))
    assert any("LibreDWG" in w for w in d.warnings)

    slow = tmp_path / "slow"
    slow.write_text("#!/bin/sh\nsleep 30\n")
    slow.chmod(0o755)
    monkeypatch.setattr(dxf, "libredwg_path", lambda: str(slow))
    monkeypatch.setattr(dxf, "CONVERT_S", 0.5)
    dwg.write_bytes(b"AC1032" + bytes(65))   # (another file version: not the cached one)
    with pytest.raises(ValueError, match="took over"):
        dxf.read(dwg)


def test_nodes_autostart_tasks_and_stats(tmp_path):
    """A project's nodes: block: a task of its own (by hand or autostart), started and stopped one by one, its
    "[stats]" lines kept apart from its log, the autostart switch written back to the project file."""
    import os
    import sys as _sys
    import time as _time

    from robotnode.project import load_project
    from worldstudio.nodes import Nodes, plan

    (tmp_path / "ticker.py").write_text(
        "import json, signal, sys, time\n"
        "signal.signal(signal.SIGTERM, lambda *_: (print('bye', flush=True), sys.exit(0)))\n"
        "print('ticking', flush=True)\n"
        "for k in range(600):\n"
        "    print('[stats] ' + json.dumps({'k': k}), flush=True)\n"
        "    time.sleep(0.05)\n")
    (tmp_path / "project.yaml").write_text(
        "project: {name: tasks}\n"
        "nodes:\n"
        "  ticker: {run: ticker.py}\n"
        "  early: {run: ticker.py, autostart: true}\n")
    project = load_project(tmp_path)
    p = {s["name"]: s for s in plan(project)}
    assert not p["ticker"]["auto"] and p["early"]["auto"] and p["ticker"]["argv"][0] == str(tmp_path / "ticker.py")
    os.environ.setdefault("WORLDSTUDIO_SIM_PY", _sys.executable)
    nodes = Nodes(log=lambda *a: None)
    try:
        assert nodes.start(project) == ["early"]  # the ones that autostart
        st = {n["name"]: n for n in nodes.state()["nodes"]}
        assert st["early"]["running"] and not st["ticker"]["running"] and st["ticker"]["task"]
        assert nodes.start(names=["ticker"]) == ["ticker"]
        end = _time.time() + 10
        while _time.time() < end and not (nodes.state()["nodes"][0]["stats"] and len(nodes.history("ticker")) > 3):
            _time.sleep(0.1)
        st = {n["name"]: n for n in nodes.state()["nodes"]}
        assert st["ticker"]["running"] and st["ticker"]["stats"]["k"] >= 0
        assert not any(ln.startswith("[stats]") for ln in nodes.log_of("ticker")) and any(ln.endswith(" ticking") and re.match(r"\d\d:\d\d:\d\d\.\d{3} ", ln) for ln in nodes.log_of("ticker"))
        assert nodes.stop(["ticker"]) == ["ticker"]
        st = {n["name"]: n for n in nodes.state()["nodes"]}
        assert not st["ticker"]["running"] and st["early"]["running"] and st["ticker"]["stats"] is None
        assert any(ln.endswith(" bye") for ln in nodes.log_of("ticker"))  # stopped by SIGTERM: it could clean up
        nodes.start(names=["ticker"])  # again
        assert {n["name"]: n for n in nodes.state()["nodes"]}["ticker"]["running"]
        nodes.set_auto("ticker", True)
        assert load_project(tmp_path).nodes["ticker"] == {"run": "ticker.py", "autostart": True}
        assert "project: {name: tasks}" in (tmp_path / "project.yaml").read_text()  # the rest as it was
        with pytest.raises(ValueError, match="no node"):
            nodes.start(names=["nope"])
    finally:
        nodes.stop()
    assert not any(n["running"] for n in nodes.state()["nodes"])
    bad = tmp_path / "bad"
    bad.mkdir()
    (bad / "project.yaml").write_text("project: {name: bad}\nnodes:\n  gatewy: {autostart: false}\n")
    with pytest.raises(ValueError, match="not a node of this project"):   # a typo is still an error
        plan(load_project(bad))
    (bad / "project.yaml").write_text("project: {name: bad}\nnodes:\n  gateway: {autostart: false}\n  plc plc: {enabled: false}\n")
    notes = []
    assert plan(load_project(bad), notes) == []                          # nodes the project does not plan now: ignored, said
    assert len(notes) == 1 and "does not plan this node" in notes[0]


def test_nodes_restart_and_stale_files(tmp_path):
    """A file a running node read changing marks a restart as needed (state()["stale"]); a restart starts the
    running nodes again with new processes (the stale mark goes), a restart of all also starts the autostart
    node that is not running, and a named restart is only those."""
    import os
    import sys as _sys
    import time as _time

    from robotnode.project import load_project
    from worldstudio.nodes import Nodes

    (tmp_path / "ticker.py").write_text("import time\nprint('up', flush=True)\ntime.sleep(60)\n")
    (tmp_path / "project.yaml").write_text(
        "project: {name: restart}\nnodes:\n  one: {run: ticker.py, autostart: true}\n  two: {run: ticker.py, autostart: true}\n"
        "  three: {run: ticker.py}\n")
    project = load_project(tmp_path)
    os.environ.setdefault("WORLDSTUDIO_SIM_PY", _sys.executable)
    nodes = Nodes(log=lambda *a: None)

    def st():
        return {n["name"]: n for n in nodes.state()["nodes"]}

    try:
        assert sorted(nodes.start(project)) == ["one", "two"]
        assert nodes.state()["stale"] == [] and nodes.state()["restart"] == []
        pids = {k: v["pid"] for k, v in st().items()}
        f = tmp_path / "project.yaml"
        later = f.stat().st_mtime + 5
        os.utime(f, (later, later))                                    # the project file changed after they started
        s = nodes.state()
        assert s["stale"] == ["project.yaml"] and sorted(s["restart"]) == ["one", "two"]
        assert st()["three"]["stale"] == []                            # a node not running read nothing
        assert nodes.restart(["one"]) == ["one"]                       # only the named one
        assert st()["one"]["running"] and st()["one"]["pid"] != pids["one"] and st()["two"]["pid"] == pids["two"]
        assert nodes.state()["restart"] == ["two"]
        nodes.stop(["two"])
        nodes.start(names=["three"])
        assert sorted(nodes.restart()) == ["one", "three", "two"]      # all: the running ones and the autostart one
        t = _time.time() + 5
        while _time.time() < t and not all(v["running"] for v in st().values()):
            _time.sleep(0.05)
        assert all(v["running"] for v in st().values()) and nodes.state()["stale"] == []
        with pytest.raises(ValueError, match="no node"):
            nodes.restart(["nope"])
    finally:
        nodes.stop()


def test_planned_nodes_can_be_switched_off_or_missing(tmp_path):
    """A project that needs no Python controller or PLC stand-in (a PLC outside does the control): a node can be
    enabled: false, a PLC program that is not there plans no stand-in, an override of a node the project does not
    plan now is kept but ignored; the notes say each."""
    import shutil

    from robotnode.project import load_project
    from worldstudio.nodes import plan

    root = __import__("pathlib").Path(__file__).resolve().parents[2] / "examples"
    proj = tmp_path / "two_arm_cell"
    shutil.copytree(root / "two_arm_cell", proj, ignore=shutil.ignore_patterns("logs", "__pycache__", "drawings"))
    _mini_workspace(tmp_path, root, [])  # (robots/: the configs copied, the models linked)
    text = (proj / "project.yaml").read_text()
    text = text.replace("    # plc: {plc: cell_plc_tcp.py}", "    plc: {plc: cell_plc_tcp.py}")
    (proj / "project.yaml").write_text(text)
    notes = []
    names = [x["name"] for x in plan(load_project(proj), notes)]
    assert "plc plc" in names and "controller ur5e" in names
    (proj / "cell_plc_tcp.py").unlink()                                   # the program is not there: no stand-in
    notes = []
    names = [x["name"] for x in plan(load_project(proj), notes)]
    assert "plc plc" not in names and any("is not there" in m for m in notes) and any("plc plc: the project does not" in m or "nodes.plc plc" in m for m in notes)
    text = (proj / "project.yaml").read_text().replace("controller ur5e: {autostart: false}", "controller ur5e: {enabled: false}")
    (proj / "project.yaml").write_text(text)
    notes = []
    names = [x["name"] for x in plan(load_project(proj), notes)]
    assert "controller ur5e" not in names and "controller crx10ia" in names and "gateway" in names
    assert any("controller ur5e: enabled: false" in m for m in notes)


def test_designed_robot_import(tmp_path):
    """The Model tab's URDF import: what SolidCraft's URDF export looks like (a root base_link with a fixed joint to the real
    base, meshes beside the URDF, effort and velocity from joint.dynamics) becomes robots/NAME/, a config and a project."""
    import base64
    import struct

    from worldstudio import solidcraft as sc

    def stl(x0, x1, y0, y1, z0, z1):  # a binary STL box in metres, 12 triangles
        v = [(x, y, z) for x in (x0, x1) for y in (y0, y1) for z in (z0, z1)]
        quads = [(0, 1, 3, 2), (4, 6, 7, 5), (0, 4, 5, 1), (2, 3, 7, 6), (0, 2, 6, 4), (1, 5, 7, 3)]
        tris = [t for q in quads for t in ((q[0], q[1], q[2]), (q[0], q[2], q[3]))]
        body = b"".join(struct.pack("<12fH", 0, 0, 0, *v[a], *v[b], *v[c], 0) for a, b, c in tris)
        return b"\0" * 80 + struct.pack("<I", len(tris)) + body

    def link(name, mass, mesh):
        return (f'<link name="{name}"><inertial><origin xyz="0 0 0" rpy="0 0 0"/><mass value="{mass}"/>'
                '<inertia ixx="0.01" ixy="0" ixz="0" iyy="0.01" iyz="0" izz="0.01"/></inertial>'
                f'<visual><origin xyz="0 0 0"/><geometry><mesh filename="{mesh}"/></geometry></visual>'
                f'<collision><origin xyz="0 0 0"/><geometry><mesh filename="{mesh}"/></geometry></collision></link>')

    def joint(name, kind, parent, child, xyz, eff=150, vel=3.14):
        lim = f'<limit lower="-1.5" upper="1.5" effort="{eff}" velocity="{vel}"/>' if kind != "fixed" else ""
        return (f'<joint name="{name}" type="{kind}"><origin xyz="{xyz}" rpy="0 0 0"/><parent link="{parent}"/><child link="{child}"/>'
                f'<axis xyz="0 0 1"/>{lim}</joint>')

    urdf = ('<robot name="arm">' + '<link name="base_link"/>' + link("base", 2, "arm-base.stl") + link("l1", 1, "arm-l1.stl")
            + link("l2", 0.5, "arm-l2.stl") + joint("base_fixed", "fixed", "base_link", "base", "0 0 0")
            + joint("shoulder", "revolute", "base", "l1", "0 0 0.1") + joint("elbow", "revolute", "l1", "l2", "0 0 0.3", 28) + "</robot>")
    files = [{"name": "arm.urdf", "data": base64.b64encode(urdf.encode()).decode()}]
    for n, box in (("arm-base.stl", (-.1, .1, -.1, .1, 0, .1)), ("arm-l1.stl", (-.04, .04, -.04, .04, .1, .4)), ("arm-l2.stl", (-.03, .03, -.03, .03, .4, .65))):
        files.append({"name": n, "data": base64.b64encode(stl(*box)).decode()})

    out = sc.import_robot(tmp_path, "My Arm", files)
    assert out["joints"] == ["shoulder", "elbow"] and out["tip"] == "l2" and out["links"] == 4 and abs(out["mass"] - 3.5) < 1e-9
    assert out["warnings"] == []
    assert (tmp_path / "robots" / out["robot"] / "arm.urdf").is_file() and (tmp_path / "robots" / out["robot"] / "arm-l2.stl").is_file()
    cfg = load(Path(out["config"]))  # the generated config is a valid robotnode config
    assert cfg.robot.joints == ["shoulder", "elbow"] and cfg.robot.tip == "l2"
    from worldstudio.workspace import scan  # the project holds it
    assert any(p["name"] == "My Arm" for p in scan([tmp_path]))
    assert "robots:" in Path(out["project"]).read_text() and f"{out['robot']}.yaml" in Path(out["project"]).read_text()

    # refused: a path in a name, a mesh the URDF names but the export did not bring, no moving joint, no URDF
    for bad in ([{"name": "../x.urdf", "data": files[0]["data"]}], files[:1] + files[1:2], []):
        with pytest.raises(ValueError):
            sc.import_robot(tmp_path, "bad", bad)
    fixed = urdf.replace('type="revolute"', 'type="fixed"')
    with pytest.raises(ValueError, match="no joint that moves"):
        sc.import_robot(tmp_path, "bad", [{"name": "arm.urdf", "data": base64.b64encode(fixed.encode()).decode()}] + files[1:])

    # a URDF without effort and velocity: the editor's defaults, a warning for each joint
    dflt = urdf.replace('effort="150" velocity="3.14"', 'effort="1000" velocity="10"').replace('effort="28" velocity="3.14"', 'effort="1000" velocity="10"')
    out2 = sc.import_robot(tmp_path, "Default Arm", [{"name": "arm.urdf", "data": base64.b64encode(dflt.encode()).decode()}] + files[1:])
    assert len(out2["warnings"]) == 2 and "joint.dynamics" in out2["warnings"][0]


def test_design_check_solvers_agree_with_beam_theory(monkeypatch):
    """The brick element and every installed solver backend: a cantilever's tip deflection against beam theory."""
    import numpy as np
    import pytest

    pytest.importorskip("trimesh")
    pytest.importorskip("scipy")
    from worldstudio import design_check as dc
    import trimesh

    mat = dc.MATERIALS["aluminium 6061-T6"]
    h, L, b, F = 0.0125, 0.5, 0.05, 100.0
    nL, nb = round(L / h), round(b / h)
    m = trimesh.creation.box(((nL - 0.2) * h, (nb - 0.2) * h, (nb - 0.2) * h))
    m.apply_translation((nL * h / 2, 0, 0))
    ran = []
    for name in dc.LinkFEM.SOLVERS:
        monkeypatch.setenv("WORLDSTUDIO_FEM_SOLVER", name)
        vox = dc.voxelize([m], h)
        fem = dc.LinkFEM(vox, mat, mat["rho"], np.zeros(3), 0.0)
        fem.support = np.flatnonzero(fem.xyz[:, 0] < fem.xyz[:, 0].min() + 1e-9)
        fem.free = np.setdiff1d(np.arange(fem.ndof), (3 * fem.support[:, None] + np.arange(3)).ravel())
        tip = np.flatnonzero(fem.xyz[:, 0] > fem.xyz[:, 0].max() - 1e-9)
        f = np.zeros(fem.ndof)
        f[3 * tip + 2] = -F / len(tip)
        try:
            r = fem.solve(f)
        except RuntimeError:  # this backend is not installed here
            continue
        fem.release()
        Lg, bg = vox.occ.shape[0] * h, vox.occ.shape[1] * h
        exact = F * Lg ** 3 / (3 * mat["E"] * bg ** 4 / 12)
        assert abs(-r["u"].reshape(-1, 3)[tip, 2].mean() / exact - 1) < 0.02
        assert r["residual"] < 1e-6
        ran.append(name)
    assert ran, "no solver backend worked"


def test_design_web_settings_are_checked(tmp_path):
    """The Design tab's server side: the page's settings become a spec of known keys, numbers checked, the model inside the workspace."""
    import pytest

    from worldstudio import design_web as dw

    ws = tmp_path / "ws"
    (ws / "design").mkdir(parents=True)
    urdf = ws / "arm.urdf"
    urdf.write_text(
        '<robot name="arm"><link name="b"><inertial><mass value="2"/></inertial></link><link name="l1"><inertial><mass value="1.5"/></inertial></link>'
        '<joint name="j1" type="revolute"><parent link="b"/><child link="l1"/><limit lower="-1" upper="1" effort="20" velocity="2"/></joint></robot>')
    info = dw.inspect_urdf(urdf)
    assert [j["name"] for j in info["joints"]] == ["j1"] and info["mass"] == 3.5 and info["joints"][0]["child"] == "l1"
    roots, mats = [ws.resolve()], {"steel S355": {}}
    folder = ws / "design"
    spec = dw.clean_spec({"urdf": str(urdf), "payload": {"mass": "2", "com": [0, 0, 0.1]}, "materials": {"default": "steel S355", "bogus_key": 1},
                          "shell": "solid", "sweep": {"l1": ["solid", 8]}, "evil": "x"}, folder, roots, mats)
    assert spec["urdf"] == "../arm.urdf" and spec["payload"]["mass"] == 2.0 and spec["shell"] is None and "evil" not in spec
    assert spec["sweep"] == {"l1": ["solid", 8.0]}
    with pytest.raises(ValueError):
        dw.clean_spec({"urdf": str(urdf), "safety_factor": "abc"}, folder, roots, mats)
    with pytest.raises(ValueError):
        dw.clean_spec({"urdf": str(urdf), "materials": {"default": "unobtainium"}}, folder, roots, mats)
    other = tmp_path / "other.urdf"
    other.write_text("<robot/>")
    with pytest.raises(PermissionError):
        dw.clean_spec({"urdf": str(other)}, folder, roots, mats)
    assert dw._finite({"a": float("inf"), "b": [float("nan"), 1.0]}) == {"a": None, "b": [None, 1.0]}


def test_projects_list_their_simulators_and_one_that_is_missing_is_not_opened(tmp_path, monkeypatch):
    """The switcher lists the simulators a project runs in (its robots' runner.kind, the cell's, the project's own, MuJoCo for a line); a
    simulator this machine lacks (Isaac Sim: no ISAAC_PY) is marked, with what to do, and the project is not opened."""
    pytest.importorskip("viser")
    from worldstudio import workspace as ws
    from worldstudio.studio import Studio

    monkeypatch.delenv("ISAAC_PY", raising=False)
    monkeypatch.setenv("HOME", str(tmp_path))                 # no ~/.venv-isaac either
    ws._PROBES.clear()
    (tmp_path / "ok").mkdir()
    (tmp_path / "ok/project.yaml").write_text("project: {name: ok}\nworld: {ground: true}\n")
    (tmp_path / "needs_isaac").mkdir()
    (tmp_path / "needs_isaac/project.yaml").write_text("project: {name: needs isaac}\nsimulator: isaac\nworld: {ground: true}\n")
    (tmp_path / "ur").mkdir()
    (tmp_path / "ur/project.yaml").write_text(f"project: {{name: ur}}\nrobots:\n  - {EXAMPLE}\nline: {{name: l}}\nworld: {{ground: true}}\n")
    found = {p["rel"]: p for p in ws.scan([tmp_path])}
    assert found["ok"]["simulators"] == []
    isaac = found["needs_isaac"]["simulators"]
    assert [(x["name"], x["ok"]) for x in isaac] == [("isaac", False)] and "ISAAC_PY" in isaac[0]["help"]
    assert [x["name"] for x in found["ur"]["simulators"]] == ["mujoco"]  # the robot's runner and the line: one MuJoCo
    assert ws.simulator_status("builtin")["ok"] and ws.simulator_status("hardware")["ok"]
    studio = Studio([tmp_path], log=lambda *a: None, no_link=True, run_nodes=False)
    studio.web = type("W", (), {"app": None})()
    studio.web.app = studio.start(tmp_path / "ok/project.yaml")
    try:
        with pytest.raises(ValueError, match="needs isaac.*not available here.*ISAAC_PY"):
            studio.action("workspace_open", {"path": str(tmp_path / "needs_isaac")})
        assert studio.app.project.name == "ok"  # the open project stays
    finally:
        studio.close()


def test_the_debug_log_keeps_fatal_lines_with_a_hint_and_counts_repeats():
    from worldstudio.debug import DebugLog

    d = DebugLog()
    d.node_line("runner", "[nodes] fine", [])
    assert d.count == 0
    ctx = ["Traceback (most recent call last):", '  File "x.py", line 1, in <module>']
    d.node_line("runner", "[fastmq] Active publisher PID 7 already owns topic: /studio_x_request", ctx)
    d.node_line("runner", "[fastmq] Active publisher PID 7 already owns topic: /studio_x_request", ctx)
    d.add("action nodes_start", "no node q", "warn")
    items = d.list()
    assert d.count == 1 and len(items) == 2 and items[0]["n"] == 2
    assert "STUDIO_LINK_NS" in items[0]["hint"] and "Traceback" in items[0]["detail"]
    assert d.list(since=items[0]["id"])[0]["source"] == "action nodes_start"
    d.clear()
    assert d.list() == []


def test_the_parol6_pd_and_mit_projects_differ_in_what_the_drive_can_do():
    from robotnode.actuator import ActuatorSpec, command_support
    from robotnode.config import load

    root = Path(__file__).resolve().parents[2] / "examples"
    sup = {}
    for tag in ("pd", "mit"):
        cfg = load(root / f"parol6_{tag}" / f"parol6_{tag}.yaml")
        sup[tag] = command_support(ActuatorSpec(**cfg.runner.actuator), {})
    assert sup["pd"]["command"] == "pd" and not sup["pd"]["modes"]["force"]["ok"] and sup["pd"]["modes"]["position"]["ok"]
    assert sup["mit"]["command"] == "mit" and all(m["ok"] for m in sup["mit"]["modes"].values())


def test_every_example_project_reads():
    """The switcher lists each project of examples/: none may be a YAML error (an unquoted `: ` in a description was one)."""
    from worldstudio import workspace as ws

    bad = {p["rel"]: p["error"] for p in ws.scan([Path(__file__).resolve().parents[2] / "examples"]) if p["error"]}
    assert not bad, bad


def test_the_parol6_pd_and_mit_drives_hold_still():
    pytest.importorskip("mujoco")
    import numpy as np

    from robotnode.config import load
    from robotnode.control import ControllerNode
    from robotnode.link import Bus
    from robotnode.runner import Runner, make_robot

    root = Path(__file__).resolve().parents[2] / "examples"
    quiet = lambda *a: None  # noqa: E731
    for tag in ("pd", "mit"):
        cfg = load(root / f"parol6_{tag}" / f"parol6_{tag}.yaml")
        cfg.runner.speed = 0.0
        bus = Bus()
        runner = Runner(cfg, make_robot(cfg, quiet), bus=bus, log=quiet)
        node = ControllerNode(cfg, bus=bus, log=quiet)
        runner.run(duration=1.0, poll=node.poll)
        node.ctrl.start_task("hold")
        dq = []
        for _ in range(20):
            runner.run(duration=0.05, poll=node.poll)
            dq.append(runner.robot.state()[2])
        assert float(np.abs(np.array(dq[5:])).max()) < 0.01, tag   # held, not shaking (the real rotor inertia made it shake)


def test_the_actuator_card_suggests_gains_from_the_inertia_and_saves_them_to_the_actuator_file(tmp_path):
    """actuator_suggest lowers kd to what kd dt / J can bear; actuator_save rewrites kp, kd, armature and delay_steps in the actuator
    file (keeping its comments and other keys); an actuator written in the config is refused."""
    import shutil

    pytest.importorskip("pinocchio")
    from worldstudio.app import WorldApp

    ex = EXAMPLE.parent
    for f in ("ur5e_reach.yaml", "ur5e_actuator.yaml"):
        shutil.copy(ex / f, tmp_path / f)
    shutil.copytree(ex / "ur5e", tmp_path / "ur5e")
    cfg = load(str(tmp_path / "ur5e_reach.yaml"))
    path = cfg.runner.actuator_file
    assert path is not None and path.name == "ur5e_actuator.yaml"
    path.write_text("name: t\nkind: pd_dc_motor   # explicit\nkp: [300, 300, 300, 100, 100, 100]   # gains\nkd: [30, 30, 30, 10, 10, 10]\narmature: 0.0\n")
    cfg = load(str(tmp_path / "ur5e_reach.yaml"))
    app = WorldApp(cfg, None, bus=Bus(), log=lambda *a: None)
    st = app.cur.actuator_state()
    assert st["explicit"] and st["file"] == str(path) and all(j["j_link"] for j in st["joints"])
    assert any("stability" in n for n in st["notes"])   # armature 0: kd dt / J is far above the limit
    sug = app.action("actuator_suggest", {})
    assert all(a <= b for a, b in zip(sug["kd"], [30, 30, 30, 10, 10, 10])) and sug["kd"][5] < 10
    out = app.action("actuator_save", {**sug, "armature": [0.01] * 6, "delay_steps": 1})
    assert out["keys"] == ["armature", "delay_steps", "kd", "kp"]
    text = path.read_text()
    assert "kind: pd_dc_motor   # explicit" in text and "# gains" in text and "delay_steps: 1" in text and "armature: [0.01," in text
    after = WorldApp(load(str(tmp_path / "ur5e_reach.yaml")), None, bus=Bus(), log=lambda *a: None).cur.actuator_state()
    assert after["delay_steps"] == 1 and after["joints"][5]["kd"] == pytest.approx(sug["kd"][5], rel=1e-3)
    with pytest.raises(ValueError, match="positive"):
        app.action("actuator_save", {"kp": [1, 2]})


def test_the_page_names_its_scripts_by_version_and_has_the_joint_monitor():
    from worldstudio.web import STATIC, _versioned

    page = _versioned((STATIC / "index.html").read_bytes()).decode()
    assert '/static/jointmon.js?v=' in page and '/static/monitor.js?v=' in page and 'id="btn-jm"' in page
    assert 'id="jm-panel"' in page and '|| "light"' in page   # the charts' dock, under the 3D view
    # the Control tab: every card with a title is on one of its four pages, and each page has a button and a card
    import re

    tab = page[page.index('<section id="tab-control"'):page.index('<section id="tab-fieldbus"')]
    cards = [c for c in re.findall(r'<div class="card(?: [^"]*)?"[^>]*>', tab) if "ctl-robot" not in c]
    pages = [re.search(r'data-page="(\w+)"', c) for c in cards]
    assert len(cards) == 14 and all(pages), [c for c, m in zip(cards, pages) if not m]
    assert {m.group(1) for m in pages} == set(re.findall(r'data-ctl="(\w+)"', tab)) == {"operate", "loads", "tests", "setup"}


def test_the_parol6_isaac_project_needs_isaac_and_shares_the_mit_drive():
    import yaml

    from worldstudio.workspace import simulators_of

    ex = Path(__file__).resolve().parents[2] / "examples" / "parol6_isaac"
    p = ex / "project.yaml"
    assert simulators_of(p, yaml.safe_load(p.read_text())) == ["isaac"]
    cfg = load(ex / "parol6_isaac.yaml")
    assert cfg.runner.kind == "isaac" and cfg.runner.joint_loads and cfg.runner.actuator["kind"] == "mit"
    assert cfg.link.state == "parol6_isaac_state"


def test_the_agreement_check_puts_every_pair_side_by_side_and_they_agree():
    """agreement: on the actuator's own values the equations' inputs match the simulator's, the Load test scan's standing payload is the Drive
    study's at no acceleration, Tip feel's numbers are the Drive study sweep's, the Drive study's equations agree with MuJoCo; the rows that need
    the running simulator say why they were not checked. A what-if kp is reported as an input that differs. push_predict: the model's balance."""
    pytest.importorskip("pinocchio")
    pytest.importorskip("mujoco")
    from worldstudio.app import WorldApp
    from worldstudio.web import STATIC

    app = WorldApp(load(str(EXAMPLE)), None, bus=Bus(), log=lambda *a: None)
    n = len(app.cur.cfg.robot.joints)
    js = app.cur.actuator_state()["joints"]
    col = lambda k: [float(j.get(k) or 0.0) for j in js]  # noqa: E731
    eff = np.asarray(app.cur.kin.effort, float)
    body = {"rated": (eff * 0.5).tolist(), "peak": eff.tolist(), "jref": col("armature"), "stiffness": col("kp"), "friction": col("friction"),
            "ratio": [1.0] * n, "efficiency": [1.0] * n, "accel": 2.0}
    r = app.action("agreement", body)
    by = {(x["group"], x["what"]): x for x in r["rows"]}
    assert r["same_inputs"] and all(x["ok"] for x in r["rows"] if x["group"] == "Inputs")
    assert by[("Payload", "standing payload, rated torque")]["ok"] and by[("Payload", "standing payload, peak torque")]["ok"]
    assert by[("Tip feel", "tip mass along z")]["ok"] and by[("Tip feel", "give along z")]["ok"]
    assert [x for x in r["rows"] if x["group"] == "Drive study"] and all(x["ok"] for x in r["rows"] if x["group"] == "Drive study")
    assert by[("Disturb", "joint change under the push")]["ok"] is None and r["agree"] == r["checked"]
    soft = app.action("agreement", {**body, "stiffness": [v * 0.5 for v in body["stiffness"]], "verify": False})
    assert not soft["same_inputs"] and any(x["what"] == "stiffness kp" and x["ok"] is False for x in soft["rows"])
    p = app.action("push_predict", {"q": list(app.cur.q_pose), "force": [0, 0, -20.0]})
    assert p["converged"] and p["moved_mm"] > 0
    page = (STATIC / "index.html").read_text(encoding="utf-8")
    assert 'id="ag-card"' in page and "/static/agree.js" in page and (STATIC / "agree.js").is_file()


def test_the_drive_architecture_card_gives_the_tip_mass_and_give_and_the_page_has_it():
    """drive_arch: the apparent mass at the tip (links plus rotors) and the give for a push, from the actuator's armature and kp or
    from the page's what-ifs (a rigid joint gives nothing); the page has the card and its script."""
    pytest.importorskip("pinocchio")
    from worldstudio.app import WorldApp
    from worldstudio.web import STATIC

    app = WorldApp(load(str(EXAMPLE)), None, bus=Bus(), log=lambda *a: None)
    n = len(app.cur.cfg.robot.joints)
    r = app.action("drive_arch", {"u": "z"})
    assert len(r["joints"]) == n and r["mass"]["links"] > 0 and r["mass"]["total"] >= r["mass"]["links"] - 1e-9
    assert [j["name"] for j in r["joints"]] == list(app.cur.cfg.robot.joints) and len(r["defaults"]["armature"]) == n
    heavy = app.action("drive_arch", {"u": "z", "jref": [0.5] * n, "stiffness": [100.0] * n})
    assert heavy["mass"]["total"] > r["mass"]["total"] and heavy["compliance"]["give_mm_per_n"] > 0
    rigid = app.action("drive_arch", {"u": "z", "jref": [0.5] * n, "stiffness": [0.0] * n})
    assert rigid["compliance"]["give_mm_per_n"] == 0 and rigid["compliance"]["rigid_joints"] == list(range(n))
    with pytest.raises(ValueError):
        app.action("drive_arch", {"u": [0, 0, 0]})
    page = (STATIC / "index.html").read_text(encoding="utf-8")
    assert 'id="da-card"' in page and "/static/drivearch.js" in page and (STATIC / "drivearch.js").is_file()


def test_the_drives_card_loads_a_library_preset_and_saves_damping_and_friction(tmp_path):
    """actuator_library lists the motors; actuator_preset gives one's joint values (an unknown motor is refused); actuator_save writes damping and friction
    (zero allowed) into the actuator file; the page has the preset bar."""
    import shutil

    pytest.importorskip("pinocchio")
    from worldstudio.app import WorldApp
    from worldstudio.web import STATIC

    ex = EXAMPLE.parent
    for f in ("ur5e_reach.yaml", "ur5e_actuator.yaml"):
        shutil.copy(ex / f, tmp_path / f)
    shutil.copytree(ex / "ur5e", tmp_path / "ur5e")
    cfg = load(str(tmp_path / "ur5e_reach.yaml"))
    path = cfg.runner.actuator_file
    path.write_text("name: t\nkind: pd_dc_motor\nkp: [300, 300, 300, 100, 100, 100]\nkd: [30, 30, 30, 10, 10, 10]\narmature: 0.0\ndamping: 0.05\nfriction: 0.05\n")
    app = WorldApp(load(str(tmp_path / "ur5e_reach.yaml")), None, bus=Bus(), log=lambda *a: None)
    lib = app.action("actuator_library", {})
    assert any(m["id"] == "cubemars_ak80_8_kv60" for m in lib["motors"]) and any(m["kind"] == "stepper" for m in lib["motors"]) and lib["gearboxes"]
    p = app.action("actuator_preset", {"motor": "cubemars_ak80_8_kv60"})
    assert p["armature"] > 0 and p["friction"] == 0.75 and "damping" in p["estimated"]
    assert app.action("actuator_preset", {"motor": "pololu_nema17_42x38_2267", "gearbox": "planetary_10"})["ratio"] == 10
    with pytest.raises(ValueError):
        app.action("actuator_preset", {"motor": "nope"})
    out = app.action("actuator_save", {"damping": [0.0] * 6, "friction": [p["friction"]] * 6})
    assert out["keys"] == ["damping", "friction"]
    after = WorldApp(load(str(tmp_path / "ur5e_reach.yaml")), None, bus=Bus(), log=lambda *a: None).cur.actuator_state()
    assert after["joints"][0]["friction"] == pytest.approx(0.75) and after["joints"][0]["damping"] == 0.0
    assert "actPresetBar" in (STATIC / "tasks.js").read_text(encoding="utf-8")
    assert after["joints"][0]["friction_static"] is None and after["joints"][0]["stick"] == pytest.approx(0.75)   # none given: as the dynamic one
    app.action("actuator_save", {"friction_static": [1.0] * 6})
    after = WorldApp(load(str(tmp_path / "ur5e_reach.yaml")), None, bus=Bus(), log=lambda *a: None).cur.actuator_state()
    assert after["joints"][5]["friction_static"] == pytest.approx(1.0) and after["joints"][5]["friction"] == pytest.approx(0.75)


def test_the_actuator_library_card_keeps_the_users_motors_in_the_workspace_and_the_drive_card_follows_the_drives_values(tmp_path):
    """actuator_library_save / _entry / _delete write the workspace's actuators/library.yaml, and the list and presets then include them; the page has the
    library card; the Drive architecture card reads the Drives card's unsaved values."""
    pytest.importorskip("pinocchio")
    from worldstudio.app import WorldApp
    from worldstudio.web import STATIC

    app = WorldApp(load(str(EXAMPLE)), None, bus=Bus(), log=lambda *a: None)
    user = app._sketch_lib_dir().parent / "actuators" / "library.yaml"
    had = user.exists()
    try:
        r = app.action("actuator_library_save", {"id": "zz_test_motor", "entry": {"name": "ZZ test", "kind": "qdd", "ratio": 6, "peak_torque": 9, "rotor_inertia": 2e-5}})
        assert r["id"] == "zz_test_motor"
        lib = app.action("actuator_library", {})
        assert any(m["id"] == "zz_test_motor" and m["origin"] == "user" for m in lib["motors"]) and any(m["id"] == "damiao_dm_j8009_2ec" for m in lib["motors"])
        assert app.action("actuator_preset", {"motor": "zz_test_motor"})["armature"] == pytest.approx(2e-5 * 36)
        assert app.action("actuator_library_entry", {"id": "zz_test_motor"})["entry"]["peak_torque"] == 9
        with pytest.raises(ValueError):
            app.action("actuator_library_save", {"id": "bad", "entry": {"name": "x", "kind": "qdd"}})
        app.action("actuator_library_delete", {"id": "zz_test_motor"})
        assert not any(m["id"] == "zz_test_motor" for m in app.action("actuator_library", {})["motors"])
    finally:
        if not had and user.exists():
            user.unlink()
            try:
                user.parent.rmdir()
            except OSError:
                pass
    page = (STATIC / "index.html").read_text(encoding="utf-8")
    assert 'id="al-card"' in page and "/static/actlib.js" in page and "daEff" in (STATIC / "drivearch.js").read_text(encoding="utf-8")


def test_a_drive_mass_swap_reloads_the_model_the_sweep_follows_it_and_runs_are_kept_in_the_report_folder(tmp_path):
    """actuator_save with drive_mass / urdf_drive_mass writes the file and hot-reloads this view's model (a heavier drive on a joint raises the arm's mass
    and the tip's apparent mass); drive_arch / drive_sweep take the masses as what-ifs without saving; study_save / _list / _load / _delete keep runs."""
    import shutil

    pytest.importorskip("pinocchio")
    from worldstudio.app import WorldApp

    ex = EXAMPLE.parent
    for f in ("ur5e_reach.yaml", "ur5e_actuator.yaml"):
        shutil.copy(ex / f, tmp_path / f)
    shutil.copytree(ex / "ur5e", tmp_path / "ur5e")
    cfg = load(str(tmp_path / "ur5e_reach.yaml"))
    cfg.runner.actuator_file.write_text("name: t\nkind: pd_dc_motor\nkp: [300, 300, 300, 100, 100, 100]\nkd: [30, 30, 30, 10, 10, 10]\narmature: 0.01\ndamping: 0.05\nfriction: 0.05\n")
    app = WorldApp(load(str(tmp_path / "ur5e_reach.yaml")), None, bus=Bus(), log=lambda *a: None)
    app._sketch_lib_dir = lambda: tmp_path / "sketches"   # the runs go to tmp_path/reports, not the working folder
    mass = lambda: sum(i.mass for i in app.cur.kin.model.inertias)  # noqa: E731
    m0 = mass()
    base = app.action("drive_arch", {"u": "z"})["mass"]["total"]
    heavy = [0.4, 0.4, 0.4, 0.4, 0.4, 0.4]
    wi = app.action("drive_arch", {"u": "z", "drive_mass": [1.4] * 6, "urdf_drive_mass": heavy})   # a what-if: nothing saved
    assert wi["mass"]["total"] > base and mass() == pytest.approx(m0)
    out = app.action("actuator_save", {"drive_mass": [1.4] * 6, "urdf_drive_mass": heavy})
    assert out["reloaded"] is True and out["model"] and mass() == pytest.approx(m0 + 6.0, rel=1e-6)
    assert app.cur.actuator_state()["drive_mass"] == [1.4] * 6 and app.cur.cfg.robot.source_urdf is not None
    again = load(str(tmp_path / "ur5e_reach.yaml"))           # the file alone gives the same model to anything that starts later
    assert again.robot.urdf == app.cur.cfg.robot.urdf
    bd = app.action("drive_backdrive", {"n": 300, "samples": 100, "friction": [0.5] * 3 + [3.0] * 3})
    assert bd["force"]["easiest"]["value"] > 0 and bd["moment"]["easiest"]["joint"] and set(bd["planes"]) == {"xz", "xy", "yz"} and bd["poses"]["n"] >= 50 and bd["poses"]["force"]["hardest"]["n"] > 0
    dd = app.action("drive_backdrive", {"n": 200, "friction": [0.5] * 6, "ratio": [8] * 3 + [50] * 3, "efficiency": [0.9] * 6, "rotor_drag": 0.02, "detect": {"noise": 0.01}, "speed": 0.5, "samples": 60})
    assert dd["detect"]["force"]["easiest"]["value"] > 0 and dd["impact"]["max"] > 0 and dd["poses"]["detect"]["force"]["easiest"]["n"] > 0
    rs = app.action("drive_ratio_sweep", {"motor": "cubemars_ak80_8_kv60", "ratios": [8, 50], "joints": [3, 4, 5], "samples": 30, "accel": 2, "rated": [150] * 6, "peak": [300] * 6})
    a, b = rs["rows"]
    assert b["armature"] > a["armature"] * 20 and b["breakaway_torque"] > a["breakaway_torque"] and b["dyn_rated"]["median"] <= a["dyn_rated"]["median"] + 1e-9
    sw = app.action("drive_sweep", {"samples": 100, "dirs": ["x", "z"], "forces": [5, 50], "rated": [150] * 6, "peak": [300] * 6, "friction": [0.5] * 6})
    assert sw["poses"] >= 50 and len(sw["summary"]) == 2 and sw["summary"][0]["f_break"]["n"] > 0 and sw["levels"] and len(sw["ranges"]) == 6
    assert sw["summary"][0]["cap_rated"]["median"] > 0
    r = app.action("study_save", {"name": "All QDD 1", "run": {"note": "n", "head": {"tip_mass": 1.2}}, "markdown": "# x"})
    assert r["id"] == "all_qdd_1" and Path(r["file"]).is_file() and Path(r["file"]).with_suffix(".md").is_file()
    assert [x["id"] for x in app.action("study_list", {})["runs"]] == ["all_qdd_1"]
    assert app.action("study_load", {"id": "all_qdd_1"})["run"]["head"]["tip_mass"] == 1.2
    app.action("study_delete", {"id": "all_qdd_1"})
    assert app.action("study_list", {})["runs"] == []
    with pytest.raises(ValueError):
        app.action("study_load", {"id": "all_qdd_1"})
    shutil.rmtree(app._study_dir().parent, ignore_errors=True)
    from worldstudio.web import STATIC

    page = (STATIC / "index.html").read_text(encoding="utf-8")
    assert 'id="hs-card"' in page and "/static/hybrid.js" in page and (STATIC / "hybrid.js").is_file() and "drive_mass" in (STATIC / "tasks.js").read_text(encoding="utf-8")


def test_the_drives_limits_are_saved_to_the_actuator_file_and_any_motor_takes_a_gearbox(tmp_path):
    """actuator_save with motor_peak / motor_rated / ratio / current / efficiency writes them (and the joint limits that follow), replaces the one-rating
    form, refuses numbers the actuator cannot read; a library motor takes a gearbox whose reduction multiplies its own."""
    import shutil

    pytest.importorskip("pinocchio")
    from worldstudio.app import WorldApp

    ex = EXAMPLE.parent
    for f in ("ur5e_reach.yaml", "ur5e_actuator.yaml"):
        shutil.copy(ex / f, tmp_path / f)
    shutil.copytree(ex / "ur5e", tmp_path / "ur5e")
    cfg = load(str(tmp_path / "ur5e_reach.yaml"))
    path = cfg.runner.actuator_file
    path.write_text("name: t\nkind: pd_dc_motor\nkp: [300, 300, 300, 100, 100, 100]\nkd: [30, 30, 30, 10, 10, 10]\narmature: 0.01\nmotor_torque: 2.0\nratio: 10\ncurrent: 1.0\n")
    app = WorldApp(load(str(tmp_path / "ur5e_reach.yaml")), None, bus=Bus(), log=lambda *a: None)
    out = app.action("actuator_save", {"motor_peak": [4.0] * 3 + [2.0] * 3, "motor_rated": [2.0] * 3 + [1.0] * 3, "ratio": [9.0] * 3 + [50.0] * 3, "current": [1.0] * 6, "efficiency": [0.9] * 3 + [0.7] * 3})
    assert {"motor_peak", "motor_rated", "ratio", "effort_limit", "rated_torque"} <= set(out["keys"]) and out["reloaded"] is True
    txt = path.read_text()
    assert "motor_torque" not in txt
    js = app.cur.actuator_state()["joints"]
    assert js[0]["effort_limit"] == pytest.approx(4.0 * 9 * 0.9) and js[5]["rated_torque"] == pytest.approx(1.0 * 50 * 0.7) and js[3]["ratio"] == 50
    before = path.read_text()
    with pytest.raises(ValueError):
        app.action("actuator_save", {"motor_peak": [4.0] * 6, "ratio": [-1.0] * 6})
    with pytest.raises(ValueError):
        app.action("actuator_save", {"motor_peak": [4.0] * 6})
    assert path.read_text() == before
    p = app.action("actuator_preset", {"motor": "cubemars_ak80_8_kv60", "gearbox": "planetary_5"})
    q = app.action("actuator_preset", {"motor": "cubemars_ak80_8_kv60"})
    assert p["ratio"] == pytest.approx(q["ratio"] * 5) and p["peak_torque"] == pytest.approx(q["peak_torque"] * 5 * 0.95, rel=0.1) and p["armature"] > q["armature"] * 20


def test_the_benchmark_keeps_a_report_per_design(tmp_path, monkeypatch):
    """bench_*: the designs are the workspace's robot configs (and the one shown); a design's report is reports/benchmark/<config>.jsonl,
    read back, relabelled and cut by batch; a config outside the workspace is refused."""
    import json

    from worldstudio.app import WorldApp

    cfg = load(EXAMPLE)
    app = WorldApp(cfg, None, bus=Bus(), log=lambda *a: None)
    monkeypatch.setattr(app, "_sketch_lib_dir", lambda: tmp_path / "sketches")
    (tmp_path / "arm").mkdir()
    other = tmp_path / "arm" / "arm_b.yaml"
    other.write_text("robot:\n  name: b\ncontroller:\n  kind: task\n")
    (tmp_path / "arm" / "project.yaml").write_text("robot:\ncontroller:\n")   # not a design
    got = app.action("bench_list", {})
    names = [d["name"] for d in got["designs"]]
    assert names[0] == "ur5e_reach" and got["designs"][0]["current"] and "arm_b" in names and "project" not in names
    rep = tmp_path / "reports" / "benchmark" / "arm_b.jsonl"
    rep.parent.mkdir(parents=True)
    rep.write_text("".join(json.dumps({"bench": b, "batch": k, "label": "", "time": f"2026-01-0{i}", "metrics": {}}) + "\n"
                           for i, (b, k) in enumerate([("ik", "one"), ("tracking", "one"), ("ik", "two")], 1)))
    assert len(app.action("bench_load", {"config": str(other)})["runs"]) == 3
    app.action("bench_label", {"config": str(other), "batch": "two", "label": "stiffer"})
    assert app.action("bench_delete", {"config": str(other), "batch": "one"})["removed"] == 2
    left = app.action("bench_load", {"config": str(other)})["runs"]
    assert [(r["batch"], r["label"]) for r in left] == [("two", "stiffer")]
    with pytest.raises(ValueError, match="not a robot config of the workspace"):
        app.action("bench_load", {"config": str(tmp_path.parent / "elsewhere.yaml")})
    with pytest.raises(ValueError, match="no bench"):
        app.action("bench_run", {"bench": "nope"})
    mods = got["modules"]                                                     # the co-design metrics: a bench each, with the job's values it uses
    assert list(mods) == [b for b in got["benches"] if b.startswith("cd_")] == ["cd_load", "cd_stop", "cd_speed", "cd_touch", "cd_price"]
    assert all(set(m["job"]) <= set(got["job"]) for m in mods.values()) and "speed" not in mods["cd_load"]["job"]
    assert got["job"]["load"] == 2.0 and set(got["job_limits"]) < set(got["job"])
    with pytest.raises(ValueError, match="job load"):                        # a wrong job is said at once
        app.action("bench_run", {"bench": "cd_load", "config": str(other), "job": {"load": -1}})
    with pytest.raises(ValueError, match="sampling poses"):
        app.action("bench_run", {"bench": "cd_load", "config": str(other), "sampling": {"poses": 1}})
    assert got["sims"] == ["sim_load", "sim_stop", "sim_speed", "sim_touch"] and set(got["sampling"]) == {"poses", "grid", "sim_poses", "r_min", "r_max", "z_min", "z_max", "tilt_min", "tilt_max"}
    with pytest.raises(ValueError, match="no simulation"):
        app.action("bench_movie", {"bench": "cd_load", "config": str(other)})
    # a simulated pose in the 3D view: the design's arm and the force on its tool; no q: away
    name, k = app.cur.name, len(app.cur.cfg.robot.joints)
    app.action("bench_ghost", {"config": got["designs"][0]["config"], "q": [0.1] * k, "tool": [0.3, 0, 0.3], "force": [0, 0, -20], "label": "2 kg: 20 N"})
    assert app.scene._ghosts[(name, "bench")]["urdf"].show_visual and len(app.scene._arrows[(name, "bench")]) == 2
    app.action("bench_ghost", {})
    assert not app.scene._ghosts[(name, "bench")]["urdf"].show_visual and (name, "bench") not in app.scene._arrows


def test_the_charts_library_is_the_python_packages():
    from worldstudio.web import STATIC, plotly_js

    f = plotly_js()
    assert f is not None and f.name == "plotly.min.js" and f.stat().st_size > 1e6 and not list(STATIC.rglob("plotly*"))
    assert "/static/vendor/plotly.min.js" in (STATIC / "codesign.js").read_text(encoding="utf-8")
    assert "bmKeep(body, () => body.replaceChildren(" in (STATIC / "benchmark.js").read_text(encoding="utf-8")   # a click must not move the page


def test_linkage_arm_verifies_and_per_joint_studies_refuse_it():
    """examples/linkage_arm: coupled motors and a spring. Verify counts them (motor torques); a study of one motor a joint says no."""
    from robotnode.mechanism import per_joint_only, why_not_per_joint
    from robotnode.project import apply, load_project
    from worldstudio.verify import verify

    folder = Path(__file__).resolve().parents[2] / "examples/linkage_arm"
    proj = load_project(folder / "project.yaml")
    c = apply(load(folder / "linkage_arm.yaml"), proj, proj.robots[0])
    rep = verify(c)
    assert rep.errors == 0 and rep.warnings == 0
    assert any("closed loop rod_pin" in f.message for f in rep.findings)
    assert any("the motor of elbow_joint: 3.1 of 20" in f.message for f in rep.findings)
    with pytest.raises(ValueError, match="one motor a joint"):
        per_joint_only(c.robot.urdf, c.robot.joints)
    assert "coupled motors" in why_not_per_joint(c.robot.urdf, c.robot.joints)   # the page shows it in the studies' cards
    u = _cfg()
    assert why_not_per_joint(u.robot.urdf, u.robot.joints) is None
    per_joint_only(u.robot.urdf, u.robot.joints)   # a plain arm passes


def test_rebot_balancer_verifies_and_the_studies_count_its_spring():
    """examples/rebot_balancer: the shoulder holds less than the plain arm; the drive study's equations agree with MuJoCo with the spring in both."""
    from robotnode import drive_verify
    from robotnode.control.kinematics import Kinematics
    from robotnode.mechanism import why_not_per_joint
    from worldstudio.scene import COIL, coil
    from worldstudio.verify import verify

    ex = Path(__file__).resolve().parents[2] / "examples"
    c, p = load(ex / "rebot_balancer/rebot_balancer.yaml"), load(ex / "rebot_b601_rs/rebot_b601_rs.yaml")
    rep = verify(c)
    assert rep.errors == 0 and any("balancer shoulder" in f.message for f in rep.findings)
    assert why_not_per_joint(c.robot.urdf, c.robot.joints) is None
    q, z = np.array([0.0, 2.2, 1.6, 0.4, 0.0, 0.0]), np.zeros(6)
    g, g0 = (Kinematics(x.robot.urdf, x.robot.joints, x.robot.tip).inverse_dynamics(q, z, z)[1] for x in (c, p))
    assert abs(g) < 0.3 * abs(g0)
    m, d, dof, adr = drive_verify.mujoco_arm(c.robot.urdf, c.robot.joints, None)
    import mujoco

    d.qpos[adr] = q
    mujoco.mj_forward(m, d)
    assert abs((d.qfrc_bias - d.qfrc_spring)[dof][1] - g) < 1e-3
    a, b = np.zeros(3), np.array([0.0, 0.0, 0.1])
    P = coil(a, b)
    assert P.shape == (COIL, 2, 3) and np.allclose(P[0, 0], a) and np.allclose(P[-1, 1], b, atol=1e-6)


def test_motor_torque_rings(world_app, monkeypatch):
    """A ring at every joint: the RMS torque of the last half second over the motor's rated torque; the model's holding torque with no runner;
    a runner that stops: not known."""
    from worldstudio.scene import RING, RING_COLORS, load_level, ring

    app, robot = world_app
    rv, n = app.cur, 6
    assert [load_level(x) for x in (None, 0.2, 0.7, 1.0, 1.01)] == ["idle", "ok", "mid", "mid", "bad"]
    P, C = ring(0.5, 0.1)
    assert P.shape == (RING, 2, 3) and tuple(C[0, 0]) == RING_COLORS["mid"] and tuple(C[RING // 2, 0]) != RING_COLORS["mid"]
    app.step()   # no state yet
    q, z, lim = np.asarray(app.cfg.robot.initial, float), np.zeros(n), rv.budget()
    assert lim.shape == (n,) and np.all(lim > 0)
    np.testing.assert_allclose(rv.load, np.abs(rv.kin.inverse_dynamics(rv.q_sliders, z, z)) / lim, atol=1e-9)
    share = np.array([0.1, -0.6, 1.5, 0.0, 0.2, -0.3])
    for k in range(5):
        robot.publish(1.0 + 0.01 * k, q, z, share * lim)
    app.live.poll()
    app._loads_at = 0.0
    app.step()
    np.testing.assert_allclose(rv.load, np.abs(share), atol=1e-6)
    rings = app.scene.robots[rv.name]["rings"]
    assert [g["label"].text for g in rings] == ["J1 10%", "J2 60%", "J3 150%", "J4 0%", "J5 20%", "J6 30%"]
    assert np.all(rings[2]["h"].colors == RING_COLORS["bad"]) and rings[2]["label"].visible and not rings[3]["label"].visible
    assert rv.live_state()["motor_load"][2] == pytest.approx(1.5)
    app.action("display", {"torque": False})
    assert not rings[0]["h"].visible and rings[0]["label"].visible   # the rings, the names and the numbers: each its own switch
    app.action("display", {"names": False})
    assert [g["label"].text for g in rings][:3] == ["10%", "60%", "150%"] and not rings[3]["label"].visible
    app.action("display", {"budget": False})
    assert not any(g["label"].visible for g in rings)
    app.action("display", {"names": True})
    assert [g["label"].text for g in rings] == [f"J{i + 1}" for i in range(n)] and all(g["label"].visible for g in rings)
    app.action("display", {"torque": True, "budget": True})
    assert rings[0]["h"].visible and rings[1]["label"].text == "J2 60%"
    rv.load_at = (time.monotonic() - 3.0, rv.load_at[1])   # nothing new for 3 s
    app._loads_at = 0.0
    app.step()
    assert rv.load is None and rings[0]["label"].text == "J1"


def test_mirror_sends_one_robots_commands_to_the_other():
    """mirror.py: targets, tasks, pushes and stops of either arm go to both; a robot that cannot follow is refused or named; off: alone again.
    The balancer's label: the pull and the torque it gives the shoulder."""
    pytest.importorskip("viser")
    from worldstudio.app import WorldApp
    from worldstudio.live import Live

    ex = Path(__file__).resolve().parents[2] / "examples"
    bus = Bus()
    cs = [load(ex / "rebot_balancer/rebot_balancer.yaml"), load(ex / "rebot_b601_rs/rebot_b601_rs.yaml"), load(str(TELEOP[0]))]
    a, b, other = (c.robot.name for c in cs)
    app = WorldApp(cs[0], live=Live(cs[0], bus=bus), bus=bus, log=lambda *x: None, extras=[(c, Live(c, bus=bus)) for c in cs[1:]])
    try:
        q = np.array([0.0, 2.2, 1.6, 0.4, 0.0, 0.0])
        arms = {c.robot.name: RobotSide(c, bus) for c in cs}
        for n in arms:
            app.robots[n].live.poll()
        for n in (a, b):
            arms[n].publish(1.0, q, np.zeros(6), np.zeros(6))
            app.robots[n].live.poll()
        app.step()
        tr, tk = app.teleop.robots, app.tasks.robots
        kinds = lambda n: [(x["kind"], x["params"]) for x in tk[n].requested.values()]  # noqa: E731

        app.action("teleop_target", {"pos": [0.3, 0.0, 0.4], "rpy": [0, 1.2, 0]})   # off: alone
        assert tr[a].target is not None and tr[b].target is None and app.mirror.event() is None
        assert app.action("mirror", {"robot": a, "to": [b]})["group"] == [a, b]
        app.action("teleop_jog", {"axis": "z", "step": 0.02})   # the target, not the step: the other had none
        np.testing.assert_allclose(tr[b].target["pos"], tr[a].target["pos"])
        np.testing.assert_allclose(tr[b].target["rpy"], tr[a].target["rpy"])
        assert tr[b].sent >= 1 and [k for k, _ in kinds(b)] == ["teleop"]
        app.action("teleop_joint_jog", {"joint": "joint2", "step": 0.1})
        np.testing.assert_allclose(tr[b].joint_goal, tr[a].joint_goal)
        assert tr[b].target is None and tr[other].joint_goal is None

        push = {"link": "gripper_end", "force": [0, 0, -10.0], "torque": [0, 0, 0], "frame": "world", "duration": 1.0}
        tid = app.action("tasks_start", {"robot": b, "kind": "disturb", "params": push})["id"]   # from the other one: both ways
        assert ("disturb", push) in kinds(a) and ("disturb", push) in kinds(b)
        stopped = []
        for n in (a, b):
            tk[n].stop = lambda i, n=n: stopped.append((n, i))
        app.action("tasks_stop", {"robot": b, "id": tid})
        aid = next(i for i, x in tk[a].requested.items() if x["kind"] == "disturb")
        assert stopped == [(b, tid), (a, aid)]
        app.action("tasks_start", {"robot": a, "kind": "home", "params": {}})
        assert dict(kinds(b))["home"]["q"] == app.mirror._home(a)
        app.action("tasks_start", {"robot": a, "kind": "record", "params": {}})
        assert "record" not in dict(kinds(b)) and not kinds(other)

        app.tasks.robots[b].tables["controller"] = {7: {"id": 7, "kind": "replay", "state": "running", "exclusive": True, "node": "controller"}}
        tk[a].requested.clear()
        tk[b].requested.clear()
        app.action("teleop_target", {"pos": [0.3, 0.0, 0.4]})   # b replays: it does not follow, a goes on
        assert "replay" in app.mirror.errors[b] and "did not follow" in app.message and tr[a].target is not None

        ev = app.monitor.event(app.mirror.group)   # the charts: the other's states beside the robot shown, each once
        assert ev["robot"] == a and list(ev["others"]) == [b] and len(ev["others"][b]) == 1 and len(ev["others"][b][0]) == 19
        assert app.monitor.event(app.mirror.group)["others"][b] == [] and app.monitor.event()["others"] == {}
        ev = app.mirror.event()["robots"]
        assert ev[a]["target"]["pos"] == [0.3, 0.0, 0.4] and set(ev[b]) >= {"tool", "target", "planned"}
        assert ev[a]["springs"][0]["pull"] > 100 and ev[a]["springs"][0]["joint"] == 1 and not ev[b]["springs"]
        z = np.zeros(6)
        gain = abs(app.robots[b].kin.inverse_dynamics(q, z, z)[1] - app.robots[a].kin.inverse_dynamics(q, z, z)[1])
        assert abs(ev[a]["springs"][0]["tau"]) == pytest.approx(gain, abs=0.2)   # (the post's own mass is on the turning base: nothing at the shoulder)
        label = app.scene.robots[a]["pulls"][0][0]
        assert label.text.startswith(f"spring {ev[a]['springs'][0]['pull']:.0f} N") and label.text.endswith("on J2")
        app.action("mirror", {"robot": a, "to": []})
        app.action("tasks_start", {"robot": a, "kind": "hold", "params": {}})
        assert "hold" not in dict(kinds(b))
        app.action("estop", {})
        with pytest.raises(RuntimeError, match="E-stop"):
            app.action("mirror_match", {"robot": a})
    finally:
        app.stop()


def test_a_page_finds_its_own_3d_view_again():
    """A page lets the 3D view go in the background and comes back to its own camera: the view's id in the path reaches viser as a header, and
    names that page's camera among the open ones."""
    from types import SimpleNamespace as NS

    from worldstudio.scene import Scene
    from worldstudio.web import STATIC, split_view

    assert split_view("/~ab12/") == ("/", "ab12") and split_view("/~ab12") == ("/", "ab12") and split_view("/~ab12?x=1") == ("/?x=1", "ab12")
    assert split_view("/assets/a.js") == ("/assets/a.js", None) and split_view("/~a%0d%0aX: y/") == ("/~a%0d%0aX: y/", None)
    cam = lambda x: NS(camera=NS(position=(x, 0.0, 1.0), look_at=(0.0, 0.0, 0.0), up_direction=(0.0, 0.0, 1.0)))  # noqa: E731
    conn = lambda v: NS(request=NS(headers={"X-Studio-View": v} if v else {}))  # noqa: E731
    server = NS(get_clients=lambda: {1: cam(1.0), 2: cam(2.0), 3: NS()}, _websock_server=NS(_live_connections={1: conn(None), 2: conn("ab12"), 3: conn("new")}))
    of = lambda v: Scene.camera_of(NS(server=server), v)  # noqa: E731
    assert of("ab12") == {"position": [2.0, 0.0, 1.0], "look_at": [0.0, 0.0, 0.0], "up_direction": [0.0, 0.0, 1.0]}
    assert of("gone") is None and of("new") is None
    js = (STATIC / "app.js").read_text(encoding="utf-8")
    assert js.count("new EventSource(") == 1 and 'addEventListener("freeze", livePause)' in js


def test_mirror_goes_to_several_robots_and_turns_the_signs_of_joints_that_turn_the_other_way():
    """Three arms: rebot_b601_dm's URDF turns every joint the other way, so the same angles would fold it onto itself; its signs are turned, an
    angle out of its range is refused and named while the third goes on, and clearing the path clears every robot's."""
    pytest.importorskip("viser")
    from worldstudio.app import WorldApp
    from worldstudio.live import Live

    ex = Path(__file__).resolve().parents[2] / "examples"
    bus = Bus()
    cs = [load(ex / f"{n}/{n}.yaml") for n in ("rebot_balancer", "rebot_b601_rs", "rebot_b601_dm")]
    a, b, dm = (c.robot.name for c in cs)
    app = WorldApp(cs[0], live=Live(cs[0], bus=bus), bus=bus, log=lambda *x: None, extras=[(c, Live(c, bus=bus)) for c in cs[1:]])
    try:
        q = np.array([0.3, 1.8, 1.4, 0.4, 0.2, 0.5])
        arms = {c.robot.name: RobotSide(c, bus) for c in cs}
        for n in arms:
            app.robots[n].live.poll()
        for n in arms:
            arms[n].publish(1.0, q if n != dm else -q, np.zeros(6), np.zeros(6))
            app.robots[n].live.poll()
        app.step()
        tr, tk, m = app.teleop.robots, app.tasks.robots, app.mirror
        assert app.action("mirror", {"robot": a, "to": [b, dm]})["group"] == [a, b, dm]
        assert m.signs(a, b).tolist() == [1] * 6 and m.signs(a, dm).tolist() == [-1] * 6
        np.testing.assert_allclose(tr[dm].kin().tip_pose(m.joints(a, dm, q))[0], tr[a].kin().tip_pose(q)[0], atol=0.05)   # (the links differ a little)
        app.action("teleop_target", {"pos": [0.3, 0.0, 0.4], "rpy": [0, 1.2, 0]})
        for n in (b, dm):
            np.testing.assert_allclose(tr[n].target["pos"], tr[a].target["pos"])
        app.action("teleop_joint_jog", {"joint": "joint2", "step": 0.1})
        np.testing.assert_allclose(tr[b].joint_goal, tr[a].joint_goal)
        np.testing.assert_allclose(tr[dm].joint_goal, -tr[a].joint_goal)
        home = lambda n: [x["params"]["q"] for x in tk[n].requested.values() if x["kind"] == "home"][-1]  # noqa: E731
        app.action("tasks_start", {"robot": a, "kind": "home", "params": {"q": q.tolist()}})
        np.testing.assert_allclose(home(b), q)
        np.testing.assert_allclose(home(dm), -q)
        assert not m.errors
        far = [0.0, 1.0, 1.0, -1.57, 0.0, 0.0]
        tr[dm].upper = tr[dm].upper.copy()
        tr[dm].upper[3] = 1.0
        app.action("tasks_start", {"robot": a, "kind": "home", "params": {"q": far}})   # joint4 would have to go to 1.57
        np.testing.assert_allclose(home(b), far)
        np.testing.assert_allclose(home(dm), -q)
        assert "joint4 cannot go to 1.57" in m.errors[dm] and b not in m.errors

        tk[dm].tables["runner"] = {9: {"id": 9, "kind": "collision", "state": "running", "exclusive": False, "node": "runner", "message": "holding: x"}}
        ev = m.event()["robots"]
        assert ev[dm]["stuck"] == "holding: x" and ev[b]["stuck"] is None and ev[dm]["signs"] == [-1] * 6
        for n in (a, dm):
            tr[n].trail.append(np.zeros(3))
        app.action("teleop_clear", {})
        assert not tr[a].trail and not tr[dm].trail
    finally:
        app.stop()


def test_springs_are_shown_and_changed(tmp_path):
    """The Drives card's springs: their numbers now, saved into the URDF (a copy's), and every view following; the coil's colour and its two
    arrows; a refused number leaves the file as it was. The singular warning's levels."""
    import shutil

    pytest.importorskip("viser")
    from worldstudio.app import SINGULAR, WorldApp
    from worldstudio.scene import PULL_COLORS, pull_arrows, pull_color

    ex = Path(__file__).resolve().parents[2] / "examples"
    shutil.copytree(ex / "rebot_b601_rs", tmp_path / "rebot_b601_rs", ignore=shutil.ignore_patterns("recordings", "reports"))
    shutil.copytree(ex / "rebot_balancer", tmp_path / "rebot_balancer")
    app = WorldApp(load(tmp_path / "rebot_balancer/rebot_balancer.yaml"), log=lambda *x: None)
    try:
        rv, urdf = app.cur, tmp_path / "rebot_balancer/model/rebot_balancer.urdf"
        rv.q_sliders = np.array([0.0, 2.2, 1.6, 0.4, 0.0, 0.0])
        app.step()
        s = rv.live_state()["springs"]
        x = s["rows"][0]
        assert (round(x["pull"], 1), round(x["tau"], 2), x["joint"]) == (166.6, -9.61, 1) and s["file"] == urdf.name
        assert x["lever"] * x["pull"] == pytest.approx(x["tau"]) and s["hold"][1] == pytest.approx(-1.88, abs=0.01)
        plain = s["hold"][1] + x["tau"]
        assert "singular" in rv.live_state() and rv.singular() is None

        old = urdf.read_bytes()
        with pytest.raises(ValueError):
            app.action("spring_save", {"springs": [{"name": "shoulder", "k": -1, "s0": 0}]})
        assert urdf.read_bytes() == old
        out = app.action("spring_save", {"springs": [{"name": "shoulder", "k": 1000.0, "s0": 0.02}]})
        assert out["robots"] == [rv.name] and app.scene.robots[rv.name]["kin"] is rv.kin
        s = rv.live_state()["springs"]
        y = s["rows"][0]
        assert y["pull"] == pytest.approx(1000 * (x["length"] - 0.02)) and s["hold"][1] + y["tau"] == pytest.approx(plain, abs=1e-3)   # the arm's own weight is as it was

        # the mount points: tried (drawn and counted, the file as it was), dropped, then saved
        old, r = urdf.read_bytes(), app.scene.robots[rv.name]
        spec = dict(rv.kin.mech.balancers[0])
        pb = [spec["pb"][0] - 0.05, spec["pb"][1], spec["pb"][2]]
        app.action("spring_try", {"springs": [{"name": "shoulder", "pb": pb}]})
        z = rv.live_state()["springs"]["rows"][0]
        assert z["pb"] == spec["pb"] and z["try"]["pb"] == pb and z["try"]["length"] > z["length"] and urdf.read_bytes() == old
        app.scene.show_robot(rv.name, rv.q_pose)
        end = np.array(r["coils"][0].points[-1][1])
        assert np.linalg.norm(end - rv.spring_kin.balancers(rv.q_pose)[0][1]) < 1e-6 and r["pulls"][0][0].text.startswith("new spring")
        assert np.linalg.norm(end - rv.kin.balancers(rv.q_pose)[0][1]) == pytest.approx(0.05, abs=1e-6)
        for bad in ({"pa": [0, 0]}, {"pa": [0, 0, float("nan")]}, {"k": 0}, {"name": "elbow"}):
            with pytest.raises(ValueError):
                app.action("spring_try", {"springs": [{"name": "shoulder", **bad}]})
        app.action("spring_try", {"springs": []})
        assert rv.live_state()["springs"]["rows"][0]["try"] is None and r["kin"] is rv.kin
        app.action("spring_try", {"springs": [{"name": "shoulder", "pb": pb}]})
        app.action("spring_save", {"springs": [{"name": "shoulder", "k": spec["k"], "s0": spec["s0"], "pa": spec["pa"], "pb": pb}]})
        w = rv.live_state()["springs"]["rows"][0]
        assert w["try"] is None and w["pb"] == pytest.approx(pb) and w["length"] == pytest.approx(z["try"]["length"]) and w["lever"] == pytest.approx(z["try"]["lever"])

        assert [pull_color(v) for v in (0, 0.5, 1, 2)] == [*PULL_COLORS, PULL_COLORS[2]]
        P = pull_arrows([0, 0, 0], [0.1, 0, 0], 100.0)
        np.testing.assert_allclose(P[0], [[-0.05, 0, 0], [0, 0, 0]], atol=1e-7)   # each ends at the spring's end and points inward
        np.testing.assert_allclose(P[3], [[0.15, 0, 0], [0.1, 0, 0]], atol=1e-7)
        app.action("display", {"torque": False})
        assert not app.scene.robots[rv.name]["arrows"][0].visible

        class Kin:
            speed = 0.0
            def singularity(self, q):
                return {"speed": self.speed, "turn": True, "axis": np.array([0, 0, 1.0]), "joints": [3, 5]}
        kin, rv.kin = rv.kin, Kin()
        seen = []
        for v in (1, SINGULAR[0] * 0.95, SINGULAR[0] * 1.05, SINGULAR[0] * 0.95, SINGULAR[1] * 1.05, SINGULAR[1] * 0.95, 1):   # it leaves a level later than it came
            rv.kin.speed = v
            seen.append((rv.singular() or {}).get("level"))
        rv.kin = kin
        assert seen == [None, None, "near", "near", "at", "at", None]
    finally:
        app.stop()


def test_planned_path_goes_with_the_state_shown():
    """The tool less its planned path is the drives' error: the command of the state's time, not the newest message."""
    from types import SimpleNamespace

    from worldstudio.teleop import _cmd_at

    q = [np.full(2, float(i)) for i in range(4)]
    live = lambda ts, tc: SimpleNamespace(states=[(1, ts, q[0], q[0], q[0])], cmds=[(i, t, q[i], q[0], q[0]) for i, t in enumerate(tc)])
    assert _cmd_at(live(1.05, [1.00, 1.05, 1.10]))[0] == 1.0  # a command that came ahead of its state waits
    assert _cmd_at(live(1.20, [1.00, 1.05, 1.10])) is None  # the commands are late: no point rather than a wrong one
    assert _cmd_at(live(99.0, [1.00, 1.05, 1.10]))[0] == 2.0  # another clock: the newest


def test_robots_are_added_to_a_project_and_taken_out(tmp_path):
    """Layout's robot tiles (robots.py): a robot put on what stands under the click, the project written and opened again; a second one of the
    same kind with its own name and data link topics; refusals that leave the file as it was."""
    pytest.importorskip("viser")
    import shutil

    from robotnode.config import load
    from robotnode.project import load_project
    from worldstudio.studio import Studio

    ex = Path(__file__).resolve().parents[2] / "examples"
    w = tmp_path / "w"
    for n in ("robots", "rebot_b601_rs"):
        shutil.copytree(ex / n, w / n, ignore=shutil.ignore_patterns("recordings", "reports", "*.npz"))
    (w / "cell").mkdir()
    pf = w / "cell/project.yaml"
    pf.write_text("project:\n  name: cell   # kept\nrobots: []\nworld:\n  ground: true\n  objects:\n"
                  "    - {name: bench, shape: box, size: [1, 1, 0.04], pos: [0, 0, 0.3], color: [0.5, 0.5, 0.5]}\n")
    studio = Studio([w], log=lambda *a: None, no_link=True, run_nodes=False)
    studio.web = type("W", (), {"app": None})()
    studio.web.app = studio.start(pf)
    act = lambda action, **kw: studio.app.action(action, kw)  # noqa: E731
    try:
        lib = {r["file"]: r for r in act("workspace_robots")["robots"]}
        assert {"rebot_b601_rs/rebot_b601_rs.yaml", "robots/crx10ia_teleop.yaml"} <= set(lib) and "robots/ur5e_reach.yaml" not in lib
        arm, crx = lib["rebot_b601_rs/rebot_b601_rs.yaml"]["config"], lib["robots/crx10ia_teleop.yaml"]["config"]
        act("layout_tool", mode="robot", asset="rebot_b601_rs")
        act("layout_point", x=0.1, y=0.2, snap="free", radius=0)
        t = act("layout_point", x=0.2, y=0.2, snap="free", radius=0)["tool"]
        assert t["mode"] == "robot" and t["points"] == [[0.2, 0.2]]   # another click moves the place
        one = act("workspace_robot_add", config=arm, pos=t["points"][0])
        assert one["name"] == "rebot_b601_rs" and one["base_pos"][:2] == [0.2, 0.2] and one["base_pos"][2] == pytest.approx(0.325, abs=2e-3)
        assert studio.web.app is studio.app and studio.app.selected == "rebot_b601_rs" and "# kept" in pf.read_text()
        crx_at = act("workspace_robot_add", config=crx, pos=[2, 0])["base_pos"]
        assert crx_at[2] == pytest.approx(-0.745, abs=2e-3)   # on the floor by its base, 0.75 m above its URDF's origin
        two = act("workspace_robot_add", config=arm, pos=[-0.3, 0])
        assert two["name"] == "rebot_b601_rs_2" and [r["name"] for r in studio.app.state()["robots"]] == ["rebot_b601_rs", "crx10ia", "rebot_b601_rs_2"]
        a, b = load(arm), load(w / "cell/rebot_b601_rs_2.yaml")
        assert b.robot.urdf == a.robot.urdf and b.runner.actuator_file == a.runner.actuator_file and list(b.controller.kp) == list(a.controller.kp)
        assert b.link.command == "rebot_b601_rs_2_command" and not {b.link.state, b.link.target, b.link.tasks} & {a.link.state, a.link.target, a.link.tasks}
        text = pf.read_text()
        for bad, why in ((dict(config=arm, pos=[0.25, 0.2]), "stands there"), (dict(config=str(w / "x.yaml"), pos=[1, 1]), "not a robot")):
            with pytest.raises(ValueError, match=why):
                act("workspace_robot_add", **bad)
        with pytest.raises(ValueError, match="no robot nobody"):
            act("workspace_robot_remove", name="nobody")
        opened, studio.open = studio.open, lambda p: (_ for _ in ()).throw(RuntimeError("does not open"))
        with pytest.raises(RuntimeError):
            act("workspace_robot_add", config=arm, pos=[3, 3])
        studio.open = opened
        assert pf.read_text() == text and not (w / "cell/rebot_b601_rs_3.yaml").exists() and len(studio.app.project.robots) == 3
        act("workspace_robot_remove", name="rebot_b601_rs")
        assert [Path(r.config).stem for r in load_project(pf).robots] == ["crx10ia_teleop", "rebot_b601_rs_2"]
    finally:
        studio.close()


def test_every_part_has_an_icon_and_the_charts_float():
    from robotnode.assets.library import CATALOG
    from worldstudio.web import STATIC

    icons = (STATIC / "icons.js").read_text(encoding="utf-8")
    assert not [n for n in (*CATALOG, "robot") if f"\n  {n}: " not in icons] and "/static/icons.js" in (STATIC / "index.html").read_text(encoding="utf-8")
    assert ".dock { position: absolute" in (STATIC / "app.css").read_text(encoding="utf-8")


def test_a_push_and_a_load_on_the_running_robot():
    """pushlive: the arm goes to the pose, stands still below the smallest push, gives way above it, is held again; a load the same, the drives on; refusals; E-stop."""
    pytest.importorskip("mujoco")
    from robotnode.control import ControllerNode
    from robotnode.runner import Runner, make_robot
    from worldstudio import pushlive
    from worldstudio.app import WorldApp
    from worldstudio.live import Live

    f = (EXAMPLE.parents[1] / "rebot_balancer/rebot_balancer.yaml").resolve()
    cfg, bus = load(str(f)), Bus()
    cfg.controller.record_dir, cfg.runner.speed, cfg.runner.collision.check = "", 0.0, "none"
    app = WorldApp(cfg, live=Live(cfg, bus=bus), bus=bus, log=lambda *a: None)
    app._sketch_lib_dir = lambda: f.parents[1] / "sketches"
    clock = [0.0]
    was, pushlive.time = pushlive.time, type("T", (), {"monotonic": staticmethod(lambda: clock[0])})
    q = [0.3, 1.9, 1.5, 0.5, 0.2, 0.0]
    try:
        with pytest.raises(RuntimeError, match="no state"):
            app.action("push_live_go", {"config": str(f), "q": q, "which": "easy"})
        run, node = Runner(cfg, make_robot(cfg, lambda *a: None), bus=bus, log=lambda *a: None), ControllerNode(cfg, bus=bus, log=lambda *a: None)

        def go(T):
            for _ in range(int(round(T / 0.05))):
                run.run(duration=0.05, poll=node.poll)
                clock[0] += 0.05
                app.live.poll()
                app.step()
        go(0.5)
        for bad, say in (({"which": "sideways", "q": q[:3]}, "every joint"), ({"kind": "pull"}, "push or load"), ({"force": -1}, "force"), ({"then": "jump"}, "grow or hold")):
            with pytest.raises(ValueError, match=say):
                app.action("push_live_go", {"config": str(f), "q": q, "which": "easy", **bad})
        for kind in ("push", "load"):
            feel = app.action("bench_pose", {"config": str(f), "q": q, "which": "easy", "kind": kind})["feel"]
            assert feel["need_n"] > 0 and len(feel["arm"]) == 8 and len(feel["q"]) == 6
            ask = {"config": str(f), "q": q, "which": "easy", "kind": kind}
            app.action("push_live_go", {**ask, "then": "hold", "force": 0.9 * feel["need_n"]})
            assert app.pushlive.state()["phase"] == "moving" or kind == "load"
            for _ in range(60):
                go(0.25)
                if app.pushlive.state()["phase"] == "pushing":
                    break
            go(3.0)
            s = app.pushlive.state()
            assert s["phase"] == "pushing" and s["moved_n"] is None and s["force_n"] == pytest.approx(0.9 * feel["need_n"], rel=1e-3) and s["tool_mm"] < 1
            app.action("push_live_go", {**ask, "then": "grow"})
            go(5.0)
            s = app.pushlive.state()
            assert s["phase"] == "released" and s["moved_joint"] == feel["joint"] and 1.0 < s["moved_n"] / feel["need_n"] < 1.15, s
        app.action("push_live_go", {**ask, "then": "hold", "force": 1.0})
        app.action("estop", {})
        go(0.1)
        assert app.pushlive.state()["phase"] == "failed"
        app.action("push_live_clear", {})
        assert app.pushlive.state() is None
    finally:
        pushlive.time = was
        app.stop()


def test_the_maps_have_the_buttons_that_try_a_pose():
    from worldstudio.web import STATIC

    js = (STATIC / "codesign.js").read_text(encoding="utf-8")
    assert all(x in js for x in ("Push until it moves", "Load it until it sinks", "Move the robot here", "push_live_stop", "function cdLive(")) and "cdLive(ev.push_live)" in (STATIC / "app.js").read_text(encoding="utf-8")
    assert "friction_static" in (STATIC / "tasks.js").read_text(encoding="utf-8")


def test_runner_backend_chosen_in_the_nodes_list(tmp_path):
    """A runner's simulator: its config's (sculta_arm: steel), switched by the project's nodes: backend (the nodes' list writes it),
    never to the real motors from there; the plan's command and Python follow it."""
    import shutil

    from robotnode.project import load_project
    from worldstudio import nodes as nd

    src = Path(worldstudio.__file__).resolve().parents[3] / "examples" / "sculta_arm"
    shutil.copytree(src, tmp_path / "sculta_arm", ignore=shutil.ignore_patterns("cad"))
    pf = tmp_path / "sculta_arm" / "project.yaml"
    run = next(x for x in nd.plan(load_project(pf)) if x["name"] == "runner sculta_arm")
    assert run["backend"] == "steel" and "--backend" not in run["argv"] and run["python"] == "sim"
    n = nd.Nodes(log=lambda *a: None)
    n.load(load_project(pf))
    with pytest.raises(ValueError, match="mujoco, isaac, steel"):
        n.set_backend("runner sculta_arm", "hardware")
    with pytest.raises(ValueError, match="not a runner"):
        n.set_backend("controller sculta_arm", "mujoco")
    assert n.set_backend("runner sculta_arm", "mujoco") == {"name": "runner sculta_arm", "backend": "mujoco", "restarted": False}
    p2 = load_project(pf)                                    # kept in the file
    assert p2.nodes["runner sculta_arm"]["backend"] == "mujoco"
    run = next(x for x in nd.plan(p2) if x["name"] == "runner sculta_arm")
    assert run["backend"] == "mujoco" and run["argv"][run["argv"].index("--backend") + 1] == "mujoco"
    st = n.state()
    assert next(x for x in st["nodes"] if x["name"] == "runner sculta_arm")["backend"] == "mujoco"
    assert [b["name"] for b in st["backends"]] == ["mujoco", "isaac", "steel"]
    pf.write_text(pf.read_text().replace("backend: mujoco", "backend: bullet"))
    with pytest.raises(ValueError, match="backend: mujoco, isaac or steel"):
        load_project(pf)


def test_stop_all_cancels_the_controller_waiting_for_a_switched_runner(tmp_path, monkeypatch):
    """A runner switched to another simulator starts its controller again after a delay: "Stop all" in between cancels that start."""
    import shutil

    from robotnode.project import load_project
    from worldstudio import nodes as nd

    src = Path(worldstudio.__file__).resolve().parents[3] / "examples" / "sculta_arm"
    shutil.copytree(src, tmp_path / "sculta_arm", ignore=shutil.ignore_patterns("cad"))
    started = []

    def start(self):
        started.append(self.name)
        self.up = True

    monkeypatch.setattr(nd.Node, "start", start)
    monkeypatch.setattr(nd.Node, "stop", lambda self: setattr(self, "up", False))
    monkeypatch.setattr(nd.Node, "running", property(lambda self: getattr(self, "up", False)))
    monkeypatch.setattr(nd, "CONTROLLER_DELAY", 0.4)
    for stop in (False, True):
        n = nd.Nodes(log=lambda *a: None)
        n.load(load_project(tmp_path / "sculta_arm" / "project.yaml"))
        for x in n.nodes:
            x.up = True
        started.clear()
        assert n.set_backend("runner sculta_arm", "mujoco")["restarted"] and started == ["runner sculta_arm"]
        if stop:
            n.stop()
        time.sleep(0.9)
        assert ("controller sculta_arm" in started) is not stop
        assert any(x.running for x in n.nodes) is not stop


def test_the_estop_does_not_wait_and_nothing_gets_round_it(two_robots):
    """The E-stop while a long action holds the app: latched at once (it waited for the action to end); then a drag of the teleop frame in
    the 3D view, which comes past the page's actions, starts nothing."""
    import threading

    from worldstudio.web import UNLOCKED

    app, *_ = two_robots
    held, go = threading.Event(), threading.Event()

    def busy():
        with app.lock:
            held.set()
            go.wait(10)

    threading.Thread(target=busy, daemon=True).start()
    assert held.wait(5)
    t0 = time.monotonic()
    try:
        app.action("estop", {})
        took = time.monotonic() - t0
    finally:
        go.set()
    assert app.estop and took < 1.0 and {"estop", "estop_reset"} <= UNLOCKED
    name, seen = next(iter(app.robots)), []
    app._teleop_dragged(lambda *a: seen.append(a), name, (0.4, 0.1, 0.5), (1.0, 0.0, 0.0, 0.0))
    assert not seen and "E-stop" in app.message
    with pytest.raises(RuntimeError, match="E-stop"):
        app._tasks_action("start", {"robot": name, "kind": "teleop", "params": {}})
    app.action("estop_reset", {})
    app._tasks_action("start", {"robot": name, "kind": "teleop", "params": {}})


def test_another_sites_page_and_a_proxys_requests_are_told_apart(world_app):
    import urllib.error
    import urllib.request

    from worldstudio.web import FORWARDED, WorldWeb

    app, _ = world_app
    web = WorldWeb(app, port=0)
    web.start()

    def get(headers):
        try:
            with urllib.request.urlopen(urllib.request.Request(web.url + "/api/state", headers=headers), timeout=5) as r:
                return r.status
        except urllib.error.HTTPError as e:
            return e.code

    try:
        assert get({}) == 200 and get({"Sec-Fetch-Site": "same-origin"}) == 200
        assert get({"Sec-Fetch-Site": "cross-site"}) == 403
        assert get({"Via": "1.1 proxy"}) != 200   # through a proxy: not this machine's own browser
        assert {"Via", "X-Forwarded-Host"} <= set(FORWARDED)
    finally:
        web.stop()


def test_blocks_inside_blocks_have_an_end(tmp_path, monkeypatch):
    """A small DXF whose blocks place blocks, ten at a time, ten deep: refused in words, not until the memory is full."""
    ezdxf = pytest.importorskip("ezdxf")
    from worldstudio.cad import dxf

    monkeypatch.setattr(dxf, "MAX_PIECES", 20_000)
    doc = ezdxf.new()
    b = doc.blocks.new("B0")
    b.add_line((0, 0), (1, 0))
    for k in range(1, 9):
        n = doc.blocks.new(f"B{k}")
        for i in range(10):
            n.add_blockref(f"B{k - 1}", (i, k))
    doc.modelspace().add_blockref("B8", (0, 0))
    f = tmp_path / "bomb.dxf"
    doc.saveas(f)
    dxf._CACHE.clear()
    with pytest.raises(ValueError, match="million pieces"):
        dxf.read(f, units="m")


def test_a_name_from_a_urdf_cannot_write_settings_into_the_config():
    import yaml

    from worldstudio.solidcraft import _scalar

    for name in ("joint_1", "a: b", "x\nrunner: {kind: hardware}", "yes", "1.5", "[a", "#c", "null", "關節"):
        assert yaml.safe_load(f"joints: [{_scalar(name)}]\ntip: {_scalar(name)}") == {"joints": [name], "tip": name}


def test_an_asset_made_of_files_is_listed_placed_drawn_and_checked(tmp_path, monkeypatch):
    """A folder in the library (model-crafter's Export Asset): in the studio's list, one click places it, its meshes are drawn, a
    robot stands on it when it is a work table, and the check sees the shapes that collide."""
    pytest.importorskip("viser")
    trimesh = pytest.importorskip("trimesh")
    from robotnode.assets import library
    from robotnode.model import RobotModel
    from worldstudio.app import WorldApp
    from worldstudio.robots import surface
    from worldstudio.verify import WorldShapes

    d = tmp_path / "bench"
    (d / "meshes").mkdir(parents=True)
    trimesh.creation.box(bounds=[[-.6, -.4, 0], [.6, .4, .75]]).export(d / "meshes/seen.stl")
    trimesh.creation.box(bounds=[[.3, -.1, .75], [.5, .1, .85]]).export(d / "meshes/hull.stl")
    (d / "bench.urdf").write_text("""<robot name="bench"><link name="base_link">
      <visual><geometry><mesh filename="meshes/seen.stl"/></geometry></visual>
      <collision><origin xyz="0 0 0.725"/><geometry><box size="1.2 0.8 0.05"/></geometry></collision>
      <collision><geometry><mesh filename="meshes/hull.stl"/></geometry></collision></link></robot>""")
    (d / "asset.yaml").write_text("kind: work_table\ncategory: equipment\ndescription: a bench\nurdf: bench.urdf\n")
    monkeypatch.setattr(library, "LIBRARY", tmp_path)
    cfg = _cfg()
    app = WorldApp(cfg, None, bus=Bus(), log=lambda *a: None)
    try:
        e = next(x for x in app.state()["world"]["library"] if x["name"] == "bench")
        assert e["kind"] == "work_table" and e["params"] == {} and e["category"] == "equipment"
        app.action("layout_tool", {"mode": "place", "asset": "bench"})
        app.layout.point({"point": [3.0, 1.0], "snap": "grid", "raw": [3.0, 1.0], "radius": 0.05})
        a = app.world.assets[-1]
        assert a.name == "bench_1" and a.asset == "bench" and np.allclose(a.pos[:2], [3, 1]) and "bench_1" in app.scene.asset_nodes
        assert surface(app.world, (3.5, 1.3)) == pytest.approx(.75) and surface(app.world, (3.8, 1.0)) == 0
        with pytest.raises(ValueError):
            app.action("asset_update", {"name": "bench_1", "fields": {"params": {"length": 2}}})
        (d / "bad.urdf").write_text('<robot name="b"><link name="l"><visual><geometry><mesh filename="no.stl"/></geometry></visual></link></robot>')
        with pytest.raises(ValueError, match="no.stl"):
            app.action("asset_add", {"asset": str(d / "bad.urdf")})
        assert [(x.name, x.params) for x in app.world.assets][-1] == ("bench_1", {})   # (what was refused is not in the world)
        cfg.world = app.world
        items = [i for i in WorldShapes(cfg, RobotModel.load(cfg.robot.urdf, "all")).items if i[0] == "bench_1"]
        assert len(items) == 2
        app.action("asset_remove", {"name": "bench_1"})
    finally:
        app.stop()


def test_a_machine_of_files_is_drawn_moving_and_told_to_the_page(tmp_path):
    """An asset whose URDF has a driven joint and a surface: the page knows it moves; the line's scene names its moving parts, a mesh
    drawn from the asset's own file and put where the line says, its still copy hidden meanwhile."""
    pytest.importorskip("viser")
    pytest.importorskip("mujoco")
    trimesh = pytest.importorskip("trimesh")
    from robotnode.flow.line import _plain, build, compact_scene, expand_scene
    from worldstudio.app import WorldApp

    trimesh.creation.box(bounds=[[-.3, -.01, 0], [.3, .01, .2]]).export(tmp_path / "plate.stl")
    (tmp_path / "gate.urdf").write_text("""<robot name="gate"><link name="base_link">
      <collision><origin xyz="0 0 0.7"/><geometry><box size="1 0.6 0.1"/></geometry></collision></link>
      <link name="plate"><visual><geometry><mesh filename="plate.stl"/></geometry></visual>
      <collision><origin xyz="0 0 0.1"/><geometry><box size="0.6 0.02 0.2"/></geometry></collision></link>
      <joint name="slide" type="prismatic"><parent link="base_link"/><child link="plate"/><origin xyz="0 -0.3 0.76"/><axis xyz="0 1 0"/>
      <limit lower="0" upper="0.5" velocity="1" effort="300"/></joint></robot>""")
    (tmp_path / "asset.yaml").write_text("""kind: gate
surfaces: [{link: base_link, velocity: [0.4, 0, 0]}]
actuators: [{name: push, joint: slide, positions: {home: 0.0, across: 0.5}}]
sensors: [{name: eye, kind: ir_sensor, beams: [[[-0.4, -0.4, 0.8], [-0.4, 0.4, 0.8]]]}]
""")
    app = WorldApp(_cfg(), None, bus=Bus(), log=lambda *a: None)
    try:
        app.action("asset_add", {"asset": str(tmp_path / "gate.urdf"), "name": "g", "pos": [3, 1, 0]})
        app.action("asset_add", {"asset": "ir_sensor", "name": "g_other", "pos": [5, 1, 0]})   # (a sensor of its own, not the gate's)
        a = next(x for x in app.state()["world"]["assets"] if x["name"] == "g")
        assert a["machine"] is True and [s["name"] for s in a["sensors"]] == ["g_eye"]
        assert all(x["machine"] is None for x in app.state()["world"]["assets"] if x["name"] != "g")
        scene = expand_scene(_plain(compact_scene(build(app.world)[3])))
        mesh = next(p for p in scene["moving"] if p["type"] == "mesh")
        app.scene.set_line_scene(scene)
        still = app.scene.group_nodes["g"]
        assert mesh["name"] in app.scene.line_nodes and still and not any(h.visible for h in still)
        app.scene.set_line_bodies({mesh["name"]: (True, (3.0, 1.2, 0.76), (1.0, 0.0, 0.0, 0.0))})
        assert np.allclose(app.scene.line_nodes[mesh["name"]].position, [3.0, 1.2, 0.76])
        app.scene.set_line_scene({"parcels": [], "moving": []})
        assert all(h.visible for h in app.scene.group_nodes["g"])
    finally:
        app.stop()
