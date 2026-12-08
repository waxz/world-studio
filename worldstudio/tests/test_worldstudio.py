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
