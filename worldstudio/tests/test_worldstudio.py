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


# ---- the page --------------------------------------------------------------------------------------------------------
def test_studio_shows_the_pose_followed():
    pytest.importorskip("viser")
    from worldstudio.live import Live
    from worldstudio.scene import FOLLOW, SLIDERS, Studio

    cfg, bus = _cfg(), Bus()
    robot = RobotSide(cfg, bus)
    live = Live(cfg, bus=bus)
    st = Studio(cfg, port=0, live=live, bus=bus, log=lambda *a: None)
    try:
        assert st.model.mass() == pytest.approx(21.70, abs=0.01)
        assert st.mode.value == FOLLOW
        q = np.asarray(cfg.robot.initial, float) + 0.1
        robot.publish(1.0, q, np.zeros(6), np.zeros(6))
        live.poll()
        st._panel_at = 0.0
        st.step()
        np.testing.assert_allclose(st.q_shown, q)
        np.testing.assert_allclose(st.sliders_q(), q, atol=1e-3)  # the sliders show the pose followed
        assert "ur5e_state" in st.link_md.content and "world:" in st.clear_md.content
        # sliders: the pose comes from them, not the link
        st.mode.value = SLIDERS
        st.sliders[0].value = 0.5
        robot.publish(1.1, q + 0.2, np.zeros(6), np.zeros(6))
        live.poll()
        st.step()
        assert st.q_shown[0] == pytest.approx(0.5) and st.q_shown[1] == pytest.approx(q[1], abs=1e-3)
    finally:
        st.close()


def test_studio_without_the_link():
    pytest.importorskip("viser")
    from worldstudio.scene import SLIDERS, Studio

    cfg = _cfg()
    st = Studio(cfg, port=0, live=None, log=lambda *a: None)
    try:
        assert st.mode.value == SLIDERS and st.drive.disabled
        st._panel_at = 0.0
        st.step()
        assert "no link" in st.link_md.content
        assert "world:" in st.clear_md.content and "tool tool0" in st.clear_md.content
    finally:
        st.close()
