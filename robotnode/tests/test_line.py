"""robotnode line (flow/line.py): the example cell's conveyors moving parcels: sources put them on, they ride the belt
past the sensors into the bin; the PLC program sorts every second one on the CRX's side; commands over the link."""

from pathlib import Path

import numpy as np
import pytest

EXAMPLES = Path(__file__).resolve().parents[2] / "examples"


@pytest.fixture
def line():
    pytest.importorskip("mujoco")
    from robotnode.flow.line import LineNode
    from robotnode.link import Bus
    from robotnode.project import load_project

    bus = Bus()
    node = LineNode(load_project(EXAMPLES / "two_arm_cell"), bus=bus, log=lambda *a: None)
    node.speed = 0.0
    try:
        yield node, bus
    finally:
        node.close()


@pytest.fixture
def sorting_line():
    """The example cell with the line's in-simulator program (cell_plc.py): the stand-in for the PLC that steers the sorter
    (the example itself leaves that to a real PLC on the fieldbus)."""
    pytest.importorskip("mujoco")
    from robotnode.flow.line import LineNode
    from robotnode.link import Bus
    from robotnode.project import load_project

    project = load_project(EXAMPLES / "two_arm_cell")
    project.line["controllers"] = ["cell_plc.py"]
    bus = Bus()
    node = LineNode(project, bus=bus, log=lambda *a: None)
    node.speed = 0.0
    try:
        yield node, bus
    finally:
        node.close()


def test_parcels_flow_and_are_sorted(sorting_line):
    from linkmsg import NodeState, Signals

    from robotnode.link import _reader

    node, bus = sorting_line
    bodies, sensors = _reader("line_bodies", Signals, bus), _reader("line_sensors", Signals, bus)
    state = _reader("line_state", NodeState, bus)
    node.run(40.0)
    u = node.flow.state()["units"]
    assert u["parcels_in"]["spawned"] >= 12 and u["bin_out"]["count"] >= 10  # through the curtain and the eye
    assert u["curtain"]["edges"] >= 10 and u["eye_1"]["edges"] >= 10
    assert u["bin_side"]["count"] >= 2 and u["bin_crx"]["count"] >= 3  # the PLC steers every second one off
    assert u["sorter"]["notes"]["sorted"] >= 3
    from robotnode.flow.line import body_names, expand_scene

    f = bodies.latest()
    names = body_names(f.layout.meta)  # channels <k>.x ...: k a body's index in these
    assert f.layout.names[:2] == ["0.on", "0.x"] and names[0] == "parcels_in/parcel0"
    assert any(n.startswith("sorter/wheel") for n in names) and len(names) * 7 < len(f.layout.names) + len(names)
    s = sensors.latest()
    assert {"eye_1.blocked", "eye_1.distance", "curtain.count", "curtain.b15"} <= set(s.layout.names)
    st = state.latest().layout.meta["state"]
    scene = expand_scene(st["scene"])  # (compact on the wire)
    assert scene["parcels"][0]["name"] == "parcels_in/parcel0" and scene["parcels"][0]["size"]
    assert [p["name"] for p in scene["parcels"]] == [p["name"] for p in node.scene["parcels"]]
    assert st["controllers"][0]["running"]
    p = st["perf"]  # the loop's pace (robotnode/perf.py)
    assert p["speed"] == 0 and p["actual"] > 1 and p["steps_s"] > 0 and 0 < p["budget"] < 1
    assert set(p["parts_ms"]) == {"traction", "physics", "scan", "publish"} and p["parcels"] >= 1


def test_line_commands(line):
    """A command (TaskRequest "command") and a reset, as the studio's Line tab sends them."""
    from linkmsg import TaskRequest

    from robotnode.link import _writer
    from robotnode.tasks import START

    node, bus = line
    w = _writer("line_request", TaskRequest, [], {"kind": "command", "params": {}}, bus)
    w.set_layout(meta={"kind": "command", "params": {"element": "infeed", "speed": 0.2}})
    w.write(t=0.0, task=1, action=START)
    w.set_layout(meta={"kind": "command", "params": {"element": "parcels_crx", "on": False}})
    w.write(t=0.0, task=2, action=START)
    node.run(3.0)
    u = node.flow.state()["units"]
    assert u["infeed"]["set"] == pytest.approx(0.2) and not u["parcels_crx"]["on"] and node.commands == 2
    w.set_layout(meta={"kind": "reset", "params": {}})
    w.write(t=0.0, task=3, action=START)
    node.run(0.01)
    assert node.d.time < 0.1


def test_speed_request_paces_the_line(line):
    """kind "speed": the real-time scale; the line then keeps it (actual ~ asked) and says so in its pace."""
    import time

    from linkmsg import TaskRequest

    from robotnode.link import _writer
    from robotnode.tasks import START

    node, bus = line
    w = _writer("line_request", TaskRequest, [], {"kind": "speed", "params": {}}, bus)
    w.set_layout(meta={"kind": "speed", "params": {"speed": 4.0}})
    w.write(t=0.0, task=1, action=START)
    node.run(0.02)  # the request taken
    assert node.speed == 4.0 and node.perf.speed == 4.0
    t0, s0 = time.monotonic(), node.d.time
    node.run(6.0)
    assert (node.d.time - s0) / (time.monotonic() - t0) == pytest.approx(4.0, rel=0.1)
    assert node.perf.snapshot["speed"] == 4.0 and node.perf.snapshot["actual"] == pytest.approx(4.0, rel=0.1)
    with pytest.raises(ValueError):
        node.set_speed(-1)


def test_perf_numbers():
    from robotnode.perf import Perf, line

    p = Perf(dt=0.004, speed=2.0, window=0.0)
    assert p.add(0.0, 0, 0.0) is None  # the first call starts the window
    snap = p.add(0.4, 100, 0.1, {"physics": 0.05})
    assert snap["step_ms"] == pytest.approx(1.0) and snap["budget"] == pytest.approx(0.5)  # 1 ms of 2 (4 ms at x2)
    assert snap["max_speed"] == pytest.approx(4.0) and snap["parts_ms"] == {"physics": pytest.approx(0.5)}
    assert "budget 50%" in line(snap)


def test_long_line_holds_hundreds_of_parcels():
    """examples/long_line_plc: the loop fills; the compact wire formats stay under
    fastmq's 64 KB with its 300 parcels."""
    pytest.importorskip("mujoco")
    from robotnode.flow.line import LineNode
    from robotnode.link import Bus
    from robotnode.project import load_project

    node = LineNode(load_project(EXAMPLES / "long_line_plc"), bus=Bus(), log=lambda *a: None)
    node.speed = 0.0
    try:
        assert len(node.scene["parcels"]) == 300
        node.run(40.0)
        on = sum(1 for x in node.flow.parcels if x["active"])
        assert on >= 100 and node.flow.state()["units"]["eye_lap"]["edges"] >= 3  # (the first reach it after ~38 s)
        assert len(node.bodies_w.enc.layout_message()) < 40_000 and len(node.state_w.enc.layout_message()) < 40_000
        drives = node.flow.drives.state(node.d)  # each conveyor's drive: a placeholder joint turning at its belt's speed
        assert len(drives) == 8 and all(d["speed"] == pytest.approx(2.0, abs=1e-6) for d in drives.values())
        assert drives["south"]["travel"] == pytest.approx(2.0 * 40.0 - 1.0, abs=0.05)  # 1 s of 2 m/s^2 to 2 m/s
    finally:
        node.close()
