"""robotnode line (flow/line.py): the example cell's conveyors moving parcels: sources put them on, they ride the belt
past the sensors into the bin; the PLC program sorts every second one on the CRX's side; commands over the link."""

from pathlib import Path

import numpy as np
import pytest

EXAMPLES = Path(__file__).resolve().parents[1] / "examples"


@pytest.fixture
def line():
    pytest.importorskip("mujoco")
    from robotnode.flow.line import LineNode
    from robotnode.link import Bus
    from robotnode.project import load_project

    bus = Bus()
    node = LineNode(load_project(EXAMPLES / "two_arm_cell.yaml"), bus=bus, log=lambda *a: None)
    node.speed = 0.0
    try:
        yield node, bus
    finally:
        node.close()


def test_parcels_flow_and_are_sorted(line):
    from linkmsg import NodeState, Signals

    from robotnode.link import _reader

    node, bus = line
    bodies, sensors = _reader("line_bodies", Signals, bus), _reader("line_sensors", Signals, bus)
    state = _reader("line_state", NodeState, bus)
    node.run(40.0)
    u = node.flow.state()["units"]
    assert u["parcels_in"]["spawned"] >= 12 and u["bin_out"]["count"] >= 10  # through the curtain and the eye
    assert u["curtain"]["edges"] >= 10 and u["eye_1"]["edges"] >= 10
    assert u["bin_side"]["count"] >= 2 and u["bin_crx"]["count"] >= 3  # the PLC steers every second one off
    assert u["sorter"]["notes"]["sorted"] >= 3
    f = bodies.latest()
    names = list(f.layout.names)
    assert "parcels_in/parcel0.x" in names and any(n.startswith("sorter/wheel") for n in names)
    s = sensors.latest()
    assert {"eye_1.blocked", "eye_1.distance", "curtain.count", "curtain.b15"} <= set(s.layout.names)
    st = state.latest().layout.meta["state"]
    assert st["scene"]["parcels"][0]["size"] and st["controllers"][0]["running"]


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
