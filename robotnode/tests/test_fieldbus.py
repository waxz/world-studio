"""The line's fieldbus (robotnode/fieldbus): the example cell's channel from its config and the line; the whole chain
(the line's inner controller -> fastmq -> the gateway -> TCP -> a PLC program -> back) holding parcels at eye_1; the
PLC's side generated (SIMATIC AX structured text) and the I/O map checked."""

import os
import socket
import threading
import time
from pathlib import Path

import pytest

EXAMPLES = Path(__file__).resolve().parents[1] / "examples"
CELL = EXAMPLES / "two_arm_cell" / "project.yaml"
CONFIG = EXAMPLES / "two_arm_cell" / "cell_fieldbus.yaml"


def test_channel_layouts_and_st():
    from robotnode.fieldbus import load, tcp
    from robotnode.fieldbus.codegen import GENERATORS
    from robotnode.fieldbus.devices import channel_of_project
    from robotnode.fieldbus.report import analyse

    project = load(CELL)
    assert {e.id for e in project.elements} >= {"infeed", "sorter", "eye_1", "curtain", "bin_out"}
    whole = channel_of_project(project)
    assert {d for d, _, _ in whole.inputs.devices} >= {"infeed", "eye_1", "curtain", "clock"}
    chans = {c.name: c for c in tcp.channels(CONFIG)}
    assert set(chans) == {"plc", "demo"} and chans["demo"].port == 5102  # demo: the belt demo's (demo_client.py)
    plc = chans["plc"]
    assert plc.port == 5101 and plc.inputs.size == 25 and plc.outputs.size == 17
    assert plc.inputs.field("eye_1/blocked").bit == 0 and plc.outputs.field("infeed/speed").byte == 1
    assert not [i for i in analyse(project, [plc])["issues"] if i[0] == "error"]
    st = GENERATORS["ax"].generate(plc, CONFIG.name, {"namespace": "", "max_payload": 4096})
    assert "NAMESPACE Fieldbus.plc" in st and "PhotoEyeIn : STRUCT" in st and "FUNCTION SerializeToBytes" in st
    assert f"{plc.inputs.fingerprint:08X}" in st
    tests = GENERATORS["ax_tests"].generate(plc, CONFIG.name, {"namespace": ""})
    assert "TEST_FIXTURE" in tests or "TestFixture" in tests or "{Test}" in tests


def _free_port() -> int:
    s = socket.socket()
    s.bind(("127.0.0.1", 0))
    port = s.getsockname()[1]
    s.close()
    return port


def test_long_line_fieldbus():
    """The long line's channel (line_fieldbus.yaml): every belt, the source, the lap eye and the chute, no findings;
    its PLC program loads (step, reset) and the project runs it on channel loop."""
    from robotnode.fieldbus import load, plc_mock, tcp
    from robotnode.fieldbus.report import analyse

    ll = EXAMPLES / "long_line"
    project = load(ll / "project.yaml")
    (loop,) = tcp.channels(ll / "line_fieldbus.yaml")
    assert loop.name == "loop" and loop.port == 5201
    assert {d for d, _, _ in loop.outputs.devices} == {"south", "curve_se", "east", "curve_ne", "north", "curve_nw",
                                                         "west", "curve_sw", "src_north", "clock"}
    assert not [i for i in analyse(project, [loop])["issues"] if i[0] == "error"]
    assert project.fieldbus() == {"config": "line_fieldbus.yaml", "plc": {"loop": "line_plc_tcp.py"}}
    mod = plc_mock.load_program(ll / "line_plc_tcp.py")
    assert callable(mod.step) and callable(mod.reset)


def test_editor_model_round_trip(tmp_path):
    """The Fieldbus tab's model (robotnode/fieldbus/editor.py): the example's config reads as a model, writes back to the
    same channels, a channel added is saved with its program in the project's line: fieldbus:, the rest of the
    project file as it was."""
    import shutil

    import yaml

    from robotnode.fieldbus import editor, load, tcp

    for f in ("project.yaml", "cell_fieldbus.yaml", "cell_plc_tcp.py"):
        shutil.copy(EXAMPLES / "two_arm_cell" / f, tmp_path / f)
    p = tmp_path / "project.yaml"
    p.write_text(p.read_text().replace("  - ../robots/ur5e_teleop.yaml", f"  - {EXAMPLES / 'robots' / 'ur5e_teleop.yaml'}")
                 .replace("config: ../robots/crx10ia_teleop.yaml", f"config: {EXAMPLES / 'robots' / 'crx10ia_teleop.yaml'}"))
    d = editor.load(load(p))
    assert d["file"] == "cell_fieldbus.yaml" and d["exists"] and d["error"] is None and d["wired"]
    assert {"eye_1", "infeed", "clock"} <= {x["id"] for x in d["devices"]} and "REAL" in d["types"]
    assert [c["name"] for c in d["model"]["channels"]] == ["plc", "demo"]
    ch = d["model"]["channels"][0]
    assert ch["name"] == "plc" and ch["port"] == 5101 and ch["program"] == "cell_plc_tcp.py"
    for old, new in zip(tcp.channels(CONFIG), editor.specs_of_model(d["model"]), strict=True):
        assert (new.inputs.fingerprint, new.outputs.fingerprint) == (old.inputs.fingerprint, old.outputs.fingerprint)
    before = p.read_text()
    assert editor.save(load(p), d["model"], "cell_fieldbus.yaml")["wired"] is False and p.read_text() == before
    d["model"]["channels"].append({"name": "eyes", "port": 5109, "node": 2, "watchdog": 0, "program": "eyes.py",
                                   "inputs": [{"dev": "eye", "from": "eye_1", "fields": [
                                       {"type": "BIT", "name": "blocked", "count": None, "src": "blocked"}]}],
                                   "outputs": []})
    out = editor.save(load(p), d["model"], "cell_fieldbus.yaml")
    assert out["wired"] and out["missing"] == ["eyes.py"]
    doc = yaml.safe_load(p.read_text())
    assert doc["line"]["fieldbus"] == {"config": "cell_fieldbus.yaml", "plc": {"plc": "cell_plc_tcp.py", "eyes": "eyes.py"}}
    assert doc["cell"] == yaml.safe_load(before)["cell"] and doc["line"]["controllers"] == ["cell_plc.py"]
    eyes = tcp.channel(tmp_path / "cell_fieldbus.yaml", "eyes")
    assert eyes.port == 5109 and [f.path for f in eyes.inputs.fields] == ["eye/blocked"] and eyes.sources == {"eye/blocked": "eye_1/blocked"}
    d["model"]["channels"][1]["port"] = 5101
    with pytest.raises(ValueError, match="port"):
        editor.specs_of_model(d["model"])
    with pytest.raises(PermissionError):
        editor.save(load(p), d["model"], "../x.yaml")


def test_the_whole_chain(tmp_path, monkeypatch):
    """robotnode line (its inner controller) and the gateway on fastmq, the PLC program on TCP: the belt held at eye_1
    a second a parcel, and the gateway's watchdog stopping the line when the PLC leaves."""
    pytest.importorskip("mujoco")
    pytest.importorskip("fastmq")
    from robotnode.fieldbus import gateway as gw
    from robotnode.fieldbus import load, plc_mock, tcp
    from robotnode.fieldbus.devices import project_speeds
    from robotnode.flow.line import LineNode
    from robotnode.link import Bus
    from robotnode.project import load_project

    monkeypatch.setenv("STUDIO_LINK_NS", f"fbtest{os.getpid()}")
    port, port2 = _free_port(), _free_port()
    cfg = tmp_path / "fb.yaml"
    cfg.write_text(CONFIG.read_text().replace("port: 5101", f"port: {port}").replace("port: 5102", f"port: {port2}"))
    project = load_project(CELL)
    project.line["fieldbus"] = {"config": str(cfg)}
    node = LineNode(project, bus=Bus(), log=lambda *a: None)
    node.speed = 1.0  # real time: the PLC answers within a scan or two, as a PLC beside a simulator
    specs = tcp.channels(cfg)
    g = gw.Gateway(specs, project_speeds(load(CELL)), verbose=False, line="line")
    threading.Thread(target=g.run, daemon=True).start()
    stats = {}
    plc = threading.Thread(target=lambda: stats.update(plc_mock.run(specs[0], "127.0.0.1", port, None,
                                                                    EXAMPLES / "two_arm_cell" / "cell_plc_tcp.py", 0.0, seconds=14.0,
                                                                    quiet=True)), daemon=True)
    from robotnode.fieldbus.demo_client import Demo

    demo = Demo(specs[1], speed=0.3, phase_s=1.5, hz=50.0, say=lambda *a: None)  # the belt demo on its own channel
    dt = threading.Thread(target=demo.run, daemon=True)
    try:
        node.run(2.0)  # the gateway there first
        plc.start()
        dt.start()
        node.run(5.0)
        r = g.report()  # both channels written, each with its own clock (its round trip)
        plc_ch, demo_ch = r["channels"]
        assert plc_ch["writer"] is not None and demo_ch["writer"] is not None and r["layout"]
        assert plc_ch["rtt_ms"]["n"] > 0 and demo_ch["rtt_ms"]["n"] > 0 and demo_ch["out_hz"] > 0
        assert demo.k >= 1 and demo.latency_ms is not None
        assert round(abs(node.flow.state()["units"]["crx_feed"]["set"]), 3) in (0.3, 0.6)  # the demo's set point reached the line
        demo.stop = True
        dt.join(3.0)
        node.run(9.0)
        u = node.flow.state()["units"]
        log = " ".join(x["text"] for c in node.flow.state()["controllers"] for x in c.get("log", []))
        assert "a PLC's outputs arrived" in log
        assert u["eye_1"]["edges"] >= 2 and u["bin_out"]["count"] >= 1
        assert g.stats["images_out"] > 1000 and g.stats["rejected"] == 0
        plc.join(5.0)
        node.run(2.0)  # the PLC gone: the watchdog stops what it commanded
        assert node.flow.state()["units"]["infeed"]["run"] is False and g.stats["watchdog"] >= 1
        # the gateway stopped and started again while the line runs (the studio's ■ ▶): the line goes on with it
        g.close()
        node.run(1.0)
        g = gw.Gateway(specs, project_speeds(load(CELL)), verbose=False, line="line")
        threading.Thread(target=g.run, daemon=True).start()
        node.run(2.0)
        errors = [x["text"] for c in node.flow.state()["controllers"] for x in c.get("log", []) if "error" in x["text"]]
        assert not errors and g.stats["images_in"] > 100
    finally:
        g.close()
        node.close()
        import fastmq

        from robotnode.fieldbus import link

        time.sleep(0.5)  # the gateway's thread ended (it holds its topics until then)
        for k in ("inputs", "outputs"):  # the test's topics, out of shared memory
            fastmq.unlink(link.topic("line", k))
