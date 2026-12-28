"""The line's fieldbus (robotnode/fieldbus): the example cell's channel from its config and the line; the whole chain
(the line's inner controller -> fastmq -> the gateway -> TCP -> a PLC program -> back) holding parcels at eye_1; the
PLC's side generated (SIMATIC AX structured text) and the I/O map checked."""

import os
import socket
import threading
import time
from pathlib import Path

import pytest

EXAMPLES = Path(__file__).resolve().parents[2] / "examples"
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
    assert plc.port == 5101 and plc.inputs.size == 29 and plc.outputs.size == 101  # (the control panel's bits, the debug device's 21 fields: the PLC's cycle and ping)
    blocked, speed = plc.inputs.field("eye_1/blocked"), plc.outputs.field("infeed/speed")  # (a bit in the first bytes; a REAL after the DWORDs)
    assert blocked.type == "BIT" and blocked.byte == 0 and speed.type == "REAL" and speed.byte > 1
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

    ll = EXAMPLES / "long_line_plc"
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
    # the example as it ships: a real PLC on the fieldbus, no Python program (the channel's program is empty)
    assert editor.load(load(p))["model"]["channels"][0]["program"] == ""
    # the Python programs (the in-simulator controller, the PLC stand-in) are what a machine without a PLC adds: kept by the editor
    p.write_text(p.read_text().replace("# controllers:", "controllers:").replace("# plc: {plc", "plc: {plc"))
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
        assert 0 <= r["busy_pct"] < 100                                  # the gateway's own load
        io = plc_ch["io"]                                                # the newest images, decoded
        assert io["inputs"] and io["outputs"] and any(k.startswith("clock/") for k in io["inputs"])
        assert plc_ch["layout"]["inputs"]["bytes"] == specs[0].inputs.size and len(plc_ch["layout"]["outputs"]["fingerprint"]) == 8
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


def test_debug_device_is_the_plcs_own(tmp_path):
    """A `debug` device in a channel's outputs (the PLC's cycle time, counters, free fields): it packs into the image
    and the generated PLC code, the router gives it no counterpart in the simulation and no note, the checker does not
    call it an error, the editor keeps it, and the gateway reports what the PLC wrote."""
    import yaml

    from robotnode.fieldbus import editor, load, tcp
    from robotnode.fieldbus.codegen import GENERATORS
    from robotnode.fieldbus.devices import channel_of_project
    from robotnode.fieldbus.gateway import Gateway, Router
    from robotnode.fieldbus.report import analyse

    doc = yaml.safe_load(CONFIG.read_text())
    doc["channels"]["plc"]["outputs"]["debug"] = {"type": "Debug", "fields": ["DWORD cycle_us", "DWORD cycles", "REAL real0", "DWORD ping", "DWORD ping_rtt_us", "DWORD ping_seq"]}
    doc["channels"]["plc"]["inputs"]["debug"] = {"type": "Debug", "fields": ["DWORD pong"]}   # the gateway's echo of the ping
    specs = tcp.channels(doc)
    plc = specs[0]
    assert [f.path for f in plc.outputs.fields if f.device == "debug"] == ["debug/cycle_us", "debug/cycles", "debug/ping", "debug/ping_rtt_us", "debug/ping_seq", "debug/real0"]
    project = load(CELL)
    assert not [i for i in analyse(project, [plc])["issues"] if i[0] == "error"]
    st = GENERATORS["ax"].generate(plc, "fb.yaml", {"namespace": "", "max_payload": 4096})
    assert "cycle_us" in st and "real0" in st
    whole = channel_of_project(project)
    router = Router(specs)
    notes = router.set_layout({"inputs": whole.inputs.describe(), "outputs": whole.outputs.describe()})
    assert not [n for n in notes if "debug" in n]                         # no counterpart in the simulation: no note
    assert not [n for n in router.set_layout({"inputs": whole.inputs.describe(), "outputs": whole.outputs.describe()}) if "debug" in n]
    cat = {d["id"]: d for d in editor.catalog(project)["devices"]}
    assert cat["debug"]["kind"] == "Debug" and any(r[1] == "cycle_us" for r in cat["debug"]["outputs"]) and [r[1] for r in cat["debug"]["inputs"]] == ["pong"]
    assert "cycle_us" in editor.text_of_model(editor.model_of_doc(doc))   # the tab keeps it
    # what the PLC wrote shows in the gateway's report
    port = _free_port()
    doc["channels"]["plc"]["port"], doc["channels"]["demo"]["port"] = port, _free_port()
    g = Gateway(tcp.channels(doc), verbose=False, line="dbgtest")
    try:
        g.router.set_layout({"inputs": whole.inputs.describe(), "outputs": whole.outputs.describe()})
        out = g.router.layouts[0][1]
        values = {f.path: 0 for f in out.fields}
        values["debug/cycle_us"], values["debug/cycles"], values["debug/real0"] = 20900, 7, 1.5
        g._last_out[0] = out.pack_flat([values[f.path] for f in out.fields])
        io = g.report()["channels"][0]["io"]["outputs"]
        assert io["debug/cycle_us"] == 20900 and io["debug/cycles"] == 7 and io["debug/real0"] == 1.5
        # a client built for another layout: its LAYOUT_CHECK and the verdict are in the report (the card says why)
        ins, outs = g.router.layouts[0]
        old = tcp.check_layouts(ins, outs)[:8] + (outs.fingerprint ^ 0xFFFF).to_bytes(4, "little") + (outs.size - 8).to_bytes(4, "little")
        g._from_client(0, tcp.Frame(1, tcp.LAYOUT_CHECK, old, 77))
        ck = g.report()["channels"][0]["check"]
        assert ck["ok"] is False and ck["sent"]["outputs"] != ck["channel"]["outputs"] and ck["sent"]["inputs"] == ck["channel"]["inputs"]
        g._from_client(0, tcp.Frame(1, tcp.LAYOUT_CHECK, tcp.check_layouts(ins, outs), 77))
        assert g.report()["channels"][0]["check"]["ok"] is True
        # the round trip: an output names the newest image the client had; the images it skipped waited too
        import collections
        now = time.monotonic()
        g._sent_t[0] = collections.OrderedDict({100: now - 0.030, 200: now - 0.026, 300: now - 0.022, 400: now - 0.018})
        g.router.outputs = lambda c, p: b"x"                                    # (no simulation here: the output is not applied)
        g._sim_w = type("W", (), {"send_json": lambda self, i: None, "close": lambda self: None})()
        vals = {f.path: 0 for f in outs.fields}
        vals["clock/ack_ns"] = 300
        vals["debug/ping"] = 42
        g._from_client(0, tcp.Frame(g.router.specs[0].node, tcp.IO, outs.pack_flat([vals[f.path] for f in outs.fields]), 77))
        rep = g.report()["channels"][0]
        assert rep["rtt_ms"]["n"] == 3 and rep["rtt_ack_ms"]["n"] == 1          # 100, 200, 300 answered; 300 is the named one
        assert rep["rtt_ms"]["max"] > rep["rtt_ack_ms"]["max"] > 20             # the skipped ones waited longer
        assert list(g._sent_t[0]) == [400]                                      # the newer one still waits
        for seq, rtt_us in ((7, 12000), (7, 12000), (8, 30000), (9, 20000)):     # a measurement per new sequence number, not per image
            vals["debug/ping_seq"], vals["debug/ping_rtt_us"] = seq, rtt_us
            g._from_client(0, tcp.Frame(g.router.specs[0].node, tcp.IO, outs.pack_flat([vals[f.path] for f in outs.fields]), 77))
        rep = g.report()["channels"][0]
        ar = rep["arrive_ms"]                                                    # the spacing of the writer's images at the gateway
        assert ar["n"] == 4 and 0 <= ar["min"] <= ar["p50"] <= ar["p95"] <= ar["max"] < 1000 and 0 <= ar["short"] <= 1
        pm = rep["ping_ms"]
        assert pm["n"] == 3 and pm["min"] == 12.0 and pm["p50"] == 20.0 and pm["max"] == 30.0
        assert g._ping[0] == 42                                                  # the ping index the PLC wrote ...
        ins0 = g.router.layouts[0][0]
        img = g.router.inputs(whole.inputs.pack_flat([0] * len(whole.inputs.fields)), {0: {"debug/pong": g._ping[0]}})[0]
        assert ins0.read(img, "debug/pong") == 42                                # ... echoed in the next input image
        assert ins0.read(g.router.inputs(whole.inputs.pack_flat([0] * len(whole.inputs.fields)))[0], "debug/pong") == 0
        # echo_now: a ping is answered at once, in an extra image (the newest one, with the pong), not counted as an image
        sent = []
        real = g.servers[0]
        g.servers[0] = type("S", (), {"clients": {1: None}, "send": lambda self, img, t, c: sent.append(img),
                                      "__getattr__": lambda self, n: getattr(real, n)})()
        g._last_in[0] = ins0.pack_flat([0] * len(ins0.fields))
        g._from_client(0, tcp.Frame(g.router.specs[0].node, tcp.IO, outs.pack_flat([vals[f.path] for f in outs.fields]), 77))
        assert sent == [] and g.report()["channels"][0]["ping_ms"]["echo_now"] is False   # off by default
        g.echo_now = True
        vals["debug/ping"] = 43
        g._from_client(0, tcp.Frame(g.router.specs[0].node, tcp.IO, outs.pack_flat([vals[f.path] for f in outs.fields]), 77))
        assert len(sent) == 1 and ins0.read(sent[0], "debug/pong") == 43 and g.echoes == 1
        assert g.report()["channels"][0]["ping_ms"]["echo_now"] is True
        g.servers[0] = real
        # ack_frames: every accepted output image is answered with a 1-byte ACK frame to its sender (off by default)
        acks = []
        g.servers[0] = type("S", (), {"send_to": lambda self, conn, p, t, node=0, latest=True: acks.append((conn, p, t)) or True,
                                      "__getattr__": lambda self, n: getattr(real, n)})()
        g._from_client(0, tcp.Frame(g.router.specs[0].node, tcp.IO, outs.pack_flat([vals[f.path] for f in outs.fields]), 77))
        assert acks == [] and g.report()["channels"][0]["ack_frames"] == {"on": False, "sent": 0}
        g.ack_frames = True
        g._from_client(0, tcp.Frame(g.router.specs[0].node, tcp.IO, outs.pack_flat([vals[f.path] for f in outs.fields]), 77))
        assert acks == [(77, b"\x01", tcp.ACK)] and g.report()["channels"][0]["ack_frames"] == {"on": True, "sent": 1}
        g.servers[0] = real
        # a client that writes on without a LAYOUT_CHECK on its connection (its session outlived the gateway's) is dropped
        closed = []
        peer = type("P", (), {"close": lambda self: closed.append(1)})()
        g.servers[0] = type("S", (), {"peer": lambda self, c: peer if c == 99 else real.peer(c), "send_to": lambda *a, **k: True,
                                      "__getattr__": lambda self, n: getattr(real, n)})()
        for _ in range(101):
            g._from_client(0, tcp.Frame(g.router.specs[0].node, tcp.IO, outs.pack_flat([vals[f.path] for f in outs.fields]), 99))
        assert closed == [1] and g.report()["channels"][0]["refused"] >= 101
        g.servers[0] = real
    finally:
        g.close()


def test_debug_device_takes_any_field_and_type(tmp_path):
    """The debug device is the PLC's: any names and types (BIT, LREAL, a WORD array, ...), through the editor's model,
    the packed image, the generated PLC code, the checker and the gateway's decoded values."""
    import yaml

    from robotnode.fieldbus import editor, load, tcp
    from robotnode.fieldbus.codegen import GENERATORS
    from robotnode.fieldbus.devices import channel_of_project
    from robotnode.fieldbus.gateway import Gateway
    from robotnode.fieldbus.report import analyse

    fields = ["BIT busy", "LREAL load_avg", "WORD temps[3]", "DWORD cycle_us", "BYTE mode", "INT delta"]
    doc = yaml.safe_load(CONFIG.read_text())
    doc["channels"]["plc"]["outputs"]["debug"] = {"type": "Debug", "fields": fields}
    doc["channels"]["plc"]["inputs"]["debug"] = {"type": "Debug", "fields": ["DWORD pong", "LREAL gw_load", "WORD slots[2]"]}   # inputs too
    model = editor.model_of_doc(doc)
    dbg = next(d for d in model["channels"][0]["outputs"] if d["from"] == "debug")
    assert [(f["type"], f["name"], f["count"]) for f in dbg["fields"]] == [
        ("BIT", "busy", None), ("LREAL", "load_avg", None), ("WORD", "temps", 3), ("DWORD", "cycle_us", None), ("BYTE", "mode", None), ("INT", "delta", None)]
    again = yaml.safe_load(editor.text_of_model(model))
    assert again["channels"]["plc"]["outputs"]["debug"]["fields"] == fields   # the editor writes them back as they were
    specs = tcp.channels(again)
    project = load(CELL)
    assert not [i for i in analyse(project, specs)["issues"] if i[0] == "error"]
    st = GENERATORS["ax"].generate(specs[0], "fb.yaml", {"namespace": "", "max_payload": 4096})
    assert "temps : ARRAY[0..2] OF WORD" in st.replace("  ", " ") or "temps" in st
    whole = channel_of_project(project)
    doc2 = again
    doc2["channels"]["plc"]["port"], doc2["channels"]["demo"]["port"] = _free_port(), _free_port()
    g = Gateway(tcp.channels(doc2), verbose=False, line="dbgany")
    try:
        g.router.set_layout({"inputs": whole.inputs.describe(), "outputs": whole.outputs.describe()})
        out = g.router.layouts[0][1]
        want = {"debug/busy": True, "debug/load_avg": 0.375, "debug/temps[0]": 11, "debug/temps[1]": 22, "debug/temps[2]": 33,
                "debug/cycle_us": 10100, "debug/mode": 4, "debug/delta": -5}
        vals = [want.get(f.path, 0) for f in out.fields]
        g._last_out[0] = out.pack_flat(vals)
        io = g.report()["channels"][0]["io"]["outputs"]
        for k, v in want.items():
            assert io[k] == v, (k, io.get(k), v)
        ins0 = g.router.layouts[0][0]
        img = g.router.inputs(whole.inputs.pack_flat([0] * len(whole.inputs.fields)), {0: {"debug/pong": 9}})[0]
        assert ins0.read(img, "debug/pong") == 9 and ins0.read(img, "debug/gw_load") == 0 and ins0.read(img, "debug/slots[1]") == 0
    finally:
        g.close()


def _two_channels(ports=(5901, 5902), speed="REAL"):
    """A line of two devices, each written by its own channel: (the channels, the simulation's layout, its input image at a time)."""
    from robotnode.fieldbus import tcp
    from robotnode.fieldbus.tcp import Layout, Spec

    sin = Layout([("clock", "Clock", [Spec("LWORD", "t_ns")])])
    sout = Layout([("c1", "Conveyor", [Spec("BIT", "run"), Spec("REAL", "speed")]),
                   ("lift", "Elevator", [Spec("BIT", "run"), Spec("WORD", "level")])])
    specs = tcp.channels({"channels": {
        "a": {"port": ports[0], "inputs": {"clock": ["LWORD t_ns"]}, "outputs": {"c1": ["BIT run", f"{speed} speed"]}},
        "b": {"port": ports[1], "inputs": {"clock": ["LWORD t_ns"]}, "outputs": {"lift": ["BIT run", "REAL level"]}}}})
    return specs, sin, sout, lambda t: sin.pack({"clock": {"t_ns": int(t * 1e9)}})


def test_a_value_that_is_no_number_is_refused_whole_and_stops_no_other_channel():
    """NaN from one PLC (or an LREAL past a REAL's range) used to stay in the shared image: every other channel's image failed after it,
    a STOP too, and so did the watchdog's safe state."""
    from robotnode.fieldbus.gateway import Router

    for speed, bad in (("REAL", float("nan")), ("REAL", float("inf")), ("LREAL", 1e300)):
        specs, sin, sout, img = _two_channels(speed=speed)
        r = Router(specs)
        r.set_layout({"inputs": sin.describe(), "outputs": sout.describe()})
        r.inputs(img(1))
        a, b = r.layouts[0][1], r.layouts[1][1]
        assert sout.unpack(r.outputs(0, a.pack({"c1": {"run": 1, "speed": 0.5}})))["c1"] == {"run": True, "speed": 0.5}
        assert r.outputs(0, a.pack({"c1": {"run": 0, "speed": bad}})) is None and r.why
        assert r.outputs(1, b.pack({"lift": {"run": 1, "level": float("nan")}})) is None and "lift/level" in r.why
        got = sout.unpack(r.outputs(1, b.pack({"lift": {"run": 1, "level": 2.0}})))   # the other channel goes on; nothing of the bad images
        assert got == {"c1": {"run": True, "speed": 0.5}, "lift": {"run": True, "level": 2}}
        assert sout.unpack(r.safe(0))["c1"]["run"] is False


def test_the_safe_state_reaches_a_simulator_that_was_not_reading_and_a_silent_writer_frees_its_channel(monkeypatch):
    import json

    from robotnode.fieldbus import link, tcp
    from robotnode.fieldbus.gateway import Gateway

    monkeypatch.setenv("STUDIO_LINK_NS", f"fbsafe{os.getpid()}")
    specs, sin, sout, img = _two_channels((_free_port(), _free_port()))
    g = Gateway(specs, verbose=False, line="safe")
    w, rd = link.Writer(link.topic("safe", "inputs")), link.Reader(link.topic("safe", "outputs"))
    t = [1.0]

    def scan(n=1):
        for _ in range(n):
            t[0] += 0.02
            w.send_json(b"I" + img(t[0]))
            g.poll(0.02)
            time.sleep(0.005)

    try:
        time.sleep(0.3)
        g.poll(0.05)
        w.send_json(b"L" + json.dumps({"inputs": sin.describe(), "outputs": sout.describe()}).encode())
        scan(10)
        ins, outs = g.router.layouts[0]
        run = outs.pack({"c1": {"run": 1, "speed": 0.5}})
        frame = lambda conn, typ, p: g._from_client(0, tcp.Frame(specs[0].node, typ, p, conn))  # noqa: E731
        frame(1, tcp.LAYOUT_CHECK, tcp.check_layouts(ins, outs))
        rd.drain()
        for _ in range(40):          # the simulator does not read: its queue fills
            frame(1, tcp.IO, run)
        g._trip(0, "silent")         # the PLC is gone: the safe state does not fit in the queue
        assert g._writer[0] is None
        waiting = [sout.unpack(x)["c1"]["run"] for x in rd.drain()]
        scan(10)                     # the simulator is back
        after = [sout.unpack(x)["c1"]["run"] for x in rd.drain()]
        assert waiting[-1] is True and after and after[-1] is False
        frame(2, tcp.LAYOUT_CHECK, tcp.check_layouts(ins, outs))   # the PLC again, on a new connection, the old one never closed
        before = g.chan[0]["refused"]
        frame(2, tcp.IO, run)
        assert g.chan[0]["refused"] == before and g._writer[0] == 2
    finally:
        g.close()
        import fastmq

        for k in ("inputs", "outputs"):
            fastmq.unlink(link.topic("safe", k))


def test_the_packer_makes_the_same_image_as_the_layout():
    """The inner controller's packer (only the devices that changed) against Layout.pack, over random changes, both byte orders."""
    import random

    from robotnode.fieldbus.tcp import Layout, Packer, Spec

    rnd = random.Random(3)
    for order in ("big", "little"):
        lay = Layout([(f"d{k}", "X", [Spec("BIT", "a"), Spec("BIT", "b"), Spec("WORD", "w"), Spec("REAL", "r"), Spec("INT", "i"), Spec("LWORD", "l")])
                      for k in range(6)], order)
        p, vals = Packer(lay), {}
        for _ in range(200):
            d = vals.setdefault(f"d{rnd.randrange(6)}", {})
            d.update(a=rnd.random() < 0.5, w=rnd.choice([0, 70000, -3, 12.6]), r=rnd.uniform(-1e3, 1e3), i=rnd.randrange(-40000, 40000), l=rnd.randrange(1 << 60))
            assert bytes(p.pack(vals)) == bytes(lay.pack(vals))
