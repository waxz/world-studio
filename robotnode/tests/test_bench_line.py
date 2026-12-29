"""The long line benchmark (examples/bench_long_line and bench_long_line_steel, tools/bench_line.py)."""
import importlib.util
import json
import os
import subprocess
import sys
from pathlib import Path

import pytest
import yaml

REPO = Path(__file__).resolve().parents[2]


def _tool():
    spec = importlib.util.spec_from_file_location("bench_line", REPO / "tools" / "bench_line.py")
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


def test_both_projects_are_the_same_line():
    """Same world and settings: only the simulator differs, or the comparison means nothing. And the world is long_line's."""
    a, b, c = (yaml.safe_load((REPO / "examples" / n / "project.yaml").read_text(encoding="utf-8")) for n in ("bench_long_line", "bench_long_line_steel", "long_line"))
    assert a["world"] == b["world"] == c["world"]
    assert a["line"].pop("simulator") == "mujoco" and b["line"].pop("simulator") == "steel"
    assert a["line"] == b["line"]


def test_copies_are_separate_loops():
    from robotnode.project import load_project

    p = load_project(REPO / "examples/bench_long_line/project.yaml")
    n = len(p.world.assets)
    _tool().copies(p, 3)
    names = [a.name for a in p.world.assets]
    assert len(names) == len(set(names)) == 3 * n
    seeds = [a.params["seed"] for a in p.world.assets if a.asset == "parcel_source"]
    assert len(set(seeds)) == 3
    assert p.world.assets[n].pos[1] - p.world.assets[0].pos[1] == pytest.approx(20.0)


def test_a_short_run_measures(tmp_path):
    pytest.importorskip("mujoco")
    out = tmp_path / "r.json"
    r = subprocess.run([sys.executable, str(REPO / "tools/bench_line.py"), "--simulators", "mujoco", "--fill", "5", "--steady", "2", "--realtime", "1",
                        "--out", str(out)], capture_output=True, text=True, timeout=120, env=dict(os.environ))
    assert r.returncode == 0, r.stdout + r.stderr
    run = json.loads(out.read_text())["runs"][0]
    assert run["steady"]["step_ms_mean"] > 0 and run["steady"]["parcels"] > 10
    assert run["behaviour"]["speed_of_belt_median"] == pytest.approx(1.0, abs=0.02)
    assert run["behaviour"]["on_the_floor"] == 0


def test_the_crafted_and_the_library_line_are_one_layout():
    """bench_crafted_line and bench_library_line: written by one script, the same names at the same places, the same settings."""
    folder = REPO / "examples/bench_crafted_line"
    spec = importlib.util.spec_from_file_location("bench_make", folder / "make.py")
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    texts = [(folder.with_name(n) / "project.yaml").read_text(encoding="utf-8") for n in ("bench_crafted_line", "bench_library_line")]
    assert texts == [mod.project(True), mod.project(False)]
    a, b = map(yaml.safe_load, texts)
    at = lambda p: [(x["name"], x["pos"], x.get("rpy")) for x in p["world"]["assets"]]  # noqa: E731
    assert at(a) == at(b)
    assert [Path(p["line"].pop("controllers")[0]).name for p in (a, b)] == ["plc.py"] * 2 and a["line"] == b["line"]


def test_a_long_line_of_machines_from_files(tmp_path):
    """100 m with 20 diverters of files: each file read once (not once a machine), its messages within a topic's 64 KB, and what
    the studio gets is the whole scene again; a machine at rest is passed over until it is told to move."""
    import json as js

    pytest.importorskip("mujoco")
    from robotnode.assets import library
    from robotnode.flow.line import LineNode, STATE_MAX, _plain, bodies_meta, body_names, compact_scene, expand_scene
    from robotnode.link import Bus
    from robotnode.project import load_project

    read, load = [], library.load_urdf_asset
    library.load_urdf_asset = lambda f: read.append(Path(f).name) or load(f)
    try:
        node = LineNode(load_project(REPO / "examples/bench_crafted_line"), bus=Bus(), log=lambda *a: None)
    finally:
        library.load_urdf_asset = load
    try:
        assert max(read.count(n) for n in read) <= 2   # (the build, the sensors' names)
        small = _plain(compact_scene(node.scene))
        assert len(js.dumps(small)) < STATE_MAX / 4
        assert expand_scene(small)["moving"] == _plain(node.scene["moving"])
        assert body_names(bodies_meta(small)) == [p["name"] for p in node.scene["parcels"] + node.scene["moving"]]
        for _ in range(900):
            node.step()
        u = node.flow.units["wheels_03"]
        assert u.rest and node.flow.units["belt_01a"].rest
        node.flow.command({"element": "wheels_03", "steer": "right"})
        assert not u.rest
        for _ in range(300):
            node.step()
        assert u.rest and u.state()["actuators"]["steer"]["at"] == "right"
        j = u.drives["joint:" + next(iter(u.motion.scale))]   # a wheel knocked off its place: woken, turned back
        node.d.qpos[j.q] += 0.5
        node.step()
        assert not u.rest
        for _ in range(300):
            node.step()
        assert u.rest and abs(j.value(node.d) - j.motor.actual) < 0.2
    finally:
        node.close()


def test_the_sorting_line_sends_every_parcel_to_its_chute():
    """bench_sort_line at 2 m/s: no parcel falls, stops or goes the wrong way; the wheels turn between two parcels 0.6 m apart."""
    pytest.importorskip("mujoco")
    from itertools import groupby

    from robotnode.flow.line import LineNode
    from robotnode.link import Bus
    from robotnode.project import load_project

    p = load_project(REPO / "examples/bench_sort_line")
    assert {a.params["speed"] for a in p.world.assets if a.asset in ("belt_conveyor", "curved_belt_90", "wheel_sorter")} == {2.0}
    # the end of the line alone (the last curve on): the parcels there after a few seconds, not a minute
    p.world.assets = [a for a in p.world.assets if a.name in ("source", "link_2", "curve_2b", "lane_3") or a.pos[0] > 31 and a.pos[1] > 11]
    src = next(a for a in p.world.assets if a.name == "source")
    link = next(a for a in p.world.assets if a.name == "link_2")
    src.pos, src.rpy = link.pos, link.rpy
    node = LineNode(p, bus=Bus(), log=lambda *a: None)
    try:
        out, had = "", {}
        for i in range(round(36 / node.dt)):
            node.step()
            if i % 5 == 0:
                for k in ("left", "right", "missed"):
                    c = node.flow.units[f"chute_{k}"].state()["count"]
                    out += k[0] * (c - had.get(k, 0))
                    had[k] = c
        runs = [(k, len(list(g))) for k, g in groupby(out)]
        assert len(runs) >= 5 and all(r == ("lr"[i % 2], 10) for i, r in enumerate(runs[:-1])), runs
        assert not [s for s in node.flow.parcels if s["active"] and node.d.xpos[s["body"]][2] < 0.6 and node.d.xpos[s["body"]][0] < 31]
    finally:
        node.close()
