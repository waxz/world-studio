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
