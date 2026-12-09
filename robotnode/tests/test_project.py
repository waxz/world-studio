"""A project (project.py): robots from their configs, the world they share, their places; written back keeping the
rest of the file; the runner's --project."""

from pathlib import Path

import numpy as np
import pytest

from robotnode.config import load

EXAMPLES = Path(__file__).resolve().parents[1] / "examples"
CELL = EXAMPLES / "two_arm_cell" / "project.yaml"


def test_the_example_project():
    from robotnode.project import is_project, load_project

    assert is_project(CELL) and not is_project(EXAMPLES / "robots" / "ur5e_teleop.yaml")
    p = load_project(CELL)
    cfgs = p.configs()
    assert [c.robot.name for c in cfgs] == ["ur5e", "crx10ia"] and p.name == "two-arm cell"
    assert cfgs[0].world is cfgs[1].world is p.world and {o.name for o in p.world.objects} == {"table", "post", "crx_bench"}
    assert cfgs[1].robot.base_pos == [0.0, 1.4, -0.75] and p.entry(cfgs[1]).base_pos == [0.0, 1.4, -0.75]
    assert p.entry(cfgs[0]).base_pos is None and cfgs[0].robot.base_pos == [0.0, 0.0, 0.0]


def test_errors(tmp_path):
    from robotnode.project import load_project

    f = tmp_path / "p.yaml"
    f.write_text("robots: []\n")
    assert load_project(f).robots == []  # an empty project (a new one: a world, nothing in it yet)
    f.write_text(f"robots:\n  - {EXAMPLES / 'robots' / 'ur5e_teleop.yaml'}\n  - {EXAMPLES / 'robots' / 'ur5e_reach.yaml'}\n")
    with pytest.raises(ValueError, match="two robots named ur5e"):
        load_project(f).configs()
    f.write_text("robots: [{config: a.yaml, base: [0, 0, 0]}]\n")
    with pytest.raises(ValueError, match="config"):
        load_project(f)


def test_written_back_keeping_the_rest(tmp_path):
    from robotnode.project import load_project, save_project

    f = tmp_path / "cell.yaml"
    f.write_text("# my cell, my comments\n" + CELL.read_text().replace("../robots/crx10ia_teleop.yaml", str(EXAMPLES / "robots" / "crx10ia_teleop.yaml"))
                 .replace("- ../robots/ur5e_teleop.yaml", f"- {EXAMPLES / 'robots' / 'ur5e_teleop.yaml'}"))
    p = load_project(f)
    p.robots[0].base_pos = [0.1, -0.2, 0.0]
    p.world.objects = p.world.objects[:1]
    save_project(p, "world:\n  ground: false\n  objects:\n    - {name: only, shape: sphere, size: [0.1], pos: [1, 0, 0]}\n")
    text = f.read_text()
    assert text.startswith("# my cell, my comments\n") and "name: two-arm cell" in text
    q = load_project(f)
    assert q.robots[0].base_pos == [0.1, -0.2, 0.0] and q.robots[1].base_pos == [0.0, 1.4, -0.75]
    assert [o.name for o in q.world.objects] == ["only"] and not q.world.ground
    assert [r.config for r in q.robots] == [r.config for r in p.robots]


def test_runner_in_the_project_world():
    """--project: the robot's config takes the project's world and its place (MuJoCo builds both)."""
    pytest.importorskip("mujoco")
    from robotnode.project import apply, load_project
    from robotnode.runner import make_robot

    cfg = load(EXAMPLES / "robots" / "crx10ia_teleop.yaml")
    assert not cfg.world.objects
    apply(cfg, load_project(CELL))
    assert cfg.robot.base_pos == [0.0, 1.4, -0.75] and len(cfg.world.objects) == 3
    r = make_robot(cfg, log=lambda *a: None)
    names = {r.m.geom(k).name for k in range(r.m.ngeom)}
    assert {"world/table", "world/crx_bench"} <= names
    np.testing.assert_allclose(r.body_pos("base_link"), [0.0, 1.4, 0.0], atol=1e-6)  # on the ground
