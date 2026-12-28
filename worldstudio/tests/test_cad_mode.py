"""A CAD project (project.mode: cad), the CAD file list's order, the STL export, the runner config of a CAD model."""
import json
import zipfile
from pathlib import Path

import numpy as np
import pytest

from test_bom_motion import box

PROJECT = """# a cell
project:
  name: cell
  description: two robots
robots:
  - config: r1.yaml
world:
  ground: true
line:
  belts: []
"""


def test_a_cad_project_has_a_placeholder_robot_and_no_simulator(tmp_path):
    from robotnode.project import add_robot, load_project, set_cad
    from worldstudio import cad_export as cx
    from worldstudio.nodes import plan

    (tmp_path / "project.yaml").write_text("# a CAD project\nproject:\n  name: arm\n")
    (tmp_path / "cad").mkdir()
    (tmp_path / "cad" / "arm.step").write_text("x")
    cfg = cx.placeholder(tmp_path, "my arm")
    set_cad(tmp_path, {"file": str(tmp_path / "cad" / "arm.step"), "robot": str(cfg)})
    add_robot(tmp_path, cfg)
    add_robot(tmp_path, cfg)   # (once)
    text = (tmp_path / "project.yaml").read_text()
    assert "file: cad/arm.step" in text and "robot: robot/my_arm.yaml" in text and text.count("robot/my_arm.yaml") == 2 and "# a CAD project" in text
    p = load_project(tmp_path)
    assert len(p.robots) == 1 and p.cad["file"] == str((tmp_path / "cad" / "arm.step").resolve())
    assert cx.is_placeholder(cfg) and p.configs()[0].runner.kind == "none"
    notes = []
    assert plan(p, notes) == [] and "no simulator bound" in notes[0]   # no runner, no controller until a simulator is bound
    cx.bind(cfg, "steel")
    assert load_project(tmp_path).configs()[0].runner.kind == "steel"
    assert [x["name"] for x in plan(load_project(tmp_path))] == ["runner my_arm", "controller my_arm"]
    with pytest.raises(ValueError):
        cx.bind(cfg, "gazebo")


def test_cad_files_step_first_and_no_urdf_mesh_folders(tmp_path):
    from worldstudio.design_web import _cad_files

    (tmp_path / "a.step").write_bytes(b"x" * 10)
    (tmp_path / "big.step").write_bytes(b"x" * 2_000_000)
    (tmp_path / "one.stl").write_bytes(b"x")
    m = tmp_path / "run" / "model"
    (m / "meshes" / "shared").mkdir(parents=True)
    (m / "arm.urdf").write_text("<robot name='a'><link name='l'><visual><geometry><mesh filename='meshes/shared/p0.stl'/></geometry></visual></link></robot>")
    for k in range(3):
        (m / "meshes" / "shared" / f"p{k}.stl").write_bytes(b"x")
    (tmp_path / "loose").mkdir()
    for k in range(2):
        (tmp_path / "loose" / f"q{k}.stl").write_bytes(b"x")
    names = [Path(f["path"]).name for f in _cad_files([tmp_path])]
    assert names == ["big.step", "a.step", "arm.urdf", "one.stl", "loose"]   # the URDF's mesh folder is not a model of its own


def test_stl_export_whole_and_parts(tmp_path):
    trimesh = pytest.importorskip("trimesh")
    from worldstudio.design_web import cad_stl

    out = tmp_path / "cache"
    out.mkdir()
    pieces = {0: box((0, 0, 0), (40, 40, 10)), 1: box((0, 0, 20), (10, 10, 30))}
    arr = {}
    for pid, (V, F) in pieces.items():
        arr[f"v{pid}"], arr[f"f{pid}"] = (np.asarray(V) * 1e-3).astype(np.float32), np.asarray(F, np.int32)
    np.savez(out / "meshes.npz", **arr)
    (out / "parts.json").write_text(json.dumps({"parts": [{"id": 0, "name": "plate"}, {"id": 1, "name": "plate"}, {"id": 2, "name": "unmeshed"}]}))
    r = cad_stl(out, tmp_path / "asm.step", tmp_path / "export")
    assert r["parts"] == 2 and r["left_out"] == 1 and r["url"] == "/cad-export/asm.stl"
    m = trimesh.load(tmp_path / "export" / "asm.stl")
    assert np.allclose(m.bounds, [[0, 0, 0], [40, 40, 30]], atol=1e-3)   # in mm
    r = cad_stl(out, tmp_path / "asm.step", tmp_path / "export", ids=[1], split=True)
    with zipfile.ZipFile(tmp_path / "export" / r["name"]) as z:
        assert z.namelist() == ["plate.stl"]


def test_runner_config_of_a_cad_model(tmp_path):
    yaml = pytest.importorskip("yaml")
    from worldstudio.bom_runner import write_config

    (tmp_path / "m.urdf").write_text("""<robot name="m"><link name="base"/><link name="a"><inertial><mass value="1.5"/></inertial></link>
<link name="b"/><joint name="j1" type="revolute"><parent link="base"/><child link="a"/><limit lower="-1" upper="1" effort="12" velocity="3"/></joint>
<joint name="j2" type="prismatic"><parent link="a"/><child link="b"/><limit lower="0" upper="0.05" effort="40" velocity="0.2"/>
<mimic joint="j1" multiplier="0.01"/></joint></robot>""")
    cfg = yaml.safe_load(write_config(tmp_path / "m.urdf", "steel").read_text())
    assert cfg["robot"]["joints"] == ["j1"] and cfg["robot"]["tip"] == "b" and cfg["runner"]["kind"] == "steel"
    assert cfg["runner"]["actuator"]["effort_limit"] == [12.0] and abs(cfg["runner"]["actuator"]["kp"][0] - 12 / np.radians(6)) < 1e-3
    assert cfg["runner"]["collision"]["simulator"] is False


def _toy(tmp_path):
    pieces = {0: box((0, 0, 0), (40, 40, 10)), 1: box((15, 15, 10), (25, 25, 60)), 2: box((15, 15, 60), (25, 60, 70))}
    arr = {}
    for pid, (V, F) in pieces.items():
        arr[f"v{pid}"], arr[f"f{pid}"] = (np.asarray(V) * 1e-3).astype(np.float32), np.asarray(F, np.int32)
    np.savez(tmp_path / "m.npz", **arr)
    parts = [{"id": i, "name": n, "bbox_mm": [*np.min(pieces[i][0], 0), *np.max(pieces[i][0], 0)], "vol_cm3": 1.0, "group": f"A / {n} / x"}
             for i, n in enumerate(["base", "post", "arm"])]
    spec = {"name": "toy arm", "links": [
        {"name": "base", "parts": [0], "material": "al"},
        {"name": "post", "parts": [1], "parent": "base", "material": "al", "mass_kg": 0.5,
         "joint": {"name": "j1", "type": "revolute", "axis": [0, 0, 1], "origin_mm": [20, 20, 10], "lower": -90, "upper": 90, "effort": 6}},
        {"name": "arm", "parts": [2], "parent": "post", "material": "al",
         "joint": {"name": "j2", "type": "revolute", "axis": [1, 0, 0], "origin_mm": [20, 20, 65], "lower": -45, "upper": 45, "effort": 3}}]}
    return parts, spec


def test_create_validate_and_save_over_the_placeholder(tmp_path):
    pytest.importorskip("trimesh")
    pytest.importorskip("mujoco")
    yaml = pytest.importorskip("yaml")
    from robotnode.config import load
    from worldstudio import cad_export as cx

    parts, spec = _toy(tmp_path)
    cfg = cx.placeholder(tmp_path, "toy")
    cx.bind(cfg, "mujoco")
    res = cx.build(spec, np.load(tmp_path / "m.npz"), parts, tmp_path / "robot" / ".staging" / "toy_arm", {"al": {"rho": 2700.0}})
    v = cx.validate(Path(res["urdf"]))
    names = {c["check"]: c for c in v["checks"]}
    assert v["ok"], v["checks"]
    base = res["links"][0]["mass_kg"]   # (MuJoCo fuses the base, fixed to the world, into the world: its compiled mass is the moving links')
    assert abs(v["compiled_mass_kg"] - (res["total_mass_kg"] - base)) < 1e-3 and names["compiled mass = the URDF's"]["ok"]
    out = cx.install(cfg, Path(res["urdf"]))
    c = load(str(cfg))
    assert c.robot.name == "toy" and c.robot.joints == ["j1", "j2"] and c.robot.tip == "arm" and c.runner.kind == "mujoco"   # (the binding kept)
    assert not cx.is_placeholder(cfg) and (tmp_path / "robot" / "meshes" / "visual" / "post.stl").is_file()
    assert '<robot name="toy"' in (tmp_path / "robot" / "toy.urdf").read_text() and out["joints"] == ["j1", "j2"]
    assert "&id" not in cfg.read_text() and yaml.safe_load(cfg.read_text())["runner"]["actuator"]["effort_limit"] == [6.0, 3.0]


def test_a_bad_urdf_fails_its_checks(tmp_path):
    pytest.importorskip("mujoco")
    from worldstudio import cad_export as cx

    (tmp_path / "bad.urdf").write_text("""<robot name="b"><link name="a"><inertial><mass value="1"/><inertia ixx="1" iyy="0.1" izz="0.1" ixy="0" ixz="0" iyz="0"/></inertial></link>
<link name="c"><inertial><mass value="0"/><inertia ixx="1e-4" iyy="1e-4" izz="1e-4" ixy="0" ixz="0" iyz="0"/></inertial><visual><geometry><mesh filename="meshes/gone.stl"/></geometry></visual></link>
<joint name="j" type="revolute"><parent link="a"/><child link="c"/><axis xyz="0 0 1"/><limit lower="1" upper="-1" effort="1" velocity="1"/></joint></robot>""")
    v = cx.validate(tmp_path / "bad.urdf")
    bad = {c["check"] for c in v["checks"] if not c["ok"]}
    assert not v["ok"] and {"mesh files", "link masses", "inertias", "joint limits"} <= bad


def test_explode_at_two_levels_and_a_parts_own_direction():
    from worldstudio.step_parts import PartsView

    class H:
        position = (0.0, 0.0, 0.0)
    v = PartsView.__new__(PartsView)
    v.info = {"parts": [{"id": 0, "bbox_mm": [0, 0, 0, 10, 10, 10], "vol_cm3": 1}, {"id": 1, "bbox_mm": [100, 0, 0, 110, 10, 10], "vol_cm3": 1},
                        {"id": 2, "bbox_mm": [120, 0, 0, 130, 10, 10], "vol_cm3": 1}]}
    v.handles = {i: H() for i in range(3)}
    groups = {0: "A", 1: "B", 2: "B"}
    v.explode(groups, 1.0, 0.0)
    assert np.allclose(v.offsets[0], [0.005 - (0.005 + 2 * 0.115) / 3, 0, 0], atol=1e-6) and np.allclose(v.offsets[1], v.offsets[2])   # groups apart, parts together
    v.explode(groups, 0.0, 1.0)
    assert np.allclose(v.offsets[1], [-0.01, 0, 0]) and np.allclose(v.offsets[2], [0.01, 0, 0]) and np.allclose(v.offsets[0], 0)
    v.explode(groups, 1.0, 1.0, parents={"A": None, "B": "A"}, axes={"B": ([0.05, 0, 0], [1, 0, 0])}, own={2: ([0, 0, 1], 0.2)}, by="links")
    size = 0.12   # (the spread of the parts' middles)
    assert np.allclose(v.offsets[0], 0) and np.allclose(v.offsets[1], [0.3 * size - 0.01, 0, 0], atol=1e-6)   # along B's axis, then out of B
    assert np.allclose(v.offsets[2], [0.3 * size, 0, 0.2], atol=1e-6)   # its own direction instead
    v.explode(groups, 0.0, 0.0)
    assert v.offsets == {} and v.handles[1].position == (0.0, 0.0, 0.0)


def test_the_view_tints_link_parts_dims_the_others_and_draws_joint_axes():
    from worldstudio.step_parts import COLORS, SELECTED, PartsView

    class H:
        def __init__(self):
            self.color, self.opacity, self.removed = None, 1.0, False

        def remove(self):
            self.removed = True

    class Scene:
        def __init__(self):
            self.added = []

        def add_line_segments(self, name, segs, **kw):
            self.added.append(("line", name, np.asarray(segs)))
            return H()

        def add_icosphere(self, name, **kw):
            self.added.append(("dot", name, kw["position"]))
            return H()

        def add_label(self, name, text, **kw):
            self.added.append(("label", name, text))
            return H()

    v = PartsView.__new__(PartsView)
    v.info = {"parts": [{"id": i, "kind": "part", "bbox_mm": [0, 0, 0, 100, 100, 100]} for i in range(3)]}
    v.handles = {i: H() for i in range(3)}
    v.selected, v.tint, v.see_through, v.axis_handles = [], {}, False, []
    v.server = type("S", (), {"scene": Scene()})()
    v.set_tint({"1": [10, 20, 30]})
    assert v.handles[1].color == (10, 20, 30) and v.handles[0].color is None   # (only the tinted part recoloured)
    v.select([1])
    assert v.handles[1].color == SELECTED   # the selection wins over the link's colour
    v.set_see_through(True)
    assert v.handles[0].opacity == 0.15 and v.handles[1].opacity == 1.0
    v.select([0])
    assert v.handles[1].opacity == 0.15 and v.handles[0].opacity == 1.0 and v.handles[1].color == (10, 20, 30)
    v.set_tint({})
    assert v.handles[1].color == COLORS["part"]
    v.show_axes([{"axis": [0, 0, 2], "origin_mm": [10, 0, 0], "label": "j1", "active": True}, {"axis": [0, 0, 0]}])   # (a zero axis: left out)
    lines = [a for a in v.server.scene.added if a[0] == "line"]
    assert len(lines) == 1 and len(v.axis_handles) == 3
    segs = lines[0][2]
    assert np.allclose(segs[0][1], [0.01, 0, 0]) and segs[1][1][2] > segs[0][1][2]   # through its point, the arrow up +z
    old = list(v.axis_handles)
    v.show_axes([])
    assert v.axis_handles == [] and all(h.removed for h in old)


def test_coaxial_bores_of_several_parts_are_one_axis():
    from worldstudio.step_parts import group_axes
    f = lambda part, r, pt, ax=(0, 1, 0), area=100.0, small=False: {"part": part, "face": part * 10, "axis": list(ax), "point": list(pt), "r": r,
                                                                       "area": area, "lo": -0.01, "hi": 0.01, "small": small}
    faces = [f(1, 14.0, (0.1, 0.0, 0.2), area=500), f(2, 8.5, (0.1, 0.05, 0.2000003)), f(3, 8.5, (0.1, -0.03, 0.2), ax=(0, -1, 0)),   # one line, three parts
             f(4, 8.5, (0.3, 0.0, 0.2)),                       # parallel, 200 mm away: another axis
             f(5, 1.6, (0.1, 0.0, 0.5)), f(6, 3.0, (0.0, 0.0, 0.0), ax=(0, 0, 1), small=True)]   # too small; a screw
    ax = group_axes(faces, min_d_mm=4)
    assert len(ax) == 2
    a = ax[0]
    assert a["parts"] == [1, 2, 3] and a["along"] == "+y" and a["diameters_mm"] == [17.0, 28.0]
    assert abs(a["origin_mm"][0] - 100) < 0.01 and abs(a["origin_mm"][2] - 200) < 0.01
    assert ax[1]["parts"] == [4]
    assert len(group_axes(faces, min_d_mm=0, small=True)) == 4


def test_a_placeholder_never_overwrites_a_robot(tmp_path):
    from worldstudio import cad_export as cx

    d = tmp_path / "robot"
    d.mkdir()
    (d / "arm.urdf").write_text("mine")
    (d / "arm.yaml").write_text("tuned")
    a, b = cx.placeholder(tmp_path, "arm"), cx.placeholder(tmp_path, "arm")
    assert (d / "arm.urdf").read_text() == "mine" and (d / "arm.yaml").read_text() == "tuned"
    assert [a.name, b.name] == ["arm_2.yaml", "arm_3.yaml"] and cx.is_placeholder(a) and cx.is_placeholder(b)


def _urdf(folder, joints, mesh="new"):
    """A chain of revolute joints [(name, effort)] with one mesh, as urdf_builder lays it out."""
    (folder / "meshes" / "visual").mkdir(parents=True, exist_ok=True)
    (folder / "meshes" / "visual" / "l0.stl").write_text(mesh)
    x = "".join(f'<link name="l{i + 1}"/><joint name="{n}" type="revolute"><parent link="l{i}"/><child link="l{i + 1}"/><limit lower="-1" upper="1" effort="{e}" velocity="1"/></joint>'
                for i, (n, e) in enumerate(joints))
    (folder / "a.urdf").write_text(f'<robot name="a"><link name="l0"><visual><geometry><mesh filename="meshes/visual/l0.stl"/></geometry></visual></link>{x}</robot>')
    return folder / "a.urdf"


def test_saving_the_urdf_again_keeps_what_was_tuned(tmp_path):
    yaml = pytest.importorskip("yaml")
    from robotnode.config import load
    from worldstudio import cad_export as cx

    cfg, st = cx.placeholder(tmp_path, "arm"), tmp_path / "robot" / ".staging" / "a"
    cx.install(cfg, _urdf(st, [("j1", 10), ("j2", 5)]), "mujoco")
    text = cfg.read_text()
    kp = yaml.safe_load(text)["runner"]["actuator"]["kp"]
    text = text.replace("runner:\n", "runner:\n  joint_loads: true   # wanted\n").replace(f"kp: [{kp[0]}, {kp[1]}]", f"kp: [300.0, {kp[1]}]", 1)
    text = text.replace("initial: [0.0, 0.0]", "initial:\n  - 0.5\n  - 0.25\n  # the rest pose").replace("rate: 250", "rate: 250\n  max_speed: 0.5  # slow")
    cfg.write_text(text)
    cx.install(cfg, _urdf(st, [("j1", 10), ("j2", 5)], "newer"))   # the same joints: the file as it was
    assert cfg.read_text() == text and (tmp_path / "robot" / "meshes" / "visual" / "l0.stl").read_text() == "newer"
    out = cx.install(cfg, _urdf(st, [("j0", 20), ("j1", 10), ("j2", 8)]))   # a joint more, j2's effort raised
    c = yaml.safe_load(cfg.read_text())
    assert c["robot"]["joints"] == ["j0", "j1", "j2"] and c["robot"]["initial"] == [0.0, 0.5, 0.25] and c["robot"]["tip"] == "l3"
    a = c["runner"]["actuator"]
    gen = [round(e / np.radians(6), 4) for e in (20, 10, 8)]
    assert a["kp"] == [gen[0], 300.0, gen[2]] and a["effort_limit"] == [20.0, 10.0, 8.0] and c["controller"]["kp"] == gen   # tuned: kept; as generated: anew
    assert c["runner"]["joint_loads"] is True and c["controller"]["max_speed"] == 0.5 and c["runner"]["kind"] == "mujoco"
    assert all(s in cfg.read_text() for s in ("# wanted", "# slow", "# the rest pose")) and out["notes"] == []
    cx.install(cfg, _urdf(st, [("j2", 8)]))   # joints gone
    k = load(str(cfg))
    assert k.robot.joints == ["j2"] and list(k.robot.initial) == [0.25] and k.runner.joint_loads
    # the config names another URDF: refused, nothing written
    before = (tmp_path / "robot" / "arm.urdf").read_text()
    (tmp_path / "robot" / "other.urdf").write_text(before)
    cfg.write_text(cfg.read_text().replace("arm.urdf", "other.urdf"))
    with pytest.raises(ValueError, match="nothing saved"):
        cx.install(cfg, _urdf(st, [("j9", 1)]))
    assert (tmp_path / "robot" / "arm.urdf").read_text() == before


def test_two_robots_in_the_folder_keep_their_own_meshes(tmp_path):
    from worldstudio import cad_export as cx

    st = tmp_path / "robot" / ".staging" / "a"
    a = cx.placeholder(tmp_path, "arm")
    cx.install(a, _urdf(st, [("j1", 10)], "first"))
    b = cx.placeholder(tmp_path, "arm")
    cx.install(b, _urdf(st, [("j1", 10)], "second"))
    d = tmp_path / "robot"
    assert (d / "meshes" / "visual" / "l0.stl").read_text() == "first" and (d / "arm_2_meshes" / "visual" / "l0.stl").read_text() == "second"
    assert "arm_2_meshes/visual/l0.stl" in (d / "arm_2.urdf").read_text() and '"meshes/visual/l0.stl' in (d / "arm.urdf").read_text()


def test_a_silent_simulator_is_stopped_at_its_time_limit(tmp_path, monkeypatch):
    import os
    import time

    from worldstudio import bom_runner as br

    (tmp_path / "m.urdf").write_text("""<robot name="m"><link name="base"/><link name="a"/><joint name="j1" type="revolute"><parent link="base"/><child link="a"/>
<limit lower="-1" upper="1" effort="12" velocity="3"/></joint></robot>""")
    fake = tmp_path / "python"   # prints nothing, and its own child holds the output too
    fake.write_text(f"#!/bin/sh\nsleep 60 &\necho $! > {tmp_path}/child\nwait\n")
    fake.chmod(0o755)
    monkeypatch.setattr(br, "_python", lambda kind: str(fake))
    t = time.time()
    with pytest.raises(TimeoutError, match="took over"):
        br.simulate_runner(tmp_path / "m.urdf", {}, 1.0, "mujoco", timeout=1.0)
    assert time.time() - t < 10
    pid = int((tmp_path / "child").read_text())
    for _ in range(50):
        try:
            os.kill(pid, 0)
        except ProcessLookupError:
            break
        if Path(f"/proc/{pid}/stat").exists() and Path(f"/proc/{pid}/stat").read_text().rsplit(")", 1)[1].split()[0] == "Z":
            break
        time.sleep(0.05)
    else:
        pytest.fail("the simulator's own child still runs")
