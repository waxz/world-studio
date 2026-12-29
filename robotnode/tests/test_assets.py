"""The asset library (robotnode/assets): built as URDFs, read back the same; placed in a world; its sensors' beams cast
in MuJoCo against the robot; the robot's sensors and the beams the same in Isaac."""

import json
import os
import subprocess
import sys
from pathlib import Path
from types import SimpleNamespace

import numpy as np
import pytest

from robotnode.config import load

EXAMPLES = Path(__file__).resolve().parents[2] / "examples"


def test_library_built_and_read_back(tmp_path):
    """Every library asset written (a URDF and an asset.yaml each): the URDF loads in MuJoCo, and read back it is the
    generator's shapes (pose within 1e-5); the committed library is what build writes."""
    mujoco = pytest.importorskip("mujoco")
    import yaml

    from robotnode.assets.library import CATALOG, LIBRARY, build, generate, has_urdf, load_urdf_asset

    files = build(tmp_path)
    written = [n for n in CATALOG if has_urdf(generate(n))]   # (a polygon belt's slab has no URDF form: listed only)
    assert "polygon_belt" not in written and len(written) == len(CATALOG) - 1
    assert len(files) == 2 * len(written) + 1
    index = {e["name"]: e for e in yaml.safe_load((tmp_path / "index.yaml").read_text())["assets"]}
    assert set(index) == set(CATALOG) and index["polygon_belt"]["urdf"] is None
    assert (tmp_path / "index.yaml").read_text() == (LIBRARY / "index.yaml").read_text()
    for name in written:
        f = tmp_path / name / f"{name}.urdf"
        mujoco.MjModel.from_xml_path(str(f))
        a, b = generate(name), load_urdf_asset(f)
        ga, gb = [p for p in a["parts"] if p["collide"]], [p for p in b["parts"] if p["collide"]]
        assert len(ga) == len(gb) and len(a["sensors"]) == len(b["sensors"])
        for p, q in zip(ga, gb):
            assert np.allclose(p["pos"], q["pos"], atol=1e-5) and 1 - abs(np.dot(p["quat"], q["quat"])) < 1e-5
        assert (tmp_path / name / f"{name}.urdf").read_text() == (LIBRARY / name / f"{name}.urdf").read_text()
    with pytest.raises(ValueError, match="no parameter"):
        generate("belt_conveyor", {"lenght": 2})


def test_world_assets_and_beams_in_mujoco():
    """The example project's assets in the UR5e's world: built by MuJoCo, their beams cast; the tool put into the
    light curtain blocks some of its beams, the photo-eye further along stays clear."""
    pytest.importorskip("mujoco")
    from robotnode.project import apply, load_project
    from robotnode.runner import make_robot

    cfg = load(EXAMPLES / "robots" / "ur5e_teleop.yaml")
    apply(cfg, load_project(EXAMPLES / "two_arm_cell"))
    names = cfg.sensor_channels()
    assert {"infeed", "curtain", "eye_1"} <= {a.name for a in cfg.world.assets} and "curtain.b15" in names
    r = make_robot(cfg, log=lambda *a: None)
    assert any(r.m.geom(k).name.startswith("asset/infeed/") for k in range(r.m.ngeom))
    v = dict(zip(names, r.sensors()))
    assert v["curtain.count"] == 0 and v["eye_1.blocked"] == 0 and v["eye_1.distance"] == pytest.approx(0.6)
    # the tool at (0.3, -0.66, 0.55): in the curtain's beams
    from robotnode.control.kinematics import Kinematics

    kin = Kinematics(cfg.robot.urdf, list(cfg.robot.joints), cfg.robot.tip)
    q, _, _ = kin.ik(np.array([0.3, -0.66, 0.55]), None, q0=np.asarray(cfg.robot.initial, float))
    r.d.qpos[r.qa] = q
    r.mj.mj_forward(r.m, r.d)
    v = dict(zip(names, r.sensors()))
    assert v["curtain.count"] > 0 and v["eye_1.blocked"] == 0


SCRIPT = Path(__file__).resolve().parent / "isaac_sensors.py"


def test_isaac_sensors_as_mujoco():
    """The UR5e held, an IR beam through its wrist, a banner beside it, then 30 N down on tool0: every sensor (the
    flange's F/T, tool0's IMU, the beams) as in MuJoCo (force within 0.5 N, acceleration within 0.1 m/s^2)."""
    import importlib.util

    if importlib.util.find_spec("isaacsim") is None:
        pytest.skip("Isaac Sim")
    src = str(Path(__file__).resolve().parents[1] / "src")
    env = {**os.environ, "OMNI_KIT_ACCEPT_EULA": "YES", "PYTHONPATH": os.pathsep.join([src, os.environ.get("PYTHONPATH", "")])}
    out = {}
    for kind in ("isaac",):
        r = subprocess.run([sys.executable, str(SCRIPT), kind], env=env, capture_output=True, text=True, timeout=900, cwd=src)
        line = next((x for x in r.stdout.splitlines() if x.startswith("SENS ")), None)
        assert line, r.stdout[-2000:] + r.stderr[-2000:]
        out[kind] = json.loads(line[5:])
    i = out["isaac"]
    assert i["rest"]["eye.blocked"] == 1 and i["rest"]["curtain.count"] == 0
    assert i["push"]["wrist_ft.fx"] == pytest.approx(-29.9, abs=0.5) and abs(i["rest"]["wrist_ft.fx"]) < 0.5
    assert i["rest"]["tool_imu.az"] == pytest.approx(-9.80, abs=0.1)


def test_device_assets_generate_and_stand_on_the_floor():
    """The cell's devices (control panel, e-stop, signal tower, cabinet, fence, table, camera, pallet) are in the library
    and every one builds parts that stand on the floor."""
    from robotnode.assets.library import CATALOG, generate

    names = ["control_panel", "e_stop_station", "signal_tower", "electrical_cabinet", "safety_fence", "work_table",
             "vision_camera", "pallet_stack"]
    for n in names:
        assert n in CATALOG
        a = generate(n)
        assert a["parts"], n
        lowest = min(p["pos"][2] - (p["size"][2] / 2 if p["type"] == "box" else 0) for p in a["parts"])
        assert lowest > -0.02, f"{n} sinks into the floor ({lowest})"


def test_tower_and_estop_are_plc_panels():
    from robotnode.assets.shapes import panel_layout, expand  # noqa: F401
    from robotnode.assets.library import CATALOG

    t, e = CATALOG["signal_tower"], CATALOG["e_stop_station"]
    assert t["kind"] == e["kind"] == "control_panel"
    from robotnode.assets.shapes import EQUIPMENT_DEFAULTS
    pt = {**EQUIPMENT_DEFAULTS["control_panel"], **t["params"]}
    pe = {**EQUIPMENT_DEFAULTS["control_panel"], **e["params"]}
    assert [x["name"] for x in panel_layout(pt)["leds"]] == ["green", "amber", "red"]
    assert [x["name"] for x in panel_layout(pe)["buttons"]] == ["estop"]


def test_asset_group_round_trips():
    from robotnode.assets import asset_dict, asset_from_dict

    a = asset_from_dict({"asset": "belt_conveyor", "name": "b", "group": "Line A"}, 0, None)
    assert a.group == "Line A" and asset_dict(a)["group"] == "Line A"
    assert "group" not in asset_dict(asset_from_dict({"asset": "belt_conveyor", "name": "c"}, 1, None))


# ---------------------------------------------------------------- assets from files: meshes, the library's own folders
def _stl(path, lo, hi, text=False):
    """A box as an STL file, binary or text."""
    from itertools import product

    P = np.array(list(product(*zip(lo, hi))), float)
    F = [(0, 1, 3), (0, 3, 2), (4, 6, 7), (4, 7, 5), (0, 4, 5), (0, 5, 1), (2, 3, 7), (2, 7, 6), (0, 2, 6), (0, 6, 4), (1, 5, 7), (1, 7, 3)]
    path.parent.mkdir(parents=True, exist_ok=True)
    if text:
        tri = "".join("facet normal 0 0 0\nouter loop\n" + "".join("vertex {} {} {}\n".format(*P[i]) for i in f) + "endloop\nendfacet\n" for f in F)
        path.write_text(f"solid b\n{tri}endsolid b\n")
        return
    rec = np.zeros(12, np.dtype([("n", "<f4", 3), ("v", "<f4", (3, 3)), ("a", "<u2")]))
    rec["v"] = P[np.array(F)]
    path.write_bytes(b"\0" * 80 + (12).to_bytes(4, "little") + rec.tobytes())


def _bench(folder, name="bench", scale="1 1 1", kind="work_table"):
    """An asset of files: a mesh to see 1 m high (its hull would fill it), a top that collides as a box, a mesh block that collides."""
    _stl(folder / name / "meshes/seen.stl", (-.6, -.4, 0), (.6, .4, 1.0))
    _stl(folder / name / "meshes/block.stl", (.3, -.1, .75), (.5, .1, .85), text=True)
    (folder / name / f"{name}.urdf").write_text(f"""<robot name="{name}"><link name="base_link">
      <visual><geometry><mesh filename="meshes/seen.stl"/></geometry><material name="r"><color rgba="1 0 0 1"/></material></visual>
      <collision><origin xyz="0 0 0.725"/><geometry><box size="1.2 0.8 0.05"/></geometry></collision>
      <collision><geometry><mesh filename="meshes/block.stl" scale="{scale}"/></geometry></collision></link></robot>""")
    (folder / name / "asset.yaml").write_text(f"kind: {kind}\ncategory: equipment\ndescription: a bench\nurdf: {name}.urdf\n"
                                              "sensors: [{kind: ir_sensor, beams: [[[0, -0.5, 0.8], [0, 0.5, 0.8]]]}]\n")
    return folder / name / f"{name}.urdf"


def test_a_mesh_asset_is_read_or_refused(tmp_path):
    """STL meshes, binary and text, with a scale; a shape that cannot be read is an error, never a part left out."""
    from robotnode.assets.library import load_urdf_asset

    f = _bench(tmp_path, scale="1 1 -2")
    a = load_urdf_asset(f)
    kinds = [(p["type"], p["draw"], p["collide"]) for p in a["parts"]]
    assert kinds == [("mesh", True, False), ("box", False, True), ("mesh", False, True)] and len(a["sensors"]) == 1
    V, F = a["parts"][2]["mesh"]
    assert V.shape == (8, 3) and F.shape == (12, 3) and np.allclose([V[:, 2].min(), V[:, 2].max()], [-1.7, -1.5])
    T = V[F]
    assert np.einsum("ij,ij->i", T[:, 0], np.cross(T[:, 1], T[:, 2])).sum() / 6 == pytest.approx(.2 * .2 * .2, rel=1e-5)   # (mirrored: still faces out)
    text = f.read_text()
    for old, new, why in (("meshes/block.stl", "meshes/no.stl", "mesh is an STL"), ("meshes/block.stl", "meshes/block.obj", "mesh is an STL"),
                          ('<box size="1.2 0.8 0.05"/>', '<capsule radius="1" length="1"/>', "capsule")):
        f.write_text(text.replace(old, new))
        with pytest.raises(ValueError, match=why):
            load_urdf_asset(f)
    f.write_text(text)
    (tmp_path / "bench/meshes/block.stl").write_text("no mesh at all")
    with pytest.raises(ValueError, match="not an STL"):
        load_urdf_asset(f)


def test_a_folder_of_the_library_is_an_asset(tmp_path, monkeypatch):
    """A folder with an asset.yaml is found by its name, has no params; a broken one is not listed; a generated name stays the generator's."""
    from robotnode.assets import asset_from_dict, library, resolve

    _bench(tmp_path), _bench(tmp_path, "work_table")
    (tmp_path / "broken").mkdir()
    (tmp_path / "broken/asset.yaml").write_text("a: [")
    monkeypatch.setattr(library, "LIBRARY", tmp_path)
    assert set(library.found()) == {"bench"} and library.found()["bench"]["kind"] == "work_table" and library.names()[-1] == "bench"
    assert len(resolve(asset_from_dict({"name": "b", "asset": "bench"}, 0, None))["parts"]) == 3
    with pytest.raises(ValueError, match="no numbers"):
        resolve(asset_from_dict({"name": "b", "asset": "bench", "params": {"height": 1}}, 0, None))
    assert len(resolve(asset_from_dict({"name": "t", "asset": "work_table"}, 0, None))["parts"]) != 3


@pytest.mark.parametrize("how", ["line", "world"])
def test_a_mesh_asset_collides_as_said(tmp_path, how):
    """In the line's simulation and a robot's world: what is only seen lets a cube through, the box and the mesh's hull hold it."""
    mujoco = pytest.importorskip("mujoco")
    from robotnode.assets import asset_from_dict
    from robotnode.config import WorldConfig

    w = WorldConfig(True, [], [asset_from_dict({"name": "b", "asset": str(_bench(tmp_path)), "pos": [2, 1, 0], "rpy": [0, 0, np.pi / 2]}, 0, None)])
    s = mujoco.MjSpec()
    if how == "line":
        from robotnode.flow.line import add_line

        add_line(s, w)
    else:
        from robotnode.runner.mujoco import add_world

        add_world(s, SimpleNamespace(world=w))
    for k, (x, y) in enumerate(((2, .8), (2, 1.4))):   # (over the box's top, over the block)
        b = s.worldbody.add_body(name=f"c{k}", pos=[x, y, .95])
        b.add_freejoint()
        b.add_geom(type=mujoco.mjtGeom.mjGEOM_BOX, size=[.04] * 3, mass=.5)
    m = s.compile()
    d = mujoco.MjData(m)
    while d.time < 1.0:
        mujoco.mj_step(m, d)
    assert d.body("c0").xpos[2] == pytest.approx(.79, abs=2e-3) and d.body("c1").xpos[2] == pytest.approx(.89, abs=2e-3)


def test_steel_takes_the_mesh_that_collides_and_not_the_one_seen(tmp_path):
    pytest.importorskip("newton")
    wp = pytest.importorskip("warp")
    if not wp.is_cuda_available():
        pytest.skip("no CUDA card")
    import newton

    from robotnode.assets import asset_from_dict
    from robotnode.config import WorldConfig
    from robotnode.flow.steel_line import SteelFlow

    a = asset_from_dict({"name": "b", "asset": str(_bench(tmp_path))}, 0, None)
    src = asset_from_dict({"name": "s", "asset": "parcel_source", "pos": [5, 0, 0]}, 1, None)   # (a line has something that moves)

    def count(assets):
        kinds = [int(t) for t in SteelFlow(WorldConfig(True, [], assets), {}, log=lambda *x: None).model.shape_type.numpy()]
        return np.array([kinds.count(int(k)) for k in (newton.GeoType.BOX, newton.GeoType.CONVEX_MESH, newton.GeoType.MESH)])
    assert (count([a, src]) - count([src])).tolist() == [1, 1, 0]
