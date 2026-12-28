"""A URDF built from CAD part meshes: mass, centre of mass and inertia of boxes against the formulas, and the file loads and behaves."""
import numpy as np
import pytest

pytest.importorskip("trimesh")


@pytest.fixture()
def parts(tmp_path):
    import trimesh

    def box(size, centre):
        b = trimesh.creation.box(extents=size)
        b.apply_translation(centre)
        return b.vertices.astype(np.float32), b.faces.astype(np.int32)

    arrs = {}
    for i, (size, c) in enumerate([((0.1, 0.1, 0.1), (0, 0, 0)), ((0.1, 0.1, 0.4), (0, 0, 0.25)), ((0.1, 0.1, 0.2), (0.1, 0, 0.25))]):
        arrs[f"v{i}"], arrs[f"f{i}"] = box(size, c)
    np.savez(tmp_path / "m.npz", **arrs)
    return np.load(tmp_path / "m.npz")


SPEC = {"name": "arm", "links": [
    {"name": "base", "parts": [0], "material": "m"},
    {"name": "link1", "parts": [1], "material": "m", "parent": "base",
     "joint": {"name": "j1", "type": "revolute", "axis": [0, 1, 0], "origin_mm": [0, 0, 50], "lower": -180, "upper": 180}}]}
MATS = {"m": {"rho": 2700.0}}


def test_box_link_mass_inertia_and_com(parts, tmp_path):
    from worldstudio import urdf_builder as ub

    r = ub.build(SPEC, parts, [], tmp_path / "out", MATS)
    l1 = next(x for x in r["links"] if x["link"] == "link1")
    m = 2700 * 0.1 * 0.1 * 0.4
    assert l1["mass_kg"] == pytest.approx(m, rel=1e-4)
    assert l1["com_mm"] == pytest.approx([0, 0, 200], abs=0.01)  # 0.25 - 0.05 above the joint
    assert l1["inertia_diag"][0] == pytest.approx(m * (0.1 ** 2 + 0.4 ** 2) / 12, rel=1e-3)
    assert l1["inertia_diag"][2] == pytest.approx(m * (0.1 ** 2 + 0.1 ** 2) / 12, rel=1e-3)
    assert (tmp_path / "out" / "meshes" / "collision" / "link1.stl").is_file()


def test_mass_override_scales_inertia(parts, tmp_path):
    from worldstudio import urdf_builder as ub

    spec = {**SPEC, "links": [SPEC["links"][0], {**SPEC["links"][1], "mass_kg": 2.0}]}
    r = ub.build(spec, parts, [], tmp_path / "o2", MATS)
    l1 = next(x for x in r["links"] if x["link"] == "link1")
    assert l1["mass_kg"] == pytest.approx(2.0)
    assert l1["inertia_diag"][0] == pytest.approx(2.0 * (0.1 ** 2 + 0.4 ** 2) / 12, rel=1e-3)


def test_two_parts_in_a_link_use_parallel_axis(parts, tmp_path):
    from worldstudio import urdf_builder as ub

    spec = {**SPEC, "links": [SPEC["links"][0], {**SPEC["links"][1], "parts": [1, 2]}]}
    r = ub.build(spec, parts, [], tmp_path / "o3", MATS)
    l1 = next(x for x in r["links"] if x["link"] == "link1")
    m1 = 2700 * 0.1 * 0.1 * 0.4  # 0.1x0.1x0.4 and 0.1x0.1x0.2
    m2 = 2700 * 0.1 * 0.1 * 0.2
    assert l1["mass_kg"] == pytest.approx(m1 + m2, rel=1e-3)
    assert l1["com_mm"][0] == pytest.approx(1000 * (m2 * 0.1) / (m1 + m2), rel=1e-2)


def test_built_urdf_loads_and_statics_match(parts, tmp_path):
    pytest.importorskip("pinocchio")
    from worldstudio import robot_loads as rl
    from worldstudio import urdf_builder as ub

    r = ub.build(SPEC, parts, [], tmp_path / "o4", MATS)
    d = rl.describe(__import__("pathlib").Path(r["urdf"]))
    assert [j["name"] for j in d["joints"]] == ["j1"]
    res = rl.analyse(__import__("pathlib").Path(r["urdf"]), "link1", q={"j1": np.pi / 2})
    m = 2700 * 0.1 * 0.1 * 0.4
    assert abs(res["joint_torque"]["j1"]) == pytest.approx(m * 9.81 * 0.2, rel=1e-3)  # the link lies along x: arm 0.2 m


def test_mistakes(parts, tmp_path):
    from worldstudio import urdf_builder as ub

    with pytest.raises(ValueError, match="two links"):
        ub.build({"links": [{"name": "a", "parts": [0]}, {"name": "a", "parts": [1], "parent": "a"}]}, parts, [], tmp_path / "e", MATS)
    with pytest.raises(ValueError, match="in two links"):
        ub.build({"links": [{"name": "a", "parts": [0]}, {"name": "b", "parts": [0], "parent": "a", "joint": {"origin_mm": [0, 0, 0], "axis": [0, 0, 1]}}]}, parts, [], tmp_path / "e", MATS)
    with pytest.raises(ValueError, match="origin"):
        ub.build({"links": [{"name": "a", "parts": [0]}, {"name": "b", "parts": [1], "parent": "a", "joint": {"axis": [0, 0, 1]}}]}, parts, [], tmp_path / "e", MATS)


def _l_parts(tmp_path, screw=False, fine=0):
    """An L of two boxes (0.3 along x, then 0.3 up), each face tessellated on its own as a CAD file has it (no shared vertices);
    `screw`: a 4 mm cube beside them; `fine`: each box subdivided that many times (many triangles)."""
    import trimesh

    def cad(m):
        for _ in range(fine):
            m = m.subdivide()
        v, f = np.asarray(m.vertices), np.asarray(m.faces)
        return v[f].reshape(-1, 3).astype(np.float32), np.arange(len(f) * 3, dtype=np.int32).reshape(-1, 3)  # every triangle its own

    a = trimesh.creation.box((0.3, 0.05, 0.05)); a.apply_translation((0.15, 0, 0))
    b = trimesh.creation.box((0.05, 0.05, 0.3)); b.apply_translation((0.275, 0, 0.175))
    arrs = {}
    shapes = [a, b] + ([trimesh.creation.box((0.004, 0.004, 0.004))] if screw else [])
    for i, m in enumerate(shapes):
        arrs[f"v{i}"], arrs[f"f{i}"] = cad(m)
    np.savez(tmp_path / "l.npz", **arrs)
    return np.load(tmp_path / "l.npz"), len(shapes)


def _l_spec(n, **kw):
    return {"name": "lshape", "links": [{"name": "base", "parts": list(range(n)), "material": "m"}], **kw}


def test_collision_per_part_follows_an_l_where_one_hull_fills_it(tmp_path):
    from worldstudio import urdf_builder as ub

    meshes, n = _l_parts(tmp_path)
    hull = ub.build(_l_spec(n), meshes, [], tmp_path / "hull", MATS, collision="hull")["links"][0]
    parts = ub.build(_l_spec(n), meshes, [], tmp_path / "parts", MATS)["links"][0]   # (the default)
    assert hull["collision_pieces"] == 1 and hull["collision_volume_ratio"] > 1.8      # the hull fills the L's corner
    assert parts["collision"] == "parts" and parts["collision_pieces"] == 2 and parts["collision_volume_ratio"] < 1.15
    urdf = (tmp_path / "parts" / "lshape.urdf").read_text()
    assert urdf.count("<collision>") == 2 and "meshes/collision/base_0.stl" in urdf and "meshes/collision/base_1.stl" in urdf
    assert not (tmp_path / "parts" / "meshes" / "collision" / "base.stl").exists()


def test_decompose_and_small_parts(tmp_path):
    pytest.importorskip("vhacdx")
    from worldstudio import urdf_builder as ub

    meshes, n = _l_parts(tmp_path, screw=True)
    r = ub.build(_l_spec(n), meshes, [], tmp_path / "p", MATS)
    row = r["links"][0]
    assert row["collision_pieces"] == 2 and any("small part" in w for w in r["warnings"])    # the 4 mm cube left out
    d = ub.build(_l_spec(n), meshes, [], tmp_path / "d", MATS, collision="decompose")["links"][0]
    assert d["collision"] == "decompose" and 2 <= d["collision_pieces"] <= ub.MAX_HULLS and d["collision_volume_ratio"] < 1.5


def test_visual_mesh_welded_and_within_its_budget(tmp_path):
    import trimesh

    from worldstudio import urdf_builder as ub

    meshes, n = _l_parts(tmp_path, fine=4)
    r = ub.build(_l_spec(n, visual_max_tris=2000), meshes, [], tmp_path / "v", MATS)["links"][0]
    assert r["cad_tris"] > 2000 >= r["visual_tris"] > 100
    m = trimesh.load(tmp_path / "v" / "meshes" / "visual" / "base.stl")
    assert len(m.faces) == r["visual_tris"] and m.volume > 0                                 # outward
    full = ub.build(_l_spec(n), meshes, [], tmp_path / "full", MATS, visual_max_tris=0)["links"][0]
    assert full["visual_tris"] == full["cad_tris"]                                           # 0: as the CAD has it, welded
    # welded: a part closed again (the CAD's triangles share no vertices, so unwelded it has an open edge at every triangle;
    # two parts that touch, as the L's, meet along shared edges: not one closed surface, and need not be for a visual)
    one = ub.build(_l_spec(1), meshes, [], tmp_path / "one", MATS, visual_max_tris=0)["links"][0]
    assert one["visual_watertight"] and not trimesh.Trimesh(meshes["v0"], meshes["f0"], process=False).is_watertight
    assert r["mass_kg"] == pytest.approx(2700 * (0.3 * 0.05 * 0.05 + 0.05 * 0.05 * 0.3), rel=1e-3)   # mass from the CAD, not the visual
    with pytest.raises(ValueError, match="collision is one of"):
        ub.build(_l_spec(n), meshes, [], tmp_path / "e", MATS, collision="spheres")


def test_several_collision_pieces_load(tmp_path):
    pytest.importorskip("pinocchio")
    from worldstudio import robot_loads as rl
    from worldstudio import urdf_builder as ub

    meshes, n = _l_parts(tmp_path)
    spec = {"name": "two", "links": [{"name": "base", "parts": [0], "material": "m"},
                                      {"name": "arm", "parts": [1], "material": "m", "parent": "base",
                                       "joint": {"name": "j", "axis": [0, 0, 1], "origin_mm": [275, 0, 25]}}]}
    r = ub.build(spec, meshes, [], tmp_path / "t", MATS, collision="decompose")
    assert [j["name"] for j in rl.describe(__import__("pathlib").Path(r["urdf"]))["joints"]] == ["j"]


def test_command_line(tmp_path):
    import json

    from worldstudio import urdf_builder as ub

    meshes, n = _l_parts(tmp_path)
    cad = tmp_path / "cad"
    cad.mkdir()
    np.savez(cad / "meshes.npz", **{k: meshes[k] for k in meshes.files})
    spec = _l_spec(n)
    spec["links"][0]["material"] = "aluminium 6061-T6"
    (tmp_path / "spec.json").write_text(json.dumps(spec))
    assert ub.main([str(tmp_path / "spec.json"), str(cad), str(tmp_path / "out"), "--visual-max-tris", "500"]) == 0
    assert (tmp_path / "out" / "lshape.urdf").is_file() and len(list((tmp_path / "out" / "meshes" / "collision").glob("*.stl"))) == 2
