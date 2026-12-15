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
