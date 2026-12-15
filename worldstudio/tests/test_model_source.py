"""Mesh models: a folder of STL files and a URDF with joints become parts like a STEP scan's; a pose moves them; the arm's statics."""
import json

import numpy as np
import pytest

pytest.importorskip("trimesh")

URDF = """<robot name="two">
 <link name="base"><inertial><origin xyz="0 0 0"/><mass value="1"/><inertia ixx="1" iyy="1" izz="1" ixy="0" ixz="0" iyz="0"/></inertial>
  <visual><geometry><mesh filename="meshes/base.stl"/></geometry></visual></link>
 <link name="arm"><inertial><origin xyz="0.1 0 0"/><mass value="2"/><inertia ixx="1" iyy="1" izz="1" ixy="0" ixz="0" iyz="0"/></inertial>
  <visual><geometry><mesh filename="meshes/arm.stl"/></geometry></visual></link>
 <joint name="j1" type="revolute"><parent link="base"/><child link="arm"/><origin xyz="0 0 0.1"/><axis xyz="0 1 0"/>
  <limit lower="-3" upper="3" effort="10" velocity="1"/></joint>
</robot>"""


@pytest.fixture()
def model(tmp_path):
    import trimesh

    d = tmp_path / "m" / "meshes"
    d.mkdir(parents=True)
    trimesh.creation.box(extents=(0.1, 0.1, 0.1)).export(d / "base.stl")
    b = trimesh.creation.box(extents=(0.2, 0.04, 0.04))
    b.apply_translation((0.1, 0, 0))
    b.export(d / "arm.stl")
    (tmp_path / "m" / "two.urdf").write_text(URDF)
    return tmp_path / "m"


def test_a_folder_of_stl_files_is_a_model_of_parts(model, tmp_path):
    from worldstudio import model_source as ms

    info = ms.scan_stl_dir(model / "meshes", tmp_path / "out", log=lambda *a: None)
    assert sorted(p["name"] for p in info["parts"]) == ["arm", "base"]
    base = next(p for p in info["parts"] if p["name"] == "base")
    assert base["vol_cm3"] == pytest.approx(1000.0, rel=1e-3)  # 10 cm cube
    assert base["watertight"]
    arr = np.load(tmp_path / "out" / "meshes.npz")
    assert arr[f"v{base['id']}"].shape[1] == 3 and f"c{base['id']}" in arr.files


def test_a_urdf_gives_parts_joints_and_a_pose(model, tmp_path):
    from worldstudio import model_source as ms

    out = tmp_path / "out"
    info = ms.scan_urdf(model / "two.urdf", out, log=lambda *a: None)
    arm = next(p for p in info["parts"] if p["name"] == "arm")
    assert arm["link"] == "arm"
    x0 = arm["bbox_mm"][3]
    assert x0 == pytest.approx(200.0, abs=0.5)  # the arm reaches 0.2 m along x
    ms.repose(out, {"j1": np.pi / 2})  # about y: the arm swings to point down (-z) or up
    arm2 = next(p for p in json.loads((out / "parts.json").read_text())["parts"] if p["name"] == "arm")
    assert arm2["bbox_mm"][3] - arm2["bbox_mm"][0] == pytest.approx(40.0, abs=0.5)  # it stands along z now: 40 mm across in x, 200 mm tall
    assert arm2["bbox_mm"][5] - arm2["bbox_mm"][2] == pytest.approx(200.0, abs=0.5)
    assert ms.load_model(out)["pose"]["j1"] == pytest.approx(np.pi / 2)


def test_the_statics_of_a_horizontal_arm(model, tmp_path):
    from worldstudio import model_source as ms

    out = tmp_path / "out"
    ms.scan_urdf(model / "two.urdf", out, log=lambda *a: None)
    m = ms.load_model(out)
    r = ms.statics(m, {"j1": 0.0}, "base", payload_kg=0.0, payload_com_m=(0.2, 0, 0))
    t = next(x for x in r["torques"] if x["joint"] == "j1")
    assert t["arm_nm"] == pytest.approx(2 * 9.81 * 0.1, rel=1e-3)  # 2 kg with its centre 0.1 m out
    assert t["per_kg_nm"] == pytest.approx(9.81 * 0.2, rel=1e-3)  # a kilogram 0.2 m out
    up = ms.statics(m, {"j1": -np.pi / 2}, "base")  # swung to point straight up or down: no moment about the joint
    assert next(x for x in up["torques"])["arm_nm"] < 1e-6


def test_actuator_limits_from_the_motor_data():
    """peak = motor torque x current x ratio x efficiency; rated = peak x hold; an explicit effort_limit wins; motor and ratio go together."""
    import numpy as np
    from pathlib import Path

    from robotnode.actuator import ActuatorSpec, actuator_arrays

    args = (["a", "b"], np.array([99.0, 99.0]), np.array([3.0, 3.0]), Path("."))
    a = actuator_arrays(ActuatorSpec(motor_torque=[0.65, 0.45], ratio=[20, 4], current=0.85, hold=[0.8, 0.7], efficiency=0.8), *args)
    assert np.allclose(a["effort_limit"], [0.65 * 0.85 * 20 * 0.8, 0.45 * 0.85 * 4 * 0.8])
    assert np.allclose(a["rated_torque"], a["effort_limit"] * [0.8, 0.7])
    b = actuator_arrays(ActuatorSpec(motor_torque=1.0, ratio=10, effort_limit=[7.0, 8.0]), *args)  # given: kept
    assert np.allclose(b["effort_limit"], [7.0, 8.0]) and np.allclose(b["rated_torque"], [7.0, 8.0])  # hold 1: rated = peak
    m = actuator_arrays(ActuatorSpec(motor_peak=[4.0, 1.4], motor_rated=[1.2, 0.5], ratio=[9, 10], efficiency=0.9, current=0.5), *args)  # two ratings
    assert np.allclose(m["effort_limit"], [4.0 * 0.5 * 9 * 0.9, 1.4 * 0.5 * 10 * 0.9]) and np.allclose(m["rated_torque"], [1.2 * 9 * 0.9, 0.5 * 10 * 0.9])
    assert np.allclose(a["motor_peak"], [0.65, 0.45]) and np.allclose(a["motor_rated"], np.array([0.65, 0.45]) * 0.85 * [0.8, 0.7])  # the one-rating form, as two
    c = actuator_arrays(ActuatorSpec(), *args)  # no motor: the URDF's effort, no rated torque
    assert np.allclose(c["effort_limit"], 99.0) and np.isnan(c["rated_torque"]).all()
    try:
        actuator_arrays(ActuatorSpec(motor_torque=1.0), *args)
    except ValueError as e:
        assert "go together" in str(e)
    else:
        raise AssertionError("a motor without a ratio must be refused")


def test_a_project_folder_with_designs_is_the_design_folder(tmp_path):
    """The Design tab lists the design files beside a project.yaml that has some (examples/design_check), else the workspace's design/."""
    from pathlib import Path
    from types import SimpleNamespace

    from worldstudio.design_web import _spec_dir

    (tmp_path / "p").mkdir()
    app = SimpleNamespace(project=SimpleNamespace(path=str(tmp_path / "p" / "project.yaml")), _sketch_lib_dir=lambda: tmp_path / "sketches")
    assert _spec_dir(app) == tmp_path / "design"
    (tmp_path / "p" / "a.design.yaml").write_text("urdf: x.urdf\n")
    assert _spec_dir(app) == (tmp_path / "p").resolve()
    real = Path(__file__).resolve().parents[2] / "examples" / "design_check" / "project.yaml"
    from robotnode.project import load_project

    assert load_project(real).robots  # the example's project loads
