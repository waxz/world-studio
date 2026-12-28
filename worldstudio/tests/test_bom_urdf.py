"""bom_urdf and bom_motion.find_axes: a simulation model from an assembly's joints; a joint's axis found among its parts' cylinders."""
import math
import xml.etree.ElementTree as ET

import numpy as np
import pytest

from worldstudio import bom_motion as bm
from worldstudio.bom_urdf import category, motor_mass

from test_bom_motion import box, cylinder


def test_motor_masses_and_categories():
    lib = {"damiao_dm_j4310_2ec": {"name": "DAMIAO DM-J4310-2EC V1.1", "mass": 0.300},
           "damiao_dm_j4340p_2ec_24v": {"name": "DAMIAO DM-J4340P-2EC (24 V)", "mass": 0.375},
           "damiao_dm_j4340_2ec": {"name": "DAMIAO DM-J4340-2EC", "mass": 0.362}, "robstride_rs00": {"name": "RobStride RS00", "mass": 0.31}}
    assert motor_mass("DM-J4310", lib)[0] == 0.300
    assert motor_mass("DM-J4340P", lib)[0] == 0.375 and motor_mass("DM-J4340", lib)[0] == 0.362   # the P not taken for the plain one
    assert motor_mass("9-M-RS00", lib)[0] == 0.31 and motor_mass("01_Finger", lib) is None
    assert category("🖨️ 3D Printed Parts") == "printed" and category("🔩 CNC Machined Metal Parts") == "metal" and category("Purchased") == "bought"


def _assembly(tmp_path, pieces):
    meshes = {}
    for pid, (V, F) in pieces.items():
        meshes[f"v{pid}"], meshes[f"f{pid}"] = (np.asarray(V) * 1e-3).astype(np.float32), np.asarray(F, np.int32)
        meshes[f"s{pid}"] = np.zeros(len(F), np.int32)
    np.savez(tmp_path / "meshes.npz", **meshes)
    return tmp_path / "meshes.npz"


def test_model_with_a_follower_and_typed_masses(tmp_path):
    pytest.importorskip("trimesh")
    pytest.importorskip("coal")
    from worldstudio.bom_urdf import build_model

    mp = _assembly(tmp_path, {0: box((0, 0, 0), (40, 40, 10)), 1: box((0, 0, 20), (10, 10, 30)), 2: box((20, 0, 20), (30, 10, 30))})
    parts = [{"id": 0, "name": "plate", "group": "A / Base / x"}, {"id": 1, "name": "crank", "group": "A / Crank / x"},
             {"id": 2, "name": "slider", "group": "A / Slide / x"}]
    joints = [{"name": "crank_j", "type": "revolute", "parent": "", "subs": ["Crank"], "parts": [], "point": [5, 5, 20], "dir": [0, 0, 1], "lo": -90, "hi": 90, "effort": 3},
              {"name": "slide_j", "type": "prismatic", "parent": "", "subs": ["Slide"], "parts": [], "point": [25, 5, 20], "dir": [1, 0, 0], "lo": 0, "hi": 20,
               "mimic": {"joint": "crank_j", "ratio": 0.5, "offset": 1.0}}]
    lines = [{"section": "CNC Machined Metal Parts", "parts": ["plate"]}, {"section": "3D Printed Parts", "parts": ["crank"]}]
    M = bm.CollisionModel(parts, mp)
    r = build_model(parts, mp, joints, M.touching, tmp_path / "model", lines, {"collision": "hull", "part_masses": {"slider": 0.25},
                                                                              "densities": {"metal": 2700}}, name="t")
    root = ET.parse(r["urdf"]).getroot()
    js = {j.get("name"): j for j in root.findall("joint")}
    assert js["crank_j"].get("type") == "revolute" and js["slide_j"].get("type") == "prismatic"
    lim = js["slide_j"].find("limit")
    assert float(lim.get("lower")) == 0 and abs(float(lim.get("upper")) - 0.02) < 1e-9                 # mm -> m
    mi = js["slide_j"].find("mimic")
    assert mi.get("joint") == "crank_j" and abs(float(mi.get("multiplier")) - 0.5 * 1e-3 / (math.pi / 180)) < 1e-6   # mm a degree -> m a radian
    assert abs(float(mi.get("offset")) - 1e-3) < 1e-9
    kg = {l["link"]: l["kg"] for l in r["links"]}
    assert abs(kg["base"] - 2700 * 0.04 * 0.04 * 0.01) < 1e-3                                           # metal at the density given
    assert abs(kg["slide_j_link"] - 0.25) < 1e-6                                                          # typed in
    assert r["zip"].endswith(".zip") and (tmp_path / "model.zip").is_file()


def test_find_axes_prefers_the_axis_the_body_turns_about(tmp_path):
    pytest.importorskip("coal")
    # the moving body: a shaft (r 4 mm, along z, at the origin) and an arm; the base: two blocks 0.3 mm either side of the shaft in y,
    # and a decoy cylinder at x = 50 (turning about it carries the shaft 4.4 mm along y, into one block or the other)
    mp = _assembly(tmp_path, {0: cylinder(4.0, 10.0, n=96), 1: box((4.0, 5.0, 2.0), (30.0, 8.0, 8.0)),
                              2: box((-1.0, 4.3, 2.0), (1.0, 10.0, 8.0)), 4: box((-1.0, -10.0, 2.0), (1.0, -4.3, 8.0)),
                              3: cylinder(3.0, 10.0, n=96, centre=(50.0, 0.0, 0.0))})
    parts = [{"id": 0, "name": "shaft", "group": "A / Arm / x"}, {"id": 1, "name": "arm", "group": "A / Arm / x"},
             {"id": 2, "name": "block", "group": "A / Base / x"}, {"id": 4, "name": "block", "group": "A / Base / x"},
             {"id": 3, "name": "post", "group": "A / Base / x"}]
    M = bm.CollisionModel(parts, mp)
    ax = bm.find_axes(M, np.load(mp), [], {"name": "j", "parent": "", "subs": ["Arm"], "parts": [], "point": [0, 0, 0], "dir": [0, 0, 1]})
    best = ax[0]
    assert best["part_name"] == "shaft" and best["turns"] and np.allclose(best["point"][:2], [0, 0], atol=0.05)
    decoy = next(a for a in ax if a["part_name"] == "post")
    assert not decoy["turns"]


def test_simulation_moves_holds_and_says_saturation(tmp_path):
    pytest.importorskip("mujoco")
    pytest.importorskip("trimesh")
    pytest.importorskip("coal")
    from worldstudio.bom_sim import simulate
    from worldstudio.bom_urdf import build_model

    # a base and an arm on a horizontal hinge (y), 120 mm of aluminium out to the side: gravity pulls it down
    mp = _assembly(tmp_path, {0: box((-20, -20, -20), (20, 20, 0)), 1: box((0, -10, 10), (120, 10, 30))})
    parts = [{"id": 0, "name": "base", "group": "A / Base / x"}, {"id": 1, "name": "arm", "group": "A / Arm / x"}]
    lines = [{"section": "CNC Machined Metal Parts", "parts": ["base", "arm"]}]
    M = bm.CollisionModel(parts, mp)
    def run(effort, target):
        joints = [{"name": "j", "type": "revolute", "parent": "", "subs": ["Arm"], "parts": [], "point": [0, 0, 20], "dir": [0, 1, 0],
                   "lo": -90, "hi": 90, "effort": effort}]
        r = build_model(parts, mp, joints, M.touching, tmp_path / f"m{effort}", lines, {"collision": "hull"}, name="t")
        return simulate(r["urdf"], {"j": target}, 2.0)
    strong = run(20.0, 20.0)["joints"][0]
    assert abs(strong["reached"] - 20.0) < 1.5 and not strong["saturated"]     # it gets there (the arm weighs 0.13 kg: 0.08 N m)
    weak = run(0.02, 0.0)["joints"][0]
    assert weak["saturated"] and abs(weak["reached"]) > 15                      # 0.02 N m cannot hold 0.08 N m: it sags (still going at 2 s)


def test_names_with_spaces_and_one_sided_limits(tmp_path):
    pytest.importorskip("mujoco")
    pytest.importorskip("trimesh")
    pytest.importorskip("coal")
    from worldstudio.bom_sim import simulate
    from worldstudio.bom_urdf import build_model

    mp = _assembly(tmp_path, {0: box((0, 0, 0), (240, 40, 10)), 1: box((0, 0, 20), (40, 40, 60)), 2: box((100, 0, 20), (140, 40, 60)), 3: box((200, 0, 20), (240, 40, 60))})
    parts = [{"id": i, "name": n, "group": f"A / {n} / x"} for i, n in enumerate(["Base", "Left", "Right", "Free"])]
    J = lambda n, s, x, **k: {"name": n, "type": "revolute", "parent": "", "subs": [s], "parts": [], "point": [x, 20, 20], "dir": [0, 0, 1], "lo": None, "hi": None, "effort": 3, **k}  # noqa: E731
    joints = [J("left finger", "Left", 20, lo=-30), J("right finger", "Right", 120, lo=-90, hi=90, mimic={"joint": "left finger", "ratio": -1.0, "offset": 0.0}),
              J("spin", "Free", 220), J("ghost", "Nothing", 0, lo=-1, hi=1)]
    M = bm.CollisionModel(parts, mp)
    r = build_model(parts, mp, joints, M.touching, tmp_path / "model", [], {"collision": "hull"}, name="t")
    js = {j.get("name"): j for j in ET.parse(r["urdf"]).getroot().findall("joint")}
    assert js["right_finger"].find("mimic").get("joint") == "left_finger"
    lim = js["left_finger"].find("limit")
    assert js["left_finger"].get("type") == "revolute" and abs(float(lim.get("lower")) + math.radians(30)) < 1e-5 and abs(float(lim.get("upper")) - math.pi) < 1e-5
    assert js["spin"].get("type") == "continuous" and any("left finger" in w and "high limit" in w for w in r["warnings"])
    got = {j["name"]: j["reached"] for j in simulate(r["urdf"], {"left_finger": 20.0}, 1.0)["joints"]}
    assert abs(got["left_finger"] - 20) < 1 and abs(got["right_finger"] + 20) < 2   # the follower moves
    # a leader that moves no part: said, and no <mimic> to a joint that is not there
    joints[1]["mimic"]["joint"] = "ghost"
    r = build_model(parts, mp, joints, M.touching, tmp_path / "model", [], {"collision": "hull"}, name="t")
    assert ET.parse(r["urdf"]).getroot().find(".//mimic") is None and any("follows ghost" in w for w in r["warnings"])
