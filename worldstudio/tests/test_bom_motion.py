"""bom_motion: joints moving an assembly's parts, the axes of a part's cylinders, collisions between bodies (docs/bom-check-workflow.md)."""
import math

import numpy as np
import pytest

from worldstudio import bom_motion as bm


def box(lo, hi):
    (x0, y0, z0), (x1, y1, z1) = lo, hi
    V = np.array([[x, y, z] for x in (x0, x1) for y in (y0, y1) for z in (z0, z1)], float)
    F = np.array([[0, 1, 3], [0, 3, 2], [4, 6, 7], [4, 7, 5], [0, 4, 5], [0, 5, 1], [2, 3, 7], [2, 7, 6], [0, 2, 6], [0, 6, 4], [1, 5, 7], [1, 7, 3]])
    return V, F


def cylinder(r, h, n=64, axis="z", centre=(0, 0, 0)):
    a = np.linspace(0, 2 * np.pi, n, endpoint=False)
    ring = np.c_[r * np.cos(a), r * np.sin(a)]
    V = np.vstack([np.c_[ring, np.zeros(n)], np.c_[ring, np.full(n, h)]])
    F = np.array([[i, (i + 1) % n, n + i] for i in range(n)] + [[(i + 1) % n, n + (i + 1) % n, n + i] for i in range(n)])
    if axis == "x":
        V = V[:, [2, 0, 1]]
    return V + np.asarray(centre, float), F


def test_joints_move_their_bodies_through_the_chain():
    J = [{"name": "a", "type": "revolute", "parent": "", "point": [1, 0, 0], "dir": [0, 0, 1], "lo": -90, "hi": 90},
         {"name": "b", "type": "prismatic", "parent": "a", "point": [0, 0, 0], "dir": [1, 0, 0], "lo": None, "hi": None},
         {"name": "c", "type": "prismatic", "parent": "a", "point": [0, 0, 0], "dir": [0, 1, 0], "mimic": {"joint": "b", "ratio": -2.0, "offset": 1.0}}]
    T = bm.body_transforms(J, {"a": 90, "b": 3})
    p = np.array([2.0, 0, 0, 1])
    assert np.allclose(T["a"] @ p, [1, 1, 0, 1])                       # 90° about z through (1, 0, 0)
    assert np.allclose(T["b"] @ p, [1, 4, 0, 1])                       # then 3 along x, turned with its parent: +y
    q = bm.joint_values(J, {"a": 120, "b": 3})
    assert q["a"] == 90 and q["c"] == -5.0                             # clamped; the follower: -2 x 3 + 1
    parts = [{"id": 1, "group": "Arm / Base / x"}, {"id": 2, "group": "Arm / Link1 / x"}, {"id": 3, "group": "Arm / Link1 / y"}]
    J2 = [{"name": "j1", "subs": ["Link1"], "parts": [], "point": [0, 0, 0], "dir": [0, 0, 1]},
          {"name": "j2", "subs": [], "parts": [3], "point": [0, 0, 0], "dir": [0, 0, 1], "parent": "j1"}]
    assert bm.part_bodies(parts, J2) == {1: "", 2: "j1", 3: "j2"}      # single parts win over sub-assemblies


def test_loose_parts_follow_the_body_they_touch():
    parts = [{"id": 1, "group": "Arm / Base / a", "vol_cm3": 50}, {"id": 2, "group": "Arm / Link1 / a", "vol_cm3": 50},
             {"id": 3, "group": "Arm", "vol_cm3": 30},                                   # a bracket drawn at the top level
             {"id": 4, "group": "Arm / Base / s", "vol_cm3": 0.1, "kind": "small"},     # a screw in the bracket
             {"id": 5, "group": "Arm / Base / s", "vol_cm3": 0.1, "kind": "small"}]     # a screw holding base and link: stays
    J = [{"name": "j1", "subs": ["Link1"], "parts": [], "point": [0, 0, 0], "dir": [0, 0, 1]}]
    touching = {(2, 3), (3, 4), (1, 5), (2, 5)}
    b = bm.part_bodies(parts, J, touching)
    assert b[3] == "j1" and b[4] == "j1" and b[5] == "" and b[1] == ""


def test_cylinder_axes_found_on_a_mesh():
    V, F = cylinder(4.0, 10.0, axis="x", centre=(5, 2, -3))
    S = np.zeros(len(F), int)
    ax = bm.cylinder_axes(V, F, S)
    assert len(ax) == 1
    a = ax[0]
    assert abs(a["radius"] - 4.0) < 0.05 and abs(abs(a["dir"][0]) - 1) < 1e-3 and a["arc"] > 340
    assert np.allclose(a["point"], [10, 2, -3], atol=0.05)             # its middle, on the axis
    Vb, Fb = box((0, 0, 0), (1, 2, 3))
    assert bm.cylinder_axes(Vb, Fb, np.arange(len(Fb)) // 2) == []      # flat faces: no axis


def test_collisions_between_bodies_and_the_stop_found(tmp_path):
    pytest.importorskip("coal")
    # the base: a block; the slider: a block 2 mm to its right, sliding left; a screw in the slider (touching it: never a collision)
    meshes = {}
    for pid, (lo, hi) in {0: ((0, 0, 0), (10, 10, 10)), 1: ((12, 0, 0), (20, 10, 10)), 2: ((20, 4, 4), (25, 6, 6))}.items():
        V, F = box(lo, hi)
        meshes[f"v{pid}"], meshes[f"f{pid}"] = (V * 1e-3).astype(np.float32), F.astype(np.int32)
    np.savez(tmp_path / "meshes.npz", **meshes)
    parts = [{"id": 0, "name": "base", "group": "A / Base / x"}, {"id": 1, "name": "slider", "group": "A / Slide / x"},
             {"id": 2, "name": "screw", "group": "A / Slide / x"}]
    M = bm.CollisionModel(parts, tmp_path / "meshes.npz")
    assert (1, 2) in M.touching
    J = [{"name": "s", "type": "prismatic", "parent": "", "subs": ["Slide"], "parts": [], "point": [0, 0, 0], "dir": [-1, 0, 0], "lo": 0, "hi": 10}]
    r0 = M.check(J, {"s": 0}, clearance=3.0)
    assert not r0["hits"] and r0["near"][0]["names"] == ["base", "slider"] and abs(r0["near"][0]["mm"] - 2.0) < 1e-6
    r1 = M.check(J, {"s": 2.5}, clearance=0.0)
    assert r1["hits"] and r1["hits"][0]["names"] == ["base", "slider"]
    s = M.sweep(J, {"s": 0}, "s", 0, 10, 41)                            # it meets the base after 2 mm
    assert s["stop_up"] and 2.0 <= s["stop_up"]["q"] <= 2.5 and s["stop_down"] is None


def test_one_limit_alone_holds():
    J = [{"name": "a", "type": "revolute", "point": [0, 0, 0], "dir": [0, 0, 1], "lo": -30, "hi": None},
         {"name": "b", "type": "prismatic", "point": [0, 0, 0], "dir": [0, 0, 1], "lo": None, "hi": 20}]
    q = bm.joint_values(J, {"a": -90, "b": 45})
    assert q == {"a": -30, "b": 20} and bm.joint_values(J, {"a": 300, "b": -80}) == {"a": 300, "b": -80}   # (the other side free)
    assert bm.limits(J[0]) == (-30, 180) and bm.limits(J[1]) == (-50, 20) and bm.limits({"lo": None, "hi": None}) == (None, None)
    assert bm.limits({"lo": 200, "hi": None}) == (200, 560) and bm.limits({"type": "prismatic", "lo": None, "hi": -60}) == (-160, -60)
