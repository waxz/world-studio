"""The loads a robot puts on a link, against hand statics: a horizontal arm held by one joint about y."""
import numpy as np
import pytest

pytest.importorskip("pinocchio")

URDF = """<robot name="r"><link name="base"/>
<link name="l1"><inertial><origin xyz="0.5 0 0"/><mass value="2"/><inertia ixx="0.01" iyy="0.01" izz="0.01" ixy="0" ixz="0" iyz="0"/></inertial></link>
<link name="l2"><inertial><origin xyz="0.5 0 0"/><mass value="1"/><inertia ixx="0.01" iyy="0.01" izz="0.01" ixy="0" ixz="0" iyz="0"/></inertial></link>
<joint name="j1" type="revolute"><parent link="base"/><child link="l1"/><origin xyz="0 0 0"/><axis xyz="0 1 0"/><limit lower="-3" upper="3" effort="100" velocity="3"/></joint>
<joint name="j2" type="revolute"><parent link="l1"/><child link="l2"/><origin xyz="1 0 0"/><axis xyz="0 1 0"/><limit lower="-3" upper="3" effort="100" velocity="3"/></joint></robot>"""


@pytest.fixture()
def urdf(tmp_path):
    p = tmp_path / "r.urdf"
    p.write_text(URDF)
    return p


def test_link_carrying_a_child_and_a_payload(urdf):
    from worldstudio import robot_loads as rl

    r = rl.analyse(urdf, "l1", payload=dict(mass=0.5, com=[1, 0, 0], link="l1"))
    g = 9.81
    assert np.allclose(r["body_accel"], [0, 0, -g], atol=1e-6)  # at rest: the weight's direction
    (k,) = r["children"]
    assert k["joint"] == "j2" and np.allclose(k["point_mm"], [1000, 0, 0], atol=1e-6)
    assert np.allclose(k["force"], [0, 0, -g], atol=1e-6)  # the child's weight
    assert np.allclose(k["moment"], [0, 0.5 * g, 0], atol=1e-6)  # about the joint: its centre of mass 0.5 m out
    assert np.allclose(r["payload"]["force"], [0, 0, -0.5 * g], atol=1e-6)
    # the joint carries everything: 2 + 1 + 0.5 kg up, and the moment of all their weights about it
    assert np.allclose(r["reaction"]["force"], [0, 0, 3.5 * g], atol=1e-6)
    assert np.allclose(r["reaction"]["moment"], [0, -(2 * 0.5 + 1 * 1.5 + 0.5 * 1.0) * g, 0], atol=1e-5)
    assert abs(r["joint_torque"]["j1"]) == pytest.approx((2 * 0.5 + 1 * 1.5 + 0.5 * 1.0) * g, rel=1e-6)


def test_free_body_balances(urdf):
    """Reaction + the loads on the link (child, payload, own weight) must sum to zero: the link is in equilibrium."""
    from worldstudio import robot_loads as rl

    r = rl.analyse(urdf, "l1", q=dict(j1=0.4, j2=-0.7), v=1.0, a=2.0, payload=dict(mass=0.5, com=[1, 0, 0], link="l1"))
    F = np.asarray(r["reaction"]["force"]) + r["mass_kg"] * np.asarray(r["body_accel"])
    F = F + sum(np.asarray(k["force"]) for k in r["children"]) + np.asarray(r["payload"]["force"])
    assert np.allclose(F, 0, atol=1e-6)


def test_alignment_moves_and_turns_the_loads(urdf):
    from worldstudio import robot_loads as rl

    a = rl.analyse(urdf, "l1", payload=dict(mass=0.5, com=[1, 0, 0], link="l1"), align=dict(xyz_mm=[100, 0, 0], rpy_deg=[0, 0, 90]))
    g = 9.81
    assert np.allclose(a["origin_mm"], [100, 0, 0], atol=1e-6)
    assert np.allclose(a["children"][0]["point_mm"], [100, 1000, 0], atol=1e-6)  # the joint 1 m out along x, turned to y
    assert np.allclose(a["children"][0]["force"], [0, 0, -g], atol=1e-6)  # gravity stays down: a turn about z
