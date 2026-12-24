"""robotnode.drive_arch: the tip's apparent mass and give, against closed forms (docs/hybrid-drive-analysis.md)."""
import numpy as np
import pytest

pytest.importorskip("pinocchio")

from robotnode.control.kinematics import Kinematics  # noqa: E402
from robotnode.drive_arch import analyse  # noqa: E402

L, M_LINK = 0.5, 1.5

ONE_JOINT = f"""<robot name="one"><link name="base"/>
<link name="arm"><inertial><origin xyz="{L} 0 0"/><mass value="{M_LINK}"/><inertia ixx="1e-9" iyy="1e-9" izz="1e-9" ixy="0" ixz="0" iyz="0"/></inertial></link>
<link name="tip"/>
<joint name="j1" type="revolute"><parent link="base"/><child link="arm"/><axis xyz="0 1 0"/><limit lower="-3" upper="3" effort="10" velocity="1"/></joint>
<joint name="jt" type="fixed"><parent link="arm"/><child link="tip"/><origin xyz="{L} 0 0"/></joint></robot>"""

TWO_LINK = """<robot name="two"><link name="base"/>
<link name="a"><inertial><origin xyz="0.4 0 0"/><mass value="2"/><inertia ixx="1e-9" iyy="1e-9" izz="1e-9" ixy="0" ixz="0" iyz="0"/></inertial></link>
<link name="b"><inertial><origin xyz="0.3 0 0"/><mass value="1"/><inertia ixx="1e-9" iyy="1e-9" izz="1e-9" ixy="0" ixz="0" iyz="0"/></inertial></link>
<link name="tip"/>
<joint name="j1" type="revolute"><parent link="base"/><child link="a"/><axis xyz="0 1 0"/><limit lower="-3" upper="3" effort="10" velocity="1"/></joint>
<joint name="j2" type="revolute"><parent link="a"/><child link="b"/><origin xyz="0.4 0 0"/><axis xyz="0 1 0"/><limit lower="-3" upper="3" effort="10" velocity="1"/></joint>
<joint name="jt" type="fixed"><parent link="b"/><child link="tip"/><origin xyz="0.3 0 0"/></joint></robot>"""


def kin_of(tmp_path, xml, joints):
    f = tmp_path / "r.urdf"
    f.write_text(xml)
    return Kinematics(f, joints, "tip")


def test_a_point_mass_on_one_joint_gives_the_closed_forms(tmp_path):
    kin = kin_of(tmp_path, ONE_JOINT, ["j1"])
    jref = 0.0096
    r = analyse(kin, [0.0], [jref], [50.0], "z")
    # the apparent mass at the tip: the link's mass plus the rotor's J_ref / L^2 (about 0.04 kg, the report's figure)
    assert r["mass"]["links"] == pytest.approx(M_LINK, rel=1e-6)
    assert r["mass"]["total"] == pytest.approx(M_LINK + jref / L**2, rel=1e-6)
    assert r["mass"]["rotors"] == pytest.approx(jref / L**2, rel=1e-6)
    assert jref / L**2 == pytest.approx(0.0384)
    # 10 N at the tip of a joint 50 N m/rad stiff, L = 0.5 m: L^2 / k x F = 50 mm (the report's example)
    assert r["compliance"]["give_mm_per_n"] * 10 == pytest.approx(50.0, rel=1e-6)
    assert r["joints"][0]["give_share"] == pytest.approx(1.0)


def test_a_rigid_wrist_joint_adds_no_give_and_the_shares_add_up(tmp_path):
    kin = kin_of(tmp_path, TWO_LINK, ["j1", "j2"])
    q = [0.3, -0.5]
    soft = analyse(kin, q, [0.01, 0.01], [50.0, 50.0], "z")
    stiff = analyse(kin, q, [0.01, 0.01], [50.0, None], "z")   # J2 rigid
    assert stiff["compliance"]["rigid_joints"] == [1]
    assert stiff["compliance"]["give_mm_per_n"] < soft["compliance"]["give_mm_per_n"]
    assert sum(j["give_share"] for j in soft["joints"]) == pytest.approx(1.0)
    assert stiff["joints"][1]["give_share"] == 0.0
    # the give along u is u^T J K^-1 J^T u: from the Jacobian directly
    J = kin.jacobian(np.array(q))[:3]
    assert soft["compliance"]["give_mm_per_n"] / 1e3 == pytest.approx(float(np.array([0, 0, 1.0]) @ J @ np.diag([1 / 50, 1 / 50]) @ J.T @ np.array([0, 0, 1.0])))


def test_the_apparent_mass_matches_the_operational_space_inertia(tmp_path):
    kin = kin_of(tmp_path, TWO_LINK, ["j1", "j2"])
    q = [0.4, 0.9]
    r = analyse(kin, q, [0.02, 0.005], [100.0, 100.0], "x")
    M = kin.mass_matrix(np.array(q)) + np.diag([0.02, 0.005])
    J = kin.jacobian(np.array(q))
    lam = np.linalg.pinv(J @ np.linalg.inv(M) @ J.T)
    # a 2-joint arm moves the tip in a plane: the apparent mass along x is 1 / (x^T Jv M^-1 Jv^T x), and the 6 x 6 inertia's smaller
    # eigen-structure is damped; the closed form must equal the direct one
    Jv = J[:3]
    assert r["mass"]["total"] == pytest.approx(1.0 / float(np.array([1, 0, 0.0]) @ Jv @ np.linalg.inv(M) @ Jv.T @ np.array([1, 0, 0.0])))
    assert r["mass"]["total"] > r["mass"]["links"]
    assert len(r["lambda_diag"]) == 6 and lam.shape == (6, 6)


def test_a_heavier_gear_ratio_raises_the_apparent_mass(tmp_path):
    kin = kin_of(tmp_path, ONE_JOINT, ["j1"])
    jm = 1.5e-4
    light = analyse(kin, [0.0], [jm * 8**2], None, "z")["mass"]["total"]
    heavy = analyse(kin, [0.0], [jm * 100**2], None, "z")["mass"]["total"]
    assert heavy - M_LINK == pytest.approx(jm * 100**2 / L**2, rel=1e-6)   # 6 kg of rotor at the tip
    assert heavy > light


def test_bad_inputs_are_refused(tmp_path):
    kin = kin_of(tmp_path, ONE_JOINT, ["j1"])
    with pytest.raises(ValueError):
        analyse(kin, [0.0], [-1.0])
    with pytest.raises(ValueError):
        analyse(kin, [0.0], [0.1], u=[0, 0, 0])
    with pytest.raises(ValueError):
        analyse(kin, [0.0], [0.1, 0.2])


def test_the_actuator_library_gives_joint_values_from_the_datasheet_and_flags_estimates():
    from robotnode import actuator_library as lib

    cat = {r["id"]: r for r in lib.catalog()}
    assert "cubemars_ak80_8_kv60" in cat and any(r["kind"] == "stepper" for r in cat.values())
    for r in cat.values():   # every entry gives a preset: inertia and torque are there
        p = lib.preset(r["id"])
        assert p["armature"] > 0 and p["peak_torque"] > 0 and p["kp"] > 0 and p["kd"] > 0 and p["mass"] != 0
    p = lib.preset("cubemars_ak80_8_kv60")
    assert p["armature"] == pytest.approx(1.2326e-4 * 64, rel=1e-3)        # rotor inertia x ratio^2
    assert p["friction"] == 0.75 and "friction" not in p["estimated"]       # the maker's back-drive torque
    assert p["motor_peak"] * p["ratio"] * p["efficiency"] == pytest.approx(25, rel=1e-2)
    assert "damping" in p["estimated"] and p["damping"] > 0
    s = lib.preset("pololu_nema17_42x38_2267", gearbox="planetary_10")
    assert s["ratio"] == 10 and s["rated_torque"] == pytest.approx(0.363 * 10 * 0.85, rel=1e-3)
    assert s["armature"] == pytest.approx(3.5e-6 * 100, rel=1e-3) and "friction" in s["estimated"] and "armature" in s["estimated"]
    assert lib.preset("pololu_nema17_42x38_2267", ratio=20)["armature"] == pytest.approx(3.5e-6 * 400, rel=1e-3)
    with pytest.raises(KeyError):
        lib.preset("nope")


def test_the_user_library_adds_edits_and_deletes_motors_and_states_override_the_rules(tmp_path):
    from robotnode import actuator_library as lib

    f = tmp_path / "actuators" / "library.yaml"
    assert not f.exists() and {r["origin"] for r in lib.catalog(f)} == {"builtin"}
    e = {"name": "My joint", "kind": "qdd", "ratio": 8, "peak_torque": 12, "rated_torque": 5, "rotor_inertia": 5e-5, "friction": 0.3, "damping": 0.01, "kp": 20, "kd": 0.5, "mass": 0.4}
    mid = lib.save_user(f, "My Joint!", e)
    assert mid == "my_joint" and f.is_file()
    rows = {r["id"]: r for r in lib.catalog(f)}
    assert rows["my_joint"]["origin"] == "user" and "cubemars_ak80_8_kv60" in rows
    p = lib.preset("my_joint", user=f)
    assert (p["friction"], p["damping"], p["kp"], p["kd"]) == (0.3, 0.01, 20, 0.5) and "friction" not in p["estimated"] and "damping" not in p["estimated"]
    assert p["armature"] == pytest.approx(5e-5 * 64)
    lib.save_user(f, "my_joint", {**e, "peak_torque": 14})                         # a save replaces
    assert lib.preset("my_joint", user=f)["peak_torque"] == 14
    kept = lib.save_user(f, "kept", {"name": "kept", "kind": "qdd", "ratio": 10, "rated_torque": 3, "armature": 0.02})   # a joint's own armature
    assert lib.preset(kept, ratio=20, user=f)["armature"] == pytest.approx(0.02 * 4)    # scales with the ratio squared
    for bad in ({**e, "kind": "x"}, {**e, "peak_torque": -1}, {**e, "rotor_inertia": None}, {"name": "s", "kind": "stepper", "rotor_inertia": 1e-6}):
        with pytest.raises(ValueError):
            lib.save_user(f, "bad", bad)
    with pytest.raises(ValueError, match="built-in"):
        lib.save_user(f, "cubemars_ak80_8_kv60", e)
    with pytest.raises(ValueError, match="built-in"):
        lib.delete_user(f, "cubemars_ak80_8_kv60")
    lib.delete_user(f, "my_joint")
    assert "my_joint" not in {r["id"] for r in lib.catalog(f)}
    assert {"damiao_dm_j8009_2ec", "damiao_dm_j4310_2ec"} <= {r["id"] for r in lib.catalog()}
    assert "armature" in lib.preset("damiao_dm_j8009p_2ec")["estimated"] and "armature" not in lib.preset("damiao_dm_j4310_2ec")["estimated"]   # only the second has a source


def test_a_drive_mass_change_puts_the_mass_on_the_parent_link_and_the_config_reads_the_derived_model(tmp_path):
    import xml.etree.ElementTree as ET

    from robotnode.config import from_dict
    from robotnode.drive_mass import apply_deltas, mass_delta

    urdf = tmp_path / "arm.urdf"
    urdf.write_text("""<robot name="a"><link name="root"/><joint name="fx" type="fixed"><parent link="root"/><child link="base"/></joint><link name="base"><inertial><origin xyz="0 0 0.1" rpy="0 0 0"/><mass value="2"/>
      <inertia ixx="0.01" iyy="0.01" izz="0.01" ixy="0" ixz="0" iyz="0"/></inertial></link>
      <link name="l1"><inertial><origin xyz="0 0 0.2"/><mass value="1"/><inertia ixx="0.01" iyy="0.01" izz="0.01" ixy="0" ixz="0" iyz="0"/></inertial></link>
      <joint name="j1" type="revolute"><parent link="base"/><child link="l1"/><origin xyz="0 0 0.3"/><axis xyz="0 0 1"/><limit lower="-3" upper="3" effort="10" velocity="3"/></joint></robot>""")
    out = ET.fromstring(apply_deltas(urdf.read_text(), ["j1"], [0.5]))
    ine = out.find("link[@name='base']/inertial")
    assert abs(float(ine.find("mass").get("value")) - 2.5) < 1e-9
    assert abs(float(ine.find("origin").get("xyz").split()[2]) - (2 * 0.1 + 0.5 * 0.3) / 2.5) < 1e-6   # the centre of mass moved toward the joint
    back = ET.fromstring(apply_deltas(ET.tostring(out, encoding="unicode"), ["j1"], [-0.5]))   # and taking it off again restores the link
    assert abs(float(back.find("link[@name='base']/inertial/mass").get("value")) - 2.0) < 1e-9
    assert abs(float(back.find("link[@name='base']/inertial/inertia").get("ixx")) - 0.01) < 1e-7
    assert mass_delta({"drive_mass": [0.9], "urdf_drive_mass": [0.4]}, 1)[0] == 0.5 and mass_delta({"drive_mass": [0.4], "urdf_drive_mass": [0.4]}, 1) is None
    cfg = from_dict({"robot": {"urdf": str(urdf), "joints": ["j1"], "tip": "l1"}, "runner": {"actuator": {"drive_mass": [0.9], "urdf_drive_mass": [0.4]}}}, tmp_path)
    assert cfg.robot.source_urdf == urdf.resolve() and cfg.robot.urdf != urdf.resolve()
    from robotnode.control.kinematics import Kinematics
    assert abs(Kinematics(cfg.robot.urdf, ["j1"], "l1").model.inertias[1].mass - 1.0) < 1e-6 and abs(Kinematics(cfg.robot.urdf, ["j1"], "l1").model.inertias[1].mass + 0 - 1.0) < 1e-6
    # (the fixed base link folds into the root: the arm's own mass is unchanged, the base carries the drive)
    assert abs(sum(i.mass for i in Kinematics(cfg.robot.urdf, ["j1"], "l1").model.inertias) - 3.5) < 1e-6


def test_the_sweep_gives_the_breakaway_force_and_the_push_the_arm_holds_for_a_one_link_arm(tmp_path):
    from robotnode.drive_arch import push_capacity, sweep

    kin = kin_of(tmp_path, ONE_JOINT, ["j1"])
    # a push along z at the tip (L out along x): 0.5 N m per N at the joint; friction 0.1 N m breaks away at 0.2 N;
    # the weight asks m g L = 7.36 N m: with 20 N m rated the push is held to (20 -+ 7.36) / 0.5 = 25.3 N the worse way
    out = sweep(kin, [[0.0]], ["z"], [0.0], None, friction=[0.1], rated=[20.0], peak=[40.0], forces=[10.0, 30.0])
    d = out["rows"][0]["dirs"][0]
    assert d["f_break"] == pytest.approx(0.2, rel=1e-6)
    assert min(d["cap_rated"]) == pytest.approx((20 - M_LINK * 9.81 * L) / L, rel=1e-3)
    assert min(d["cap_peak"]) > min(d["cap_rated"])
    at = lambda F: sorted(x["ok_rated"] for x in out["levels"] if x["F"] == F)  # noqa: E731
    assert at(10.0) == [1.0, 1.0] and at(30.0) == [0.0, 1.0]
    assert out["summary"][0]["f_break"]["median"] == pytest.approx(0.2, rel=1e-6)
    assert push_capacity([5.0], [1.0], [2.0], 1.0) == 0.0          # cannot hold its own weight
    assert push_capacity([1.0], [1.0], [2.0], 1.0) == pytest.approx(3.0) and push_capacity([1.0], [1.0], [2.0], -1.0) == pytest.approx(1.0)


def test_the_backdrive_map_by_direction_for_a_one_link_arm_and_a_two_drive_arm(tmp_path):
    from robotnode.drive_arch import backdrive_map, breakaway

    kin = kin_of(tmp_path, ONE_JOINT, ["j1"])
    m = backdrive_map(kin, [0.0], [0.0], [0.1], n=400, names=["j1"])
    # the tip moves only along z: a push along z needs f / L = 0.2 N; a push across (x, y) needs nothing the joint feels: locked
    assert m["force"]["easiest"]["value"] == pytest.approx(0.1 / L, rel=0.02) and abs(m["force"]["easiest"]["dir"][2]) > 0.99
    assert m["force"]["hardest"]["value"] > 20 * m["force"]["easiest"]["value"] and m["planes"]["xy"]["force"][0] is None
    assert m["planes"]["xz"]["force"][18] == pytest.approx(0.1 / L, rel=1e-6)    # 90 deg of 72 steps: straight along z
    # two joints in one plane: the arm moves if ANY joint gives, so the heavy-friction joint does not set the push where the light one reaches
    kin2 = kin_of(tmp_path, TWO_LINK, ["j1", "j2"])
    q = [0.3, 0.6]
    light = backdrive_map(kin2, q, [0.0, 0.0], [0.05, 0.05], n=300, names=["a", "b"])
    hybrid = backdrive_map(kin2, q, [0.0, 0.0], [0.05, 2.0], n=300, names=["a", "b"])
    assert hybrid["force"]["easiest"]["value"] == pytest.approx(light["force"]["easiest"]["value"], rel=0.05)
    assert hybrid["force"]["hardest"]["value"] >= light["force"]["hardest"]["value"] - 1e-9
    # a direction only the geared joint moves needs that joint's friction
    assert breakaway(np.array([[0.0, 1.0]]), [0.05, 2.0])[0][0] == pytest.approx(2.0)
    v, j = breakaway(np.array([[2.0, 0.5]]), [0.1, 0.1])
    assert v[0] == pytest.approx(0.05) and j[0] == 0


def test_gearing_and_efficiency_make_a_joint_harder_to_back_drive(tmp_path):
    from robotnode.drive_arch import backdrive_map, backdrive_torque

    t = backdrive_torque([0.1, 0.1], ratio=[1, 50], efficiency=[1.0, 0.5], rotor_drag=0.02)
    assert t[0] == pytest.approx(0.12) and t[1] == pytest.approx((0.1 + 50 * 0.02) / 0.5)
    kin = kin_of(tmp_path, ONE_JOINT, ["j1"])
    a = backdrive_map(kin, [0.0], [0.0], [0.1], n=100, names=["j1"])
    b = backdrive_map(kin, [0.0], [0.0], [0.1], n=100, names=["j1"], ratio=[50], efficiency=[0.5], rotor_drag=0.02)
    assert b["force"]["easiest"]["value"] == pytest.approx(a["force"]["easiest"]["value"] * t[1] / 0.1, rel=0.02)
    with pytest.raises(ValueError):
        backdrive_torque([0.1], ratio=[0.0])


def test_the_backdrive_map_splits_the_tip_mass_into_links_and_rotors(tmp_path):
    from robotnode.drive_arch import backdrive_map

    kin = kin_of(tmp_path, ONE_JOINT, ["j1"])
    a = backdrive_map(kin, [0.0], [0.0], [0.1], n=100, names=["j1"])
    b = backdrive_map(kin, [0.0], [0.05], [0.1], n=100, names=["j1"])
    assert a["mass"]["rotor_share_max"] == pytest.approx(0.0, abs=1e-9)
    assert b["mass"]["rotor_share_max"] > 0.05 and b["mass"]["max"] > b["mass"]["links_max"]


def test_dynamic_payload_falls_with_acceleration_and_with_reflected_inertia(tmp_path):
    from robotnode.drive_arch import detect_torque, dyn_payload, backdrive_map

    kin = kin_of(tmp_path, ONE_JOINT, ["j1"])
    # one link of length L about a horizontal-axis joint at the horizontal pose: payload m needs (m_link g L / 2 ... ) + m (a + g) L within the limit
    lim = [20.0]
    still = dyn_payload(kin, [0.0], [0.0], [0, 0, 1], 0.0, lim)
    fast = dyn_payload(kin, [0.0], [0.0], [0, 0, 1], 5.0, lim)
    heavy_rotor = dyn_payload(kin, [0.0], [0.5], [0, 0, 1], 5.0, lim)
    assert still > fast > heavy_rotor > 0
    Mq = float(kin.mass_matrix(np.array([0.0]))[0, 0])                        # by hand: tau0 = M a / L + gravity torque; the payload adds m (a + g) L
    # a payload at rest: (lim - gravity torque of the link) / (g L)
    g_tau = kin.inverse_dynamics(np.array([0.0]), np.zeros(1), np.zeros(1))[0]
    assert still == pytest.approx((20.0 - abs(g_tau)) / (9.81 * L), rel=1e-3)
    g_tau0 = kin.inverse_dynamics(np.array([0.0]), np.zeros(1), np.zeros(1))[0]
    assert fast == pytest.approx((20.0 - (Mq * 5.0 / L + abs(g_tau0))) / ((5.0 + 9.81) * L), rel=1e-3)
    # the monitor sees a high-ratio joint's push later, and a noisier current later still
    d1 = detect_torque([1.0, 2.6], ratio=[8, 50], noise=0.01)
    assert d1[1] > d1[0] and detect_torque([1.0], ratio=[8], noise=0.05)[0] > detect_torque([1.0], ratio=[8], noise=0.01)[0]
    m = backdrive_map(kin, [0.0], [0.0], [0.1], n=100, names=["j1"], detect=[0.5], stiffness=[300.0], speed=0.5)
    assert m["detect"]["force"]["easiest"]["value"] == pytest.approx(0.5 / L, rel=0.03) and m["impact"]["max"] > 0


def test_the_impact_force_is_the_two_mass_spring_peak():
    """ISO/TS 15066 Annex A's transient contact, v sqrt(k mu), against a numerical integration of the two masses meeting through the spring."""
    from robotnode.drive_arch import impact_force

    mr, mh, k, v = 2.0, 0.6, 75e3, 0.5
    x1, x2, v1, v2, dt, peak = 0.0, 0.0, v, 0.0, 1e-7, 0.0
    for _ in range(200000):                                  # semi-implicit Euler, 20 ms: the contact is over in about 4 ms
        f = k * max(0.0, x1 - x2)
        v1 -= f / mr * dt
        v2 += f / mh * dt
        x1 += v1 * dt
        x2 += v2 * dt
        peak = max(peak, f)
    assert impact_force(mr, v, k, mh) == pytest.approx(peak, rel=1e-3)
    assert impact_force(1e9, v, k, mh) == pytest.approx(v * (k * mh) ** 0.5, rel=1e-6)    # a very heavy arm: the body's own mass limits it


def test_the_tip_acceleration_puts_the_linear_task_first(tmp_path):
    from robotnode.drive_arch import tip_qdd

    # a two-link planar arm cannot keep the tool's angle while the tip accelerates: the tip still gets exactly the acceleration asked for
    kin = kin_of(tmp_path, TWO_LINK, ["j1", "j2"])
    q = np.array([0.3, 0.9])
    J = kin.jacobian(q)
    acc = np.array([0.0, 0.0, 2.0])
    assert J[:3] @ tip_qdd(J, acc) == pytest.approx(acc, abs=1e-9)
    # a 6-joint arm: the tip accelerates and the tool does not turn
    rng = np.random.default_rng(0)
    J6 = rng.normal(size=(6, 6))
    qdd = tip_qdd(J6, acc)
    assert J6 @ qdd == pytest.approx(np.concatenate([acc, np.zeros(3)]), abs=1e-9)


def test_the_back_drive_extremes_are_exact(tmp_path):
    from robotnode.drive_arch import backdrive_map, backdrive_torque

    # the easiest push is along a joint's own column of Jv: min_i B_i / |Jv_i|, whatever directions the sphere happens to sample
    kin = kin_of(tmp_path, TWO_LINK, ["j1", "j2"])
    q = np.array([0.3, 0.9])
    fr, N, eff = [0.4, 0.3], [8.0, 50.0], [0.9, 0.85]
    m = backdrive_map(kin, q, [0.01, 0.02], fr, n=40, names=["j1", "j2"], ratio=N, efficiency=eff, rotor_drag=0.02, speed=0.5)
    B = backdrive_torque(fr, N, eff, 0.02)
    J = kin.jacobian(q)
    assert m["force"]["easiest"]["value"] == pytest.approx(np.min(B / np.linalg.norm(J[:3], axis=0)), rel=1e-12)
    # the apparent mass at its extremes lies along the eigenvectors of Jv M^-1 Jv^T: the lightest is 1 / its largest eigenvalue (the heaviest, 1 / the
    # smallest, which a planar arm does not have: it cannot move sideways at all)
    M = kin.mass_matrix(q) + np.diag([0.01, 0.02])
    lam = np.linalg.eigvalsh(J[:3] @ np.linalg.solve(M, J[:3].T))
    assert m["mass"]["min"] == pytest.approx(1.0 / lam.max(), rel=1e-9)


def test_the_clamp_holds_the_speed_then_the_drives_saturate_and_an_earlier_trip_gives_less():
    from robotnode.drive_arch import clamp_force, clamp_trace, detect_torque

    m, v, k = 1.0, 0.1, 75e3
    c = v * np.sqrt(k * m)
    free = clamp_force(m, v, k)                       # no drive: the arm's momentum into the spring, v sqrt(k m)
    assert free["peak"] == pytest.approx(c)
    stuck = clamp_force(m, v, k, f_drive=100.0, f_detect=1e9)        # never seen: the drives saturate, the hand stays clamped
    assert not stuck["detected"] and stuck["peak"] == pytest.approx(100 + c) and stuck["t_saturate"] == pytest.approx(100 / (k * v))
    # seen while the speed is held: F_s = F_det + k v t_r, then the momentum against the spring and the friction
    a = clamp_force(m, v, k, f_drive=500.0, f_detect=5.0, reaction=0.01, f_friction=2.0)
    Fs = 5.0 + k * v * 0.01
    assert a["peak"] == pytest.approx(-2.0 + np.sqrt((Fs + 2.0) ** 2 + k * m * v ** 2))
    b = clamp_force(m, v, k, f_drive=500.0, f_detect=20.0, reaction=0.01, f_friction=2.0)      # a less sensitive monitor: later, higher
    assert b["t_detect"] > a["t_detect"] and b["peak"] > a["peak"]
    t, F = clamp_trace(a, m, v, k, 500.0, 2.0, 2000)
    assert F.max() == pytest.approx(a["peak"], rel=1e-3) and F[0] == pytest.approx(0, abs=1e-9)
    # saturated before the stop: energy from the stop on, 1/2 k (x_p^2 - x_s^2) + f (x_p - x_s) = 1/2 m v_s^2
    e = clamp_force(m, v, k, f_drive=40.0, f_detect=5.0, reaction=6e-3, f_friction=3.0)
    w, t1 = np.sqrt(k / m), 40.0 / (k * v)
    Fs, vs = 40.0 + c * np.sin(w * (e["t_stop"] - t1)), v * np.cos(w * (e["t_stop"] - t1))
    xs, xp = Fs / k, e["peak"] / k
    assert e["t_stop"] > t1 and 0.5 * k * (xp ** 2 - xs ** 2) + 3.0 * (xp - xs) == pytest.approx(0.5 * m * vs ** 2, rel=1e-9)
    # the threshold: the gear's load friction adds unc (1 - eta) |load|
    th = detect_torque([1.0, 1.0], [9, 40], 0.01, 3.0, 0.3, [0.9, 0.81], [10.0, 10.0])
    assert th == pytest.approx([3 * 9 * 0.01 + 0.3 + 0.3 * 0.1 * 10, 3 * 40 * 0.01 + 0.3 + 0.3 * 0.19 * 10])


def test_the_hardest_direction_is_exact():
    from robotnode.drive_arch import breakaway, hardest_dirs, sphere_dirs

    rng = np.random.default_rng(5)
    for _ in range(20):
        C, sc = rng.normal(size=(3, 6)), rng.uniform(0.5, 3.0, 6)
        (u,) = hardest_dirs(C, sc)
        exact = breakaway((u @ C)[None, :], sc)[0][0]
        dense = breakaway(sphere_dirs(20000) @ C, sc)[0]
        assert np.isclose(np.linalg.norm(u), 1.0) and exact >= dense.max() - 1e-9          # no sampled direction beats it (20000 fall short by up to a few %)
        P = u + 1e-3 * rng.normal(size=(2000, 3))
        P /= np.linalg.norm(P, axis=1, keepdims=True)
        assert breakaway(P @ C, sc)[0].max() <= exact + 1e-9                                 # nor any direction near it: a maximum
    C = np.array([[1.0, 0, 0], [0, 1.0, 0], [0, 0, 0]])      # nothing feels z: infinite there
    (u,) = hardest_dirs(C, [1, 1, 1])
    assert abs(abs(u[2]) - 1) < 1e-9


def test_deflection_balances_the_push_and_meets_the_slope_for_a_light_one(tmp_path):
    """drive_arch.deflection: the arm settles where the drives' springs, gravity and the push balance; for a light push that is the slope
    J K^-1 J^T F (analyse's give); rigid drives do not move."""
    from robotnode.drive_arch import deflection

    kin = kin_of(tmp_path, TWO_LINK, ["j1", "j2"])
    q, k, z = np.array([0.3, -0.6]), [40.0, 15.0], np.zeros(2)
    light = deflection(kin, q, k, [0, 0, -0.01])
    give = analyse(kin, q, [0, 0], k, u=[0, 0, -1])["compliance"]["give_mm_per_n"]
    assert light["linear_along_mm"] == pytest.approx(give * 0.01, rel=1e-9)     # linear_along_mm: analyse's slope, the springs alone
    # a light push: the slope with gravity's own stiffness, (K + dg/dq)^-1 (gravity's pull changes as the joints turn)
    e = 1e-6
    G = np.column_stack([(kin.inverse_dynamics(q + e * np.eye(2)[i], z, z) - kin.inverse_dynamics(q - e * np.eye(2)[i], z, z)) / (2 * e) for i in range(2)])
    Jv = kin.jacobian(q)[:3]
    lin_g = -(Jv @ np.linalg.solve(np.diag(k) + G, Jv.T @ np.array([0, 0, -0.01])))[2] * 1e3
    assert light["converged"] and light["along_mm"] == pytest.approx(lin_g, rel=1e-3)
    F = np.array([0, 0, -20.0])
    d = deflection(kin, q, k, F)
    x = q + np.array(d["dq"])
    res = np.array(k) * (x - q) + kin.inverse_dynamics(x, z, z) - kin.inverse_dynamics(q, z, z) - kin.jacobian(x)[:3].T @ F
    assert d["converged"] and np.max(np.abs(res)) < 1e-6
    assert abs(d["along_mm"] - d["linear_along_mm"]) > 0.01 * abs(d["linear_along_mm"])   # a hard push is not the slope
    still = deflection(kin, q, [0, None], F)
    assert still["converged"] and still["moved_mm"] == 0.0


def test_a_push_in_the_links_frame_turns_with_it(tmp_path):
    """deflection(frame="link"): the force in the link's own axes. On a rigid arm it asks the joints for what the same force turned into
    the world frame does; on a compliant one the link turns as it gives, so the answer differs from the world push a little, and both balance."""
    from robotnode.drive_arch import deflection

    kin = kin_of(tmp_path, TWO_LINK, ["j1", "j2"])
    q = np.array([0.3, -0.6])
    f_link = np.array([0.0, 0.0, -2.0])
    _, R = kin.tip_pose(q)
    rigid = [None] * len(q)
    a = deflection(kin, q, rigid, f_link, frame="link")
    b = deflection(kin, q, rigid, R @ f_link)
    np.testing.assert_allclose(a["tau_push"], b["tau_push"], atol=1e-9)
    soft = [40.0, 15.0]
    c = deflection(kin, q, soft, f_link, frame="link")
    assert c["converged"]
    x = np.asarray(c["x"])
    _, Rx = kin.tip_pose(x)
    from robotnode.drive_arch import push_jacobian

    Jv, Jw, _ = push_jacobian(kin, x, None, None)
    z = np.zeros(len(q))
    res = np.asarray(soft) * (x - q) + kin.inverse_dynamics(x, z, z) - kin.inverse_dynamics(q, z, z) - Jv.T @ (Rx @ f_link)
    assert np.max(np.abs(res)) < 1e-6   # balanced with the force turned as the link stands at x
    with pytest.raises(ValueError, match="world or link"):
        deflection(kin, q, soft, f_link, frame="tool")
