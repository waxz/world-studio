"""Linkage, belt and spring from the URDF (robotnode/mechanism.py) on examples/linkage_arm: the controller's model (Pinocchio, follower joints)
against the simulator's real closed loop (MuJoCo), and both against the equations by hand."""
import xml.etree.ElementTree as ET
from pathlib import Path

import numpy as np
import pytest

pytest.importorskip("mujoco")
pin = pytest.importorskip("pinocchio")
from robotnode import mechanism  # noqa: E402
from robotnode.config import load  # noqa: E402
from robotnode.control.kinematics import Kinematics  # noqa: E402

CFG = Path(__file__).resolve().parents[2] / "examples/linkage_arm/linkage_arm.yaml"
L1, C = 0.30, 0.08
POSES = [[0, 0, 0, 0, 0, 0], [0.4, 0.8, -0.5, 0.7, 0.3, 1.0], [-1.0, -0.6, 0.9, -1.2, -0.8, 0.2], [0.2, 1.2, 0.8, 0.1, 1.0, -2.0]]


@pytest.fixture(scope="module")
def cfg():
    return load(CFG)


@pytest.fixture(scope="module")
def kin(cfg):
    return Kinematics(cfg.robot.urdf, cfg.robot.joints, cfg.robot.tip)


def robot(cfg, q=None):
    from robotnode.runner.mujoco import MujocoRobot

    r = MujocoRobot(cfg, log=lambda *_: None)
    if q is not None:
        r.set_state(np.asarray(q, float))
    return r


def test_reader(cfg):
    m = mechanism.read(cfg.robot.urdf)
    assert m.followers["elbow_joint_crank"] == ("elbow_joint", 1.0, 0.0) and m.followers["elbow_joint_rod"][1] == -1.0
    assert m.couplings == {"elbow_joint": ("shoulder_joint", 1.0), "wrist_pitch_joint": ("elbow_joint", 2.0)}
    assert m.pulls["elbow_joint"][0] == "elbow_joint_crank" and m.loops[0]["joints"] == ["elbow_joint_rod", "elbow_joint_crank"]
    G = m.motor_matrix(cfg.robot.joints)
    q = np.array(POSES[1])
    assert np.allclose(G @ q, [q[0], q[1], q[1] + q[2], q[2] + 2 * q[3], q[4], q[5]])


def test_followers_dynamics_against_the_full_tree(cfg, kin):
    """The model with followers = the tree with every joint free, projected: S^T M S, S^T rnea (S: followers per leader), and the spring."""
    full = pin.buildModelFromUrdf(str(cfg.robot.urdf))
    d = full.createData()
    S = np.zeros((full.nv, 6))
    m = mechanism.read(cfg.robot.urdf)
    for i in range(1, full.njoints):
        n, v = full.names[i], full.joints[i].idx_v
        lead, mul, _ = m.followers.get(n, (n, 1.0, 0.0))
        S[v, cfg.robot.joints.index(lead)] = mul
    rng = np.random.default_rng(0)
    k, q0 = m.spring_arrays(cfg.robot.joints)
    for q in POSES:
        q, v, a = np.array(q, float), rng.normal(size=6), rng.normal(size=6)
        want = S.T @ pin.rnea(full, d, S @ q, S @ v, S @ a) + k * (q - q0)
        assert np.allclose(kin.inverse_dynamics(q, v, a), want, atol=1e-9)
        A = np.triu(pin.crba(full, d, S @ q))
        A = A + np.triu(A, 1).T
        assert np.allclose(kin.mass_matrix(q), S.T @ A @ S, atol=1e-9)
        eps, J = 1e-6, kin.jacobian(q)[:3]
        num = np.array([(kin.tip_pose(q + eps * e)[0] - kin.tip_pose(q - eps * e)[0]) / (2 * eps) for e in np.eye(6)]).T
        assert np.allclose(J, num, atol=1e-6)


@pytest.mark.parametrize("q", POSES)
def test_simulator_holds_with_the_models_torque(cfg, kin, q):
    """The real closed loop held by the model's torque alone (kp 0): it stays, the loop stays closed, the tip is where the model says."""
    r = robot(cfg, q)
    r.m.dof_frictionloss[:], r.m.tendon_frictionloss[:] = 0.0, 0.0
    q = np.asarray(q, float)
    z = np.zeros(6)
    tau = kin.inverse_dynamics(q, z, z)
    for _ in range(100):  # 0.1 s
        r.apply(np.full(6, np.nan), z, tau, z, z)
        r.step()
    assert np.max(np.abs(r.state()[1] - q)) < 2e-3
    assert r.loop_error()["rod_pin"] < 1e-5
    assert np.linalg.norm(r.body_pos("tcp") - kin.tip_pose(r.state()[1])[0]) < 1e-5


def test_servo_torques_and_the_rod_force_by_hand(cfg, kin):
    """Held by its servos: joint torques as the model's, motors' as G^-T tau; the rod's pull = the crank motor's torque over its lever."""
    q = np.array([0.0, 0.5, 0.3, 0.4, 0.0, 0.0])
    r = robot(cfg, q)
    r.m.dof_frictionloss[:], r.m.tendon_frictionloss[:] = 0.0, 0.0
    z = np.zeros(6)
    tau = kin.inverse_dynamics(q, z, z)
    for _ in range(1500):
        r.apply(q, z, tau, r.kp, r.kd)
        r.step()
    assert np.max(np.abs(r.state()[1] - q)) < 1e-4
    assert np.allclose(r.state()[3], tau, atol=0.02)
    G = r.G
    u = r.motor_torque()
    assert np.allclose(u, np.linalg.solve(G.T, tau), atol=0.02)
    assert abs(u[1]) < 1.0 and abs(tau[1]) > 3.0    # the shoulder motor: relieved of the elbow's moment and of the spring's share
    # the crank alone: motor torque = its own weight's moment + the pin's force x its lever (horizontal, vertical arms of the crank)
    i = [k for k in range(r.m.neq) if r.m.equality(k).name.endswith("rod_pin")][0]
    rows = np.flatnonzero((r.d.efc_type == int(r.mj.mjtConstraint.mjCNSTR_EQUALITY)) & (r.d.efc_id == i))
    f = r.d.efc_force[rows]     # the pin's force, world axes (on the rod or on the forearm: the sign follows MuJoCo's order)
    th = q[1] + q[2]
    lever = -C * np.array([np.cos(th), 0, -np.sin(th)])   # shoulder -> crank end
    rod = 0.12 * 9.81        # the rod hangs on both pins: its whole weight and the pin's force meet at the crank's end
    hand = lambda s: -(np.cross(lever, s * f - [0, 0, rod])[1] + np.cross(lever / 2, [0, 0, -0.15 * 9.81])[1])  # noqa: E731
    assert min(abs(hand(1) - u[2]), abs(hand(-1) - u[2])) < 0.02 * abs(u[2])


def test_spring_and_parallelogram_by_hand(cfg, kin):
    """The shoulder motor's gravity torque by hand: k q2 - G2 sin(q2) + tau4 / 2. The parallelogram sends the forearm's moment to motor 3;
    motor 4 sits on the upper arm, so its reaction (the wrist's moment over the belt's ratio) comes on top."""
    m = mechanism.read(cfg.robot.urdf)
    G, k = m.motor_matrix(cfg.robot.joints), m.springs["shoulder_joint"][0]
    G2 = 9.81 * (0.9 * L1 / 2 + (0.35 + 0.03 + 0.6 + 0.45 + 0.35 + 0.25) * L1 + 0.12 * L1 / 2)
    wrist = 9.81 * (0.45 * 0.03 + 0.35 * (0.08 + 0.02) + 0.25 * (0.08 + 0.05 + 0.03))   # the masses past the wrist x their distance from it
    z = np.zeros(6)
    for q2 in (-0.6, 0.0, 0.8, 1.2):
        for q3 in (-0.8, 0.0, 0.9):
            q = np.array([0, q2, q3, 0.5, 0, 0])
            tau4 = -wrist * np.cos(q2 + q3 + 0.5)
            u = np.linalg.solve(G.T, kin.inverse_dynamics(q, z, z))
            assert abs(u[1] - (k * q2 - G2 * np.sin(q2) + tau4 / 2)) < 2e-3
            assert abs(u[3] - tau4 / 2) < 1e-6
            without = u[1] - k * q2
            if abs(q2) > 0.5:
                assert abs(u[1]) < 0.35 * abs(without)     # the spring takes most of it


def test_wrong_tags_are_named():
    def err(body):
        with pytest.raises(ValueError) as e:
            mechanism.parse(ET.fromstring(f"<robot>{body}</robot>"))
        return str(e.value)

    j = lambda n, p, c, x="": f'<joint name="{n}" type="revolute"><parent link="{p}"/><child link="{c}"/>{x}</joint>'  # noqa: E731
    assert "follower" in err(j("a", "0", "1") + j("b", "1", "2", '<mimic joint="a"/><dynamics spring_stiffness="3"/>'))
    assert "no <mimic>" in err(j("a", "0", "1") + j("b", "0", "2") + '<loop_joint name="l"><link1 link="1"/><link2 link="2"/></loop_joint>')
    t = '<transmission name="t"><type>x/FourBarLinkageTransmission</type><joint name="a"><role>joint1</role></joint><joint name="b"><role>joint2</role></joint>'
    assert "ratio" in err(j("a", "0", "1") + j("b", "1", "2") + t + '<actuator name="m"><mechanicalReduction>9</mechanicalReduction></actuator></transmission>')


def test_other_backends_refuse(cfg):
    with pytest.raises(ValueError, match="does not model"):
        mechanism.only_mujoco(cfg.robot.urdf, "x")


BAL = CFG.parents[1] / "rebot_balancer/rebot_balancer.yaml"
BAL_POSES = [[0, 1.0, 1.6, 0.4, 0, 0], [0.7, 0.3, 2.4, -0.5, 0.5, 1.0], [-1.0, 2.2, 1.2, 0.8, -0.6, 0.0], [0.2, 1.6, 0.2, 0.0, 0.9, -1.0]]


def test_balancer_torque_by_hand():
    """k A L sin(angle) about joint2 alone; the rest of the arm as without the spring (the post on link1 weighs nothing about joint2)."""
    c = load(BAL)
    kin = Kinematics(c.robot.urdf, c.robot.joints, c.robot.tip)
    p = load(BAL.parents[1] / "rebot_b601_rs/rebot_b601_rs.yaml")
    plain = Kinematics(p.robot.urdf, p.robot.joints, p.robot.tip)
    b = kin.mech.balancers[0]
    o = np.array([0.020343, 0.027237, 0.07])
    a = np.array(b["pa"]) - o
    A, L, z = np.hypot(a[0], a[2]), 0.1, np.zeros(6)
    assert abs(A - 0.06) < 1e-5 and abs(a[1] - 0.03) < 1e-6
    for q in BAL_POSES:
        arm = np.array([-np.cos(q[1]), 0, np.sin(q[1])])       # the upper arm's direction in link1
        sin = np.cross(arm, [a[0] / A, 0, a[2] / A])[1]          # turning towards the post, about +y; joint2 turns about +y
        want = np.array([0, b["k"] * A * L * sin, 0, 0, 0, 0])
        assert np.allclose(kin.spring_torque(q), want, atol=2e-3)
        assert np.allclose(kin.inverse_dynamics(q, z, z), plain.inverse_dynamics(q, z, z) - want, atol=2e-3)


@pytest.mark.parametrize("q", BAL_POSES)
def test_balancer_in_the_simulator(q):
    """MuJoCo's tendon and the model: the same torque; held by its servos, the motors give the model's torque."""
    c = load(BAL)
    kin = Kinematics(c.robot.urdf, c.robot.joints, c.robot.tip)
    r = robot(c, q)
    q, z = np.asarray(q, float), np.zeros(6)
    r.mj.mj_forward(r.m, r.d)
    assert np.allclose(r.d.qfrc_spring[r.da], kin.spring_torque(q), atol=1e-6)
    tau = kin.inverse_dynamics(q, z, z)
    for _ in range(500):
        r.apply(q, z, tau, r.kp, r.kd)
        r.step()
    assert np.max(np.abs(r.state()[1] - q)) < 1e-4 and np.allclose(r.state()[3], tau, atol=0.02)


def test_balancer_with_moved_ends_in_the_simulator(tmp_path):
    """The mount points written by edit_springs: the simulator and the model still give the same torque, another than before."""
    c = load(BAL)
    old = Kinematics(c.robot.urdf, c.robot.joints, c.robot.tip)
    text = mechanism.edit_springs(c.robot.urdf.read_text(encoding="utf8"), [{"name": "shoulder", "k": 1500, "s0": 0.01, "pa": [-0.03, 0.05, 0.13], "pb": [-0.14, 0.01, 0.02]}])
    meshes = (BAL.parents[1] / "rebot_b601_rs/model/meshes").as_posix()
    c.robot.urdf = tmp_path / "moved.urdf"
    c.robot.urdf.write_text(text.replace("../../rebot_b601_rs/model/meshes", meshes), encoding="utf8")
    kin = Kinematics(c.robot.urdf, c.robot.joints, c.robot.tip)
    for q in BAL_POSES:
        r = robot(c, q)
        r.mj.mj_forward(r.m, r.d)
        assert np.allclose(r.d.qfrc_spring[r.da], kin.spring_torque(q), atol=1e-6)
        assert np.max(np.abs(kin.spring_torque(q) - old.spring_torque(q))) > 0.1


def test_balancer_only_pulls():
    """Shorter than its free length: no force, in the model and in the simulator."""
    c = load(BAL)
    kin = Kinematics(c.robot.urdf, c.robot.joints, c.robot.tip)
    kin.mech = mechanism.Mechanism(balancers=[{**kin.mech.balancers[0], "s0": 0.12}])
    s = [(kin.balancers([0, x, 1.6, 0, 0, 0])[0][2], kin.spring_torque([0, x, 1.6, 0, 0, 0])[1]) for x in np.linspace(0.1, 3.0, 30)]
    assert any(l < 0.12 for l, _ in s) and all((t == 0) == (l <= 0.12) for l, t in s)


def test_springs_edited_in_the_file():
    """edit_springs: only the named spring's numbers change; a comment's copy, a missing spring and a bad number do not pass."""
    bal = (CFG.parents[1] / "rebot_balancer/model/rebot_balancer.urdf").read_text(encoding="utf8")
    new = mechanism.edit_springs(bal, [{"name": "shoulder", "k": 1200, "s0": 0.02}])
    m = mechanism.parse(ET.fromstring(new))
    assert (m.balancers[0]["k"], m.balancers[0]["s0"]) == (1200, 0.02)
    diff = [(x, y) for x, y in zip(bal.splitlines(), new.splitlines()) if x != y]
    assert len(diff) == 1 and "<spring_link" in diff[0][0] and len(bal.splitlines()) == len(new.splitlines())
    moved = mechanism.edit_springs(bal, [{"name": "shoulder", "k": 1698.3, "s0": 0, "pa": [0.01, -0.02, 0.1], "pb": [-0.15, 0, 0.03]}])
    b = mechanism.parse(ET.fromstring(moved)).balancers[0]
    assert (b["pa"], b["pb"], b["a"], b["b"]) == ([0.01, -0.02, 0.1], [-0.15, 0, 0.03], "link1", "link2")
    assert sum(x != y for x, y in zip(bal.splitlines(), moved.splitlines())) == 2 and len(bal.splitlines()) == len(moved.splitlines())
    for p in ([0, 0], [0, 0, float("inf")]):
        with pytest.raises(ValueError):
            mechanism.edit_springs(bal, [{"name": "shoulder", "k": 1, "s0": 0, "pa": p}])
    said = bal.replace("<spring_link", '<!-- <spring_link name="shoulder" stiffness="1"/> -->\n  <spring_link', 1)
    assert '<!-- <spring_link name="shoulder" stiffness="1"/> -->' in mechanism.edit_springs(said, [{"name": "shoulder", "k": 1200, "s0": 0}])
    for bad in ({"name": "elbow", "k": 1, "s0": 0}, {"name": "shoulder", "k": 0, "s0": 0}, {"name": "shoulder", "k": 1, "s0": -1}, {"joint": "joint2", "k": 1, "q0": 0}):
        with pytest.raises(ValueError):
            mechanism.edit_springs(bal, [bad])
    arm = load(CFG).robot.urdf.read_text(encoding="utf8")
    (j, _), = mechanism.parse(ET.fromstring(arm)).springs.items()
    assert mechanism.parse(ET.fromstring(mechanism.edit_springs(arm, [{"joint": j, "k": 7.5, "q0": -0.25}]))).springs == {j: (7.5, -0.25)}


def test_singular_poses_are_named():
    """PAROL6 with its wrist straight (joint 5 at 0): joints 4 and 6 turn the tool alike, no joint speed is enough; bent, a slow move takes little."""
    c = load(CFG.parents[1] / "parol6_pd/parol6_pd.yaml")
    k = Kinematics(c.robot.urdf, c.robot.joints, c.robot.tip)
    s = k.singularity([0, 0.2, 0.2, 0, 0, 0])
    assert s["speed"] > 1e6 and s["joints"] == [3, 5]
    ok = k.singularity(c.robot.initial)
    assert ok["speed"] < 2
    # the claim itself: moving the tool the worst way at the slow speed takes this joint speed
    J, v = k.jacobian(c.robot.initial), None
    U, sv, Vt = np.linalg.svd(np.diag([10, 10, 10, 2, 2, 2.0]) @ J)
    v = np.linalg.solve(J, np.diag([.1, .1, .1, .5, .5, .5]) @ U[:, 5])
    assert np.abs(v).max() == pytest.approx(ok["speed"], rel=1e-9)
