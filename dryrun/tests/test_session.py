"""A spec run without robot_studio: the URDF read without Pinocchio, the run on MuJoCo (when installed) through the
`dryrun` command, and the gate before a robot run."""

import json

import numpy as np
import pytest

from dryrun.robot import Robot, link_filter_pairs, urdf_joints

URDF = """<robot name="arm">
  <link name="base"><collision><geometry><box size="0.1 0.1 0.1"/></geometry></collision>
    <inertial><mass value="1"/><inertia ixx="0.01" iyy="0.01" izz="0.01" ixy="0" ixz="0" iyz="0"/></inertial></link>
  <link name="l1"><collision><geometry><box size="0.05 0.05 0.3"/></geometry></collision>
    <inertial><origin xyz="0 0 0.15"/><mass value="1"/><inertia ixx="0.01" iyy="0.01" izz="0.01" ixy="0" ixz="0" iyz="0"/></inertial></link>
  <link name="l1_cap"><collision><geometry><sphere radius="0.03"/></geometry></collision></link>
  <link name="l2"><collision><origin xyz="0 0 0.15"/><geometry><box size="0.05 0.05 0.3"/></geometry></collision>
    <inertial><origin xyz="0 0 0.15"/><mass value="0.5"/><inertia ixx="0.01" iyy="0.01" izz="0.01" ixy="0" ixz="0" iyz="0"/></inertial></link>
  <link name="tip"><inertial><mass value="0.01"/><inertia ixx="1e-5" iyy="1e-5" izz="1e-5" ixy="0" ixz="0" iyz="0"/></inertial></link>
  <joint name="z_shoulder" type="revolute"><parent link="base"/><child link="l1"/><axis xyz="0 1 0"/>
    <limit lower="-1.5" upper="1.5" effort="20" velocity="3"/></joint>
  <joint name="cap" type="fixed"><parent link="l1"/><child link="l1_cap"/><origin xyz="0 0 0.3"/></joint>
  <joint name="a_elbow" type="revolute"><parent link="l1"/><child link="l2"/><origin xyz="0 0 0.3"/><axis xyz="0 1 0"/>
    <limit lower="-10" upper="10" effort="10" velocity="4"/></joint>
  <joint name="tip_mimic" type="revolute"><parent link="l2"/><child link="tip"/><origin xyz="0 0 0.3"/>
    <axis xyz="0 1 0"/><limit lower="-1" upper="1" effort="1" velocity="1"/><mimic joint="a_elbow"/></joint>
</robot>
"""


@pytest.fixture
def arm(tmp_path):
    p = tmp_path / "arm.urdf"
    p.write_text(URDF)
    return p


def test_urdf_joints_in_pinocchios_order(arm):
    joints, mimic = urdf_joints(arm)
    assert [j["name"] for j in joints] == ["z_shoulder", "a_elbow"] and mimic == ["tip_mimic"]  # depth first
    r = Robot.load(arm)
    assert r.names == ["z_shoulder", "a_elbow"] and r.effort.tolist() == [20, 10] and r.velocity.tolist() == [3, 4]
    assert r.placeholder.tolist() == [False, True]  # +-10 rad is not a stop
    assert r.mass == pytest.approx(2.51)


def test_filter_pairs(arm):
    # l1 and its cap are one body; base-l1 and l1-l2 are joined by one joint; base-l2 are two joints apart
    assert link_filter_pairs(arm) == [["base", "l1"], ["base", "l1_cap"], ["l1", "l1_cap"], ["l1", "l2"],
                                      ["l1_cap", "l2"]]


def _spec(tmp_path, arm, **kw):
    import yaml

    spec = {"name": "arm", "robot": {"urdf": str(arm), "base_height": 0.5}, "dt": 0.002,
            "actuator": {"kind": "pd_dc_motor", "kp": 100.0, "kd": 2.0},
            "initial": {"pose": {"z_shoulder": 0.2, "a_elbow": 0.3}, "start": "placed", "hold": 0.2},
            "commands": [{"name": "sway", "kind": "sine", "frequency": 1.0, "duration": 1.0,
                          "offset": {"z_shoulder": 0.2, "a_elbow": 0.3}, "amplitude": 0.1}],
            "hardware": {"driver": "emulator", "damping": 2.0}, **kw}
    path = tmp_path / "arm.yaml"
    path.write_text(yaml.safe_dump(spec))
    return path


def test_prepare_without_a_simulator(tmp_path, arm):
    from dryrun.session import Session, command_hash
    from dryrun.spec import load

    s = Session(load(_spec(tmp_path, arm)), log=lambda *a: None)
    s.prepare()
    assert [c.name for c in s.cmds] == ["sway"]
    m = s.model_message()
    assert m["joints"] == ["z_shoulder", "a_elbow"] and m["filter_pairs"]
    sf = s.safety(hardware=True)
    assert sf["enforce"] and np.isinf(sf["upper"][1]) and sf["upper"][0] == pytest.approx(1.5)
    assert len(command_hash(s.cmds[0], s.spec)) == 16


def test_run_on_mujoco_and_the_gate(tmp_path, arm):
    pytest.importorskip("mujoco")
    from dryrun.cli import main

    spec = _spec(tmp_path, arm)
    out = tmp_path / "sim"
    assert main(["run", str(spec), "--on", "mujoco", "-o", str(out)]) == 0
    res = json.loads((out / "result.json").read_text())
    row = res["commands"][0]
    assert res["on"] == "simulator" and row["completed"] and not row["trips"]
    d, log = np.load(out / "sway.npz"), np.load(out / "sway.log.npz")
    assert d["time"][0] == 0 and len(d["time"]) == 500 and np.all(d["phase"] == 4)
    assert len(log["time"]) > len(d["time"]) and 7 in log["phase"]  # the hold before, the stop after
    # the gate: a simulator run that is not analysed yet is not enough
    from dryrun.session import Session, gate
    from dryrun.spec import load

    def why():
        sess = Session(load(spec), log=lambda *a: None)
        sess.prepare()
        return gate(sess.cmds, sess.spec, out)

    assert "not analysed yet" in why()[0]
    assert main(["run", str(spec), "--on", "hardware", "--yes", "--after", str(out), "-o", str(tmp_path / "hw")]) == 2
    # a robot run of a changed command is refused
    import yaml

    original = spec.read_text()
    changed = yaml.safe_load(original)
    changed["commands"][0]["amplitude"] = 0.2
    spec.write_text(yaml.safe_dump(changed))
    assert "changed since the simulator run" in why()[0]
    spec.write_text(original)
    # analysed (needs Pinocchio): nothing found, the gate opens
    pytest.importorskip("pinocchio")
    assert main(["analyze", str(out), "--no-report"]) == 0
    a = json.loads((out / "analysis.json").read_text())
    assert a["commands"][0]["name"] == "sway" and a["commands"][0]["found"] == [] and a["commands"][0]["hash"] == row["hash"]
    assert why() == []


def test_analysis_of_a_robot_run(tmp_path, arm):
    """A run on the robot (here the emulator) analysed like a simulator run: the measured state through the checks."""
    pytest.importorskip("mujoco")
    pytest.importorskip("pinocchio")
    from dryrun.cli import main

    spec = _spec(tmp_path, arm)
    sim, hw = tmp_path / "sim", tmp_path / "hw"
    assert main(["run", str(spec), "--on", "mujoco", "-o", str(sim), "--analyze", "--no-report"]) == 0
    assert main(["run", str(spec), "--on", "hardware", "--yes", "--after", str(sim), "-o", str(hw)]) == 0
    assert main(["analyze", str(hw)]) == 0
    a = json.loads((hw / "analysis.json").read_text())
    assert a["on"] == "hardware" and a["commands"][0]["error"] is None and (hw / "report.html").exists()
    r = a["commands"][0]["readiness"]
    assert r["status"] in ("yes", "care") and not r["control"] and a["readiness"]["commands"] == 1
    media = json.loads((hw / "media" / "index.json").read_text())  # the report's pictures, three views
    assert len(media["commands"]["sway"]["sheets"]) == 3 and (hw / media["commands"]["sway"]["sheets"]["side"]).exists()
    assert "sway_side.jpg" in (hw / "report.html").read_text()
    # the export: the run's angles as files the studio's player reads
    assert main(["export", str(hw), "--format", "csv,json,npz"]) == 0
    from dryrun.analysis.export import load_trajectory

    j, c = load_trajectory(hw / "export" / "sway.json"), load_trajectory(hw / "export" / "sway.csv")
    assert j["joints"] == ["z_shoulder", "a_elbow"] == c["joints"] and np.allclose(j["q"], c["q"], atol=1e-5)
    assert len(j["time"]) == len(np.load(hw / "sway.log.npz")["time"])


def test_collision_guard_on_the_arm(arm):
    """The guard (Pinocchio + Coal): only the pairs that can come close, a margin per pair from the start pose, the
    pose of the collision control, and the first tick of a motion where it trips."""
    pytest.importorskip("pinocchio")
    from dryrun.analysis.model import Guard, RobotModel

    m = RobotModel.load(arm, ["z_shoulder", "a_elbow"])
    m.allow_start_overlaps(np.zeros(2))
    pairs = m.near_pairs(cache=False)
    assert ("base_0", "l2_0") in pairs and len(pairs) <= len(m.pair_names())
    g = Guard(m, pairs, 0.01, start=np.zeros(2))
    assert g.check(np.zeros(2)) is None
    found = m.collision_pose(np.zeros(2))
    assert found is not None
    pose, moved, a, b = found
    assert moved and g.check(pose) is not None and m._distances(pose).min() < -0.005
    Q = np.linspace(np.zeros(2), pose, 50)
    k, hit, what = g.first(Q)
    assert 0 < k < 50 and what == "at" and hit[2] < hit[3]  # closer than its margin
    assert g.first(np.zeros((5, 2)), np.vstack([np.zeros((4, 2)), pose]))[:3:2] == (4, "commanded to")


def test_collision_control_trips_the_guard(tmp_path, arm):
    """control_collision is found by the analysis in the simulator (the guard applied after the run); on the robot
    (the emulator; positive controls never go to a robot) the guard stops a command that folds the arm into its
    base."""
    pytest.importorskip("mujoco")
    pytest.importorskip("pinocchio")
    from dryrun.cli import main

    fold = {"name": "fold", "kind": "hold", "duration": 1.0, "offset": {"z_shoulder": 0.0, "a_elbow": 3.0},
            "initial": {"pose": "first_target", "start": "ramp", "from": "zero", "ramp": 1.5, "hold": 0.2}}
    spec = _spec(tmp_path, arm, controls=True)
    import yaml

    d = yaml.safe_load(spec.read_text())
    d["commands"].append(fold)
    spec.write_text(yaml.safe_dump(d))
    sim, hw = tmp_path / "sim", tmp_path / "hw"
    main(["run", str(spec), "--on", "mujoco", "-o", str(sim), "--only", "control_collision", "--analyze",
          "--no-report"])
    a = json.loads((sim / "analysis.json").read_text())
    c = a["commands"][0]
    assert c["name"] == "control_collision" and "collision" in c["found"] and c["verdict"]["pass"]
    assert main(["run", str(spec), "--on", "hardware", "--yes", "--force", "--only", "fold", "-o", str(hw)]) == 1
    r = json.loads((hw / "result.json").read_text())["commands"][0]
    assert r["abort"] == "collision" and r["trips"][0]["kind"] == "collision"


def test_contact_pairs_verdicts():
    """The simulator's contacts against Coal's, per pair of links: both, only the simulator (a warning), only the
    URDF's shapes; a pair Coal does not check counts as both; a far pair says so."""
    from types import SimpleNamespace

    from dryrun.analysis.checks import contact_pairs

    model = SimpleNamespace(body_of=lambda s: s.rsplit("_", 1)[0])
    clear = {"pairs": [("a_0", "b_0"), ("a_0", "c_0"), ("b_0", "c_0"), ("c_0", "d_0")],
             "per_pair": [-0.002, 0.05, -0.001, 0.03], "within": 0.05}
    contact = lambda a, b, f: {"bodies": [a, b], "force": f, "depth": 0.001, "first": 7, "steps": 3}  # noqa: E731
    sim = {"contacts": [contact("b", "a", 40.0), contact("a", "c", 25.0), contact("e", "a", 9.0),
                        contact("c", "d", 0.5)]}
    checks = SimpleNamespace(contact_force=1.0, contact_agree=0.005)
    v = {tuple(p["bodies"]): p for p in contact_pairs(sim, model, clear, checks)}
    assert v[("a", "b")]["verdict"] == "both" and v[("a", "b")]["coal"] == -0.002
    assert v[("a", "c")]["verdict"] == "simulator" and v[("a", "c")]["within"] == 0.05  # 5 cm or more apart
    assert v[("a", "e")]["verdict"] == "both" and v[("a", "e")]["coal"] is None  # a pair Coal does not check
    assert v[("b", "c")]["verdict"] == "urdf" and v[("b", "c")]["steps"] == 0
    assert ("c", "d") not in v  # under contact_force


def test_clearance_within_a_range(arm):
    """Exact distances only for the pairs closer than `within` (a yes/no query first): the same closest pair and
    distance where it is within range, `within` (pair -1) where none is."""
    pytest.importorskip("pinocchio")
    from dryrun.analysis.model import RobotModel

    m = RobotModel.load(arm, ["z_shoulder", "a_elbow"])
    m.allow_start_overlaps(np.zeros(2))
    Q = np.linspace([0.0, 0.0], [0.0, 3.0], 60)  # the elbow folds l2 into the base
    a, b = m.clearance(Q, 1, None), m.clearance(Q, 1, 0.05)
    near = a["min"] < 0.05
    assert near.any() and (~near).any()
    assert np.allclose(a["min"][near], b["min"][near], atol=2e-6) and (a["pair"][near] == b["pair"][near]).all()
    assert (b["min"][~near] == 0.05).all() and (b["pair"][~near] == -1).all() and b["within"] == 0.05


@pytest.mark.parametrize("self_collisions", [True, False])
def test_simulator_contacts_against_coal(tmp_path, arm, self_collisions):
    """The arm folded into its base in MuJoCo: with self-collisions MuJoCo and Coal both see base / l2 touch;
    without (physics.self_collisions: false) only Coal does, and MuJoCo lets l2 pass through."""
    pytest.importorskip("mujoco")
    pytest.importorskip("pinocchio")
    import yaml

    from dryrun.cli import main

    fold = {"name": "fold", "kind": "hold", "duration": 1.0, "offset": {"z_shoulder": 0.0, "a_elbow": 3.0},
            "initial": {"pose": "first_target", "start": "ramp", "from": "zero", "ramp": 1.5, "hold": 0.2}}
    spec = _spec(tmp_path, arm, physics={"self_collisions": self_collisions})
    d = yaml.safe_load(spec.read_text())
    d["commands"] = [fold]
    spec.write_text(yaml.safe_dump(d))
    main(["run", str(spec), "--on", "mujoco", "-o", str(tmp_path / "sim"), "--analyze", "--no-report"])
    c = json.loads((tmp_path / "sim" / "analysis.json").read_text())["commands"][0]
    pairs = {tuple(p["bodies"]): p["verdict"] for p in c["contact_pairs"]}
    assert pairs.get(("base", "l2")) == ("both" if self_collisions else "urdf")
    assert ("contact" in c["found"]) and ("collision" in c["found"])
