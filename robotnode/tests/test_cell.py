"""robotnode cell (cell.py): the example project's robots and line in one MuJoCo; what runs where (the plan); a robot
meets the parcels; a robot's disturbance leaves the rest alone."""

from pathlib import Path

import numpy as np
import pytest

EXAMPLES = Path(__file__).resolve().parents[2] / "examples"
CELL = EXAMPLES / "two_arm_cell" / "project.yaml"


def test_plan():
    from robotnode.cell import plan
    from robotnode.project import load_project

    p = load_project(CELL)
    a = plan(p)
    assert (a["simulator"], a["cell"], a["line_in_cell"], a["standalone"], a["line_standalone"]) == \
        ("mujoco", ["ur5e", "crx10ia"], True, {}, False)
    # the cell's PLC is a real one (PLCSIM, a controller) on the fieldbus: no Python PLC is started for it
    assert a["fieldbus"] and a["plcs"] == {}
    p.line["fieldbus"]["plc"] = {"plc": "cell_plc_tcp.py"}  # (the stand-in, for a machine without a PLC: a channel's program)
    assert plan(p)["plcs"] == {"plc": str(EXAMPLES / "two_arm_cell" / "cell_plc_tcp.py")}
    del p.line["fieldbus"]["plc"]
    q = plan(p, robots=["ur5e"], line=False)
    assert q["cell"] == ["ur5e"] and q["standalone"] == {"crx10ia": "mujoco"} and q["line_standalone"]
    p.cell = {"robots": ["ur5e"], "standalone": {"crx10ia": "isaac"}}
    assert plan(p)["standalone"] == {"crx10ia": "isaac"} and plan(p)["line_in_cell"]
    p.cell = {"simulator": "isaac"}
    with pytest.raises(ValueError, match="MuJoCo for now"):
        plan(p)
    with pytest.raises(ValueError, match="no robot"):
        plan(load_project(CELL), robots=["kuka"])


def test_one_model_robots_line_and_contact():
    """Both robots hold (their controllers on the cell's topics), parcels go to the bins; the CRX's tool put over its
    roller conveyor holds a parcel back (a contact between the two)."""
    pytest.importorskip("mujoco")
    from robotnode.cell import Cell
    from robotnode.control import ControllerNode
    from robotnode.control.kinematics import Kinematics
    from robotnode.link import Bus
    from robotnode.project import load_project
    from robotnode.tasks import TaskClient

    project = load_project(CELL)
    bus = Bus()
    cell = Cell(project, bus=bus, log=lambda *a: None)
    cfgs = {c.robot.name: c for c in project.configs()}
    for c in cfgs.values():
        c.controller.record_dir = ""
    nodes = [ControllerNode(cfgs[n], bus=bus, log=lambda *a: None) for n in cell.runners]

    def run(sec):
        for _ in range(int(sec / cell.dt)):
            cell.step()
            for nd in nodes:
                nd.poll()

    try:
        assert set(cell.robots) == {"ur5e", "crx10ia"} and cell.line is not None
        run(16.0)
        u = cell.line.flow.state()["units"]
        assert u["bin_out"]["count"] >= 3 and u["bin_side"]["count"] + u["bin_crx"]["count"] >= 2
        for n, r in cell.robots.items():
            np.testing.assert_allclose(r.state()[1], cfgs[n].robot.initial, atol=2e-3)
        cr = cfgs["crx10ia"]
        kin = Kinematics(cr.robot.urdf, list(cr.robot.joints), cr.robot.tip)
        seed = np.asarray(cr.robot.initial, float).copy()
        seed[0] = 1.2
        q, _, _ = kin.ik(np.array([0.2, 0.9, 1.6]), None, q0=seed)
        TaskClient(cr, bus).start("home", q=[float(x) for x in q])
        run(20.0)
        m, d = cell.m, cell.d
        mine = set(cell.robots["crx10ia"]._bodies.tolist())
        po = cell.line.flow.parcel_of
        hits = [c for c in d.contact[:d.ncon] if (po[c.geom1] >= 0 and m.geom_bodyid[c.geom2] in mine)
                or (po[c.geom2] >= 0 and m.geom_bodyid[c.geom1] in mine)]
        assert hits, "a parcel against the CRX"
    finally:
        cell.close()


def test_a_robots_disturbance_is_its_own():
    """set_wrenches on one robot of a cell clears and sets its own bodies only (the other's force stays)."""
    pytest.importorskip("mujoco")
    from robotnode.cell import Cell
    from robotnode.link import Bus
    from robotnode.project import load_project

    cell = Cell(load_project(CELL), line=False, bus=Bus(), log=lambda *a: None)
    try:
        ur, crx = cell.robots["ur5e"], cell.robots["crx10ia"]
        crx.set_wrenches({"ee_link": (np.array([0, 0, -10.0]), np.zeros(3))})
        ur.set_wrenches({"tool0": (np.array([0, 0, -20.0]), np.zeros(3))})
        assert np.abs(cell.d.xfrc_applied).sum() == pytest.approx(30.0)
        ur.set_wrenches({})
        assert np.abs(cell.d.xfrc_applied).sum() == pytest.approx(10.0)
        assert cell.line is None and "robot/" not in " ".join(cell.m.body(b).name for b in range(cell.m.nbody))
    finally:
        cell.close()
