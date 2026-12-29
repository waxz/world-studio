"""Machines from files (robotnode/assets/model.py): their joints, surfaces and sensors in the line, in MuJoCo and in Steel, for a PLC;
and the diverter's paddle on its motor. examples/file_machines is a pusher and a wheel sorter of files."""

from pathlib import Path
from types import SimpleNamespace

import numpy as np
import pytest

EXAMPLE = Path(__file__).resolve().parents[2] / "examples" / "file_machines"
DT = 0.002


def _world(rows, objects=()):
    from robotnode.assets import asset_from_dict
    from robotnode.config import WorldConfig

    return WorldConfig(True, list(objects), [asset_from_dict(r, k, None) for k, r in enumerate(rows)])


def _line(world, **opts):
    """(model, data, flow, step(n))."""
    mujoco = pytest.importorskip("mujoco")
    from robotnode.flow.line import build

    m, d, flow, _ = build(world, {"timestep": DT, **opts}, EXAMPLE)

    def step(seconds, each=None):
        for k in range(round(seconds / DT)):
            flow.before_step(DT)
            mujoco.mj_step(m, d)
            if k % 2:
                flow.after_steps()
            if each is not None:
                each()
    return m, d, flow, step


ONE = {"asset": "parcel_source", "name": "source", "params": {
    "interval": 1000.0, "jitter": 0.0, "yaw_jitter_deg": 0.0, "pool": 1, "min_length": 0.3, "max_length": 0.3, "min_width": 0.25, "max_width": 0.25,
    "min_height": 0.2, "max_height": 0.2, "min_mass": 2.0, "max_mass": 2.0}}
PUSHER = str(EXAMPLE / "assets/pusher/pusher.urdf")
SORTER = str(EXAMPLE / "assets/row_sorter/row_sorter.urdf")
WALL = SimpleNamespace(name="wall", shape="box", size=[1.0, 0.1, 0.4], pos=[0.5, 0.36, 1.0], rpy=[0, 0, 0], color=[1, 0, 0], collision=True)


def _push(asset, params, wall):
    """A parcel in front of the paddle, the paddle sent across: (stroke 0..1 at the end, deepest overlap m, the unit's state, the rest)."""
    row = {"asset": asset, "name": "div", **({"params": params} if params else {})}
    m, d, flow, step = _line(_world([ONE, row], [WALL] if wall else []))
    step(0.6)
    flow.command({"element": "div", "speed": 0.0})
    seen = [0.0]

    def look():
        for c in range(d.ncon):
            if flow.machine[d.contact.geom[c]].any():
                seen[0] = max(seen[0], -float(d.contact.dist[c]))
    flow.command({"element": "div", "push": True})
    step(1.5, look)
    return seen[0], flow, step


@pytest.mark.parametrize("asset,params", [("pusher_diverter", {}), (PUSHER, None)], ids=["library", "file"])
def test_a_paddle_pushes_and_a_jam_stops_it(asset, params):
    def place(flow):
        st = flow.units["div"].state()
        a = st.get("actuators", {}).get("push")
        return (st["stroke"], st["stroke"] > 0.95) if a is None else (a["value"][0] / 0.65, a["at"] == "pushed")

    deep, flow, step = _push(asset, params, wall=False)
    assert deep < 0.010 and place(flow)[1]                       # (as a mocap body: 40 mm at 1 m/s)
    assert flow.d.xipos[flow.p_body[0], 1] > 0.3                 # pushed over the edge
    deep, flow, step = _push(asset, params, wall=True)
    s, there = place(flow)
    assert deep < 0.015 and not there and 0.3 < s < 0.9          # held by the wall: it does not say it is across
    flow.command({"element": "div", "push": False})
    step(0.1)
    assert s - 0.2 < place(flow)[0] < s                          # back at its speed, not in a leap
    step(1.0)
    assert place(flow)[0] == pytest.approx(0, abs=0.01)


def test_the_example_sorts_the_parcels_in_c_and_numpy(monkeypatch):
    """The pusher takes every second parcel, the sorter every second one left; the traction in C and in numpy the same."""
    from robotnode.project import load_project

    p = load_project(EXAMPLE)
    seen = []
    for no_c in ("", "1"):
        monkeypatch.setenv("STUDIO_NO_CKERNEL", no_c)
        _, d, flow, step = _line(p.world, controllers=["plc.py"])
        assert (flow._ck is None) or not no_c
        step(20.0)
        u = flow.state()["units"]
        assert not flow.io.lines and all(c["error"] is None for c in flow.ctrls), flow.io.lines
        assert (u["left_bin"]["count"], u["right_bin"]["count"], u["end_bin"]["count"]) == (2, 1, 1)
        assert u["pusher_eye"]["edges"] == 5 and u["sorter_eye"]["edges"] in (2, 3) and "sorter/surface0" not in u
        seen.append(d.xipos[flow.p_body].copy())
    assert np.allclose(*seen, atol=1e-3)


def test_commands_by_name_number_and_row():
    _, _, flow, step = _line(_world([{**ONE, "pos": [0, 5, 0]}, {"asset": PUSHER, "name": "p"}, {"asset": SORTER, "name": "s", "pos": [3, 0, 0]}]))
    act = lambda e, n: flow.units[e].state()["actuators"][n]  # noqa: E731
    flow.command({"element": "p", "push": "pushed"})
    flow.command({"element": "s", "steer": 90})                   # (kept within the joint's limits)
    flow.command({"element": "s", "steer": -20.0, "row": 4})
    step(1.2)
    assert act("p", "push")["at"] == "pushed" and act("p", "push")["value"][0] == pytest.approx(0.65, abs=1e-3)
    x = act("s", "steer")["value"]
    assert x[4] == pytest.approx(-20, abs=0.1) and np.allclose(np.delete(x, 4), 60, atol=0.1)
    flow.command({"element": "p", "push": 0.3})
    flow.command({"element": "p", "run": False})
    step(1.2)
    assert act("p", "push")["value"][0] == pytest.approx(0.3, abs=1e-3) and act("p", "push")["at"] is None
    assert flow.units["p"].state()["speed"] == 0
    for bad, why in (({"push": "far"}, "no position"), ({"steer": 3}, "has no steer"), ({"push": 0.1, "row": 3}, "no row"), ({"push": float("nan")}, "finite")):
        with pytest.raises(ValueError, match=why):
            flow.command({"element": "p", **bad})
    with pytest.raises(ValueError, match="two positions"):
        flow.command({"element": "s", "steer": True})
    flow.io.later(0.0, "p", steer=3)                              # (a program's mistake is said, the line goes on)
    step(0.02)
    assert "has no steer" in flow.io.lines[-1]
    flow.reset()
    assert act("p", "push")["at"] == "home" and max(map(abs, act("s", "steer")["value"])) < 1e-9


SHUTTLE = """<robot name="shuttle"><link name="base_link"/>
  <link name="car"><inertial><mass value="20"/><inertia ixx="1" iyy="1" izz="1"/></inertial></link>
  <link name="deck"><inertial><mass value="5"/><inertia ixx="1" iyy="1" izz="1"/></inertial>
    <collision name="top"><origin xyz="0 0 -0.02"/><geometry><box size="0.8 0.6 0.04"/></geometry></collision>
    <collision><origin xyz="0 0 -0.2"/><geometry><box size="0.6 0.5 0.1"/></geometry></collision></link>
  <joint name="go" type="prismatic"><parent link="base_link"/><child link="car"/><origin xyz="0 0 0.3"/><axis xyz="0 1 0"/>
    <limit lower="-1" upper="3" velocity="0.5" effort="500"/></joint>
  <joint name="turn" type="revolute"><parent link="car"/><child link="deck"/><origin xyz="0.4 0 0.45"/><axis xyz="0 0 1"/>
    <limit lower="-1.6" upper="1.6" velocity="1.6" effort="200"/></joint></robot>"""
META = """kind: shuttle
surfaces: [{name: belt, link: deck, velocity: [0.5, 0, 0], parts: [top]}]
actuators:
  - {name: go, joint: go, positions: {left: 0.0, right: 2.0}}
  - {name: turn, joint: turn}
"""


def _shuttle(folder, urdf=SHUTTLE, meta=META):
    (folder / "s.urdf").write_text(urdf)
    (folder / "asset.yaml").write_text(meta)
    return folder / "s.urdf"


def test_a_link_on_a_link_and_a_surface_that_goes_along(tmp_path):
    """A deck that turns on a car that slides: the parcel rides with the car; the belt runs the way the deck points."""
    m, d, flow, step = _line(_world([ONE, {"asset": str(_shuttle(tmp_path)), "name": "s"}]))
    flow.command({"element": "s", "run": False})
    step(1.0)
    at = lambda: d.xipos[flow.p_body[0]].copy()  # noqa: E731
    x0 = at()
    assert x0[2] == pytest.approx(0.85, abs=0.005) and flow.units["s"].touch == {0} and len(flow.io.parcels_on("s")) == 1
    flow.command({"element": "s", "go": "right"})
    step(5.0)
    assert at()[1] - x0[1] == pytest.approx(2.0, abs=0.05) and at()[0] == pytest.approx(x0[0], abs=0.01)
    flow.command({"element": "s", "turn": 90})
    step(1.5)
    x1 = at()
    flow.command({"element": "s", "run": True})
    step(0.6)
    assert at()[1] - x1[1] > 0.1 and abs(at()[0] - x1[0]) < 0.02
    # the parts are where MuJoCo's own kinematics has them
    u = flow.units["s"]
    turn, shift = u.linked()[0]["deck"]
    from robotnode.assets.shapes import _quat_rot

    assert np.allclose(_quat_rot(turn, [0.4, 0, 0.75]) + shift, d.body("s/link:deck").xpos, atol=1e-6)


@pytest.mark.parametrize("no_c", ["", "1"], ids=["c", "numpy"])
def test_a_turntable_turns_its_parcel(tmp_path, monkeypatch, no_c):
    """`turns`: a parcel off the table's axis goes round it, turned as far as the deck; without it, it keeps the way it faces."""
    monkeypatch.setenv("STUDIO_NO_CKERNEL", no_c)
    for turns in (True, False):
        meta = META.replace("parts: [top]", "parts: [top], turns: true") if turns else META
        _, d, flow, step = _line(_world([{**ONE, "pos": [0, 0, 0.0]}, {"asset": str(_shuttle(tmp_path, meta=meta)), "name": "s", "pos": [0.1, 0, 0], "rpy": [0, 0, 0.3]}]))
        flow.command({"element": "s", "run": False})
        step(1.0)
        axis, b = d.body("s/link:deck").xpos[:2].copy(), flow.p_body[0]
        r0, R0 = d.xipos[b][:2] - axis, d.xmat[b].reshape(3, 3).copy()
        flow.command({"element": "s", "turn": 80})
        step(2.0)
        r1, R1 = d.xipos[b][:2] - axis, d.xmat[b].reshape(3, 3)
        yaw = np.degrees(np.arctan2(R1[1, 0], R1[0, 0]) - np.arctan2(R0[1, 0], R0[0, 0]))
        if not turns:
            assert abs(yaw) < 2 and np.allclose(r0, r1, atol=0.01)
            continue
        a = np.radians(80)
        assert yaw == pytest.approx(80, abs=2)
        assert np.allclose(r1, [np.cos(a) * r0[0] - np.sin(a) * r0[1], np.sin(a) * r0[0] + np.cos(a) * r0[1]], atol=0.012), (r0, r1)
        # and with its belt running and the car sliding while it turns: the surface's own velocity at a point, by its definition
        flow.command({"element": "s", "run": True, "turn": -60, "go": 1.0})
        step(0.4)
        pytest.importorskip("mujoco").mj_forward(flow.m, d)   # (the bodies where the joints are now, not a step ago)
        u, s = flow.units["s"], flow.units["s"].subs[0]
        p = np.array([axis[0] + 0.1, axis[1] + 0.2, 0.8])
        w = u.drives["joint:turn"].speed(d) * np.pi / 180
        pivot = d.body("s/link:deck").xpos
        want = s._straight() + np.cross([0, 0, w], p - pivot)
        got, wz = s.surface_velocity(p)
        assert abs(w) > 0.5 and wz == pytest.approx(w) and np.allclose(got[:2], want[:2], atol=1e-4)


@pytest.mark.parametrize("old,new,why", [
    ("  - {name: turn, joint: turn}\n", "", "turn move and nothing drives"),
    ("joint: go,", "joint: gone,", "no moving joint gone"),
    ("right: 2.0", "right: 4.0", "outside joint go"),
    ("name: turn", "name: speed", "name 'speed'"),
    ("name: turn", "name: go", "two named go"),
    ("joint: turn}", "joint: turn, home: 120}", "outside joint turn"),
    ("joint: turn}", "joint: turn, sped: 1}", "unknown sped"),
    ("joint: turn}", "joint: turn, speed: 0}", "above 0"),
    ("link: deck", "link: desk", "no link desk"),
    ("parts: [top]", "parts: [tip]", "no collision tip"),
    ("[0.5, 0, 0]", "[0, 0, 0]", "not all 0"),
    ("link: deck, velocity: [0.5, 0, 0], parts: [top]", "link: car, velocity: [0.5, 0, 0]", "has no collision"),
])
def test_a_wrong_asset_yaml_is_refused_and_says_why(tmp_path, old, new, why):
    from robotnode.assets.library import load_urdf_asset

    assert META.count(old) >= 1
    with pytest.raises(ValueError, match=why):
        load_urdf_asset(_shuttle(tmp_path, meta=META.replace(old, new, 1)))


def test_a_home_that_is_not_zero_is_where_it_is_drawn(tmp_path):
    from robotnode.assets import placed

    f = _shuttle(tmp_path, meta=META.replace("left: 0.0, right: 2.0", "right: 2.0, left: 0.0").replace("joint: turn}", "joint: turn, home: 90}"))
    w = _world([{**ONE, "pos": [9, 0, 0]}, {"asset": str(f), "name": "s"}])
    top = next(p for p in placed(w)[1]["parts"] if p.get("role") == "surface")
    assert np.allclose(top["pos"], [0.4, 2.0, 0.73])
    _, d, flow, step = _line(w)
    step(0.1)
    assert np.allclose(d.body("s/link:deck").xpos, [0.4, 2.0, 0.75], atol=1e-3)
    assert flow.units["s"].subs[0].uniform_velocity()[1] > 0.03 and flow.state()["units"]["s"]["actuators"]["go"]["at"] == "right"


def test_the_plc_reads_and_drives_them():
    """The channel from the project and from the running line are the same one; a bit pushes, the feedback is the measured place."""
    from robotnode.fieldbus import load
    from robotnode.fieldbus.devices import channel_of_project, channel_of_states, commands, feedback, hold, safe

    from robotnode.project import load_project

    chan = channel_of_project(load(EXAMPLE))
    _, _, flow, step = _line(load_project(EXAMPLE).world)
    live = channel_of_states({u: flow.io.state(u) for u in flow.io.ids()})
    assert chan.check() == live.check()
    kinds = {d: k for d, k, _ in chan.devices}
    assert kinds["pusher"].name == "Machine" and kinds["pusher_eye"].name == "PhotoEye"
    fb = lambda d: feedback(kinds[d], flow.io.state(d))  # noqa: E731
    names = lambda layout, dev: [s.name for d, _, specs in layout.devices if d == dev for s in specs]  # noqa: E731
    assert set(names(chan.inputs, "pusher")) == set(fb("pusher")) and names(chan.outputs, "pusher") == ["run", "speed", "push"]
    was = hold(kinds["pusher"], fb("pusher"))
    assert was == {"run": True, "speed": 0.5, "push": False}
    for c in commands(kinds["pusher"], {**was, "push": True}, was):
        flow.io.command("pusher", **c)
    s = hold(kinds["sorter"], fb("sorter"))
    new = {**s, "steer": [30.0, *s["steer"][1:]]}
    assert commands(kinds["sorter"], new, s) == [{"steer": 30.0, "row": 0}]
    flow.io.command("sorter", steer=30.0, row=0)
    step(1.0)
    assert fb("pusher")["push_at_pushed"] and not fb("pusher")["push_at_home"] and fb("sorter")["steer_value"][0] == pytest.approx(30, abs=0.1)
    now = hold(kinds["pusher"], fb("pusher"))
    assert now["push"] is True and safe(kinds["pusher"], now) == {"run": False, "speed": 0.5, "push": False}
    assert safe(kinds["sorter"], new)["steer"] == new["steer"]


def test_a_robots_world_has_them_at_home_and_a_cells_robot_meets_the_paddle():
    mujoco = pytest.importorskip("mujoco")
    from robotnode.flow.line import MOVED, add_line, make_flow
    from robotnode.runner.mujoco import add_world

    w = _world([ONE, {"asset": PUSHER, "name": "p"}])
    s = mujoco.MjSpec()
    add_world(s, SimpleNamespace(world=w))
    assert s.compile().nv == 0
    s = mujoco.MjSpec()
    made = add_line(s, w)
    arm = s.worldbody.add_body(name="arm", pos=[0, 3, 0])
    arm.add_joint(type=mujoco.mjtJoint.mjJNT_HINGE)
    arm.add_geom(type=mujoco.mjtGeom.mjGEOM_SPHERE, size=[.1, 0, 0], mass=1)
    m = s.compile()
    make_flow(m, mujoco.MjData(m), made)
    g = int(m.body("arm").geomadr[0])
    paddle = [k for k in range(m.ngeom) if m.geom_contype[k] == MOVED]
    assert paddle and m.geom_conaffinity[g] & MOVED and not m.geom_conaffinity[int(m.geom("ground").id)] & MOVED


def test_steel_runs_the_example_too():
    pytest.importorskip("newton")
    wp = pytest.importorskip("warp")
    if not wp.is_cuda_available():
        pytest.skip("no CUDA card")
    from robotnode.flow.steel_line import SteelFlow
    from robotnode.project import load_project

    p = load_project(EXAMPLE)
    flow = SteelFlow(p.world, p.line, EXAMPLE)
    for k in range(10000):
        flow.step()
        if k % 2:
            flow.after_steps(2 * DT)
    u = flow.state()["units"]
    assert not flow.io.lines and (u["left_bin"]["count"], u["right_bin"]["count"], u["end_bin"]["count"]) == (2, 1, 1)
    assert u["pusher_eye"]["edges"] == 5 and u["pusher"]["actuators"]["push"]["at"] == "home"


CRAFTED = EXAMPLE.with_name("crafted_line")


def _yaw(R):
    return np.degrees(np.arctan2(R[1, 0], R[0, 0]))


def test_the_crafted_line_sorts_by_size():
    """examples/crafted_line (model-crafter's assets): the banner measures, wide ones pushed left, long ones steered right, the rest
    turned on the table and lifted: each of the first nine in its bin."""
    from robotnode.project import load_project

    p = load_project(CRAFTED)
    _, d, flow, step = _line(p.world, controllers=[str(CRAFTED / "plc.py")])
    step(14.6)   # (the first: off the table, onto the lift)
    b = flow.p_body[0]
    assert np.allclose(d.xipos[b][:2], [6.5, 0.8], atol=[0.02, 0.35]) and _yaw(d.xmat[b].reshape(3, 3)) == pytest.approx(90, abs=6)
    step(35.0)
    u = flow.state()["units"]
    kinds = [x.rsplit(": ", 1)[1] for x in flow.io.lines if ": parcel" in x or "parcel " in x]
    assert kinds[:9] == ["up", "long", "wide", "long", "wide", "up", "long", "wide", "long"] and not any("nothing came" in x for x in flow.io.lines)
    assert (u["wide_bin"]["count"], u["long_bin"]["count"], u["upper_bin"]["count"]) == (3, 4, 2)
    assert flow.ctrls[0]["error"] is None


def test_steel_turns_a_parcel_on_the_crafted_table():
    pytest.importorskip("newton")
    wp = pytest.importorskip("warp")
    if not wp.is_cuda_available():
        pytest.skip("no CUDA card")
    from robotnode.flow.steel_line import SteelFlow
    from robotnode.project import load_project

    p = load_project(CRAFTED)
    flow = SteelFlow(p.world, p.line, CRAFTED)
    for k in range(7300):
        flow.step()
        if k % 2:
            flow.after_steps(2 * DT)
    x, y, _, qx, qy, qz, qw = flow._X[flow.p_body[0]]
    assert abs(x - 6.5) < 0.02 and 0.45 < y < 1.15 and np.degrees(2 * np.arctan2(qz, qw)) % 180 == pytest.approx(90, abs=6)


@pytest.mark.parametrize("yaw", [0.0, 2.1])
def test_the_librarys_wheel_sorter_carries_in_c_as_in_numpy(monkeypatch, yaw):
    """Rows steered apart, wheels at speeds of their own, parcels from a belt and over the edges: the same velocities, state by state;
    C does it alone (it used to leave a parcel on a sorter to numpy)."""
    c, s = np.cos(yaw), np.sin(yaw)
    at = lambda x, y: [c * x - s * y + 0.3, s * x + c * y - 0.7, 0.0]  # noqa: E731
    place = lambda asset, name, x, y=0.0, **p: {"asset": asset, "name": name, "pos": at(x, y), "rpy": [0, 0, yaw], "params": p}  # noqa: E731
    monkeypatch.delenv("STUDIO_NO_CKERNEL", raising=False)
    _, d, flow, step = _line(_world([
        place("parcel_source", "source", 0.1, interval=0.45, jitter=0.1, yaw_jitter_deg=20.0, pool=12, min_length=0.2, max_length=0.35, min_mass=1.0, max_mass=2.0),
        place("belt_conveyor", "in", 0.0, length=1.0, speed=1.0), place("wheel_sorter", "w1", 1.0, length=1.2, rows=5, columns=4, open_side="both"),
        place("wheel_sorter", "w2", 2.2, open_side="both"), place("chute_bin", "bin", 3.2)]))
    if flow._ck is None:
        pytest.skip("no C compiler")
    far, on, k = [], [0], [0]

    def look():
        k[0] += 1
        if k[0] in (300, 1500, 2700):
            flow.command({"element": "w1", "steer": {300: 40.0, 1500: -50.0, 2700: 0.0}[k[0]]})
            flow.command({"element": "w1", "steer": 10.0, "row": 2})
            flow.command({"element": "w2", "wheel_speed": 0.4 + k[0] / 3000, "row": 1})
        if k[0] % 7:
            return
        q0 = d.qvel.copy()
        rests = [u.rest for u in flow.order]
        assert flow._traction_c(DT)
        on[0] += len(flow.units["w1"].touch) + len(flow.units["w2"].touch)
        qc = d.qvel.copy()
        d.qvel[:] = q0
        ck, flow._ck, flow._groups_key = flow._ck, None, b""
        flow._traction(DT)
        flow._ck = ck
        far.append(float(np.abs(d.qvel - qc).max()))
        d.qvel[:] = q0
        assert rests == [u.rest for u in flow.order]
    step(8.0, look)
    assert on[0] > 300 and max(far) < 1e-12, (on, max(far))


def test_a_reset_line_forgets_the_speeds_it_was_told():
    """A belt that stands from the start (speed 0), told to run, then reset: it stands again, and so does the parcel on it."""
    for asset in ("belt_conveyor", "wheel_sorter"):
        _, d, flow, step = _line(_world([ONE, {"asset": asset, "name": "b", "params": {"speed": 0.0, "length": 1.0}}]))
        flow.command({"element": "b", "speed": 0.5})
        step(1.0)
        assert d.xipos[flow.p_body[0], 0] > 0.55                 # (put on at 0.4)
        flow.reset()
        step(1.5)
        assert d.xipos[flow.p_body[0], 0] == pytest.approx(0.4, abs=0.01), asset
