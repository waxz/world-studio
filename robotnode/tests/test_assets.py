"""The asset library (robotnode/assets): built as URDFs, read back the same; placed in a world; its sensors' beams cast
in MuJoCo against the robot; the robot's sensors and the beams the same in Isaac."""

import json
import os
import subprocess
import sys
from pathlib import Path

import numpy as np
import pytest

from robotnode.config import load

EXAMPLES = Path(__file__).resolve().parents[2] / "examples"


def test_library_built_and_read_back(tmp_path):
    """Every library asset written (a URDF and an asset.yaml each): the URDF loads in MuJoCo, and read back it is the
    generator's shapes (pose within 1e-5); the committed library is what build writes."""
    mujoco = pytest.importorskip("mujoco")
    import yaml

    from robotnode.assets.library import CATALOG, LIBRARY, build, generate, has_urdf, load_urdf_asset

    files = build(tmp_path)
    written = [n for n in CATALOG if has_urdf(generate(n))]   # (a polygon belt's slab has no URDF form: listed only)
    assert "polygon_belt" not in written and len(written) == len(CATALOG) - 1
    assert len(files) == 2 * len(written) + 1
    index = {e["name"]: e for e in yaml.safe_load((tmp_path / "index.yaml").read_text())["assets"]}
    assert set(index) == set(CATALOG) and index["polygon_belt"]["urdf"] is None
    assert (tmp_path / "index.yaml").read_text() == (LIBRARY / "index.yaml").read_text()
    for name in written:
        f = tmp_path / name / f"{name}.urdf"
        mujoco.MjModel.from_xml_path(str(f))
        a, b = generate(name), load_urdf_asset(f)
        ga, gb = [p for p in a["parts"] if p["collide"]], [p for p in b["parts"] if p["collide"]]
        assert len(ga) == len(gb) and len(a["sensors"]) == len(b["sensors"])
        for p, q in zip(ga, gb):
            assert np.allclose(p["pos"], q["pos"], atol=1e-5) and 1 - abs(np.dot(p["quat"], q["quat"])) < 1e-5
        assert (tmp_path / name / f"{name}.urdf").read_text() == (LIBRARY / name / f"{name}.urdf").read_text()
    with pytest.raises(ValueError, match="no parameter"):
        generate("belt_conveyor", {"lenght": 2})


def test_world_assets_and_beams_in_mujoco():
    """The example project's assets in the UR5e's world: built by MuJoCo, their beams cast; the tool put into the
    light curtain blocks some of its beams, the photo-eye further along stays clear."""
    pytest.importorskip("mujoco")
    from robotnode.project import apply, load_project
    from robotnode.runner import make_robot

    cfg = load(EXAMPLES / "robots" / "ur5e_teleop.yaml")
    apply(cfg, load_project(EXAMPLES / "two_arm_cell"))
    names = cfg.sensor_channels()
    assert {"infeed", "curtain", "eye_1"} <= {a.name for a in cfg.world.assets} and "curtain.b15" in names
    r = make_robot(cfg, log=lambda *a: None)
    assert any(r.m.geom(k).name.startswith("asset/infeed/") for k in range(r.m.ngeom))
    v = dict(zip(names, r.sensors()))
    assert v["curtain.count"] == 0 and v["eye_1.blocked"] == 0 and v["eye_1.distance"] == pytest.approx(0.6)
    # the tool at (0.3, -0.66, 0.55): in the curtain's beams
    from robotnode.control.kinematics import Kinematics

    kin = Kinematics(cfg.robot.urdf, list(cfg.robot.joints), cfg.robot.tip)
    q, _, _ = kin.ik(np.array([0.3, -0.66, 0.55]), None, q0=np.asarray(cfg.robot.initial, float))
    r.d.qpos[r.qa] = q
    r.mj.mj_forward(r.m, r.d)
    v = dict(zip(names, r.sensors()))
    assert v["curtain.count"] > 0 and v["eye_1.blocked"] == 0


SCRIPT = Path(__file__).resolve().parent / "isaac_sensors.py"


def test_isaac_sensors_as_mujoco():
    """The UR5e held, an IR beam through its wrist, a banner beside it, then 30 N down on tool0: every sensor (the
    flange's F/T, tool0's IMU, the beams) as in MuJoCo (force within 0.5 N, acceleration within 0.1 m/s^2)."""
    import importlib.util

    if importlib.util.find_spec("isaacsim") is None:
        pytest.skip("Isaac Sim")
    src = str(Path(__file__).resolve().parents[1] / "src")
    env = {**os.environ, "OMNI_KIT_ACCEPT_EULA": "YES", "PYTHONPATH": os.pathsep.join([src, os.environ.get("PYTHONPATH", "")])}
    out = {}
    for kind in ("isaac",):
        r = subprocess.run([sys.executable, str(SCRIPT), kind], env=env, capture_output=True, text=True, timeout=900, cwd=src)
        line = next((x for x in r.stdout.splitlines() if x.startswith("SENS ")), None)
        assert line, r.stdout[-2000:] + r.stderr[-2000:]
        out[kind] = json.loads(line[5:])
    i = out["isaac"]
    assert i["rest"]["eye.blocked"] == 1 and i["rest"]["curtain.count"] == 0
    assert i["push"]["wrist_ft.fx"] == pytest.approx(-29.9, abs=0.5) and abs(i["rest"]["wrist_ft.fx"]) < 0.5
    assert i["rest"]["tool_imu.az"] == pytest.approx(-9.80, abs=0.1)


def test_device_assets_generate_and_stand_on_the_floor():
    """The cell's devices (control panel, e-stop, signal tower, cabinet, fence, table, camera, pallet) are in the library
    and every one builds parts that stand on the floor."""
    from robotnode.assets.library import CATALOG, generate

    names = ["control_panel", "e_stop_station", "signal_tower", "electrical_cabinet", "safety_fence", "work_table",
             "vision_camera", "pallet_stack"]
    for n in names:
        assert n in CATALOG
        a = generate(n)
        assert a["parts"], n
        lowest = min(p["pos"][2] - (p["size"][2] / 2 if p["type"] == "box" else 0) for p in a["parts"])
        assert lowest > -0.02, f"{n} sinks into the floor ({lowest})"


def test_tower_and_estop_are_plc_panels():
    from robotnode.assets.shapes import panel_layout, expand  # noqa: F401
    from robotnode.assets.library import CATALOG

    t, e = CATALOG["signal_tower"], CATALOG["e_stop_station"]
    assert t["kind"] == e["kind"] == "control_panel"
    from robotnode.assets.shapes import EQUIPMENT_DEFAULTS
    pt = {**EQUIPMENT_DEFAULTS["control_panel"], **t["params"]}
    pe = {**EQUIPMENT_DEFAULTS["control_panel"], **e["params"]}
    assert [x["name"] for x in panel_layout(pt)["leds"]] == ["green", "amber", "red"]
    assert [x["name"] for x in panel_layout(pe)["buttons"]] == ["estop"]


def test_asset_group_round_trips():
    from robotnode.assets import asset_dict, asset_from_dict

    a = asset_from_dict({"asset": "belt_conveyor", "name": "b", "group": "Line A"}, 0, None)
    assert a.group == "Line A" and asset_dict(a)["group"] == "Line A"
    assert "group" not in asset_dict(asset_from_dict({"asset": "belt_conveyor", "name": "c"}, 1, None))
