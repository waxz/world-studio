"""Run by test_assets.py (Isaac Sim's Python; or MuJoCo): the same scene in either: the UR5e held, an IR beam through its wrist, a banner beside; then 30 N down
on tool0: the sensors before and during."""
import sys, os, json, numpy as np
kind = sys.argv[1]
if kind == "isaac":
    from robotnode.runner.isaac import app
    app()
from robotnode.config import load
from robotnode.assets import asset_from_dict
from robotnode.runner import make_robot
from pathlib import Path
cfg = load(Path(__file__).resolve().parents[1] / "examples" / "robots" / "ur5e_teleop.yaml"); cfg.runner.kind = kind
cfg.world.assets = [asset_from_dict({"name": "eye", "asset": "ir_sensor", "pos": [0.49, 0.13, 0], "params": {"beam_height": 0.55}}, 0, None),
                    asset_from_dict({"name": "curtain", "asset": "laser_banner", "pos": [0.0, 0.9, 0]}, 1, None),
                    asset_from_dict({"name": "belt", "asset": "belt_conveyor", "pos": [-0.5, 0.9, 0], "params": {"length": 1.0}}, 2, None)]
names = cfg.sensor_channels()
r = make_robot(cfg, log=lambda *a: None)
q0 = np.array(cfg.robot.initial, float); z = np.zeros(6)
def run(n):
    for _ in range(n):
        r.apply(q0, z, z, r.kp, r.kd); r.step()
    return dict(zip(names, map(float, r.sensors())))
a = run(500)
r.set_wrenches({"tool0": (np.array([0, 0, -30.0]), np.zeros(3))})
b = run(500)
pick = lambda v: {k: round(v[k], 3) for k in names if not k.startswith("curtain.b")}
print("SENS " + json.dumps({"rest": pick(a), "push": pick(b)}), flush=True)
sys.stdout.flush(); os._exit(0)
