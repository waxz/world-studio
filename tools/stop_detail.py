"""The stop taken apart: from the equation to the detailed drive, one detail at a time, with the config's gains and with gains tuned for each arm (codesign_control.tune,
1 ms loop, stable with doubled gains). Current arm and design B, worst joint, tool from 1 m/s; mm. Also: does the arm stand still after the stop (no vibration)?
PYTHONPATH=robotnode/src:linkmsg/src python tools/stop_detail.py  ->  docs/design-validation/stop_detail.json"""
import json
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
import codesign_control as cc  # noqa: E402
import design_optimize as do  # noqa: E402
import metric_agreement as ma  # noqa: E402
import payload_cases as pc  # noqa: E402

from robotnode import drive_arch as da  # noqa: E402
from robotnode.design_tests import level_pose  # noqa: E402

if __name__ == "__main__":
    C = json.load(open(do.OUT / "design_six_checked.json"))["chosen"]
    A = json.load(open(do.OUT / "metric_agreement.json"))
    full = dict(CMD=ma.CMD, MEAS=ma.MEAS, TAU=ma.TAU, PLAY=ma.PLAY)
    STEPS = {"gains only": dict(CMD=0, MEAS=0, TAU=ma.DT, PLAY=0, B=0), "+ friction": dict(CMD=0, MEAS=0, TAU=ma.DT, PLAY=0), "+ measurement 1 ms, current 2 ms": dict(CMD=0, PLAY=0), "+ command 2 ms, play": {}}
    out = {}
    for name, d in (("current arm", do.BUILT), ("design B", C["equal"]["design"])):
        kin, c, arm = pc.setup(d)
        v = do.drives(d)
        B = da.backdrive_torque(*(np.array([x[k] for x in v], float) for k in ("fr", "N", "eta")), .02)
        q = level_pose(kin)
        J, R = kin.jacobian(q)[:3], float(np.hypot(*kin.tip_pose(q)[0][:2]))
        js = [j for j in range(6) if np.linalg.norm(J[:, j]) > .1 * R]
        t = cc.tune((d, 1e-3))
        kd = np.array(t["kd"])
        G = {"normal gains": (np.array([300, 450, 300, 60, 60, 30.0]), np.array([15, 22, 15, 3, 3, 1.5])), "tuned gains": (t["rate"] * kd, kd)}
        out[name] = dict(equation=A[name]["stop"][0], tuned_kd=t["kd"], tuned_rate=t["rate"], tuned_idea_mm=t["tuned_mm"])
        for g, (kp, kd_) in G.items():
            ma.KP, ma.KD = kp, kd_
            for s, o in STEPS.items():
                for k, x in {**full, **{k: x for k, x in o.items() if k != "B"}}.items():
                    setattr(ma, k, x)
                b = B * o.get("B", 1)
                r, rest = 0.0, 0.0
                for j in js:
                    ma.clean(arm)
                    r = max(r, ma.det_stop(arm, q, j, b, c["peak"], 1 / np.linalg.norm(J[:, j])))
                    rest = max(rest, float(np.max(np.abs(arm.d.qvel[arm.dof]))))
                out[name].setdefault(g, {})[s] = dict(mm=r, joint_speed_after=rest)
        print(name, "equation", round(out[name]["equation"], 1), "tuned kd", t["kd"], "rate", t["rate"], "its own estimate", round(t["tuned_mm"], 1))
        for g in G:
            print("  ", g, {s: (round(x["mm"], 1), "still" if x["joint_speed_after"] < .05 else f"moving {x['joint_speed_after']:.2f} rad/s") for s, x in out[name][g].items()})
    (do.OUT / "stop_detail.json").write_text(json.dumps(out, indent=1), newline="\n")
