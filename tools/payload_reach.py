"""Payload and reach are one curve, not two numbers: the load the arm moves (peak torque, 2 m/s^2) at each reach, and the reach it has with a given load.
Poses even over reach and height (design_tests.even_poses); in each 5 cm of reach the load at 90 % of the poses (as the payload benchmark) and the median.
The reach with a load W: up to where 90 % of the poses in every 5 cm from 0.3 m outwards move W, linear between the bins' centres.
PYTHONPATH=robotnode/src:linkmsg/src python tools/payload_reach.py  ->  docs/design-validation/payload_reach.json"""
import json
import os
import sys
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
import contact_design as cd  # noqa: E402
import design_optimize as do  # noqa: E402

from robotnode import drive_arch as da  # noqa: E402
from robotnode.design_tests import even_poses  # noqa: E402

W, FROM, N = .05, .3, 4000
LOADS = (1.0, 2.0, 2.5, 3.0, 4.0)


def other(name):
    import yaml
    from qdd_compare import J8, J10, J43, J43P, LIB, rows

    from robotnode.control.kinematics import Kinematics
    if name == "reBot DM":
        c = yaml.safe_load((do.ROOT / "examples/rebot_b601_dm/rebot_b601_dm.yaml").read_text(encoding="utf-8"))["robot"]
        kin, v = Kinematics((do.ROOT / "examples/rebot_b601_dm" / c["urdf"]).resolve(), c["joints"], c["tip"]), rows([J43P] * 3 + [J10] * 3)
    else:
        kin, v = Kinematics(LIB / "openarm_v2/openarm_v2_left.urdf", [f"joint{i}" for i in range(1, 8)], "ee_base_link"), rows([J8] * 2 + [J43] * 2 + [J10] * 3)
    return kin, v["jref"], v["peak"]


def curve(a):
    name, d, k, acc = a
    if isinstance(d, str):                                                       # another arm (qdd_compare.py)
        kin, jr, pk = other(d)
    else:
        kin, v = cd.model(d), do.drives(d)
        jr, pk = (np.array([x[n] for x in v], float) for n in ("jref", "rated" if k == "rated" else "peak"))
    k = 1 if k == "rated" else k
    P = np.array([(np.hypot(*kin.tip_pose(q)[0][:2]), da.dyn_payload(kin, q, jr, np.array([0, 0, 1.0]), acc, k * pk)) for q in even_poses(kin, N, 1)])
    b = []
    for lo in np.arange(FROM, P[:, 0].max(), W):
        m = P[(P[:, 0] >= lo) & (P[:, 0] < lo + W), 1]
        if len(m) >= 40:
            b.append((float(lo + W / 2), float(np.percentile(m, 10)), float(np.median(m)), len(m)))
    full = float(P[:, 0].max())
    r, y = np.array([x[0] for x in b]), np.array([x[1] for x in b])
    reach = {}
    for w in LOADS:
        bad = np.where(y < w)[0]
        i = bad[0] if len(bad) else None
        reach[f"{w:g}"] = full if i is None else 0.0 if i == 0 else float(r[i - 1] + W * (y[i - 1] - w) / (y[i - 1] - y[i]))
    return dict(name=name, full_reach_m=full, curve=b, reach_with_load_m=reach)


if __name__ == "__main__":
    CC = json.load(open(do.OUT / "codesign_control.json"))
    B = do.BUILT
    J = [("today", B, 1, 2.), ("links 0.7", {**B, "lu": .7, "lf": .7}, 1, 2.), ("links 1.4", {**B, "lu": 1.4, "lf": 1.4}, 1, 2.), ("today, torque limit 70 %", B, .7, 2.), ("today, gentle 0.5 m/s2", B, 1, .5), ("today, fast 5 m/s2", B, 1, 5.), ("links 1.2", {**B, "lu": 1.2, "lf": 1.2}, 1, 2.), ("elbow motor RS00", {**B, "elbow": "robstride_rs00"}, 1, 2.),
                                                ("today, peak, still", B, 1, 0.), ("today, rated, still", B, "rated", 0.), ("reBot DM", "reBot DM", 1, 2.), ("OpenArm 2.0", "OpenArm 2.0", 1, 2.)]
    J += [("new" if c["chosen"] else c["name"], c["design"], 1, 2.) for c in CC[1:]]
    with ProcessPoolExecutor(min(16, os.cpu_count())) as ex:
        R = list(ex.map(curve, J))
    for x in R:
        print(f"{x['name']:28s} full {x['full_reach_m']:.2f}  with load", {k: round(v, 2) for k, v in x["reach_with_load_m"].items()})
        if x["name"] in ("today", "new", "reBot DM", "OpenArm 2.0", "elbow motor RS00", "today, rated, still"):
            print("     p10", [(round(a, 2), round(b, 1)) for a, b, _, _ in x["curve"]], "\n     med", [round(c, 1) for _, _, c, _ in x["curve"]])
    (do.OUT / "payload_reach.json").write_text(json.dumps(R, indent=1), newline="\n")
