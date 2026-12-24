"""Why the search changes two link lengths and not all: each distance between two joints of the reBot B601-RS made 10 % shorter and 10 % longer, all else as it is.
  base height (joint 1 to 2), upper arm (2 to 3), forearm (3 to 4), wrist a (4 to 5), wrist b (5 to 6), hand (6 to the tool's tip). Masses: only the upper arm's and forearm's go with the length.
PYTHONPATH=robotnode/src:linkmsg/src python tools/link_effect.py  ->  docs/design-validation/link_effect.json"""
import json
import sys
import xml.etree.ElementTree as ET
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
import design_direct as dd  # noqa: E402
import design_optimize as do  # noqa: E402

PART = {"base height": "joint2", "wrist a": "joint5", "wrist b": "joint6", "hand": "j_gripper_end"}
_urdf, SCALE = do.urdf, {}


def urdf(d, path):
    p = _urdf(d, path)
    t = ET.parse(path)
    for part, f in SCALE.items():
        o = next(j for j in t.getroot().findall("joint") if j.get("name") == PART[part]).find("origin")
        x = np.array([float(v) for v in o.get("xyz").split()])
        o.set("xyz", " ".join(repr(float(v)) for v in (x * [1, 1, f] if part == "base height" else x * f)))
    t.write(path)
    return p


do.urdf = urdf


def run(a):
    part, f = a
    SCALE.clear()
    d = dict(dd.REBOT)
    if part in ("upper arm", "forearm"):
        d["lu" if part == "upper arm" else "lf"] = f
    elif part:
        SCALE[part] = f
    r = dd.evaluate((d, None, 600, 4000, 2000))
    return {k: r[k] for k in ("load_kg", "stop2_mm", "reach_level_m")}


if __name__ == "__main__":
    P = ["base height", "upper arm", "forearm", "wrist a", "wrist b", "hand"]
    J = [(None, 1.0)] + [(p, f) for p in P for f in (.9, 1.1)]
    L = {}
    for n, j in (("base height", "joint2"), ("upper arm", "joint3"), ("forearm", "joint4"), ("wrist a", "joint5"), ("wrist b", "joint6"), ("hand", "j_gripper_end")):
        x = [float(v) for v in next(k for k in ET.parse(do.BASE).getroot().findall("joint") if k.get("name") == j).find("origin").get("xyz").split()]
        L[n] = 1e3 * (x[2] + .075 if n == "base height" else float(np.linalg.norm(x)))
    with ProcessPoolExecutor(6) as ex:
        R = list(ex.map(run, J))
    b, out = R[0], dict(rebot=R[0], length_mm=L, change={})
    print("reBot", {k: round(v, 3) for k, v in b.items()}, {k: round(v) for k, v in L.items()})
    for (p, f), r in zip(J[1:], R[1:]):
        out["change"].setdefault(p, {})[f"{f:g}"] = {k: 100 * (r[k] / b[k] - 1) for k in b}
        print(f"{p:12s} x {f}", {k: round(100 * (r[k] / b[k] - 1), 1) for k in b}, "%")
    (do.OUT / "link_effect.json").write_text(json.dumps(out, indent=1), newline="\n")
