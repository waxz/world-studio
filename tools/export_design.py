"""Write a design found by tools/design_optimize.py as an arm of the workspace: examples/rebot_codesign (URDF with its links drawn at their new length, drives,
config, project), so the studio shows it and the benchmark runs on it.   PYTHONPATH=robotnode/src:linkmsg/src python tools/export_design.py [balanced|reach|built|file DESIGN.json NAME]"""
import json
import sys
import xml.etree.ElementTree as ET
from pathlib import Path

import numpy as np
import trimesh
import yaml

sys.path.insert(0, str(Path(__file__).resolve().parent))
import design_optimize as do

ROOT = do.ROOT
which = sys.argv[1] if len(sys.argv) > 1 else "balanced"
NAME = sys.argv[3] if which == "file" else "rebot_reference" if which == "built" else "rebot_codesign"          # built: today's arm through the same path (the catalogue's drive values)
d = json.loads(Path(sys.argv[2]).read_text()) if which == "file" else do.BUILT if which == "built" else json.loads((do.OUT / "optimize.json").read_text())["chosen"][which]["design"]
dst = ROOT / "examples" / NAME
(dst / "model/meshes").mkdir(parents=True, exist_ok=True)
rel = "../../rebot_b601_rs/model/"
u = dst / f"model/{NAME}.urdf"
do.urdf(d, u)
tree = ET.parse(u)
root = tree.getroot()
root.set("name", NAME)
m = trimesh.load(ROOT / "examples/rebot_b601_rs/model/meshes/visual/motor_2_3.STL")      # both motors in one file: one file each
far = m.triangles_center[:, 0] < -.118
for name, k in (("motor_2", ~far), ("motor_3", far)):
    m.submesh([np.where(k)[0]], append=True).export(dst / f"model/meshes/{name}.STL")


def stretch(stem, folder, L, f):
    """A link's mesh at its new length: its middle stretched, its two ends (the joints' housings) as they are."""
    m = trimesh.load(ROOT / f"examples/rebot_b601_rs/model/meshes/{folder}/{stem}.STL")
    x = np.abs(m.vertices[:, 0]) * np.sign(m.vertices[:, 0] * L).clip(0)
    v = m.vertices.copy()
    v[:, 0] += L * (f - 1) * np.clip((x - .06) / (abs(L) - .12), 0, 1)
    trimesh.Trimesh(v, m.faces, process=False).export(dst / f"model/meshes/{folder}_{stem}.STL")
    return f"meshes/{folder}_{stem}.STL"


scale, shift = {"cnc2": (-.236, d["lu"]), "cnc3": (.228, d["lf"])}, {"motor_4": .228 * (d["lf"] - 1), "motor_3": -.236 * (d["lu"] - 1) if d["elbow_at"] == "elbow" else .236}
for l in root.findall("link"):
    for tag in ("visual", "collision"):
        for v in list(l.findall(tag)):
            g = v.find("geometry/mesh")
            stem = Path(g.get("filename")).stem
            if stem == "motor_2_3":
                w = ET.fromstring(ET.tostring(v))
                g.set("filename", "meshes/motor_2.STL")
                w.find("geometry/mesh").set("filename", "meshes/motor_3.STL")
                x = w.find("origin")
                x.set("xyz", f"{shift['motor_3']} 0 {-.062 if d['elbow_at'] == 'shoulder' else 0}")   # (at the shoulder: beside the shoulder's own motor)
                l.append(w)
                continue
            L = (scale.get(stem) or {"link2": (-.236, d["lu"]), "link3": (.228, d["lf"])}.get(l.get("name"))) if tag == "collision" or stem in scale else None
            g.set("filename", stretch(stem, Path(g.get("filename")).parent.name, *L) if L else rel + g.get("filename"))
            if stem in shift:
                v.find("origin").set("xyz", f"{shift[stem]} 0 0")
tree.write(u)
v = do.drives(d)
r4 = lambda k: [round(float(x[k]), 5) for x in v]  # noqa: E731
act = dict(name="co-design drives (catalogue values)", kind="mit", motor_peak=[round(x["peak"] / x["N"] / x["eta"], 5) for x in v], motor_rated=[round(x["rated"] / x["N"] / x["eta"], 5) for x in v],
           current=0.85, efficiency=r4("eta"), ratio=r4("N"), armature=r4("jref"), friction=r4("fr"), motors=[do.motor(d, j) for j in range(1, 7)])
src = yaml.safe_load((ROOT / "examples/rebot_b601_rs/rebot_b601_rs_actuator_mit.yaml").read_text(encoding="utf-8"))
if which == "built":      # joints 5 and 6: at 3 and 1.5 they could shake without end after a push or a move (small inertia); calm up to 2.5 and 1.0
    src["kd"] = [*src["kd"][:4], 1.5, 0.6]
(dst / f"{NAME}_actuator.yaml").write_text("# written by tools/export_design.py from docs/design-validation/optimize.json: do not edit by hand\n" + yaml.safe_dump({**src, **act}, sort_keys=False), encoding="utf-8", newline="\n")
c = (ROOT / "examples/rebot_b601_rs/rebot_b601_rs_mit.yaml").read_text(encoding="utf-8")
c = c.replace("model/rebot_b601_rs.urdf", f"model/{NAME}.urdf").replace("rebot_b601_rs_actuator_mit.yaml", f"{NAME}_actuator.yaml").replace("rebot_b601_rs_mit", NAME).replace("rebot_rs_mit", NAME)
if which == "built":
    assert c.count("kd: [15, 22, 15, 3, 3, 1.5]") == 1
    c = c.replace("kd: [15, 22, 15, 3, 3, 1.5]", "kd: [15, 22, 15, 3, 1.5, 0.6]")
(dst / f"{NAME}.yaml").write_text(c, encoding="utf-8", newline="\n")
print(which, d, "->", dst)
