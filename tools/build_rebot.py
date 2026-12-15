#!/usr/bin/env python3
"""Build the reBot Arm B601-DM and B601-RS example models from Seeed's reBot-DevArm repository.

    python tools/build_rebot.py --src /path/to/reBot-DevArm            (needs trimesh, numpy, pyvista: the WSL venv)

Copies each arm's URDF with only the meshes it uses into examples/rebot_b601_{dm,rs}/model/, the meshes thinned (about 8000 triangles
at most each, a quarter of the repository's 40-80 MB), the mesh paths made local (meshes/...). The joints, masses and inertias are the
repository's, untouched. The URDFs' own <limit effort> values are the motors' peak torques (checked by tools/check_rebot_specs.py).

Licence: the hardware and its description are CERN-OHL-W-2.0 (reBot-DevArm/LICENSE); the RS arm's meshes come from a third party
(LAN-GER/reBot-B601-RS-for-mujoco_sim) whose repository has no licence file (see Rebot_Arm_description/source.json): they stay in the
example only as a local build product, noted in model/ATTRIBUTION.md.
"""
from __future__ import annotations

import argparse
import re
import shutil
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
ARMS = {"dm": ("DM", "ReBot_Arm_DM.urdf", "rebot_b601_dm", "rebot_b601_dm.urdf"),
        "rs": ("RS", "ReBot_Arm_RS.urdf", "rebot_b601_rs", "rebot_b601_rs.urdf")}
MAX_TRIS = 8000


def thin(src: Path, dst: Path) -> tuple[int, int]:
    import numpy as np
    import pyvista as pv
    import trimesh

    m = trimesh.load(str(src), force="mesh")
    n0 = len(m.faces)
    if n0 > MAX_TRIS:
        p = pv.wrap(m)
        f = np.c_[np.full(len(m.faces), 3), m.faces].ravel()
        pd = pv.PolyData(np.asarray(m.vertices), f).decimate(1 - MAX_TRIS / n0)
        m = trimesh.Trimesh(np.asarray(pd.points), pd.faces.reshape(-1, 4)[:, 1:], process=True)
    dst.parent.mkdir(parents=True, exist_ok=True)
    m.export(str(dst))
    return n0, len(m.faces)


def build(src: Path, key: str) -> None:
    sub, urdf, out, name = ARMS[key]
    base = src / "Rebot_Arm_description" / sub
    text = (base / "urdf" / urdf).read_text(encoding="utf-8")
    dest = ROOT / "examples" / out / "model"
    n_in = n_out = 0
    for rel in sorted(set(re.findall(r'filename="\.\./(meshes/[^"]+)"', text))):
        a, b = thin(base / rel, dest / rel)
        n_in += a
        n_out += b
    text = text.replace('filename="../meshes/', 'filename="meshes/')
    (dest / name).write_text(text, encoding="utf-8")
    (dest / "ATTRIBUTION.md").write_text(
        f"# Model attribution\n\nreBot Arm B601-{sub} URDF and meshes: Seeed-Projects/reBot-DevArm (Rebot_Arm_description/{sub}), "
        "CERN-OHL-W-2.0. Joints, masses and inertias unchanged; the meshes are thinned to at most "
        f"{MAX_TRIS} triangles each and their paths made local (tools/build_rebot.py).\n"
        + ("The RS meshes come from LAN-GER/reBot-B601-RS-for-mujoco_sim, whose repository has no licence file: keep this build local.\n"
           if key == "rs" else ""), encoding="utf-8")
    print(f"{key}: {name}: meshes {n_in} -> {n_out} triangles in {dest}")


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--src", required=True, help="the cloned reBot-DevArm repository")
    ap.add_argument("--arm", choices=("dm", "rs", "both"), default="both")
    a = ap.parse_args()
    for k in (("dm", "rs") if a.arm == "both" else (a.arm,)):
        build(Path(a.src), k)
    return 0


if __name__ == "__main__":
    sys.exit(main())
