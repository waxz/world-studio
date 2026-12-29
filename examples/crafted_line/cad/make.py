"""The machines' assets, made with model-crafter (https://github.com/waxz/model-crafter, beside this repository or $MODEL_CRAFTER):

    ~/.venv/bin/python examples/crafted_line/cad/make.py [NAME ...]

For each machine of machines.py:
  1. step/NAME.step          its solids, named and coloured (OpenCascade)
  2. step/NAME.robot.json    its links and joints, which parts are in which, which collide, which are a sensor's beam, and the asset builder's
                             options: model-crafter's robot definition (its page opens the STEP with it: ./run.sh NAME.step; the same machines
                             are model-crafter's examples/machines)
  3. ../assets/NAME/         model-crafter's asset export with joints: the URDF, the meshes, the shapes that collide; then what
                             machines.py says of it written into its asset.yaml
"""

import os
import sys
import tempfile
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path[:0] = [str(HERE), str(Path(os.environ.get("MODEL_CRAFTER") or HERE.parents[3] / "model-crafter") / "src")]
from machines import MACHINES  # noqa: E402


def draw(m, path: Path) -> None:
    from model_crafter.assembly_edit import _empty, _write
    from OCP.BRepPrimAPI import BRepPrimAPI_MakeBox, BRepPrimAPI_MakeCylinder
    from OCP.gp import gp_Ax2, gp_Dir, gp_Pnt
    from OCP.Quantity import Quantity_Color, Quantity_TOC_sRGB
    from OCP.TCollection import TCollection_ExtendedString
    from OCP.TDataStd import TDataStd_Name
    from OCP.TopLoc import TopLoc_Location
    from OCP.XCAFDoc import XCAFDoc_ColorType, XCAFDoc_DocumentTool

    doc, st = _empty()
    colours = XCAFDoc_DocumentTool.ColorTool_s(doc.Main())
    root = st.NewShape()
    TDataStd_Name.Set_s(root, TCollection_ExtendedString(path.stem))
    for name, _, sh, hx in m.parts:
        if sh[0] == "box":
            s = BRepPrimAPI_MakeBox(gp_Pnt(*map(float, sh[1])), gp_Pnt(*map(float, sh[2]))).Shape()
        else:
            s = BRepPrimAPI_MakeCylinder(gp_Ax2(gp_Pnt(*map(float, sh[1])), gp_Dir(*map(float, sh[2]))), float(sh[3]), float(sh[4])).Shape()
        part = st.AddShape(s, False)
        TDataStd_Name.Set_s(part, TCollection_ExtendedString(name))
        colours.SetColor(part, Quantity_Color(*(int(hx[k:k + 2], 16) / 255 for k in (1, 3, 5)), Quantity_TOC_sRGB), XCAFDoc_ColorType.XCAFDoc_ColorGen)
        TDataStd_Name.Set_s(st.AddComponent(root, part, TopLoc_Location()), TCollection_ExtendedString(name))
    st.UpdateAssemblies()
    _write(doc, str(path))


def definition(m, name: str, parts: list[dict]) -> dict:
    """model-crafter's robot definition: the parts by their numbers in the STEP."""
    ids = {p["name"]: p["id"] for p in parts}
    assert len(ids) == len(m.parts) and all(n in ids for n, *_ in m.parts), (name, sorted(ids))
    return {"name": name, "origin_mm": [0.0, 0.0, 0.0], "collide": {"rest": "none", "parts": {str(ids[n]): how for n, how in m.collide.items()}}, "links": [
        {"name": link, "parts": [ids[n] for n, of, *_ in m.parts if of == link], "material": "aluminium 6061-T6", "mass_kg": None,
         "parent": up[0] if up else None, "joint": up[1] if up else None} for link, up in m.links.items()],
        "asset": {"name": name, "category": "conveyor" if m.yaml.get("surfaces") else "sensor", "description": m.yaml["description"], "origin": "cad", "joints": True,
                  "machine": {k: m.yaml[k] for k in ("surfaces", "actuators", "accel") if m.yaml.get(k)}}}


def make(name: str, work: Path) -> None:
    import yaml

    from model_crafter.asset import export_asset
    from model_crafter.export import _copy_spec
    from model_crafter.model import Model

    m, step = MACHINES[name](), HERE / "step" / f"{name}.step"
    step.parent.mkdir(exist_ok=True)
    draw(m, step)
    c = Model(step, work / name)
    c.out.mkdir(parents=True)
    c.load(log=lambda s: None)
    c.spec = definition(m, name, c.parts)
    c.save_spec()   # (with each part's name, volume and place: they are found again in the STEP)
    _copy_spec(c.spec_file.read_text(encoding="utf-8"), step.with_suffix(".robot.json"))
    r = export_asset(c, name, str(HERE.parent / "assets"), **{k: v for k, v in c.spec["asset"].items() if k != "name"}, log=lambda s: None)
    f = Path(r["path"]) / "asset.yaml"
    head, y = f.read_text(encoding="utf-8").split("\nname:", 1)
    y = yaml.safe_load("name:" + y)
    y.update({"kind": name, **m.yaml})
    for s in y["sensors"]:
        if s.get("part") in m.sensor_names:
            s["name"] = m.sensor_names[s["part"]]
    f.write_text(head + "\n" + yaml.safe_dump(y, default_flow_style=None, sort_keys=False, width=110), encoding="utf-8", newline="\n")
    print(f"{name}: {r['parts']} parts, {r['links']} links, {r['joints']} joints; collides: {r['how']}; from above {r['above']}"
          + "".join(f"\n  ! {w}" for w in r["warnings"]), flush=True)


if __name__ == "__main__":
    os.makedirs(HERE.parent / "assets", exist_ok=True)
    with tempfile.TemporaryDirectory() as tmp:
        for n in sys.argv[1:] or MACHINES:
            make(n, Path(tmp))
