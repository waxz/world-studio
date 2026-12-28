"""The Model tab's editor: SolidCraft's web build (a static site, MIT or Apache-2.0), hosted by the studio itself.

The site is 276 MB, so it is not in the repository: tools/get_solidcraft.py downloads the release, checks its SHA-256
against the release's SHA256SUMS.txt and unpacks it to worldstudio/vendor/solidcraft (or WS_SOLIDCRAFT). The studio serves
it at /solidcraft/ (web.py) from its own origin, so the page can drive the editor in a frame
(window.solidcraft: SolidCraft's docs/browser-api.md).

A design is a JSON text (the editor's document.export). The project keeps them as files of a models/ folder beside the
sketches/ one: <name>.sc.json (app.py, model_list / model_load / model_save / model_delete).
"""
from __future__ import annotations

import base64
import os
import re
import xml.etree.ElementTree as ET
from pathlib import Path

VERSION = "0.73.0"
MAX_DESIGN = 16 * 1024 * 1024  # the editor's own limit for a design's text


def site_dir() -> Path:
    env = os.environ.get("WS_SOLIDCRAFT")
    return Path(env) if env else Path(__file__).resolve().parents[2] / "vendor" / "solidcraft"


def installed() -> bool:
    return (site_dir() / "index.html").is_file()


def safe_name(name) -> str:
    n = re.sub(r"[^\w\-. ]", "_", str(name or "")).strip().strip(".")
    return n[:80] or "design"


def design_file(folder: Path, name) -> Path:
    return folder / (safe_name(name) + ".sc.json")


def list_designs(folder: Path) -> list[dict]:
    if not folder.is_dir():
        return []
    out = []
    for p in sorted(folder.glob("*.sc.json"), key=lambda x: x.stat().st_mtime, reverse=True):
        st = p.stat()
        out.append({"name": p.name[: -len(".sc.json")], "size": st.st_size, "mtime": st.st_mtime})
    return out


# ---- a robot designed in the editor: its URDF and meshes (File, Export, Simulation & Robotics, URDF) into the workspace
ROBOT_FILES = (".urdf", ".stl", ".obj", ".dae", ".glb", ".gltf")
MAX_ROBOT = 400 * 1024 * 1024
DEFAULT_LIMITS = (1000.0, 10.0)  # what the editor writes where joint.dynamics gave none (effort N m, velocity rad/s)


def analyse_urdf(text: str) -> dict:
    """The robot a URDF describes: links, joints (type, parent, child, limits), the driven ones in the order the file
    gives them, the tool link (the end of the chain after the last driven joint) and the total mass."""
    root = ET.fromstring(text)
    if root.tag != "robot":
        raise ValueError("not a URDF: no <robot>")
    links = [x.get("name") for x in root.findall("link")]
    mass = 0.0
    for x in root.findall("link"):
        m = x.find("inertial/mass")
        mass += float(m.get("value")) if m is not None else 0.0
    joints = []
    for j in root.findall("joint"):
        lim = j.find("limit")
        joints.append({"name": j.get("name"), "type": j.get("type"), "parent": j.find("parent").get("link"), "child": j.find("child").get("link"),
                       "lower": float(lim.get("lower", 0)) if lim is not None else None, "upper": float(lim.get("upper", 0)) if lim is not None else None,
                       "effort": float(lim.get("effort")) if lim is not None and lim.get("effort") else None,
                       "velocity": float(lim.get("velocity")) if lim is not None and lim.get("velocity") else None})
    driven = [j for j in joints if j["type"] in ("revolute", "continuous", "prismatic")]
    if not driven:
        raise ValueError("the robot has no joint that moves (revolute, continuous or prismatic): add joints in the editor (joint.create)")
    tip = driven[-1]["child"]
    kids = {}
    for j in joints:
        kids.setdefault(j["parent"], []).append(j["child"])
    while len(kids.get(tip, [])) == 1:
        tip = kids[tip][0]
    return {"name": root.get("name"), "links": links, "joints": joints, "driven": driven, "tip": tip, "mass": mass}


def _scalar(text) -> str:
    """A name as YAML reads it back: plain when that is what it means, else quoted. The names come from a URDF someone made: one with a
    line break in it would otherwise write settings of its own into the config."""
    import json

    import yaml

    t = str(text)
    return t if re.fullmatch(r"[\w./-]+", t, re.ASCII) and yaml.safe_load(t) == t else json.dumps(t)


def robot_config(name: str, urdf_rel: str, info: dict) -> tuple[str, list[str]]:
    """A robotnode config for the designed robot (the task controller, MuJoCo, implicit drives with gains from each
    joint's effort limit), and what the user should still set."""
    warn = []
    drv = info["driven"]
    names = [j["name"] for j in drv]
    kp, kd, init = [], [], []
    for j in drv:
        eff = j["effort"] or DEFAULT_LIMITS[0]
        if (j["effort"], j["velocity"]) == DEFAULT_LIMITS or j["effort"] is None:
            warn.append(f"{j['name']}: no effort or velocity limit was set (the editor wrote {DEFAULT_LIMITS[0]:g} N m and {DEFAULT_LIMITS[1]:g} rad/s): "
                        "set them with joint.dynamics in the editor")
        k = min(max(eff * 13.0, 50.0), 4000.0)
        kp.append(round(k, 1))
        kd.append(round(k / 20.0, 2))
        lo, hi = j["lower"], j["upper"]
        init.append(round(min(max(0.0, lo), hi), 4) if lo is not None and hi is not None else 0.0)
    for j in drv:
        if j["lower"] is None or j["upper"] is None:
            warn.append(f"{j['name']}: no limits in the URDF")
    lst = lambda a: "[" + ", ".join(f"{x:g}" for x in a) + "]"  # noqa: E731
    text = f"""# The robot designed in the Model tab ({name}): the task controller holds it until asked (the Tasks and Control tabs), MuJoCo
# simulates it. Written by worldstudio from the URDF SolidCraft exported; edit it like any config (robotnode/README.md).
robot:
  name: {name}
  urdf: {_scalar(urdf_rel)}
  joints: [{", ".join(map(_scalar, names))}]
  tip: {_scalar(info["tip"])}
  initial: {lst(init)}
link:
  state: {name}_state
  command: {name}_command
  status: {name}_status
  target: {name}_target
  joint_target: {name}_joint_target
runner:
  kind: mujoco
  dt: 0.002
  speed: 1.0
  publish_every: 2
  actuator:
    kind: implicit          # the simulator's joint drive; gains from each joint's effort limit (13 x effort, kd = kp / 20)
    kp: {lst(kp)}
    kd: {lst(kd)}
  command_timeout: 0.2
  collision:
    simulator: false
    check: coal
    margin: 0.005
    on_hit: log             # a designed robot's neighbouring links often overlap: log, then choose hold
controller:
  kind: task
  path: joint
  rate: 250
  kp: {lst(kp)}
  kd: {lst(kd)}
  feedforward: true
  max_speed: 1.0
  max_acc: 3.0
  max_jerk: 30.0
  max_lin_speed: 0.25
  max_lin_acc: 1.0
  max_lin_jerk: 5.0
  max_ang_speed: 1.0
  max_ang_acc: 3.0
  max_ang_jerk: 15.0
world:
  ground: true
"""
    return text, warn


def import_robot(workspace: Path, name: str, files: list[dict]) -> dict:
    """Write a designed robot's files ({name, data: base64}) to <workspace>/robots/<slug>/ with a config
    <workspace>/robots/<slug>.yaml, and a new project <workspace>/<slug>/ holding it. -> what was made."""
    from worldstudio.workspace import new_project, slug

    robot = slug(name)
    if not files:
        raise ValueError("no files")
    folder = Path(workspace) / "robots" / robot
    blobs: dict[str, bytes] = {}
    total = 0
    for f in files:
        fn = str(f.get("name") or "")
        if fn != Path(fn).name or fn.startswith(".") or not fn.lower().endswith(ROBOT_FILES):
            raise ValueError(f"file {fn!r}: a plain file name of a URDF or mesh")
        data = base64.b64decode(f.get("data") or "", validate=True)
        total += len(data)
        if total > MAX_ROBOT:
            raise ValueError("the robot's files are over 400 MB")
        blobs[fn] = data
    urdfs = [n for n in blobs if n.lower().endswith(".urdf")]
    if len(urdfs) != 1:
        raise ValueError(f"exactly one .urdf file expected, got {len(urdfs)}")
    info = analyse_urdf(blobs[urdfs[0]].decode("utf-8"))
    missing = [m for m in re.findall(r'filename="([^"]+)"', blobs[urdfs[0]].decode("utf-8")) if Path(m).name not in blobs]
    if missing:
        raise ValueError("the URDF names meshes that were not exported: " + ", ".join(sorted(set(missing))))
    folder.mkdir(parents=True, exist_ok=True)
    for fn, data in blobs.items():
        (folder / fn).write_bytes(data)
    cfg_path = Path(workspace) / "robots" / f"{robot}.yaml"
    text, warnings = robot_config(robot, f"{robot}/{urdfs[0]}", info)
    cfg_path.write_text(text, encoding="utf-8")
    proj = new_project(Path(workspace), name)
    ptxt = proj.read_text(encoding="utf-8").replace("robots: []                  # robotnode configs, relative to this file",
                                                    f"robots:                     # robotnode configs, relative to this file\n  - ../robots/{robot}.yaml")
    proj.write_text(ptxt, encoding="utf-8")
    return {"robot": robot, "config": str(cfg_path), "project": str(proj), "folder": str(folder), "joints": [j["name"] for j in info["driven"]],
            "links": len(info["links"]), "tip": info["tip"], "mass": round(info["mass"], 4), "warnings": warnings}
