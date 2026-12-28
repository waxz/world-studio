"""A project's robot from its CAD model, in the project itself: a placeholder URDF first, the URDF made from the CAD (the Design tab's
links and joints: the robot builder's spec, urdf_builder.py) built, validated and saved over it, then a simulator bound to it.

    placeholder(project_dir, name)                        robot/<name>.urdf (a base and a locked placeholder joint), robot/<name>.yaml;
                                                          a robot of that name there already stays: <name>_2, _3...
                                                          (runner.kind: none: no simulator, no node starts) -> the config's path
    build(spec, meshes, parts, staging, materials)        the URDF and its meshes into a staging folder -> urdf_builder's table
    validate(urdf, joints)                                checks: it loads, MuJoCo compiles it (its total mass), masses and inertias
                                                          are physical, limits in order, it holds its pose under gravity
    install(config, staging_urdf, runner=None)            the staged URDF and meshes over the robot's; over the placeholder: its config
                                                          written (joints, tip, gains from each joint's effort). Saved again: only what
                                                          the CAD changed is set in the config, what was tuned since stays
    bind(config, kind)                                    runner.kind: none | mujoco | steel | isaac

The drives: implicit, the full effort at about 6 degrees (or 2 mm) off, kd = 0.06 kp, capped at the effort. The CAD's frame is the
robot's (z up as drawn). Collisions between links stay off (the parts touch as built at the joints).
"""

from __future__ import annotations

import math
import re
import shutil
import xml.etree.ElementTree as ET
from pathlib import Path

FULL_EFFORT_AT = {"revolute": math.radians(6.0), "continuous": math.radians(6.0), "prismatic": 0.002}
DAMPING_RATIO = 0.06
KINDS = ("none", "mujoco", "steel", "isaac")
PLACEHOLDER = "placeholder"   # the placeholder's joint: a URDF from the CAD replaces it


def _name(s: str) -> str:
    return re.sub(r"[^\w-]", "_", str(s or "robot")).strip("_")[:50] or "robot"


def _gains(kind: str, effort: float) -> tuple[float, float]:
    kp = round(effort / FULL_EFFORT_AT.get(kind, FULL_EFFORT_AT["revolute"]), 4)
    return kp, round(kp * DAMPING_RATIO, 5)


def _config(name: str, urdf: str, joints: list[str], tip: str, kinds: list[str], effort: list[float], runner: str, note: str) -> str:
    import yaml

    kp, kd = ([_gains(k, e)[i] for e, k in zip(effort, kinds)] for i in (0, 1))
    cfg = {"robot": {"name": name, "urdf": urdf, "joints": joints, "tip": tip, "initial": [0.0] * len(joints)},
           "link": {k: f"{name}_{k}" for k in ("state", "command", "status", "target", "joint_target")},
           "runner": {"kind": runner, "dt": 0.002, "speed": 1.0, "publish_every": 2,
                      "actuator": {"kind": "implicit", "kp": kp, "kd": kd, "effort_limit": [float(e) for e in effort]},
                      "command_timeout": 0.2, "collision": {"simulator": False, "check": "none", "margin": 0.001, "on_hit": "hold"}},
           "controller": {"kind": "task", "path": "joint", "rate": 250, "kp": list(kp), "kd": list(kd)}}
    return (f"# {name}: {note} (worldstudio cad_export.py)\n"
            "# runner.kind: none (no simulator bound: no node starts) | mujoco | steel | isaac. The drives: the full effort at about 6 degrees\n"
            "# (or 2 mm) off. Collisions between links are off (the parts touch as built at the joints).\n"
            + yaml.safe_dump(cfg, sort_keys=False, default_flow_style=None, width=120))


def placeholder(project_dir: Path, name: str) -> Path:
    """robot/<name>.urdf and .yaml: a base (a 5 cm marker) and one locked joint, until the URDF from the CAD is saved over it.
    Never over a robot already there: the next free name (<name>_2...)."""
    d = Path(project_dir) / "robot"
    d.mkdir(parents=True, exist_ok=True)
    first = name = _name(name)
    k = 2
    while (d / f"{name}.urdf").exists() or (d / f"{name}.yaml").exists():
        name, k = f"{first}_{k}", k + 1
    urdf = d / f"{name}.urdf"
    urdf.write_text(f"""<?xml version="1.0"?>
<!-- {name}: a PLACEHOLDER (worldstudio cad_export.py). The Design tab's CAD model card, 3 · Robot: Create and validate, then Save to
     the project, writes the URDF made from the CAD over this file. -->
<robot name="{name}">
  <link name="base">
    <inertial><origin xyz="0 0 0.025"/><mass value="1"/><inertia ixx="4e-4" iyy="4e-4" izz="4e-4" ixy="0" ixz="0" iyz="0"/></inertial>
    <visual><origin xyz="0 0 0.025"/><geometry><box size="0.05 0.05 0.05"/></geometry></visual>
  </link>
  <link name="{PLACEHOLDER}_tip">
    <inertial><mass value="0.01"/><inertia ixx="1e-6" iyy="1e-6" izz="1e-6" ixy="0" ixz="0" iyz="0"/></inertial>
  </link>
  <joint name="{PLACEHOLDER}" type="revolute">
    <parent link="base"/><child link="{PLACEHOLDER}_tip"/><origin xyz="0 0 0.05"/><axis xyz="0 0 1"/>
    <limit lower="-0.001" upper="0.001" effort="1" velocity="0.1"/>
  </joint>
</robot>
""")
    cfg = d / f"{name}.yaml"
    cfg.write_text(_config(name, urdf.name, [PLACEHOLDER], f"{PLACEHOLDER}_tip", ["revolute"], [1.0], "none",
                           "a placeholder until the URDF made from the project's CAD model is saved"))
    return cfg


def is_placeholder(config: Path) -> bool:
    from robotnode.config import load

    return load(str(config)).robot.joints == [PLACEHOLDER]


def build(spec: dict, meshes, parts: list[dict], staging: Path, materials: dict, collision: str = "parts") -> dict:
    from worldstudio import urdf_builder as ub

    spec = {**spec, "name": _name(spec.get("name")), "links": [{**L, "name": ub._name(L["name"]), "parent": ub._name(L["parent"]) if L.get("parent") else None}
                                                               for L in spec["links"]]}
    order = ub.check(spec)
    if not any(L.get("parent") and (L.get("joint") or {}).get("type", "revolute") != "fixed" for L in order):
        raise ValueError("no moving joint: give a link a revolute, continuous or prismatic joint")
    if staging.exists():
        shutil.rmtree(staging)
    staging.mkdir(parents=True)
    return ub.build(spec, meshes, parts, staging, materials, collision=collision)


def urdf_robot(urdf: Path) -> dict:
    """{joints: the moving ones [(name, type, effort)], tip: the end of the longest chain}."""
    root = ET.parse(urdf).getroot()
    parent = {j.find("child").get("link"): j.find("parent").get("link") for j in root.findall("joint")}
    links = [ln.get("name") for ln in root.findall("link")]
    depth = {}
    for ln in links:
        k, n = 0, ln
        while n in parent and k < 200:
            n, k = parent[n], k + 1
        depth[ln] = k
    moving = []
    for j in root.findall("joint"):
        if j.get("type") in ("revolute", "continuous", "prismatic") and j.find("mimic") is None:
            lim = j.find("limit")
            moving.append((j.get("name"), j.get("type"), float(lim.get("effort", 10)) if lim is not None else 10.0))
    return {"joints": moving, "tip": max(depth, key=lambda n: depth[n]) if depth else "", "links": links}


def validate(urdf: Path) -> dict:
    """The URDF's checks: [{check, ok, detail}] and the compiled model's total mass. ok overall: no check failed."""
    import numpy as np

    checks = []
    add = lambda c, ok, d: checks.append({"check": c, "ok": bool(ok), "detail": d})  # noqa: E731
    root = ET.parse(urdf).getroot()
    r = urdf_robot(urdf)
    add("moving joints", r["joints"], ", ".join(n for n, _, _ in r["joints"]) or "none")
    missing = [m.get("filename") for m in root.iter("mesh") if not (urdf.parent / m.get("filename", "")).is_file()]
    add("mesh files", not missing, "all there" if not missing else f"missing: {', '.join(missing[:3])}")
    bad_mass, bad_I = [], []
    for ln in root.findall("link"):
        inr = ln.find("inertial")
        if inr is None:
            continue
        m = float(inr.find("mass").get("value"))
        ie = inr.find("inertia")
        I = np.array([[float(ie.get(a)) for a in r_] for r_ in (("ixx", "ixy", "ixz"), ("ixy", "iyy", "iyz"), ("ixz", "iyz", "izz"))])
        ev = np.linalg.eigvalsh(I)
        if not m > 0:
            bad_mass.append(ln.get("name"))
        if ev.min() <= 0 or ev.max() > ev.sum() - ev.max() + 1e-12:   # positive, and the triangle inequality
            bad_I.append(ln.get("name"))
    add("link masses", not bad_mass, "all above 0" if not bad_mass else f"not above 0: {', '.join(bad_mass)}")
    add("inertias", not bad_I, "positive, triangle inequality holds" if not bad_I else f"not physical: {', '.join(bad_I)}")
    bad_lim = [j.get("name") for j in root.findall("joint") if j.get("type") in ("revolute", "prismatic") and j.find("limit") is not None
               and not float(j.find("limit").get("lower", 0)) < float(j.find("limit").get("upper", 0))]
    add("joint limits", not bad_lim, "lower below upper" if not bad_lim else f"lower not below upper: {', '.join(bad_lim)}")
    try:
        from worldstudio import robot_loads as rl

        rl.describe(urdf)
        add("loads as a robot", True, "Pinocchio")
    except Exception as e:  # noqa: BLE001
        add("loads as a robot", False, f"{type(e).__name__}: {e}"[:200])
    mass = None
    try:
        import mujoco

        m = mujoco.MjModel.from_xml_path(str(urdf))
        mass = round(float(m.body_mass.sum()), 4)
        # the links MuJoCo keeps: every link but the root and those fixed to it (a chain of fixed joints from the root is fused
        # into the world: a root with no mass and the base hanging on it, as SolidCraft writes it, included)
        kids = {j.find("child").get("link") for j in root.findall("joint")}
        fixed_to = {}
        for j in root.findall("joint"):
            if j.get("type") == "fixed":
                fixed_to.setdefault(j.find("parent").get("link"), []).append(j.find("child").get("link"))
        world = {ln.get("name") for ln in root.findall("link") if ln.get("name") not in kids}
        todo = list(world)
        while todo:
            for c in fixed_to.get(todo.pop(), []):
                if c not in world:
                    world.add(c)
                    todo.append(c)
        urdf_moving = sum(float(ln.find("inertial/mass").get("value")) for ln in root.findall("link")
                          if ln.get("name") not in world and ln.find("inertial") is not None)
        add("MuJoCo compiles it", True, f"{m.nbody - 1} bodies, {m.njnt} joints; compiled mass {mass} kg (MuJoCo leaves out the base: it is "
            f"fixed to the world)")
        add("compiled mass = the URDF's", abs(mass - urdf_moving) <= max(1e-3, 0.01 * urdf_moving),
            f"{mass} kg compiled, {urdf_moving:.4f} kg in the URDF's moving links")
    except Exception as e:  # noqa: BLE001
        add("MuJoCo compiles it", False, f"{type(e).__name__}: {e}"[:200])
    if mass is not None and r["joints"]:
        try:
            from worldstudio.bom_sim import simulate

            s = simulate(urdf, {}, seconds=1.0)
            worst = max((abs(j["error"]) for j in s["joints"] if j["error"] is not None), default=0.0)
            sat = [j["name"] for j in s["joints"] if j["saturated"]]
            ok = np.isfinite(worst) and not sat and worst < 5.0
            add("holds its pose under gravity", ok, f"1 s at 0, drives at their effort limits: worst error {worst:.2f}"
                + (f"; at the effort limit: {', '.join(sat)} (raise its effort or lighten what it carries)" if sat else ""))
        except Exception as e:  # noqa: BLE001
            add("holds its pose under gravity", False, f"{type(e).__name__}: {e}"[:200])
    return {"checks": checks, "ok": all(c["ok"] for c in checks), "compiled_mass_kg": mass}   # (the moving links': MuJoCo fuses the base)


def _block(node) -> bool:
    """A list or mapping on lines of its own (a list no deeper than its key has flow_style None, not False)."""
    return isinstance(node.value, list) and not node.flow_style


def _span(node) -> tuple[int, int]:
    """A YAML node's own text (a block list's end mark lies past the comments after it: its last item's end instead)."""
    if _block(node) and node.value:
        last = node.value[-1]
        return node.start_mark.index, _span(last[1] if isinstance(last, tuple) else last)[1]
    return node.start_mark.index, node.end_mark.index


def _set_values(text: str, changes: dict) -> str:
    """The YAML text with these values ({(key, key...): value}, keys that are in it) replaced, the rest (comments too) as it is."""
    import yaml

    root, cuts = yaml.compose(text), []
    for path, value in changes.items():
        node = root
        for key in path:
            node = next(v for k, v in node.value if k.value == key)
        a, b = _span(node)
        s = yaml.safe_dump(value, default_flow_style=True, sort_keys=False, width=100000).strip().removesuffix("...").strip()
        cuts.append((a, b, (" " if _block(node) else "") + s))   # (deeper than its key, for a list on lines of its own)
    for a, b, s in sorted(cuts, reverse=True):
        text = text[:a] + s + text[b:]
    return text


def _updated(text: str, old: dict, new: dict, runner: str | None) -> tuple[str, list[str]]:
    """A robot's config after its URDF changed from `old` to `new` (urdf_robot's): -> (the text, notes). The joints and the tip follow the
    URDF. A value a joint (gain, effort limit) still as the old URDF gave it follows the new one; one changed since is kept, by the
    joint's name. Every other key stays."""
    import yaml

    cfg = yaml.safe_load(text)
    if "extends" in cfg:
        raise ValueError("the robot's config extends another one: save the CAD model's URDF to a config of its own")
    was = [str(j) for j in cfg["robot"]["joints"]]
    names = [n for n, _, _ in new["joints"]]
    given = {n: (k, e) for n, k, e in old["joints"]}
    now = {n: (k, e) for n, k, e in new["joints"]}
    auto = {"kp": lambda k, e: _gains(k, e)[0], "kd": lambda k, e: _gains(k, e)[1], "effort_limit": lambda k, e: float(e), "initial": lambda k, e: 0.0,
            "home": lambda k, e: 0.0}
    changes, notes = {}, []

    def per_joint(path: tuple, v) -> None:
        if not isinstance(v, list) or len(v) != len(was):
            return
        have, key, out = dict(zip(was, v)), path[-1], []
        for n in names:
            f = auto.get(key)
            if n not in have:   # a new joint
                if f:
                    out.append(f(*now[n]))
                else:
                    out.append(0.0 if key in ("damping", "friction", "friction_static", "armature", "encoder_bias") else max(v) if v else 0.0)
                    notes.append(f"{'.'.join(path)}: {out[-1]:g} put in for the new joint {n}: check it")
            elif f and n in given and isinstance(have[n], (int, float)) and abs(have[n] - f(*given[n])) <= 1e-6 * max(1.0, abs(have[n])):
                out.append(f(*now[n]))
            else:
                out.append(have[n])
        if out != v:
            changes[path] = out

    if names != was:
        changes["robot", "joints"] = names
        gone = [n for n in was if n not in names]
        if gone:
            notes.append(f"joints gone from the CAD model: {', '.join(gone)}")
    tip = cfg["robot"].get("tip")
    if tip and tip != new["tip"] and (tip == old["tip"] or tip not in new["links"]):   # (a tip chosen since stays while its link is there)
        changes["robot", "tip"] = new["tip"]
    if runner and cfg["runner"].get("kind") != runner:
        changes["runner", "kind"] = runner
    per_joint(("robot", "initial"), cfg["robot"].get("initial"))
    act = (cfg.get("runner") or {}).get("actuator")
    for key in ("kp", "kd"):
        per_joint(("runner", key), (cfg.get("runner") or {}).get(key))
    for key in act if isinstance(act, dict) else ():
        per_joint(("runner", "actuator", key), act[key])
    for key in ("kp", "kd", "home"):
        per_joint(("controller", key), (cfg.get("controller") or {}).get(key))
    if isinstance(act, str) and names != was:
        notes.append(f"runner.actuator: {act}: its values a joint are for the joints before: check them")
    if not changes:
        return text, notes
    want = yaml.safe_load(text)
    for path, v in changes.items():
        d = want
        for key in path[:-1]:
            d = d[key]
        d[path[-1]] = v
    out = _set_values(text, changes)
    try:
        same = yaml.safe_load(out) == want
    except yaml.YAMLError:
        same = False
    if not same:   # (a layout the edit does not handle, an anchor say: written anew, without its comments)
        out = yaml.safe_dump(want, sort_keys=False, default_flow_style=None, width=120)
        notes.append("the config was written anew: its comments are gone")
    return out, notes


def install(config: Path, staging_urdf: Path, runner: str | None = None) -> dict:
    """The staged URDF and its meshes into the robot's folder, over the robot's URDF. The placeholder's config is written anew; one saved
    before keeps what was set in it since (_updated). Nothing is written when the new config would not load."""
    import yaml

    from robotnode.config import from_dict, load

    config = Path(config)
    old = load(str(config))
    name = old.robot.name
    d = config.parent
    staging_urdf = Path(staging_urdf)
    urdf = d / f"{name}.urdf"
    r = urdf_robot(staging_urdf)
    names, notes = [n for n, _, _ in r["joints"]], []
    before = Path(old.robot.urdf)
    if old.robot.joints == [PLACEHOLDER]:
        cfg = _config(name, urdf.name, names, r["tip"], [k for _, k, _ in r["joints"]], [e for _, _, e in r["joints"]], runner or old.runner.kind,
                      "made from the project's CAD model")
    else:
        if before != urdf.resolve() or not before.is_file():
            raise ValueError(f"{config.name}: its robot.urdf is {before}, not the {urdf.name} beside it: nothing saved")
        cfg, notes = _updated(config.read_text(), urdf_robot(before), r, runner)
    c = yaml.safe_load(cfg)
    from_dict({**c, "robot": {**c["robot"], "urdf": str(staging_urdf.resolve())}}, d, config)   # (with the new URDF; raises: nothing written yet)
    # the meshes: robot/meshes, or a folder of the robot's own when another robot's URDF is in robot/ (it may use meshes/)
    shared = any(p.resolve() != urdf.resolve() for p in d.glob("*.urdf"))
    folder = f"{name}_meshes" if shared else "meshes"
    for sub in ("visual", "collision"):
        src, dst = staging_urdf.parent / "meshes" / sub, d / folder / sub
        if dst.exists():
            shutil.rmtree(dst)
        if src.exists():
            shutil.copytree(src, dst)
    text = staging_urdf.read_text()
    text = re.sub(r'<robot name="[^"]*"', f'<robot name="{name}"', text, count=1)
    if shared:
        text = text.replace('filename="meshes/', f'filename="{folder}/')
    urdf.write_text(text)
    if not config.is_file() or config.read_text() != cfg:
        config.write_text(cfg)
    return {"config": str(config), "urdf": str(urdf), "joints": names, "tip": r["tip"], "runner": runner or old.runner.kind, "notes": notes}


def bind(config: Path, kind: str) -> None:
    """The robot's simulator: runner.kind in its config (the rest of the file as it is)."""
    import yaml

    if kind not in KINDS:
        raise ValueError(f"simulator: {' | '.join(KINDS)}")
    config = Path(config)
    text = config.read_text()
    lines = text.splitlines(keepends=True)
    start = next((i for i, ln in enumerate(lines) if re.match(r"^runner\s*:", ln)), None)
    if start is None:
        raise ValueError(f"{config.name}: no runner: block")
    for i in range(start + 1, len(lines)):
        if re.match(r"^\S", lines[i]):
            break
        m = re.match(r"^(\s+)kind\s*:\s*\S+(.*)$", lines[i].rstrip("\n"))
        if m and len(m.group(1)) == len(re.match(r"^(\s+)", lines[start + 1]).group(1)):
            lines[i] = f"{m.group(1)}kind: {kind}{m.group(2)}\n"
            out = "".join(lines)
            assert (yaml.safe_load(out)["runner"]["kind"]) == kind
            config.write_text(out)
            return
    raise ValueError(f"{config.name}: no runner.kind")
