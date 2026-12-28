"""A project: several robots (each a robotnode config) in one world.

    project:
      name: two-arm cell
      description: the UR5e and the CRX-10iA side by side
    robots:                         # robotnode configs, relative to this file
      - ur5e_teleop.yaml
      - config: crx10ia_teleop.yaml
        base_pos: [0.0, 1.4, -0.75] # where this robot stands in the project (instead of its config's robot.base_pos)
    world:                          # the world every robot is in (instead of each config's own world:)
      ground: true
      objects: [...]
    nodes:                          # the studio's tasks for it (worldstudio/nodes.py): which start with the project
      gateway: {autostart: true}    # a node the project plans (the cell, runners, line, gateway, plc stand-ins,
      plc plc: {autostart: false}   #   controllers): started with it unless autostart: false; Run starts these
      controller ur5e: {enabled: false}   # enabled: false: not run at all (not listed): a PLC outside does the control
      belt demo:                    # a task of your own: a module (-m) or a .py beside the project, by hand unless
        run: robotnode.fieldbus.demo_client   # autostart: true; args, delay (s after the others), python (sim, isaac)
        args: [--channel, demo]

Each robot keeps its own config (its URDF, link topics, runner, controller); the project says which robots there are,
where they stand and the one world they share. The runners take the project with `--project` (`python -m robotnode
sim ROBOT.yaml --project PROJECT.yaml`), the studio opens it (`python -m worldstudio PROJECT.yaml`).
"""

from __future__ import annotations

import re
from dataclasses import dataclass, field
from pathlib import Path

from robotnode.config import Config, WorldConfig, load, world_from_dict


@dataclass
class ProjectRobot:
    config: Path  # the robot's robotnode config
    base_pos: list[float] | None = None  # the project's placement, else the config's robot.base_pos


@dataclass
class Project:
    name: str
    path: Path | None
    robots: list[ProjectRobot]
    world: WorldConfig = field(default_factory=WorldConfig)
    description: str = ""
    line: dict = field(default_factory=dict)  # robotnode line's settings (robotnode/flow/line.py): its conveyors moving
    layout: dict = field(default_factory=dict)  # worldstudio's: the drawings (DXF) and the sketch on the floor
    cell: dict = field(default_factory=dict)  # robotnode cell's: which robots and whether the line share one simulator
    nodes: dict = field(default_factory=dict)  # the studio's tasks: {name: {autostart, run, args, delay, python}}
    cad: dict = field(default_factory=dict)  # its CAD model: {file: the STEP/STL; robot: the robot config it becomes; spec: its links & joints} (absolute)

    def configs(self) -> list[Config]:
        """The robots' configs, each with the project's world and placement. The world is one object, shared."""
        out, names = [], set()
        for r in self.robots:
            cfg = load(r.config)
            if cfg.robot.name in names:
                raise ValueError(f"project: two robots named {cfg.robot.name} (robot.name must differ)")
            names.add(cfg.robot.name)
            apply(cfg, self, r)
            out.append(cfg)
        return out

    def entry(self, cfg: Config) -> ProjectRobot | None:
        """The project's entry for this config (by its file)."""
        p = Path(cfg.path).resolve() if cfg.path else None
        return next((r for r in self.robots if p is not None and r.config == p), None)


CAD_KEYS = ("file", "robot", "spec")


def cad_of(d: dict, folder: Path) -> dict:
    """The cad: block (a project made from a CAD model): file (the STEP or STL), robot (the robot config it becomes: a placeholder URDF
    until the URDF made from the CAD replaces it), spec (the links and joints set on it); paths made absolute."""
    c = dict(d.get("cad") or {})
    bad = set(c) - set(CAD_KEYS)
    if bad:
        raise ValueError(f"cad: unknown {', '.join(sorted(bad))} ({', '.join(CAD_KEYS)})")
    return {k: str((folder / Path(str(v)).expanduser()).resolve()) for k, v in c.items() if v}
PROJECT_FILE = "project.yaml"  # a project is a folder with this file (its other files beside it)


def project_file(path: str | Path) -> Path:
    """A project's file: the folder's project.yaml, or the file given."""
    p = Path(path).expanduser()
    return p / PROJECT_FILE if p.is_dir() else p


def is_project(path: str | Path) -> bool:
    """A project folder (its project.yaml), or a YAML file of a project (project:, robots: or line:; a robot config has
    robot:)."""
    import yaml

    p = project_file(path)
    try:
        d = yaml.safe_load(p.read_text()) or {}
    except (OSError, yaml.YAMLError):
        return False
    if not isinstance(d, dict) or "robot" in d:
        return False
    return p.name == PROJECT_FILE or isinstance(d.get("robots"), list) or "line" in d or "project" in d


def load_project(path: str | Path) -> Project:
    import yaml

    path = project_file(path).resolve()
    d = yaml.safe_load(path.read_text()) or {}
    unknown = set(d) - {"project", "robots", "world", "line", "layout", "cell", "nodes", "cad"}
    if unknown:
        raise ValueError(f"{path.name}: unknown {', '.join(sorted(unknown))} (project, robots, world, line, layout, cell, "
                         "nodes, cad)")
    meta = d.get("project") or {}
    cad = cad_of(d, path.parent)
    robots = []
    for k, r in enumerate(d.get("robots") or []):
        if isinstance(r, str):
            r = {"config": r}
        bad = set(r) - {"config", "base_pos"}
        if bad or not r.get("config"):
            raise ValueError(f"robots[{k}]: config (a robotnode config) and optionally base_pos")
        base = None
        if r.get("base_pos") is not None:
            base = [float(x) for x in r["base_pos"]]
            if len(base) != 3:
                raise ValueError(f"robots[{k}].base_pos: x, y, z")
        robots.append(ProjectRobot((path.parent / Path(r["config"]).expanduser()).resolve(), base))
    return Project(str(meta.get("name") or path.stem), path, robots, world_from_dict(d.get("world") or {}, path.parent),
                   str(meta.get("description") or ""), dict(d.get("line") or {}), dict(d.get("layout") or {}),
                   dict(d.get("cell") or {}), nodes_of(d.get("nodes") or {}, path.name), cad)


NODE_KEYS = {"autostart", "run", "args", "delay", "python", "enabled", "backend"}


def nodes_of(d, where: str = "project") -> dict:
    """The nodes: block checked: {name: {autostart: bool, enabled: bool, run: str, args: [str], delay: s, python: sim | isaac, backend: mujoco | isaac | steel}}."""
    if not isinstance(d, dict):
        raise ValueError(f"{where}: nodes: a mapping of node names")
    out = {}
    for name, v in d.items():
        v = {"autostart": bool(v)} if isinstance(v, bool) else dict(v or {})
        bad = set(v) - NODE_KEYS
        if bad:
            raise ValueError(f"{where}: nodes.{name}: unknown {', '.join(sorted(bad))} ({', '.join(sorted(NODE_KEYS))})")
        if "args" in v and not isinstance(v["args"], list):
            raise ValueError(f"{where}: nodes.{name}.args: a list")
        if v.get("python", "sim") not in ("sim", "isaac"):
            raise ValueError(f"{where}: nodes.{name}.python: sim or isaac")
        if "backend" in v and v["backend"] not in ("mujoco", "isaac", "steel"):   # a runner's simulator instead of its config's
            raise ValueError(f"{where}: nodes.{name}.backend: mujoco, isaac or steel")
        out[str(name)] = v
    return out


def nodes_yaml(nodes: dict) -> str:
    """The nodes: block as the studio writes it (one line a node)."""
    import yaml

    if not nodes:
        return "nodes: {}\n"
    lines = ["nodes:                      # the studio's tasks: autostart (with the project) or by hand; run: a task "
             "of your own"]
    for name, v in nodes.items():
        body = yaml.safe_dump(v, default_flow_style=True, sort_keys=False, width=1000).strip()
        key = yaml.safe_dump(name, default_style=None).strip().removesuffix("\n...").strip()
        lines.append(f"  {key}: {body}")
    return "\n".join(lines) + "\n"


def save_nodes(project: Project) -> None:
    """The project file's nodes: block written back (the rest of the file as it is)."""
    import yaml

    path = Path(project.path)
    out = replace_block(path.read_text(), "nodes", nodes_yaml(project.nodes))
    nodes_of(yaml.safe_load(out).get("nodes") or {}, path.name)  # reads back
    path.write_text(out)


def apply(cfg: Config, project: Project, entry: ProjectRobot | None = None) -> Config:
    """The project's world and this robot's placement into its config."""
    cfg.world = project.world
    entry = entry or project.entry(cfg)
    if entry is not None and entry.base_pos is not None:
        cfg.robot.base_pos = list(entry.base_pos)
    return cfg


def from_configs(cfgs: list[Config]) -> Project:
    """No project file: the configs given, in the first one's world (saved into that file)."""
    first = cfgs[0]
    world = first.world
    for c in cfgs:
        c.world = world
    return Project(first.robot.name if len(cfgs) == 1 else "(no project file)", None,
                   [ProjectRobot(Path(c.path).resolve() if c.path else Path(c.robot.name)) for c in cfgs], world)


# ---- writing back: a top-level block replaced, the rest of the file (its comments too) as it is ----------------------
def _num(x: float) -> str:
    s = f"{float(x):.6g}"
    return "0" if s == "-0" else s


def replace_block(text: str, key: str, block: str) -> str:
    """The YAML text with its top-level `key:` block (to the next top-level key) replaced by block, or appended."""
    lines = text.splitlines(keepends=True)
    start = next((k for k, ln in enumerate(lines) if re.match(rf"^{key}\s*:", ln)), None)
    if start is None:
        return text + ("" if text.endswith("\n") or not text else "\n") + "\n" + block
    end = next((k for k in range(start + 1, len(lines)) if re.match(r"^[A-Za-z_]", lines[k])), len(lines))
    while end > start + 1 and not lines[end - 1].strip():  # blank lines before the next key stay
        end -= 1
    return "".join(lines[:start]) + block + "".join(lines[end:])


def robots_yaml(project: Project) -> str:
    base = Path(project.path).parent if project.path else Path.cwd()
    lines = ["robots:                     # robotnode configs, relative to this file (written by worldstudio)"]
    if not project.robots:
        return "robots: []\n"
    for r in project.robots:
        try:
            rel = r.config.relative_to(base)
        except ValueError:
            import os

            rel = Path(os.path.relpath(r.config, base))
        if r.base_pos is None:
            lines.append(f"  - {rel}")
        else:
            lines.append(f"  - {{config: {rel}, base_pos: [{', '.join(_num(v) for v in r.base_pos)}]}}")
    return "\n".join(lines) + "\n"


def set_cad(path: str | Path, cad: dict) -> None:
    """The project file's cad: block's keys (file, robot, spec: paths written relative to the project's folder when near it; None
    removes one); the rest of the file as it is."""
    import os

    import yaml

    path = project_file(path)
    text = path.read_text()
    d = yaml.safe_load(text) or {}
    block = dict(d.get("cad") or {})
    for k, v in cad.items():
        if k not in CAD_KEYS:
            raise ValueError(f"cad: {k}: {', '.join(CAD_KEYS)}")
        if v in (None, ""):
            block.pop(k, None)
            continue
        p = Path(str(v)).expanduser().resolve()
        rel = os.path.relpath(p, path.parent.resolve())
        block[k] = rel if not rel.startswith("../../..") else str(p)
    body = yaml.safe_dump(block, default_flow_style=False, sort_keys=False, allow_unicode=True, width=110)
    out = replace_block(text, "cad", "cad:                        # its CAD model (written by worldstudio)\n" + "".join("  " + ln + "\n" for ln in body.splitlines()))
    yaml.safe_load(out)   # (still YAML)
    path.write_text(out)


def add_robot(path: str | Path, config: str | Path) -> None:
    """A robot config into the project file's robots: (once), the rest of the file as it is."""
    import os

    import yaml

    path = project_file(path)
    text = path.read_text()
    d = yaml.safe_load(text) or {}
    rel = os.path.relpath(Path(config).resolve(), path.parent.resolve())
    have = [r if isinstance(r, str) else r.get("config") for r in d.get("robots") or []]
    if any((path.parent / h).resolve() == Path(config).resolve() for h in have if h):
        return
    lines = ["robots:                     # robotnode configs, relative to this file (written by worldstudio)"]
    for r in d.get("robots") or []:
        lines.append(f"  - {r}" if isinstance(r, str) else "  - " + yaml.safe_dump(r, default_flow_style=True, width=1000).strip())
    lines.append(f"  - {rel}")
    out = replace_block(text, "robots", "\n".join(lines) + "\n")
    yaml.safe_load(out)
    path.write_text(out)


def save_project(project: Project, world_yaml: str) -> None:
    """The project file's robots:, world: and layout: blocks written back (the rest of the file as it is)."""
    import yaml

    path = Path(project.path)
    out = replace_block(replace_block(path.read_text(), "robots", robots_yaml(project)), "world", world_yaml)
    if project.layout:
        body = yaml.safe_dump(project.layout, default_flow_style=None, sort_keys=False, width=110)
        out = replace_block(out, "layout", "layout:                     # the floor plan: drawings (DXF) and the sketch "
                            "(written by worldstudio)\n" + "".join("  " + ln + "\n" for ln in body.splitlines()))
    d = yaml.safe_load(out)  # still YAML, and it reads back
    world_from_dict(d.get("world") or {})
    path.write_text(out)

