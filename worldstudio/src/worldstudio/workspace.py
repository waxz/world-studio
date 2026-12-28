"""Workspaces: folders that hold projects, each a folder with a project.yaml (robotnode/project.py), as robot_studio's
studio/workspace.py. The studio is started on a workspace and switches between its projects in the page; opening and
making projects stays inside the workspaces. A robot's config can sit anywhere (a project names it by path, e.g. the
workspace's ../robots/ur5e_teleop.yaml, shared by several projects).

    scan([Path("examples")])   -> [{"name", "path", "rel", "workspace", "robots", "line", "assets", ...}]
    resolve("examples/two_arm_cell")  -> Target(workspaces=[.../examples], project=.../project.yaml)
    new_project(workspace, "my cell")    -> .../my_cell/project.yaml (a ground, nothing else)
"""

from __future__ import annotations

import json
import os
import re
from dataclasses import dataclass, field
from pathlib import Path

import yaml

from robotnode.project import PROJECT_FILE

MAX_DEPTH = 3
SKIP = {"robots", "meshes", "urdf", "plugins", "recordings", "drawings", "build", "install", "log", "node_modules",
        "__pycache__"}
LAST = Path(os.environ.get("XDG_CACHE_HOME", "~/.cache")).expanduser() / "worldstudio" / "last_projects.json"


# ---- the simulators a project needs, and whether this machine has them ----
_PROBES: dict = {}   # (python, module) -> (when, found): a subprocess's answer, kept a while (the switcher lists often)
PROBE_TTL = 60.0


def _has_module(python: str, module: str) -> bool:
    import subprocess
    import sys
    import time

    key = (python, module)
    hit = _PROBES.get(key)
    if hit and time.monotonic() - hit[0] < PROBE_TTL:
        return hit[1]
    try:
        code = "import importlib.util, sys; sys.exit(0 if importlib.util.find_spec(sys.argv[1]) else 1)"
        found = subprocess.run([python, "-c", code, module], capture_output=True, timeout=15).returncode == 0
    except (OSError, subprocess.TimeoutExpired):
        found = False
    _PROBES[key] = (time.monotonic(), found)
    return found


def simulator_status(name: str) -> dict:
    """Whether a simulator can run here: {"name", "ok", "help"}. mujoco: the module in the nodes' Python (nodes.node_python:
    this one, or WORLDSTUDIO_SIM_PY); isaac: Isaac Sim's (~/.venv-isaac, or ISAAC_PY) with isaacsim in it. Others (builtin,
    hardware): nothing to check."""
    from worldstudio.nodes import node_python

    if name == "mujoco":
        py = node_python("sim")
        if _has_module(py, "mujoco"):
            return {"name": name, "ok": True, "help": ""}
        return {"name": name, "ok": False, "help": f"MuJoCo is not installed in {py}: pip install mujoco there (worldstudio/run.sh setup "
                                                    "makes the simulation venv), or point WORLDSTUDIO_SIM_PY at a Python that has it."}
    if name == "isaac":
        py = node_python("isaac")
        if py is None:
            return {"name": name, "ok": False, "help": "No Isaac Sim here: no ~/.venv-isaac. Set ISAAC_PY to the python of a venv with isaacsim, or open the project on a "
                                                        "machine that has Isaac Sim."}
        if not _has_module(py, "isaacsim"):
            return {"name": name, "ok": False, "help": f"isaacsim is not installed in {py}: pip install isaacsim there."}
        return {"name": name, "ok": True, "help": ""}
    if name == "steel":   # Newton's SolverSteel, in the same Python as MuJoCo (the runner's): newton and warp there
        py = node_python("sim")
        if _has_module(py, "newton") and _has_module(py, "warp"):
            return {"name": name, "ok": True, "help": ""}
        return {"name": name, "ok": False, "help": f"Newton (with Steel) is not installed in {py}: pip install \"newton>=1.9\" there "
                                                    "(it needs warp-lang 1.19 or newer, an NVIDIA card for the full solver)."}
    return {"name": name, "ok": True, "help": ""}


def simulators_of(path: Path, d: dict) -> list[str]:
    """The simulators a project needs, read from its YAML and its robots' configs (runner.kind): robots' kinds, the cell's, the
    project's own `simulator:`, a line's (line.simulator: mujoco by default, or steel). 'builtin' and 'hardware' are listed, not checked."""
    from robotnode.config import read

    sims: list[str] = []
    add = lambda s: sims.append(str(s)) if s and str(s) not in sims else None   # noqa: E731
    add(d.get("simulator"))
    add((d.get("cell") or {}).get("simulator"))
    for r in d.get("robots") or []:
        cfg = r.get("config") if isinstance(r, dict) else r
        try:
            c, _ = read((path.parent / str(cfg)).expanduser())
            add((c.get("runner") or {}).get("kind") or "mujoco")
        except Exception:  # noqa: BLE001  (a missing config: opening the project says so)
            continue
    if d.get("line"):
        add(str((d.get("line") or {}).get("simulator") or "mujoco"))   # robotnode line: mujoco, or steel (robotnode/flow/steel_line.py)
    return sims


def project_simulators(path: Path) -> list[dict]:
    """simulator_status of each simulator the project file needs ([] if it cannot be read: opening it says what is wrong)."""
    try:
        d = yaml.safe_load(Path(path).read_text()) or {}
        return [simulator_status(s) for s in simulators_of(Path(path), d)]
    except Exception:  # noqa: BLE001
        return []


def _summary(path: Path, workspace: Path) -> dict:
    """What the project switcher shows: the YAML read (no robot loaded)."""
    out = {"path": str(path), "workspace": str(workspace), "rel": str(path.parent.relative_to(workspace)),
           "name": path.parent.name, "description": "", "robots": 0, "line": False, "cell": False, "assets": 0,
           "simulators": [], "error": None, "modified": path.stat().st_mtime}
    try:
        d = yaml.safe_load(path.read_text()) or {}
        meta = d.get("project") or {}
        world = d.get("world") or {}
        out.update(name=str(meta.get("name") or path.parent.name), description=str(meta.get("description") or "")[:200],
                   robots=len(d.get("robots") or []), line=bool(d.get("line")), cell=bool(d.get("cell")),
                   assets=len(world.get("assets") or []),
                   simulators=[simulator_status(s) for s in simulators_of(path, d)])
    except Exception as e:  # noqa: BLE001  (listed anyway: opening it says what is wrong)
        out["error"] = f"{type(e).__name__}: {e}"
    return out


def scan(workspaces: list[Path]) -> list[dict]:
    """Every project folder in the workspaces (the workspace itself counts), a few levels deep."""
    found, seen = [], set()
    for ws in workspaces:
        ws = Path(ws).expanduser().resolve()
        if not ws.is_dir():
            continue
        for dirpath, dirnames, filenames in os.walk(ws):
            depth = len(Path(dirpath).relative_to(ws).parts)
            if PROJECT_FILE in filenames:
                p = (Path(dirpath) / PROJECT_FILE).resolve()
                if p not in seen:
                    seen.add(p)
                    found.append(_summary(p, ws))
            if depth >= MAX_DEPTH:
                dirnames[:] = []
            dirnames[:] = sorted(d for d in dirnames if not d.startswith(".") and d not in SKIP)
    return sorted(found, key=lambda p: (p["workspace"], p["rel"]))


def inside(path: Path, workspaces: list[Path]) -> bool:
    p = Path(path).expanduser().resolve()
    return any(p == w or w in p.parents for w in (Path(x).expanduser().resolve() for x in workspaces))


@dataclass
class Target:
    workspaces: list[Path] = field(default_factory=list)
    project: Path | None = None  # the project.yaml to open first


def resolve(target: str | Path) -> Target:
    """What `worldstudio TARGET` means: a project folder or its project.yaml (the folder's parent becomes the
    workspace, so its neighbours open too), or a workspace folder (its last project, else its first)."""
    p = Path(target).expanduser().resolve()
    if p.is_file() and p.name == PROJECT_FILE:
        return Target([p.parent.parent], p)
    if (p / PROJECT_FILE).is_file():
        return Target([p.parent], p / PROJECT_FILE)
    if p.is_dir():
        return Target([p])
    raise FileNotFoundError(f"no project (a folder with {PROJECT_FILE}) or workspace at {p}")


def remembered(workspaces: list[Path]) -> Path | None:
    """The project last opened in these workspaces, if it is still there."""
    try:
        data = json.loads(LAST.read_text())
    except (OSError, ValueError):
        return None
    for w in workspaces:
        p = data.get(str(Path(w).resolve()))
        if p and Path(p).is_file():
            return Path(p)
    return None


def remember(project: Path, workspaces: list[Path]) -> None:
    try:
        data = json.loads(LAST.read_text()) if LAST.exists() else {}
    except (OSError, ValueError):
        data = {}
    for w in workspaces:
        if inside(project, [w]):
            data[str(Path(w).resolve())] = str(Path(project).resolve())
    try:
        LAST.parent.mkdir(parents=True, exist_ok=True)
        LAST.write_text(json.dumps(data, indent=1))
    except OSError:
        pass


def slug(name: str) -> str:
    s = re.sub(r"[^A-Za-z0-9_-]+", "_", name.strip()).strip("_").lower()
    return s or "project"


def new_project(workspace: Path, name: str) -> Path:
    """A new project folder in the workspace (its name from the project's), its project.yaml: a ground, nothing else
    (add robots, assets and a line in the page, or in the file)."""
    ws = Path(workspace).expanduser().resolve()
    folder = ws / slug(name)
    k = 1
    while folder.exists():
        folder = ws / f"{slug(name)}_{k}"
        k += 1
    folder.mkdir(parents=True)
    path = folder / PROJECT_FILE
    path.write_text(f"project:\n  name: {json.dumps(name.strip() or folder.name)}\n  description: \"\"\n"
                    "robots: []                  # robotnode configs, relative to this file\n"
                    "world:\n  ground: true\n")
    return path
