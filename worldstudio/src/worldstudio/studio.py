"""The studio on a workspace (workspace.py): the project open (a WorldApp), its nodes (nodes.py), and switching. Opening
a project builds its app first (a project that does not load leaves the one open as it is), tells the page to reload
(the event "reload"), puts the new app behind the page's server, stops the old one and its nodes, starts the new
project's nodes that autostart (unless --no-run: then none; each can still be started from the page).

    workspace_list                     -> {workspaces, projects (workspace.scan), current}
    workspace_open {path}              a project of the workspaces opened
    workspace_new {name, workspace?}   a new project folder (a ground), opened
    workspace_robots                   -> {robots}: the ones that can be added (robots.py)
    workspace_robot_add {config, pos}  one put into the open project at x, y: the file written, the project opened again
    workspace_robot_remove {name}      one taken out of it
    nodes_start {names?}               the open project's nodes: these, or the ones that autostart (Run)
    nodes_stop {names?}                these, or all
    nodes_restart {names?}             these stopped and started again, or all (the autostart ones too): they read their files afresh
    nodes_auto {name, on}              whether it starts with the project (the project file's nodes: block)
    nodes_log {name}                   -> {lines}: a node's output (its last lines)
    nodes_stats {name, since?}         -> {history: [[time, stats]]}: its performance lines (the gateway's)
"""

from __future__ import annotations

import threading
from pathlib import Path


class Studio:
    def __init__(self, workspaces: list[Path], log=print, no_link: bool = False, run_nodes: bool = True):
        from worldstudio.nodes import Nodes

        self.workspaces = [Path(w).expanduser().resolve() for w in workspaces]
        self.log, self.no_link, self.run_nodes = log, no_link, run_nodes
        self.nodes = Nodes(log)
        self.app = None
        self.web = None  # the page's server (WorldWeb): its app is switched on open
        self.lock = threading.RLock()

    def _build(self, path: Path):
        from robotnode.project import load_project
        from worldstudio.app import WorldApp

        project = load_project(path)
        cfgs = project.configs()
        lives = [None] * len(cfgs)
        if not self.no_link:
            from worldstudio.live import Live

            lives = [Live(c).start() for c in cfgs]
        app = WorldApp(cfgs[0] if cfgs else None, live=lives[0] if cfgs else None,
                       extras=list(zip(cfgs[1:], lives[1:])), project=project, log=self.log)
        app.studio = self
        return app

    def start(self, path: Path):
        """The first project: its app (started), its nodes."""
        from worldstudio.workspace import remember

        self.app = self._build(Path(path))
        self.app.start()
        remember(Path(path), self.workspaces)
        if self.run_nodes:
            self.nodes.start(self.app.project)
        else:
            self.nodes.load(self.app.project)
        return self.app

    def open(self, path: str | Path) -> dict:
        from robotnode.project import project_file
        from worldstudio.workspace import inside, project_simulators, remember

        p = project_file(path).resolve()
        if not inside(p, self.workspaces):
            raise PermissionError(f"{p}: not in the workspaces ({', '.join(map(str, self.workspaces))})")
        missing = [s for s in project_simulators(p) if not s["ok"]]
        if missing:  # a simulator this machine lacks: the project is not opened (the one open stays)
            raise ValueError(f"{p.parent.name} needs {', '.join(s['name'] for s in missing)}, which is not available here. "
                             + " ".join(s["help"] for s in missing))
        with self.lock:
            new = self._build(p)  # (raises: the project open stays)
            old = self.app
            old.emit({"type": "reload", "project": str(p)})
            self.app = new
            new.start()
            if self.web is not None:
                self.web.app = new
            old.stop()
            remember(p, self.workspaces)
            if self.run_nodes:
                started = self.nodes.start(new.project)
            else:
                self.nodes.load(new.project)
                started = []
        self.log(f"[worldstudio] opened {new.project.name} ({p})")
        return {"path": str(p), "name": new.project.name, "nodes": started}

    def state(self) -> dict:
        return {"workspaces": [str(w) for w in self.workspaces],
                "current": str(self.app.project.path) if self.app and self.app.project.path else None,
                "run_nodes": self.run_nodes, "nodes": self.nodes.state()}

    def _cad(self, name: str, data: dict) -> dict:
        """A project made from a CAD model (its cad: block): workspace_cad_setup {file, name} (the file as its CAD model, a placeholder
        robot for it), workspace_cad_save {urdf} (the validated URDF over the placeholder), workspace_cad_bind {kind} (its simulator)."""
        from robotnode.project import add_robot, set_cad

        from worldstudio import cad_export as cx

        proj = self.app.project
        if not proj.path:
            raise ValueError("no project file: start the studio on a project")
        pdir = Path(proj.path).resolve().parent
        cfg = Path(proj.cad["robot"]) if proj.cad.get("robot") else None
        if name == "workspace_cad_setup":
            f = Path(str(data.get("file") or "")).expanduser().resolve()
            if not f.is_file() or f.suffix.lower() not in (".step", ".stp", ".stl"):
                raise ValueError("choose a STEP or STL file")
            if cfg is None or not cfg.is_file():
                cfg = cx.placeholder(pdir, data.get("name") or f.stem)
            set_cad(proj.path, {"file": str(f), "robot": str(cfg)})
            add_robot(proj.path, cfg)
            return self.open(str(proj.path))
        if cfg is None or not cfg.is_file():
            raise ValueError("the project has no CAD robot yet: set its CAD model first")
        if name == "workspace_cad_save":
            u = Path(str(data.get("urdf") or "")).resolve()
            staging = (pdir / "robot" / ".staging").resolve()
            if staging not in u.parents or not u.is_file():
                raise ValueError("create and validate the URDF first")
            for note in cx.install(cfg, u, data.get("runner") or None)["notes"]:
                self.log(f"[cad] {cfg.name}: {note}")
            return self.open(str(proj.path))
        cx.bind(cfg, str(data.get("kind")))
        return self.open(str(proj.path))

    def action(self, name: str, data: dict) -> dict:
        from worldstudio import workspace as ws

        if name == "workspace_list":
            return {"workspaces": [str(w) for w in self.workspaces], "projects": ws.scan(self.workspaces),
                    "current": str(self.app.project.path) if self.app.project.path else None}
        if name == "workspace_open":
            return self.open(str(data["path"]))
        if name in ("workspace_cad_setup", "workspace_cad_save", "workspace_cad_bind"):   # the project's CAD robot: then it opens again
            return self._cad(name, data)
        if name == "workspace_new":
            if not self.workspaces:
                raise ValueError("no workspace: start the studio on a workspace folder to make projects")
            w = Path(data["workspace"]).expanduser().resolve() if data.get("workspace") else self.workspaces[0]
            if not ws.inside(w, self.workspaces):
                raise PermissionError(f"{w}: not a workspace")
            path = ws.new_project(w, str(data.get("name") or "project"))
            return self.open(path)
        if name in ("workspace_robots", "workspace_robot_add", "workspace_robot_remove"):  # robots of the open project (robots.py)
            from worldstudio import robots

            if name == "workspace_robots":
                return {"robots": robots.library(self.workspaces)}
            if not self.app.project.path:
                raise RuntimeError("no project file to write the robot into")
            return robots.add(self, data["config"], data["pos"]) if name == "workspace_robot_add" else robots.remove(self, str(data["name"]))
        names = [str(x) for x in data["names"]] if data.get("names") is not None else None
        if name == "nodes_start":
            return {"nodes": self.nodes.start(self.app.project, names)}
        if name == "nodes_stop":
            return {"nodes": self.nodes.stop(names)}
        if name == "nodes_restart":
            self.nodes.start(self.app.project, [])       # the project loaded (a no-op when it is)
            return {"nodes": self.nodes.restart(names)}
        if name == "nodes_auto":
            self.nodes.set_auto(str(data["name"]), bool(data["on"]))
            return {}
        if name == "nodes_backend":   # a runner in another simulator: MuJoCo, Isaac or Steel (kept in the project's nodes:)
            if getattr(self.app, "estop", False):
                raise RuntimeError("E-stop is latched: reset it before a runner starts again")
            return self.nodes.set_backend(str(data["name"]), str(data["backend"]))
        if name == "nodes_stats":
            since = float(data.get("since") or 0)
            return {"history": [x for x in self.nodes.history(str(data["name"])) if x[0] > since]}
        if name == "nodes_log":
            return {"lines": self.nodes.log_of(str(data["name"]))}
        raise ValueError(f"no studio action {name}")

    def close(self) -> None:
        self.nodes.stop()
        if self.app is not None:
            self.app.stop()
