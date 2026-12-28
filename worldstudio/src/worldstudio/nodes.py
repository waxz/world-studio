"""The opened project's nodes, run by the studio (as worldstudio/run.sh did): robotnode cell, each robot's runner (MuJoCo,
Isaac or the real motors), the line, the fieldbus gateway and the PLC stand-ins, then a controller per robot, and the
project's own tasks (its nodes: block, robotnode/project.py). Opening another project stops these and starts its own:
the ones that autostart (every planned node unless `autostart: false`; a task of its own only with `autostart: true`);
the others wait for their ▶ in the page.

    plan(project) -> [{"name", "argv", "python", "delay", "auto", "task"}]   what there is (robotnode/cell.py's plan for a cell)
    Nodes(log).load(project) / start(project, names) / stop(names) / set_auto(name, on) / state() / log_of(name)

A node's output line "[stats] {json}" is its performance (the gateway's, the demo client's): kept as its stats (the
newest, in state()) and their history (history(name): the last 15 min), not in its log.

The nodes' Python: this page's own (MuJoCo, Pinocchio, fastmq), or WORLDSTUDIO_SIM_PY;
Isaac's: ~/.venv-isaac, or ISAAC_PY. Their PYTHONPATH: robotnode, linkmsg and fastmq (FASTMQ_PY, else where this process found fastmq).
Their topics: the studio's STUDIO_LINK_NS. Each node's output is kept (the last lines) for the page.
"""

from __future__ import annotations

import collections
import json
import os
import signal
import subprocess
import sys
import threading
import time
from pathlib import Path

from worldstudio.debug import DEBUG

REPO = Path(__file__).resolve().parents[3]
CONTROLLER_DELAY = 3.0  # s: the runners publishing before the controllers start (run.sh's)
PLC_DELAY = 2.0  # s: the gateway listening before a PLC stand-in connects
STOP_WAIT = 5.0  # s after SIGTERM before SIGKILL (the hardware runner disables its motors on SIGTERM)


def _python(var: str, *fallbacks: str) -> str | None:
    for v in (os.environ.get(var), *fallbacks):
        if v and Path(v).expanduser().is_file():
            return str(Path(v).expanduser())
    return None


def node_python(kind: str) -> str | None:
    """The nodes' Python: two environments. sim (MuJoCo, the controllers): the one this page runs in; isaac: ~/.venv-isaac. WORLDSTUDIO_SIM_PY
    and ISAAC_PY name others."""
    if kind == "isaac":
        return _python("ISAAC_PY", "~/.venv-isaac/bin/python")
    return _python("WORLDSTUDIO_SIM_PY", os.environ.get("SIM_PY", "")) or sys.executable


def environment() -> dict:
    """The nodes' environment: this one's, PYTHONPATH with robotnode, linkmsg and fastmq first, output unbuffered."""
    fastmq_py = os.environ.get("FASTMQ_PY")
    if not fastmq_py:
        try:
            import fastmq

            fastmq_py = str(Path(fastmq.__file__).resolve().parents[1])
        except ImportError:
            fastmq_py = ""
    paths = [str(REPO / "robotnode/src"), str(REPO / "linkmsg/src"), fastmq_py]
    env = dict(os.environ)
    env["PYTHONPATH"] = os.pathsep.join([p for p in paths if p] + ([env["PYTHONPATH"]] if env.get("PYTHONPATH") else []))
    env["PYTHONUNBUFFERED"] = "1"
    return env


PLANNED = ("cell", "line", "gateway", "runner ", "controller ", "plc ")
SIMULATORS = ("mujoco", "isaac", "steel")   # what the nodes' list can put a runner in (not the real motors: a config does that)   # the names a project's plan gives (the nodes: block's overrides)


def plan(project, notes: list | None = None) -> list[dict]:
    """What the project runs: [{"name", "argv" (after the python), "python": sim | isaac, "delay"}]. notes: gets what
    was left out and why (an override of a node the project does not plan now, a PLC program that is not there,
    enabled: false), so a project can have no Python controller or PLC stand-in at all (a PLC outside does the control)."""
    note = notes.append if notes is not None else (lambda _m: None)
    from robotnode.cell import plan as cell_plan

    pf = str(project.path)
    cfgs = {cfg.robot.name: cfg for cfg in project.configs()}
    out = []
    if project.cell:
        p = cell_plan(project)
        if p["cell"] or p["line_in_cell"]:
            out.append({"name": "cell", "argv": ["-m", "robotnode", "cell", pf]})
        for n, kind in p["standalone"].items():
            out.append({"name": f"runner {n}", "argv": ["-m", "robotnode", "runner", p["configs"][n], "--backend", kind,
                                                         "--project", pf], "python": "isaac" if kind == "isaac" else "sim", "backend": kind})
        if p["line_standalone"]:
            out.append({"name": "line", "argv": ["-m", "robotnode", "line", pf]})
    else:
        for n, cfg in cfgs.items():
            if cfg.runner.kind == "none":   # no simulator bound (a CAD project's placeholder robot): no runner, no controller
                note(f"{n}: no simulator bound (runner.kind: none): its runner and controller are not run")
                continue
            out.append({"name": f"runner {n}", "argv": ["-m", "robotnode", "runner", str(cfg.path), "--project", pf],
                        "python": "isaac" if cfg.runner.kind == "isaac" else "sim", "backend": cfg.runner.kind})
        if project.line:
            out.append({"name": "line", "argv": ["-m", "robotnode", "line", pf]})
    fb = (project.line or {}).get("fieldbus")
    if fb:
        p = cell_plan(project, robots=[], line=False) if not project.cell else cell_plan(project)
        perf = Path(pf).parent / "logs" / "gateway_perf.csv"  # its performance, a row a channel a second
        out.append({"name": "gateway", "argv": ["-m", "robotnode.fieldbus.gateway", pf, "--stats", "--perf-log", str(perf)]})
        for ch, prog in p["plcs"].items():
            if not Path(prog).is_file():
                note(f"plc {ch}: {prog} is not there, so no PLC stand-in (a PLC outside connects to the channel's port)")
                continue
            out.append({"name": f"plc {ch}", "argv": ["-m", "robotnode.fieldbus.plc_mock", "--config", p["fieldbus_config"],
                                                      "--channel", ch, "--program", prog], "delay": PLC_DELAY})
    for n, cfg in cfgs.items():
        if cfg.runner.kind == "none":
            continue
        out.append({"name": f"controller {n}", "argv": ["-m", "robotnode", "controller", str(cfg.path), "--project", pf],
                    "delay": CONTROLLER_DELAY})
    own = dict(getattr(project, "nodes", None) or {})
    for name in [n for n, o in own.items() if o.get("enabled") is False and not o.get("run")]:   # a planned node switched off
        own.pop(name)
        if any(x["name"] == name for x in out):
            out = [x for x in out if x["name"] != name]
            note(f"{name}: enabled: false, not run")
    for name in [n for n, o in own.items() if not o.get("run") and n.startswith(PLANNED) and not any(x["name"] == n for x in out)]:
        own.pop(name)                     # an override of a node the project does not plan now (its PLC program is not set, its robot is gone)
        note(f"nodes.{name}: the project does not plan this node now (kept in the file for when it does)")
    for x in out:  # the project's say on its planned nodes: autostart, delay, more args
        o = own.pop(x["name"], {})
        if o.get("run"):
            raise ValueError(f"nodes.{x['name']}: a node the project plans (its run: is its own); name your task "
                             "differently")
        x["auto"] = bool(o.get("autostart", True))
        x["argv"] = x["argv"] + [str(a) for a in o.get("args", [])]
        if "delay" in o:
            x["delay"] = float(o["delay"])
        if "python" in o:
            x["python"] = o["python"]
        if o.get("backend") and x.get("backend"):   # a runner in another simulator than its config's (the nodes' list chooses)
            if x["backend"] == "hardware" and o["backend"] != "hardware":
                note(f"{x['name']}: in {o['backend']} instead of its real motors (nodes.{x['name']}.backend)")
            argv = list(x["argv"])
            if "--backend" in argv:
                argv[argv.index("--backend") + 1] = o["backend"]
            else:
                argv[4:4] = ["--backend", o["backend"]]   # (after -m robotnode runner CONFIG)
            x["argv"], x["backend"] = argv, o["backend"]
            x["python"] = "isaac" if o["backend"] == "isaac" else "sim"
    for name, o in own.items():  # its own tasks: a module or a .py beside the project
        run = str(o.get("run") or "")
        if not run:
            raise ValueError(f"nodes.{name}: not a node of this project ({', '.join(x['name'] for x in out) or 'none'}); "
                             "a task of its own needs run: (a module, or a .py beside the project)")
        if o.get("enabled") is False:
            note(f"{name}: enabled: false, not run")
            continue
        if run.endswith(".py"):
            home = Path(pf).parent.resolve()
            f = (home / Path(run).expanduser()).resolve()   # a script of the project: inside its folder (or the one it names beside it)
            if home not in f.parents:
                raise ValueError(f"nodes.{name}: run: {run} is outside the project's folder")
            argv = [str(f)]
        else:
            argv = ["-m", run]
        if run.startswith("robotnode.fieldbus.") or run.endswith(".py"):
            argv.append(pf)  # the project: its fieldbus config, its files
        out.append({"name": name, "argv": argv + [str(a) for a in o.get("args", [])], "python": o.get("python", "sim"),
                    "delay": float(o.get("delay", 0.0)), "auto": bool(o.get("autostart", False)), "task": True})
    for x in out:
        x.setdefault("python", "sim")
        x.setdefault("delay", 0.0)
        x.setdefault("task", False)
    return out


def watched(project) -> list[Path]:
    """The files a running node read at its start: a change to one needs a restart. The project file, the fieldbus
    config, the PLC programs and the robots' configs."""
    from robotnode.cell import plan as cell_plan

    out = []
    if getattr(project, "path", None):
        out.append(Path(project.path))
    try:
        p = cell_plan(project, robots=[], line=False) if not project.cell else cell_plan(project)
        if p.get("fieldbus_config"):
            out.append(Path(p["fieldbus_config"]))
        out += [Path(x) for x in p["plcs"].values()]
        out += [Path(x) for x in p["configs"].values()]
    except (ValueError, KeyError, OSError):
        pass                                    # a project that does not plan: its project file alone
    seen, files = set(), []
    for f in out:
        if f not in seen:
            seen.add(f)
            files.append(f)
    return files


def _mtimes(files: list[Path]) -> dict:
    out = {}
    for f in files:
        try:
            out[f] = f.stat().st_mtime
        except OSError:
            out[f] = None
    return out


def _stamp(t: float) -> str:
    """The clock time of a log line, to the millisecond (a node that takes long to start shows where the time went)."""
    return time.strftime("%H:%M:%S", time.localtime(t)) + f".{int(t * 1000) % 1000:03d}"


class Node:
    def __init__(self, spec: dict, python: str | None, env: dict, cwd: Path):
        self.name, self.spec = spec["name"], spec
        self.auto = bool(spec.get("auto", True))
        self.lines: collections.deque[str] = collections.deque(maxlen=400)
        self.restarted = False
        self.stopping = False
        self.stats: dict | None = None
        self.stats_at = 0.0
        self.history: collections.deque = collections.deque(maxlen=900)  # (time, stats): 15 min at one a second
        self.proc: subprocess.Popen | None = None
        self.started = self.ended = None
        self.error = None if python else f"no Python for it ({'ISAAC_PY' if spec['python'] == 'isaac' else 'WORLDSTUDIO_SIM_PY'})"
        self._python, self._env, self._cwd = python, env, cwd
        self.watch: list[Path] = []                       # the files it reads (Nodes.load sets them)
        self._seen: dict = {}                             # their modification times when it started

    def stale_files(self) -> list[str]:
        """The files that changed since this node started (a running node: it read the old ones)."""
        if not self.running:
            return []
        now = _mtimes(list(self._seen))
        return [f.name for f, m in self._seen.items() if now[f] != m]

    @property
    def running(self) -> bool:
        return self.proc is not None and self.proc.poll() is None

    def start(self) -> None:
        if self._python is None:
            self.lines.append(f"{_stamp(time.time())} [studio] {self.error}")
            DEBUG.add(f"node {self.name}", self.error)
            return
        if self.running:
            return
        self.stats, self.ended = None, None
        self._seen = _mtimes(self.watch)
        env = dict(self._env)
        if self.spec["python"] == "isaac":
            env["OMNI_KIT_ACCEPT_EULA"] = "YES"
        self.stopping = False
        self.proc = subprocess.Popen([self._python, *self.spec["argv"]], env=env, cwd=self._cwd, text=True,
                                     stdout=subprocess.PIPE, stderr=subprocess.STDOUT, start_new_session=True)
        self.started = time.time()
        self.lines.append(f"{_stamp(self.started)} [studio] {'started again' if self.restarted else 'started'}"
                          f" (pid {self.proc.pid}; the node's own output follows)")
        self.restarted = True
        threading.Thread(target=self._read, name=f"node {self.name}", daemon=True).start()

    def _read(self) -> None:
        proc = self.proc
        for line in proc.stdout:
            line = line.rstrip("\n")
            if line.startswith("[stats] "):
                try:
                    st = json.loads(line[8:])
                except ValueError:
                    continue
                self.stats, self.stats_at = st, time.time()
                self.history.append((round(self.stats_at, 2), st))
                continue
            DEBUG.node_line(self.name, line, list(self.lines)[-12:])
            self.lines.append(f"{_stamp(time.time())} {line}")  # when each line came: a slow start shows where it waits
        proc.wait()
        self.ended = time.time()
        if proc.returncode not in (0, None, -signal.SIGTERM) and not self.stopping:   # it died by itself
            DEBUG.add(f"node {self.name}", f"exited with code {proc.returncode}", "error", "\n".join(list(self.lines)[-15:]))

    def stop(self) -> None:
        if self.proc is None or self.proc.poll() is not None:
            return
        self.stopping = True
        self.lines.append(f"{_stamp(time.time())} [studio] stopping")
        self.proc.send_signal(signal.SIGTERM)
        try:
            self.proc.wait(STOP_WAIT)
        except subprocess.TimeoutExpired:
            self.proc.kill()
            self.proc.wait(2.0)

    def state(self) -> dict:
        code = None if self.proc is None else self.proc.poll()
        running = self.proc is not None and code is None
        fresh = running and self.stats is not None and time.time() - self.stats_at < 3.0
        return {"name": self.name, "running": running, "code": code, "error": self.error,
                "pid": None if self.proc is None else self.proc.pid, "started": self.started,
                "command": " ".join(self.spec["argv"]), "last": self.lines[-1] if self.lines else "",
                "auto": self.auto, "task": self.spec.get("task", False), "delay": self.spec["delay"],
                "backend": self.spec.get("backend"),   # a runner: its simulator (the nodes' list switches it: Nodes.set_backend)
                "stale": self.stale_files(),
                "stats": self.stats if fresh else None, "rss_mb": _rss_mb(self.proc.pid) if running else None}


def _rss_mb(pid: int) -> float | None:
    """A process's resident memory in MB (Linux /proc; None elsewhere or when it is gone)."""
    try:
        with open(f"/proc/{pid}/status") as f:
            for line in f:
                if line.startswith("VmRSS:"):
                    return round(int(line.split()[1]) / 1024.0, 1)
    except (OSError, ValueError):
        pass
    return None


class Nodes:
    def __init__(self, log=print):
        self.log = log
        self.nodes: list[Node] = []
        self.project = None
        self.notes: list[str] = []                      # what the plan left out and why (plan(): its notes)
        self.lock = threading.RLock()
        self._timers: list[threading.Timer] = []

    def load(self, project) -> None:
        """The project's nodes, none started (the ones of the project before stopped)."""
        with self.lock:
            self.stop()
            self.project = project
            env = environment()
            pythons = {k: node_python(k) for k in ("sim", "isaac")}
            cwd = Path(project.path).parent
            self.notes = []
            self.nodes = [Node(s, pythons[s["python"]], env, cwd) for s in plan(project, self.notes)]
            for m in self.notes:
                self.log(f"[nodes] {m}")
            files = watched(project)
            for n in self.nodes:
                n.watch = files

    def start(self, project=None, names: list[str] | None = None) -> list[str]:
        """Nodes started: these names now (their delays skipped), or (none named) the ones that autostart, each after
        its delay. A project given that is not the one loaded: loaded first (the old one's stopped). Their names."""
        with self.lock:
            if project is not None and (project is not self.project or not self.nodes):
                self.load(project)
            if names is not None:
                unknown = set(names) - {n.name for n in self.nodes}
                if unknown:
                    raise ValueError(f"no node {', '.join(sorted(unknown))}")
                todo = [n for n in self.nodes if n.name in names and not n.running]
                for n in todo:
                    n.start()
            else:
                todo = [n for n in self.nodes if n.auto and not n.running]
                self._launch(todo)
            if todo:
                name = self.project.name if self.project is not None else ""
                self.log(f"[nodes] {name}: started {', '.join(n.name for n in todo)}")
            return [n.name for n in todo]

    def _launch(self, todo: list) -> None:
        """Start nodes, each after its delay (the PLC after the gateway, the controllers after the line)."""
        for n in todo:
            if n.spec["delay"] > 0:
                t = threading.Timer(n.spec["delay"], n.start)
                t.daemon = True
                self._timers.append(t)
                t.start()
            else:
                n.start()

    def restart(self, names: list[str] | None = None) -> list[str]:
        """These nodes stopped and started again (none named: all of them). Their names. A restart of all also starts
        the nodes that autostart and are not running, and cancels the starts still waiting for their delay. Each
        starts after its delay, so the gateway is up before its PLC. They read their files afresh."""
        with self.lock:
            if names is not None:
                unknown = set(names) - {n.name for n in self.nodes}
                if unknown:
                    raise ValueError(f"no node {', '.join(sorted(unknown))}")
            was = [n.name for n in self.nodes if n.running and (names is None or n.name in names)]
            self.stop(None if names is None else was)
            todo = [n for n in self.nodes if n.name in was or (names is None and n.auto)]
            if names is not None:
                todo = [n for n in self.nodes if n.name in names]
            self._launch(todo)
            if todo:
                self.log(f"[nodes] restarted {', '.join(n.name for n in todo)}")
            return [n.name for n in todo]

    def stop(self, names: list[str] | None = None) -> list[str]:
        """These nodes stopped (none named: all, the controllers first, the runners last). Their names."""
        with self.lock:
            if names is None:
                for t in self._timers:
                    t.cancel()
                self._timers = []
            todo = [n for n in reversed(self.nodes) if (names is None or n.name in names) and n.running]
            for n in todo:
                n.stop()
            if todo:
                self.log(f"[nodes] stopped {', '.join(n.name for n in todo)}")
            return [n.name for n in todo]

    def set_auto(self, name: str, on: bool) -> None:
        """Whether a node starts with the project: kept in the project file's nodes: block."""
        from robotnode.project import save_nodes

        with self.lock:
            n = next((x for x in self.nodes if x.name == name), None)
            if n is None:
                raise ValueError(f"no node {name}")
            nodes = self.project.nodes
            entry = dict(nodes.get(name) or {})
            entry["autostart"] = bool(on)
            if not n.spec.get("task") and on and set(entry) == {"autostart"}:
                nodes.pop(name, None)  # a planned node's default: autostart
            else:
                nodes[name] = entry
            save_nodes(self.project)
            n.auto = bool(on)

    def set_backend(self, name: str, backend: str) -> dict:
        """A runner in another simulator (mujoco, isaac or steel): kept in the project file's nodes: block (backend:), the node planned
        again, and restarted when it was running. Never the real motors from here: a robot is put on them in its config."""
        from robotnode.project import save_nodes

        if backend not in SIMULATORS:
            raise ValueError(f"backend: {', '.join(SIMULATORS)}")
        with self.lock:
            k = next((i for i, x in enumerate(self.nodes) if x.name == name), None)
            if k is None or not self.nodes[k].spec.get("backend"):
                raise ValueError(f"{name}: not a runner")
            old = self.nodes[k]
            was = old.running
            # its controller follows the new runner: one left running keeps the old runner's topics (its tasks then end "at the
            # pose" while the arm stays put, 2026-12-26), so it is stopped first and started again after the new runner
            ctl = next((x for x in self.nodes if x.name == "controller " + name[len("runner "):]), None) if name.startswith("runner ") else None
            ctl_was = bool(was and ctl is not None and ctl.running)
            if ctl_was:
                ctl.stop()
            if was:
                old.stop()
            entry = dict(self.project.nodes.get(name) or {})
            entry["backend"] = backend
            self.project.nodes[name] = entry
            save_nodes(self.project)
            spec = next(x for x in plan(self.project) if x["name"] == name)
            new = Node(spec, node_python(spec["python"]), environment(), Path(self.project.path).parent)
            new.watch, new.auto = old.watch, old.auto
            self.nodes[k] = new
            if was:
                new.start()
            if ctl_was:   # (after the runner, as a project's start does; among the timers, so a stop of all cancels it)
                self._launch([ctl])
            self.log(f"[nodes] {name}: {backend}" + (" (restarted" + (", its controller too" if ctl_was else "") + ")" if was else ""))
            return {"name": name, "backend": backend, "restarted": was}

    def backends(self) -> list[dict]:
        """The simulators a runner can switch to, each with whether it runs here (workspace.simulator_status)."""
        from worldstudio.workspace import simulator_status

        return [simulator_status(k) for k in SIMULATORS]

    def history(self, name: str) -> list:
        with self.lock:
            n = next((x for x in self.nodes if x.name == name), None)
        if n is None:
            raise ValueError(f"no node {name}")
        return list(n.history)

    def state(self) -> dict:
        with self.lock:
            nodes = [n.state() for n in self.nodes]
        stale = sorted({f for n in nodes for f in n["stale"]})
        return {"project": None if self.project is None else str(self.project.path), "nodes": nodes,
                "running": sum(1 for n in nodes if n["running"]), "auto": sum(1 for n in nodes if n["auto"]),
                "notes": list(self.notes),
                "backends": self.backends() if any(n.get("backend") for n in nodes) else [],
                "stale": stale,       # files changed since a running node started: the nodes read the old ones
                "restart": [n["name"] for n in nodes if n["stale"]]}

    def log_of(self, name: str) -> list[str]:
        with self.lock:
            n = next((x for x in self.nodes if x.name == name), None)
        if n is None:
            raise ValueError(f"no node {name}")
        return list(n.lines)


if __name__ == "__main__":  # the plan of a project, as the studio would start it
    from robotnode.project import load_project

    for s in plan(load_project(sys.argv[1])):
        print(f"{s['name']:>20}  {'auto  ' if s['auto'] else 'manual'}  +{s['delay']:.0f}s  {s['python']}  "
              f"{' '.join(s['argv'])}")
