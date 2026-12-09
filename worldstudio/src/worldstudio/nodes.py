"""The opened project's nodes, run by the studio (as worldstudio/run.sh did): robotnode cell, each robot's runner (MuJoCo,
Isaac or the real motors), the line, the fieldbus gateway and the PLC stand-ins, then a controller per robot. Opening
another project stops these and starts its own.

    plan(project) -> [{"name", "argv", "python", "delay"}]     what to start (robotnode/cell.py's plan for a cell)
    Nodes(env).start(project) / stop() / state() / log(name)

The nodes' Python: WORLDSTUDIO_SIM_PY (else SIM_PY, else ~/.venv-robotnode/bin/python): MuJoCo, Pinocchio, fastmq;
Isaac's: ISAAC_PY. Their PYTHONPATH: robotnode, linkmsg and fastmq (FASTMQ_PY, else where this process found fastmq).
Their topics: the studio's STUDIO_LINK_NS. Each node's output is kept (the last lines) for the page.
"""

from __future__ import annotations

import collections
import os
import signal
import subprocess
import sys
import threading
import time
from pathlib import Path

REPO = Path(__file__).resolve().parents[3]
CONTROLLER_DELAY = 3.0  # s: the runners publishing before the controllers start (run.sh's)
PLC_DELAY = 2.0  # s: the gateway listening before a PLC stand-in connects
STOP_WAIT = 5.0  # s after SIGTERM before SIGKILL (the hardware runner disables its motors on SIGTERM)


def _python(var: str, *fallbacks: str) -> str | None:
    for v in (os.environ.get(var), *fallbacks):
        if v and Path(v).expanduser().is_file():
            return str(Path(v).expanduser())
    return None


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


def plan(project) -> list[dict]:
    """What the project runs: [{"name", "argv" (after the python), "python": sim | isaac, "delay"}]."""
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
                                                         "--project", pf], "python": "isaac" if kind == "isaac" else "sim"})
        if p["line_standalone"]:
            out.append({"name": "line", "argv": ["-m", "robotnode", "line", pf]})
    else:
        for n, cfg in cfgs.items():
            out.append({"name": f"runner {n}", "argv": ["-m", "robotnode", "runner", str(cfg.path), "--project", pf],
                        "python": "isaac" if cfg.runner.kind == "isaac" else "sim"})
        if project.line:
            out.append({"name": "line", "argv": ["-m", "robotnode", "line", pf]})
    fb = (project.line or {}).get("fieldbus")
    if fb:
        p = cell_plan(project, robots=[], line=False) if not project.cell else cell_plan(project)
        out.append({"name": "gateway", "argv": ["-m", "robotnode.fieldbus.gateway", pf]})
        for ch, prog in p["plcs"].items():
            out.append({"name": f"plc {ch}", "argv": ["-m", "robotnode.fieldbus.plc_mock", "--config", p["fieldbus_config"],
                                                      "--channel", ch, "--program", prog], "delay": PLC_DELAY})
    for n, cfg in cfgs.items():
        out.append({"name": f"controller {n}", "argv": ["-m", "robotnode", "controller", str(cfg.path), "--project", pf],
                    "delay": CONTROLLER_DELAY})
    for x in out:
        x.setdefault("python", "sim")
        x.setdefault("delay", 0.0)
    return out


class Node:
    def __init__(self, spec: dict, python: str | None, env: dict, cwd: Path):
        self.name, self.spec = spec["name"], spec
        self.lines: collections.deque[str] = collections.deque(maxlen=400)
        self.proc: subprocess.Popen | None = None
        self.started = self.ended = None
        self.error = None if python else f"no Python for it ({'ISAAC_PY' if spec['python'] == 'isaac' else 'WORLDSTUDIO_SIM_PY'})"
        self._python, self._env, self._cwd = python, env, cwd

    def start(self) -> None:
        if self._python is None:
            self.lines.append(f"[studio] {self.error}")
            return
        env = dict(self._env)
        if self.spec["python"] == "isaac":
            env["OMNI_KIT_ACCEPT_EULA"] = "YES"
        self.proc = subprocess.Popen([self._python, *self.spec["argv"]], env=env, cwd=self._cwd, text=True,
                                     stdout=subprocess.PIPE, stderr=subprocess.STDOUT, start_new_session=True)
        self.started = time.time()
        threading.Thread(target=self._read, name=f"node {self.name}", daemon=True).start()

    def _read(self) -> None:
        for line in self.proc.stdout:
            self.lines.append(line.rstrip("\n"))
        self.proc.wait()
        self.ended = time.time()

    def stop(self) -> None:
        if self.proc is None or self.proc.poll() is not None:
            return
        self.proc.send_signal(signal.SIGTERM)
        try:
            self.proc.wait(STOP_WAIT)
        except subprocess.TimeoutExpired:
            self.proc.kill()
            self.proc.wait(2.0)

    def state(self) -> dict:
        code = None if self.proc is None else self.proc.poll()
        running = self.proc is not None and code is None
        return {"name": self.name, "running": running, "code": code, "error": self.error,
                "pid": None if self.proc is None else self.proc.pid, "started": self.started,
                "command": " ".join(self.spec["argv"]), "last": self.lines[-1] if self.lines else ""}


class Nodes:
    def __init__(self, log=print):
        self.log = log
        self.nodes: list[Node] = []
        self.project = None
        self.lock = threading.RLock()
        self._timers: list[threading.Timer] = []

    def start(self, project) -> list[str]:
        """The project's nodes started (the ones running stopped first): their names."""
        with self.lock:
            self.stop()
            self.project = project
            env = environment()
            pythons = {"sim": _python("WORLDSTUDIO_SIM_PY", os.environ.get("SIM_PY", ""), "~/.venv-robotnode/bin/python"),
                       "isaac": _python("ISAAC_PY")}
            cwd = Path(project.path).parent
            self.nodes = [Node(s, pythons[s["python"]], env, cwd) for s in plan(project)]
            for n in self.nodes:
                if n.spec["delay"] > 0:
                    t = threading.Timer(n.spec["delay"], n.start)
                    t.daemon = True
                    self._timers.append(t)
                    t.start()
                else:
                    n.start()
            self.log(f"[nodes] {project.name}: started {', '.join(n.name for n in self.nodes) or 'nothing'}")
            return [n.name for n in self.nodes]

    def stop(self) -> None:
        with self.lock:
            for t in self._timers:
                t.cancel()
            self._timers = []
            for n in reversed(self.nodes):  # the controllers first, the runners last
                n.stop()
            if self.nodes:
                self.log(f"[nodes] stopped {len(self.nodes)}")

    def state(self) -> dict:
        with self.lock:
            nodes = [n.state() for n in self.nodes]
        return {"project": None if self.project is None else str(self.project.path), "nodes": nodes,
                "running": sum(1 for n in nodes if n["running"])}

    def log_of(self, name: str) -> list[str]:
        with self.lock:
            n = next((x for x in self.nodes if x.name == name), None)
        if n is None:
            raise ValueError(f"no node {name}")
        return list(n.lines)


if __name__ == "__main__":  # the plan of a project, as the studio would start it
    from robotnode.project import load_project

    for s in plan(load_project(sys.argv[1])):
        print(f"{s['name']:>20}  +{s['delay']:.0f}s  {s['python']}  {' '.join(s['argv'])}")
