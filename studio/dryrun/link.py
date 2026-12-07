"""The dryrun link of a project: dry-runs shown on the project's robots, from one config file (dryrun_link.yaml).

Two controllers of the project read the same file (the entries' `config`):

  inner     studio:dryrun_link.py, in the simulation loop: per robot, reads dryrun's messages on its topic (fastmq),
            renames the joints, and moves the robot element (control: external) there; logs each command, its
            phases, the safety monitor's trips, the end
  external  studio:dryrun (this module, `python -m studio.dryrun.link PROJECT [--robot ID]`): runs each robot's
            dry-run (`studio dryrun SPEC --studio-topic TOPIC ...`), in a simulator or on the real robot, all at
            once; Stop in the Project tab stops them (on the robot: damped, as Ctrl-C)

The file:

    robots:
      - robot: anymal                # the robot element (control: external)
        topic: ""                    # fastmq topic dryrun writes and the link reads; default {ns}_{robot}_dryrun
        joints: {}                   # dryrun's joint name -> the robot's; the others: prefix + the same name
        prefix: ""
        run:                         # what studio:dryrun runs for it (none: the link only shows runs started
                                     # elsewhere, `studio dryrun SPEC --studio-topic TOPIC`)
          spec: ../dryrun/anymal_d_pace_real.yaml   # relative to this file
          on: mujoco                 # mujoco | isaac (simulators) | hardware (the spec's hardware: the real robot)
          only: [real_commands]      # the commands (default all)
          live: 1.0                  # simulators: paced to the wall clock at this speed (0: as fast as it runs)
          out: runs/anymal           # the run's folder (relative to this file; default runs/ROBOT-ON)
          after: runs/anymal         # hardware: the simulator run that passed (the gate)
          yes: false                 # hardware: true lets Start be the operator's go, for every command
          args: ""                   # more `studio dryrun` arguments

On the robot the run needs `yes: true` and an entry with `autostart: false` (it starts only when Start is pressed);
else it is refused, and runs from a terminal instead (`studio dryrun SPEC --on hardware --studio-topic TOPIC`).
"""

from __future__ import annotations

import os
import shlex
import subprocess
import sys
import threading
from dataclasses import dataclass, field
from pathlib import Path

CONFIG = "dryrun_link.yaml"  # the default, next to the project file
ON = ("mujoco", "isaac", "hardware")


@dataclass
class Run:
    spec: Path
    on: str = "mujoco"
    only: list[str] = field(default_factory=list)
    live: float = 1.0
    out: Path | None = None
    after: Path | None = None
    yes: bool = False
    args: str = ""


@dataclass
class Link:
    robot: str
    topic: str
    joints: dict[str, str] = field(default_factory=dict)
    prefix: str = ""
    run: Run | None = None

    def name_of(self, joint: str) -> str:
        """The robot's joint for dryrun's `joint`."""
        return self.joints.get(joint, self.prefix + joint)


def default_topic(robot: str, ns: str | None = None) -> str:
    from studio import robot_link as rl

    return rl.topic(robot, "dryrun", ns)


def load(path: str | Path, ns: str | None = None) -> list[Link]:
    """The links of a config file; paths in it are relative to the file. Raises ValueError on a bad entry."""
    import yaml

    path = Path(path)
    data = yaml.safe_load(path.read_text()) or {}
    base = path.parent
    rel = lambda p: None if p in (None, "") else (base / Path(str(p)).expanduser()).resolve()  # noqa: E731
    out, seen = [], set()
    for k, e in enumerate(data.get("robots") or []):
        if not isinstance(e, dict) or not e.get("robot"):
            raise ValueError(f"{path.name}: robots[{k}] needs a robot (the robot element's id)")
        rid = str(e["robot"])
        if rid in seen:
            raise ValueError(f"{path.name}: robot '{rid}' twice")
        seen.add(rid)
        unknown = {str(k) for k in e} - {"robot", "topic", "joints", "prefix", "run"}
        if unknown:
            raise ValueError(f"{path.name}: {rid}: unknown {', '.join(sorted(unknown))}")
        run = None
        if e.get("run"):
            r = {("on" if k is True else str(k)): v for k, v in dict(e["run"]).items()}  # YAML 1.1: on is true
            unknown = set(r) - {"spec", "on", "only", "live", "out", "after", "yes", "args"}
            if unknown:
                raise ValueError(f"{path.name}: {rid}: run: unknown {', '.join(sorted(unknown))}")
            if not r.get("spec"):
                raise ValueError(f"{path.name}: {rid}: run needs a spec")
            on = str(r.get("on", "mujoco"))
            if on not in ON:
                raise ValueError(f"{path.name}: {rid}: run.on is {on}, not one of {', '.join(ON)}")
            only = r.get("only") or []
            run = Run(spec=rel(r["spec"]), on=on, only=[only] if isinstance(only, str) else [str(x) for x in only],
                      live=float(r.get("live", 1.0) or 0.0), out=rel(r.get("out")), after=rel(r.get("after")),
                      yes=bool(r.get("yes", False)), args=str(r.get("args") or ""))
        out.append(Link(robot=rid, topic=str(e.get("topic") or default_topic(rid, ns)),
                        joints={str(a): str(b) for a, b in (e.get("joints") or {}).items()},
                        prefix=str(e.get("prefix") or ""), run=run))
    return out


def config_path(project: str | Path | None, given: str | None = None) -> Path:
    """The config: given, else the entry's (STUDIO_CONTROLLER_CONFIG), else dryrun_link.yaml beside the project."""
    p = given or os.environ.get("STUDIO_CONTROLLER_CONFIG")
    if p:
        return Path(p).expanduser().resolve()
    return Path(project or os.environ.get("STUDIO_PROJECT", "project.yaml")).resolve().parent / CONFIG


def command(link: Link, autostart: bool = True) -> list[str]:
    """`studio dryrun` for the link's run. Raises ValueError where it may not run (the robot without its go)."""
    r = link.run
    if r is None:
        raise ValueError(f"{link.robot}: no run in the config")
    out = r.out or (Path.cwd() / "runs" / f"{link.robot}-{r.on}")
    cmd = [sys.executable, "-m", "studio.cli", "dryrun", str(r.spec), "--studio-topic", link.topic, "-o", str(out)]
    for name in r.only:
        cmd += ["--only", name]
    if r.on == "hardware":
        if not r.yes or autostart:
            raise ValueError(f"{link.robot}: a run on the robot from the studio needs run.yes: true and the entry's "
                             "autostart: false (Start is the operator's go); or run it from a terminal: "
                             + shlex.join(cmd[1:] + ["--on", "hardware"]))
        cmd += ["--on", "hardware", "--yes"] + (["--after", str(r.after)] if r.after else [])
    else:
        if r.on == "isaac":
            cmd += ["--simulator", "isaac"]
        if r.live > 0:
            cmd += ["--live", f"{r.live:g}"]
    return cmd + shlex.split(r.args)


def _pump(name: str, stream) -> None:
    for line in stream:
        print(f"[{name}] {line.rstrip()}", flush=True)


def main(argv: list[str] | None = None) -> int:
    import argparse

    ap = argparse.ArgumentParser(prog="studio.dryrun.link", description=__doc__.split("\n\n")[0])
    ap.add_argument("project", nargs="?", help="the project file (default STUDIO_PROJECT)")
    ap.add_argument("--config", help=f"the link's config (default: the entry's, else {CONFIG} beside the project)")
    ap.add_argument("--robot", action="append", help="only this robot's run (repeat)")
    a = ap.parse_args(argv)
    path = config_path(a.project, a.config)
    try:
        links = load(path)
    except (OSError, ValueError) as e:
        print(f"ERROR dryrun link: {e}", flush=True)
        return 2
    links = [x for x in links if x.run is not None and (not a.robot or x.robot in a.robot)]
    if not links:
        print(f"WARN dryrun link: nothing to run in {path}" + (f" for {', '.join(a.robot)}" if a.robot else ""))
        return 0
    autostart = os.environ.get("STUDIO_CONTROLLER_AUTOSTART", "1") != "0"
    cmds = {}
    for x in links:
        try:
            cmds[x.robot] = command(x, autostart)
        except ValueError as e:
            print(f"ERROR {e}", flush=True)
    procs = {}
    for rid, cmd in cmds.items():
        r = next(x for x in links if x.robot == rid).run
        print(f"dryrun link: {rid} on {r.on}: {shlex.join(cmd[1:])}", flush=True)
        procs[rid] = subprocess.Popen(cmd, stdin=subprocess.DEVNULL, stdout=subprocess.PIPE,
                                      stderr=subprocess.STDOUT, text=True, cwd=str(path.parent))
    pumps = [threading.Thread(target=_pump, args=(rid, p.stdout), daemon=True) for rid, p in procs.items()]
    for t in pumps:
        t.start()
    import signal

    def term(*_):  # Stop: SIGTERM reaches the whole process group; the runs stop (on the robot: damped) themselves
        raise KeyboardInterrupt

    try:
        signal.signal(signal.SIGTERM, term)
    except ValueError:  # not the main thread (tests)
        pass
    codes = {}
    try:
        for rid, p in procs.items():
            codes[rid] = p.wait()
    except KeyboardInterrupt:
        print("dryrun link: stopped; waiting for the runs to end", flush=True)
        codes = {rid: p.wait() for rid, p in procs.items()}
    for t in pumps:
        t.join(timeout=1.0)
    for rid, c in codes.items():
        print(("" if c == 0 else "ERROR ") + f"dryrun link: {rid} ended ({c})", flush=True)
    return 0 if all(c == 0 for c in codes.values()) and len(cmds) == len(links) else 1


if __name__ == "__main__":
    sys.exit(main())
