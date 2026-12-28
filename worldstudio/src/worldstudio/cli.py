"""python -m worldstudio WORKSPACE | PROJECT_FOLDER [--no-run] [--new NAME] [--port 8090] [--host 127.0.0.1] [--verify]
                       [--no-link] [--access-key KEY]
python -m worldstudio CONFIG [CONFIG ...] [...]          robot configs alone (no workspace, no project switching)
python -m worldstudio verify CONFIG [--project PROJECT]  the report only, in the terminal (exit 1 on an error)
python -m worldstudio bom-check ASSEMBLY.step BOM.md [--rules R.yaml]  the assembly against its bill of materials (bom_check.py)

WORKSPACE: a folder of projects (workspace.py: each a folder with a project.yaml); the studio opens the last project
opened there (else the first) and switches between them in the page (the project's name in the top bar), makes new
ones (--new NAME: one at the start). PROJECT_FOLDER: that project, its folder's parent the workspace. A project
(robotnode/project.py): its robots (robotnode configs), where they stand, the world they share, its line (parcels
and belts: a project may have no robots); Save writes it back. The studio runs the open project's nodes (nodes.py:
the cell or the runners, the line, the fieldbus, the controllers; --no-run: you start them) and stops them when
another project opens. CONFIG: a robotnode config (the robot, its link, its runner, its world); more configs: more
robots in the first one's world (saved into that file). The page:
http://HOST:PORT; every tab shows the robot chosen in the bar under the title.
From this machine (and its user) no sign-in; from another machine (--host 0.0.0.0) or by a domain name
(--allowed-host) the page asks for the access key (--access-key, or one made and printed at the start).
"""

from __future__ import annotations

import argparse
import signal
import sys
import threading
from pathlib import Path

import worldstudio  # noqa: F401  (the sibling packages on the path)


def main(argv=None) -> int:
    argv = list(sys.argv[1:] if argv is None else argv)
    if argv and argv[0] == "bom-check":
        from worldstudio.bom_check import main as bom_main

        return bom_main(argv[1:])
    if argv and argv[0] == "design-check":
        from worldstudio.design_check import main as design_main

        return design_main(argv[1:])
    if argv and argv[0] == "verify":
        ap = argparse.ArgumentParser(prog="worldstudio verify", description="Verify a robotnode config's model.")
        ap.add_argument("config")
        ap.add_argument("--margin", type=float, help="m: how close shapes may come (default: the runner's)")
        ap.add_argument("--project", help="a project file: its world and this robot's place in it")
        a = ap.parse_args(argv[1:])
        from robotnode.config import load
        from worldstudio.verify import verify

        cfg = load(a.config)
        if a.project:
            from robotnode.project import apply, load_project

            apply(cfg, load_project(a.project))
        rep = verify(cfg, margin=a.margin)
        print(rep.text())
        return 1 if rep.errors else 0

    ap = argparse.ArgumentParser(prog="worldstudio", description=__doc__, formatter_class=argparse.RawTextHelpFormatter)
    ap.add_argument("config", nargs="+")
    ap.add_argument("--host", default="127.0.0.1")
    ap.add_argument("--port", type=int, default=8090)
    ap.add_argument("--verify", action="store_true", help="verify the model when the page starts")
    ap.add_argument("--no-link", action="store_true", help="do not follow the data link (the model and the world only)")
    ap.add_argument("--access-key", help="the key to sign in with from another machine (default: one made at the start)")
    ap.add_argument("--no-run", action="store_true", help="a workspace: do not start the project's nodes (start them yourself)")
    ap.add_argument("--new", metavar="NAME", help="a workspace: make a project of this name in it and open it")
    ap.add_argument("--allowed-host", action="append", default=[],
                    help="a domain name the page may be reached by (a reverse proxy, a tunnel); signing in needed")
    a = ap.parse_args(argv)

    from robotnode.config import load
    from robotnode.project import PROJECT_FILE, is_project, load_project
    from worldstudio.app import WorldApp
    from worldstudio.web import WorldWeb

    first = Path(a.config[0]).expanduser()
    if len(a.config) == 1 and (first.is_dir() or first.name == PROJECT_FILE):
        return _workspace(a, first)
    project = None
    if len(a.config) == 1 and is_project(a.config[0]):
        project = load_project(a.config[0])
        cfgs = project.configs()
    else:
        cfgs = [load(c) for c in a.config]
    cfg = cfgs[0]
    lives = [None] * len(cfgs)
    if not a.no_link:
        from worldstudio.live import Live

        lives = [Live(c).start() for c in cfgs]
    app = WorldApp(cfg, live=lives[0], extras=list(zip(cfgs[1:], lives[1:])), project=project)
    web = WorldWeb(app, host=a.host, port=a.port, allowed_hosts=a.allowed_host, access_key=a.access_key)
    app.start()
    web.start()
    print(f"[worldstudio] {app.project.name}: " + ", ".join(f"{n} ({rv.model.mass():.2f} kg compiled)"
                                                             for n, rv in app.robots.items()) + ": "
          f"http://{a.host}:{web.port}" + ("" if a.no_link else
                                           f"  (following {', '.join(c.link.state for c in cfgs)})"), flush=True)
    if web.access_key:
        print(f"[worldstudio] sign-in key (another machine, a domain name): {web.access_key}", flush=True)
    if a.verify:
        for name in app.robots:
            app.action("verify", {"robot": name})
    done = _until_stopped()
    try:
        done.wait()
    finally:
        web.stop()
        app.stop()
    return 0


def _until_stopped() -> threading.Event:
    """Set by Ctrl-C, a stop (SIGTERM) or the terminal closing (SIGHUP): the nodes run in sessions of their own, so without it they
    would go on alone, a real arm's runner too. Under nohup (SIGHUP ignored) the terminal may close."""
    done = threading.Event()
    sigs = [signal.SIGINT, signal.SIGTERM]
    if hasattr(signal, "SIGHUP") and signal.getsignal(signal.SIGHUP) != signal.SIG_IGN:
        sigs.append(signal.SIGHUP)
    for sig in sigs:
        signal.signal(sig, lambda *_: done.set())
    return done


def _workspace(a, target: Path) -> int:
    """The studio on a workspace (studio.py): the project to open first, its nodes, the page."""
    from worldstudio import workspace as ws
    from worldstudio.studio import Studio
    from worldstudio.web import WorldWeb

    t = ws.resolve(target)
    if a.new:
        path = ws.new_project(t.workspaces[0], a.new)
    else:
        projects = ws.scan(t.workspaces)
        path = t.project or ws.remembered(t.workspaces) or (Path(projects[0]["path"]) if projects else None)
    if path is None:
        print(f"no project in {', '.join(map(str, t.workspaces))}: --new NAME makes one", file=sys.stderr)
        return 2
    log = lambda *x: print(*x, flush=True)  # noqa: E731
    studio = Studio(t.workspaces, log=log, no_link=a.no_link, run_nodes=not a.no_run)
    app = studio.start(path)
    web = WorldWeb(app, host=a.host, port=a.port, allowed_hosts=a.allowed_host, access_key=a.access_key)
    studio.web = web
    web.start()
    print(f"[worldstudio] workspace {', '.join(map(str, t.workspaces))}: {len(ws.scan(t.workspaces))} projects; "
          f"open: {app.project.name} ({path}): http://{a.host}:{web.port}", flush=True)
    if web.access_key:
        print(f"[worldstudio] sign-in key (another machine, a domain name): {web.access_key}", flush=True)
    done = _until_stopped()
    try:
        done.wait()
    finally:
        web.stop()
        studio.close()
    return 0
