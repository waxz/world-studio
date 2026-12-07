"""Command-line interface: `studio doctor`, `studio config`, `studio serve`, `studio check`, `studio dryrun`,
`studio curve` ..."""

from __future__ import annotations

import argparse
from pathlib import Path
import os
import sys

from studio import __version__
from studio.config import DEFAULT_PATH, load_config, write_template


def _doctor(args) -> int:
    from studio.doctor import format_report, load_rules, run_doctor

    cfg, cfg_file = load_config(args.config)
    report = run_doctor(cfg, cfg_file, rules=load_rules(args.rules), import_torch=not args.no_import,
                        only=args.only or None, smoke=args.smoke, gif=args.gif)
    if args.json:
        print(report.model_dump_json(indent=2))
    else:
        print(format_report(report, verbose=args.verbose))
    return 1 if report.worst == "fail" else 0


def _config(args) -> int:
    if args.action == "init":
        try:
            p = write_template(args.config, force=args.force)
        except FileExistsError as e:
            print(f"{e} exists; use --force to overwrite", file=sys.stderr)
            return 1
        print(f"wrote {p}")
        return 0
    cfg, cfg_file = load_config(args.config)
    print(f"# {cfg_file or 'built-in defaults; no file at ' + str(DEFAULT_PATH)}")
    print(cfg.model_dump_json(indent=2))
    return 0


def _xacro_args(items: list[str] | None) -> dict[str, str]:
    out = {}
    for item in items or []:
        k, sep, v = item.partition(":=")
        if not sep:
            k, sep, v = item.partition("=")
        if not sep or not k:
            raise SystemExit(f"xacro argument '{item}': write NAME:=VALUE")
        out[k.strip()] = v.strip()
    return out


def _check(args) -> int:
    """Validate robot models without a simulator; exit 1 if any has an error."""
    import json
    from pathlib import Path

    from studio.urdf.validate import html_report, text_report, validate

    cfg, _ = load_config(args.config)
    packages = list(args.package_path or []) + list(cfg.ros.package_paths)
    mirror = {"frame": args.mirror_frame or None, "normal": args.mirror_normal} if (args.mirror_frame or args.mirror_normal) else None
    initial = {}
    for item in args.joint or []:
        k, _, v = item.partition("=")
        initial[k] = float(v)
    reports = []
    for model in args.models:
        try:
            model_args = _xacro_args(args.arg)
            if model.startswith("lib://") or (Path(model).is_dir() and (Path(model) / "robot.yaml").exists()):
                from studio.library import entry, library_dirs, resolve

                e = resolve(model, library_dirs([Path(w).expanduser() for w in cfg.server.workspaces] + [Path.cwd()],
                                                None, cfg.library.paths)) if model.startswith("lib://") \
                    else entry(Path(model))
                model, model_args = e["file"], {**e.get("xacro_args", {}), **model_args}
            reports.append(validate(Path(model), model_args, packages, initial or None, mirror))
        except Exception as e:  # a model that does not load is a result too
            reports.append({"model": {"source": str(Path(model).resolve()), "name": Path(model).name, "xacro": False,
                                      "args": {}, "packages": {}, "links": 0, "dof": 0, "mass": 0.0, "joints": {},
                                      "mimic": 0, "root": None, "visual_parts": 0, "collision_parts": 0,
                                      "looks": {"textured": 0, "colored": 0, "default": 0}},
                            "summary": {"error": 1, "warning": 0, "info": 0}, "contacts": [], "seconds": 0,
                            "issues": [{"severity": "error", "category": "load", "message": f"{type(e).__name__}: {e}"}]})
    if args.html:
        Path(args.html).write_text(html_report(reports))
    if args.json:
        print(json.dumps(reports if len(reports) > 1 else reports[0], indent=1, default=str))
    else:
        print("\n\n".join(text_report(r) for r in reports))
        if args.html:
            print(f"\nHTML report: {args.html}")
    return 1 if any(r["summary"]["error"] for r in reports) else 0


def _projects(args) -> int:
    import json

    from studio.workspace import scan

    cfg, _ = load_config(args.config)
    from pathlib import Path

    ws = [Path(w).expanduser() for w in (args.workspaces or cfg.server.workspaces)]
    projects = scan(ws)
    if args.json:
        print(json.dumps(projects, indent=1))
        return 0
    for w in ws:
        mine = [p for p in projects if p["workspace"] == str(w.resolve())]
        print(f"{w.resolve()}  ({len(mine)} projects{'' if w.exists() else ', missing'})")
        for p in mine:
            extra = f"  ERROR {p['error']}" if p["error"] else f"  {p['simulator']}, {p['robots']} robots"
            print(f"  {p['rel']:28s} {p['name']}{extra}")
    return 0


def _robots(args) -> int:
    """The robot library of workspaces: what lib://NAME can name."""
    import json
    from pathlib import Path

    from studio.library import library_dirs, scan

    cfg, _ = load_config(args.config)
    ws = [Path(w).expanduser() for w in (args.workspaces or cfg.server.workspaces)]
    dirs = library_dirs(ws, None, cfg.library.paths)
    entries = scan(dirs)
    if args.json:
        print(json.dumps(entries, indent=1))
        return 0
    if not dirs:
        print("no robot library: add a robots/ folder to the workspace, or [library] paths in studio.toml")
        return 0
    for d in dirs:
        mine = [e for e in entries if e.get("library") == str(d) or Path(e["folder"]).parent == d]
        print(f"{d}  ({len(mine)} robots)")
        for e in mine:
            if e.get("error"):
                print(f"  lib://{e['id']:22s} ERROR {e['error']}")
            else:
                print(f"  lib://{e['id']:22s} {e['name']}  ({Path(e['file']).name}{', ' + e['base'] if e.get('base') else ''})")
    return 0


def _serve(args) -> int:
    from pathlib import Path

    from studio.app import StudioApp
    from studio.project import GroundElement, Project, load_project, quick_project
    from studio.workspace import remembered, resolve, scan

    cfg, _ = load_config(args.config)
    if args.robot:
        if args.target:
            print("give a workspace/project or --robot FILE, not both", file=sys.stderr)
            return 2
        path, project, workspaces = None, quick_project(args.robot, simulator=args.simulator,
                                                        xacro_args=_xacro_args(args.arg),
                                                        packages=args.package_path), []
    else:
        try:
            target = resolve(args.target, cfg.server.workspaces)
        except FileNotFoundError as e:
            print(e, file=sys.stderr)
            return 2
        workspaces = target.workspaces
        projects = scan(workspaces)
        path = target.project
        if args.project:  # by name or folder, inside the workspaces
            want = args.project.lower()
            hits = [p for p in projects if want in (p["name"].lower(), p["rel"].lower(), Path(p["rel"]).name.lower())]
            if not hits:
                print(f"no project '{args.project}' in {', '.join(map(str, workspaces))}; found: "
                      f"{', '.join(p['rel'] for p in projects) or 'none'}", file=sys.stderr)
                return 2
            path = Path(hits[0]["path"])
        if path is None:
            path = remembered(workspaces) or (Path(projects[0]["path"]) if projects else None)
        for w in workspaces:
            print(f"workspace {w}: {sum(1 for p in projects if p['workspace'] == str(w))} projects")
        if path is not None:
            project = load_project(path)
        else:  # an empty workspace: an unsaved project to start from (Save as puts it in the workspace)
            if not workspaces:
                print("no project and no workspace: give a folder (`studio serve WORKSPACE`), or set [server] "
                      "workspaces in studio.toml", file=sys.stderr)
                return 2
            project = Project(name="untitled", elements=[GroundElement(id="ground")])
    from studio.web import StudioWeb

    host = args.host or cfg.server.host
    port = args.port or cfg.server.port
    import socket

    with socket.socket() as sock:  # the 3D view (viser) on an internal port, reached through the page's port
        sock.bind(("127.0.0.1", 0))
        internal = sock.getsockname()[1]
    app = StudioApp(cfg, project, path, host="127.0.0.1", port=internal, verbose=False, workspaces=workspaces)
    allowed = list(cfg.server.allowed_hosts) + list(args.allow_host or [])
    key = args.access_key or os.environ.get("STUDIO_ACCESS_KEY") or cfg.server.access_key
    if key and len(key) < 16:
        print("the access key is short (under 16 characters): anyone who can reach the URL may guess it",
              file=sys.stderr)
    # one port: the page, the panel API and the 3D view under /viser/
    web = StudioWeb(app, host, port, allowed_hosts=allowed, access_key=key)
    web.start()
    print(f"Robot Studio: {web.url}  (Ctrl-C to stop)")
    if web.allowed_hosts:
        print(f"  also at {', '.join('https://' + h for h in sorted(web.allowed_hosts))}: sign in at /login with the "
              f"access key{'' if key else ' (made for this run)'}: {web.access_key}")
    if web.access_key and host not in ("127.0.0.1", "localhost", "::1"):
        print(f"  from other machines: sign in at /login with the access key"
              f"{'' if key else ' (made for this run)'}: {web.access_key}")
    app.start()
    try:
        import time

        while True:
            time.sleep(1)
    except KeyboardInterrupt:
        pass
    finally:
        web.stop()
        app.close()
    return 0


def _dryrun(args) -> int:
    """Try joint commands on a hanging robot in the simulator; write the results and an HTML report."""
    from studio.dryrun.run import main_compare, main_hardware, main_run

    cfg, _ = load_config(args.config)
    if args.render:
        from studio.dryrun.render import render_folder

        size = tuple(int(x) for x in args.gif_size.lower().split("x"))
        return 0 if render_folder(args.spec, args.render, cfg, args.only, fps=args.gif_fps, size=size,
                                  phases=args.gif_phases) else 1
    if args.compare:
        return main_compare(args.spec, args.compare, args.out, cfg, simulator=args.simulator)
    if args.on == "hardware":
        return main_hardware(args.spec, args.out, cfg, only=args.only, yes=args.yes, force=args.force, after=args.after,
                             report=not args.no_report, cdn=args.cdn, gif=args.gif)
    return main_run(args.spec, args.out, cfg, with_controls=args.controls, only=args.only, report=not args.no_report,
                    cdn=args.cdn, simulator=args.simulator, gif=args.gif)


def _hardware_emulate(args) -> int:
    from studio.dryrun.run import DryRun, emulator_config, start_emulator
    from studio.dryrun.spec import load

    cfg, _ = load_config(args.config)
    spec = load(args.spec)
    dr = DryRun(spec)
    dr.prepare(False)
    extra = {k: v for k, v in (("noise", args.noise), ("latency_steps", args.latency_steps)) if v is not None}
    p, port = start_emulator(cfg, emulator_config(dr, extra), Path(f"emulator-{spec.name}"), args.port)
    print(f"emulating {spec.name} on 127.0.0.1:{port}; Ctrl-C to stop")
    try:
        p.wait()
    except KeyboardInterrupt:
        p.terminate()
    return 0


def _hardware_check(args) -> int:
    import time as _time

    import numpy as np

    from studio.dryrun import hardware
    from studio.dryrun.spec import load

    spec = load(args.spec)
    hw = spec.hardware
    if hw is None or hw.driver == "emulator":
        print("the spec's hardware: a tcp or python driver (an emulator: start it with `studio hardware emulate`)")
        return 2
    b = hardware.HardwareBackend(hardware.make_driver(hw, Path(spec.folder)), spec.joints, spec.dt, hw.joint_map,
                                 hw.sign, hw.offset, hw.send_gains, hw.rate)
    try:
        print(f"connected: {b.robot_info}")
        lat = []
        for _ in range(args.reads):
            st = b.state()
            lat.append(st["read_latency"])
            _time.sleep(spec.dt)
        for n, q, dq, tau in zip(spec.joints, st["q"], st["dq"], st["tau"]):
            print(f"  {n:24s} q {q:+.4f} rad  dq {dq:+.3f} rad/s  tau {tau:+.2f} N m")
        print(f"read latency: median {np.median(lat) * 1e3:.2f} ms, max {np.max(lat) * 1e3:.2f} ms; "
              f"state age {st['age'] * 1e3:.1f} ms")
    finally:
        b.close()
    return 0


def build_parser() -> argparse.ArgumentParser:
    p = argparse.ArgumentParser(prog="studio", description="Robot Studio")
    p.add_argument("--version", action="version", version=f"robot-studio {__version__}")
    p.add_argument("--config", help=f"app config file (default {DEFAULT_PATH})")
    sub = p.add_subparsers(dest="command", required=True)

    d = sub.add_parser("doctor", help="check the machine and the simulator environments")
    d.add_argument("--json", action="store_true", help="machine-readable report")
    d.add_argument("-v", "--verbose", action="store_true", help="list every installed package")
    d.add_argument("--only", action="append", choices=["studio", "mujoco", "isaac"], help="check only this environment")
    d.add_argument("--smoke", action="store_true",
                   help="also run a small program in each simulator (MuJoCo: seconds, Isaac Sim: a minute or more)")
    d.add_argument("--gif", action="store_true",
                   help="with the smoke test, render a GIF of each simulation to look at (implies --smoke)")
    d.add_argument("--no-import", action="store_true", help="do not import torch (faster, no CUDA check)")
    d.add_argument("--rules", help="rules file (default: the built-in studio/doctor/rules/default.yaml)")
    d.set_defaults(func=_doctor)

    s = sub.add_parser("serve", help="start the web UI on a workspace (switch projects in the browser)")
    s.add_argument("target", nargs="?", help="a workspace folder (its projects are listed in the web UI), a project "
                                             "folder or project.yaml (its parent folder becomes the workspace); "
                                             "default: [server] workspaces in studio.toml")
    s.add_argument("--project", help="the project to open first, by name or folder (default: the last one opened)")
    s.add_argument("--robot", help="view a single robot file (URDF/MJCF) on a ground plane, without a project")
    s.add_argument("--simulator", default="builtin", choices=["builtin", "mujoco", "isaac"],
                   help="with --robot (builtin: plain Python, no simulator needed; no physics)")
    s.add_argument("--arg", action="append", metavar="NAME:=VALUE", help="with --robot: a xacro argument")
    s.add_argument("--package-path", action="append", metavar="DIR", help="with --robot: a folder with ROS packages")
    s.add_argument("--host", help="default: [server] host in studio.toml (127.0.0.1)")
    s.add_argument("--port", type=int, help="default: [server] port in studio.toml (8090)")
    s.add_argument("--allow-host", action="append", metavar="NAME",
                   help="also serve the page under this domain name (a reverse proxy, a Cloudflare tunnel), behind the "
                        "access key; adds to [server] allowed_hosts")
    s.add_argument("--access-key", help="the key to sign in with under an allowed host (default: STUDIO_ACCESS_KEY, "
                   "[server] access_key, else one made at start and printed)")
    s.set_defaults(func=_serve)

    k = sub.add_parser("check", help="validate URDF / xacro robot models (no simulator needed)")
    k.add_argument("models", nargs="+", help="URDF or xacro files, library entry folders, or lib://NAME")
    k.add_argument("--arg", action="append", metavar="NAME:=VALUE", help="xacro argument (repeat)")
    k.add_argument("--package-path", action="append", metavar="DIR",
                   help="folder with ROS packages, searched below (repeat); besides ROS_PACKAGE_PATH, "
                        "AMENT_PREFIX_PATH and the model's own repository")
    k.add_argument("--joint", action="append", metavar="NAME=VALUE", help="joint value of the pose checked (rad, m)")
    k.add_argument("--mirror-frame", help="also check mirror symmetry about a plane through this link")
    k.add_argument("--mirror-normal", choices=["x", "y", "z"], help="the plane's normal in that link (default y)")
    k.add_argument("--json", action="store_true", help="machine-readable report")
    k.add_argument("--html", metavar="FILE", help="also write an HTML report")
    k.set_defaults(func=_check)

    y = sub.add_parser("dryrun", help="try joint commands on a hanging robot in a simulator before the real one "
                                      "(studio/dryrun): checks, cross-checks, HTML report")
    y.add_argument("spec", help="the dry-run spec (YAML), e.g. examples/dryrun/anymal_d_pace.yaml")
    y.add_argument("-o", "--out", help="output folder (default dryrun-<name>): one .npz per command, result.json, "
                                       "report.html")
    y.add_argument("--simulator", choices=["mujoco", "isaac"], help="run in this simulator (default: the spec's)")
    y.add_argument("--controls", action="store_true",
                   help="also run the positive controls made from the model (as `controls: true` in the spec)")
    y.add_argument("--only", action="append", metavar="NAME", help="run only this command (repeat)")
    y.add_argument("--no-report", action="store_true", help="no HTML report")
    y.add_argument("--cdn", action="store_true", help="the report loads plotly from the web (smaller file)")
    y.add_argument("--on", choices=["simulator", "hardware"], default="simulator",
                   help="hardware: the commands on the real robot (the spec's `hardware`), after a passing dry-run")
    y.add_argument("--after", metavar="DIR", help="with --on hardware: the simulator dry-run's folder "
                                                  "(default dryrun-<name>-<simulator>)")
    y.add_argument("--force", action="store_true", help="with --on hardware: without a passing dry-run")
    y.add_argument("--yes", action="store_true", help="with --on hardware: do not ask before moving the robot")
    y.add_argument("--compare", metavar="HWDIR", help="replay a hardware run (its folder) in the simulator and "
                                                      "compare the angles per joint")
    y.add_argument("--gif", action="store_true", help="also draw each command's run as NAME.gif (MuJoCo, offscreen)")
    y.add_argument("--render", metavar="DIR", help="draw a finished run's folder as GIFs (NAME.gif per command)")
    y.add_argument("--gif-fps", type=float, default=25.0, help="frames per second of the GIF (default 25)")
    y.add_argument("--gif-size", default="480x360", help="WIDTHxHEIGHT of the picture (default 480x360)")
    y.add_argument("--gif-phases", choices=["all", "record"], default="all",
                   help="all: the whole run (to the pose, the command, the stop); record: the command alone")
    y.set_defaults(func=_dryrun)

    hw = sub.add_parser("hardware", help="the real robot for the dry-run (studio/dryrun/hardware.py)")
    hs = hw.add_subparsers(dest="hardware_command", required=True)
    e = hs.add_parser("emulate", help="the spec's robot in MuJoCo in real time, behind the TCP protocol (to rehearse)")
    e.add_argument("spec")
    e.add_argument("--port", type=int, default=5555)
    e.add_argument("--noise", type=float, help="rad, on the angles read")
    e.add_argument("--latency-steps", type=int, help="commands take effect this many ticks late")
    e.set_defaults(func=_hardware_emulate)
    c = hs.add_parser("check", help="connect, read the robot's state a few times, show it in the spec's joints; "
                                    "sends no command")
    c.add_argument("spec")
    c.add_argument("--reads", type=int, default=20)
    c.set_defaults(func=_hardware_check)

    cv = sub.add_parser("curve", help="make and look at joint commands for a dry-run (studio/dryrun/curve.py)")
    cs = cv.add_subparsers(dest="curve_command", required=True)
    f = cs.add_parser("fit", help="a recording's targets as one wave command: centre, amplitude and sign per joint, "
                                  "one shared shape (ramp, sweep, sine)")
    f.add_argument("file", help="the recording (.npz, .npy, .csv, .json, .pt)")
    f.add_argument("--key", default="des_dof_pos", help="its targets (default des_dof_pos)")
    f.add_argument("--joints-key", default="joints", help="its array of joint names (default joints)")
    f.add_argument("--joints", help="the joint names in the file's column order, comma separated (if it has none)")
    f.add_argument("--dt", type=float, default=0.0025, help="s between samples (default 0.0025)")
    f.add_argument("--name", default="fitted", help="the command's name")
    f.add_argument("--tolerance", type=float, default=1e-3,
                   help="how far a joint may be from the shared shape, as a fraction of its amplitude")
    f.add_argument("--knots-per-cycle", type=float, default=2.0, help="frequency points per cycle of the sweep (2)")
    f.add_argument("-o", "--out", help="write the command (YAML, for a spec's commands) here; default: print it")
    f.add_argument("--html", metavar="FILE", help="chart: recorded vs generated targets, the shape and its frequency")
    f.add_argument("--cdn", action="store_true", help="the chart loads plotly from the web (smaller file)")
    f.set_defaults(func=lambda a: __import__("studio.dryrun.curve", fromlist=["x"]).main_fit(a))
    v = cs.add_parser("preview", help="chart a dry-run spec's commands as the simulator gets them (no simulator)")
    v.add_argument("spec", help="the dry-run spec (YAML)")
    v.add_argument("--only", action="append", metavar="NAME", help="only this command (repeat)")
    v.add_argument("--controls", action="store_true", help="also the positive controls")
    v.add_argument("-o", "--out", help="the chart (default curves-<name>.html)")
    v.add_argument("--export", metavar="DIR", help="also write each command's targets as npz and csv")
    v.add_argument("--cdn", action="store_true", help="the chart loads plotly from the web (smaller file)")
    v.set_defaults(func=lambda a: __import__("studio.dryrun.curve", fromlist=["x"]).main_preview(a))

    w = sub.add_parser("projects", help="list the projects in workspaces")
    w.add_argument("workspaces", nargs="*", help="default: [server] workspaces in studio.toml")
    w.add_argument("--json", action="store_true")
    w.set_defaults(func=_projects)

    r = sub.add_parser("robots", help="list the robot library (models projects share as lib://NAME)")
    r.add_argument("workspaces", nargs="*", help="default: [server] workspaces in studio.toml")
    r.add_argument("--json", action="store_true")
    r.set_defaults(func=_robots)

    c = sub.add_parser("config", help="show or create the app config")
    c.add_argument("action", choices=["show", "init"])
    c.add_argument("--force", action="store_true")
    c.set_defaults(func=_config)
    return p


def main(argv: list[str] | None = None) -> int:
    args = build_parser().parse_args(argv)
    return args.func(args)


if __name__ == "__main__":
    sys.exit(main())
