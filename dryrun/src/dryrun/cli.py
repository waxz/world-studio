"""The `dryrun` command: run a spec's commands on a simulator or a robot, record them, then analyse the run.

    dryrun run SPEC                          in the spec's simulator (MuJoCo, in this process; isaac: Isaac's Python)
    dryrun run SPEC --on mujoco | isaac      in that simulator
    dryrun run SPEC --on hardware            on the robot (spec `hardware`), after a passing analysed simulator run
    dryrun analyze FOLDER                    the checks on a run: analysis.json and report.html ([analysis])
    dryrun gif FOLDER [--view side]          each command of a run drawn as NAME.gif ([mujoco])
    dryrun export FOLDER [--format csv,json] the run's joint angles as files (for the studio's player, PACE's .pt)
    dryrun curve fit FILE | preview SPEC     fit a wave to a recording; chart a spec's commands ([analysis])
    dryrun emulate SPEC [--port 5555]        the spec's robot in MuJoCo, in real time, behind the TCP protocol

Each run writes a folder (default dryrun-NAME-SIMULATOR, hardware-NAME): NAME.npz (the command alone),
NAME.log.npz (the whole run) and result.json (events, the safety monitor's trips, timing). `run --analyze` runs the
analysis right after (needs Pinocchio here).
"""

from __future__ import annotations

import argparse
import sys
from pathlib import Path


def _run(a) -> int:
    from dryrun.session import SIM_NAME, Session
    from dryrun.spec import load

    spec = load(a.spec)
    on = a.on or spec.simulator
    s = Session(spec)
    if a.studio or a.studio_topic:
        s.show_in_studio(a.studio or a.studio_topic, a.live or 0.0, topic=a.studio_topic)
    elif a.live:
        s.log("[run] --live paces the run for the studio's view: it needs --studio ROBOT")
    if on == "hardware":
        s.prepare(a.only, frames_shift=False)
        s.out = str(Path(a.out or f"hardware-{spec.name}").expanduser())
        code = s.run_hardware(yes=a.yes, after=a.after, force=a.force)
        if code == 2 or not s.results:
            return code
    else:
        spec.simulator = on
        s.prepare(a.only)
        s.log(f"[run] {len(s.cmds)} commands in {SIM_NAME.get(on, on)}")
        s.out = str(Path(a.out or f"dryrun-{spec.name}-{on}").expanduser())
        s.run_simulator(on)
        code = 1 if any(r.get("error") for r in s.results) else 0
    path = s.save(s.out)
    s.log(f"[run] {path.parent}")
    if a.analyze and s.results:
        from dryrun.analysis.analyze import main as analyze

        code = max(code, analyze(s.out, a.spec, report=not a.no_report, cdn=a.cdn, media=not a.no_media))
    if a.gif and s.results:
        from dryrun.analysis.render import render_folder

        render_folder(s.out, a.spec, a.only)
    return code


def _analyze(a) -> int:
    from dryrun.analysis.analyze import main

    return main(a.folder, a.spec, report=not a.no_report, cdn=a.cdn, media=not a.no_media,
                views=a.views.split(",") if a.views else None)


def _gif(a) -> int:
    from dryrun.analysis.render import render_folder

    size = tuple(int(x) for x in a.size.lower().split("x"))
    view = a.view if "," not in a.view else tuple(float(x) for x in a.view.split(","))
    return 0 if render_folder(a.folder, a.spec, a.only, fps=a.fps, size=size, phases=a.phases, view=view) else 1


def _export(a) -> int:
    from dryrun.analysis.export import export_folder

    return 0 if export_folder(a.folder, a.spec, a.format.split(","), a.only, a.out) else 1


def _emulate(a) -> int:
    from dryrun.session import Session, start_emulator
    from dryrun.spec import load

    spec = load(a.spec)
    s = Session(spec)
    s.prepare()
    extra = {k: v for k, v in (("noise", a.noise), ("latency_steps", a.latency_steps)) if v is not None}
    p, port = start_emulator(s.emulator_config(extra), Path(f"emulator-{spec.name}"), a.port)
    print(f"emulating {spec.name} on 127.0.0.1:{port}; Ctrl-C to stop")
    try:
        p.wait()
    except KeyboardInterrupt:
        p.terminate()
    return 0


def build_parser() -> argparse.ArgumentParser:
    p = argparse.ArgumentParser(prog="dryrun", description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = p.add_subparsers(dest="command", required=True)
    r = sub.add_parser("run", help="run a spec's commands on a simulator or the robot, and record them")
    r.add_argument("spec", help="the spec (YAML)")
    r.add_argument("--on", choices=["mujoco", "isaac", "hardware"], help="where (default: the spec's simulator)")
    r.add_argument("-o", "--out", help="the output folder (default dryrun-NAME-SIMULATOR or hardware-NAME)")
    r.add_argument("--only", action="append", metavar="NAME", help="run only this command (repeat)")
    r.add_argument("--after", metavar="DIR", help="with --on hardware: the simulator run's folder "
                                                  "(default dryrun-NAME-SIMULATOR)")
    r.add_argument("--force", action="store_true", help="with --on hardware: without a passing simulator run")
    r.add_argument("--yes", action="store_true", help="with --on hardware: do not ask before moving the robot")
    r.add_argument("--analyze", action="store_true", help="analyse the run right after (dryrun analyze)")
    r.add_argument("--no-report", action="store_true", help="with --analyze: no report.html")
    r.add_argument("--cdn", action="store_true", help="the report loads plotly from the web (smaller file)")
    r.add_argument("--no-media", action="store_true", help="with --analyze: no pictures in the report")
    r.add_argument("--gif", action="store_true", help="draw each command as NAME.gif after the run (dryrun gif)")
    r.add_argument("--studio", metavar="ROBOT", help="show the run live on this robot element of a running studio "
                   "(control: external; needs fastmq)")
    r.add_argument("--studio-topic", metavar="TOPIC", help="send the live view on this fastmq topic instead (a studio's "
                   "dryrun link: studio:dryrun_link.py and its config)")
    r.add_argument("--live", nargs="?", type=float, const=1.0, metavar="SPEED",
                   help="with --studio: pace a simulated run to the wall clock (default 1x)")
    r.set_defaults(func=_run)
    y = sub.add_parser("analyze", help="the checks on a run's folder: analysis.json and report.html")
    y.add_argument("folder", help="the run's folder (result.json, NAME.log.npz)")
    y.add_argument("--spec", help="the spec (default: the one in result.json)")
    y.add_argument("--no-report", action="store_true", help="no report.html")
    y.add_argument("--cdn", action="store_true", help="the report loads plotly from the web (smaller file)")
    y.add_argument("--no-media", action="store_true", help="no pictures in the report (they need MuJoCo)")
    y.add_argument("--views", help="the report's viewpoints, comma separated (default three_quarter,front,side; "
                                   "also top)")
    y.set_defaults(func=_analyze)
    g = sub.add_parser("gif", help="each command of a run drawn as NAME.gif (MuJoCo, offscreen)")
    g.add_argument("folder", help="the run's folder")
    g.add_argument("--spec", help="the spec (default: the one in result.json)")
    g.add_argument("--only", action="append", metavar="NAME", help="only this command (repeat)")
    g.add_argument("--fps", type=float, default=25.0, help="frames per second (default 25)")
    g.add_argument("--size", default="480x360", help="WIDTHxHEIGHT (default 480x360)")
    g.add_argument("--phases", choices=["all", "record"], default="all",
                   help="the whole run (default), or the command alone")
    g.add_argument("--view", default="three_quarter",
                   help="three_quarter (NAME.gif), front, side, top (NAME_VIEW.gif), or azimuth,elevation in degrees")
    g.set_defaults(func=_gif)
    x = sub.add_parser("export", help="a run's joint angles as files: csv, json, npz, pt (PACE's names)")
    x.add_argument("folder", help="the run's folder")
    x.add_argument("--spec", help="the spec (default: the one in result.json)")
    x.add_argument("--format", default="csv,json", help="comma separated: csv, json, npz, pt (default csv,json)")
    x.add_argument("--only", action="append", metavar="NAME", help="only this command (repeat)")
    x.add_argument("-o", "--out", help="the folder (default FOLDER/export)")
    x.set_defaults(func=_export)
    from dryrun.analysis.curve import add_parser as add_curve

    add_curve(sub)
    e = sub.add_parser("emulate", help="the spec's robot in MuJoCo, in real time, behind the TCP protocol")
    e.add_argument("spec")
    e.add_argument("--port", type=int, default=5555)
    e.add_argument("--noise", type=float, help="rad on the angles read")
    e.add_argument("--latency-steps", type=int, help="commands take effect this many ticks late")
    e.set_defaults(func=_emulate)
    return p


def main(argv: list[str] | None = None) -> int:
    a = build_parser().parse_args(argv)
    return a.func(a)


if __name__ == "__main__":
    sys.exit(main())
