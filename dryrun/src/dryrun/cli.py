"""The `dryrun` command: run a spec's commands on a simulator or a robot and record them.

    dryrun run SPEC                          in the spec's simulator (MuJoCo, in this process; isaac: Isaac's Python)
    dryrun run SPEC --on mujoco | isaac      in that simulator
    dryrun run SPEC --on hardware            on the robot (spec `hardware`), after a passing simulator run (--after)
    dryrun emulate SPEC [--port 5555]        the spec's robot in MuJoCo, in real time, behind the TCP protocol

Each run writes a folder (default dryrun-NAME-SIMULATOR, hardware-NAME): NAME.npz (the command alone),
NAME.log.npz (the whole run) and result.json (events, the safety monitor's trips, timing).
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
    return code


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
    r.set_defaults(func=_run)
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
