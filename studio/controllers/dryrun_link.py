"""The dryrun link: dry-runs (`studio dryrun SPEC --studio-topic TOPIC`, or the external controller studio:dryrun)
shown on the project's robots, as they run in a simulator or on the real robot.

An inner controller: it runs in the simulator's loop, once per scan. Its config (the entry's `config`, the file the
external controller studio:dryrun reads too; studio/dryrun/link.py has the format) lists the robots:

    robots:
      - robot: anymal          # a robot element with control: external
        topic: ""              # the fastmq topic dryrun writes; default {ns}_{robot}_dryrun
        joints: {}             # dryrun's joint name -> the robot's; the others: prefix + the same name
        prefix: ""

Each scan, per robot: the newest message on its topic (dryrun/src/dryrun/view.py: the URDF angles and the run's state),
its joints renamed, and the robot moved there (held, dq = 0; between runs it holds the last pose). The robot's Live
panel shows the link (connected while dryrun runs), the command, where it runs, its phase and the monitor's trip.
The log: the link, each command, its phases (debug), a trip (warn in a simulator, "would stop"; error on the robot),
the end, the link gone; once per robot, dryrun's joints the robot does not have and its joints dryrun does not move.

Without a config: every robot with control: external, on its default topic, joints by the same name. A dryrun run
sent straight to a robot's own command topic (`--studio ROBOT`) moves it without this controller; it is logged too.

params: phases 0 leaves the phases out of the log (the default 1 logs them at debug level).
"""

NAME = "dryrun link"
DESCRIPTION = "moves the project's robots as dryrun runs them (a simulator or the real robot), by its config: topics, joints"


def reset(io):
    for x in (io.memory.get("readers") or {}).values():
        x.close()
    io.memory.clear()
    from studio import robot_link as rl
    from studio.dryrun.link import Link, default_topic, load

    robots = set(io.robots())
    links = []
    if io.config_path:
        try:
            links = load(io.config_path)
        except (OSError, ValueError) as e:
            io.error(f"dryrun link: {e}")
    else:
        links = [Link(robot=rid, topic=default_topic(rid)) for rid in sorted(robots)]
    for x in [x for x in links if x.robot not in robots]:
        io.error(f"dryrun link: no robot '{x.robot}' with control: external in the project")
    links = [x for x in links if x.robot in robots]
    io.memory["links"] = {x.robot: x for x in links}
    io.memory["readers"] = {x.robot: rl.Reader(x.topic) for x in links}
    for x in links:
        io.robot(x.robot).link(f"dryrun ({x.topic})", False)
        io.info(f"{x.robot}: waiting for dryrun on {x.topic}")


def _names(io, rid, link, msg):
    """dryrun's joints renamed to the robot's; said once what does not match."""
    r = io.robot(rid)
    have = set(r.names)
    q = {link.name_of(j): float(v) for j, v in (msg.get("q") or {}).items()}
    key = ("checked", rid, tuple(sorted(q)))
    if key not in io.memory:
        io.memory[key] = True
        missing = sorted(j for j in msg.get("q") or {} if link.name_of(j) not in have)
        if missing:
            io.warn(f"{rid}: not a joint of the robot: {', '.join(missing)} (dryrun's names; set joints or prefix)")
        idle = sorted(have - set(q))
        if idle:
            io.info(f"{rid}: not moved by dryrun: {', '.join(idle)}")
    return {k: v for k, v in q.items() if k in have}


def _log(io, rid, s, linked):
    """The run's state changes, from the status dryrun sends (as a robot program's)."""
    if s.get("source") != "dryrun":  # nothing from dryrun yet, or a robot program's status
        return
    m = io.memory.setdefault(("log", rid), {"linked": False, "run": None, "state": None, "message": ""})
    if linked and not m["linked"]:
        io.info(f"{rid}: dryrun linked")
    run = (s.get("id"), s.get("op"))
    if run != m["run"]:  # a new command
        m.update(run=run, state=None, message="")
        io.info(f"{rid}: {s.get('id') or 'a command'} {s.get('op', '')}".rstrip())
    state, msg = s.get("state"), s.get("message") or ""
    if msg and msg != m["message"]:
        (io.error if state == "error" else io.warn)(f"{rid}: {s.get('id')}: {msg}")
        m["message"] = msg
    if state != m["state"]:
        if state == "done":
            io.info(f"{rid}: {s.get('id')} done at t = {float(s.get('t', 0.0)):.2f} s")
        elif state == "error":
            io.error(f"{rid}: {s.get('id')} stopped at t = {float(s.get('t', 0.0)):.2f} s")
        elif io.params.get("phases", 1):
            io.debug(f"{rid}: {s.get('id')}: {state}")
        m["state"] = state
    if m["linked"] and not linked:
        io.info(f"{rid}: dryrun gone; the robot holds its last pose")
    m["linked"] = linked


def step(io):
    if "links" not in io.memory:
        reset(io)
    links, readers = io.memory["links"], io.memory["readers"]
    for rid in io.robots():
        r = io.robot(rid)
        if rid in links:
            rd = readers[rid]
            msg = rd.latest()
            if msg is not None:
                r.follow(_names(io, rid, links[rid], msg), msg.get("status"))
            linked = rd.connected
            r.link(f"dryrun ({links[rid].topic})", linked)
        else:  # dryrun on the robot's own command topic (--studio ROBOT): it moves the robot; logged here
            linked = r.connected
        _log(io, rid, r.status, linked)
