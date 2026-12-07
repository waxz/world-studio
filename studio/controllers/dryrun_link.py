"""The link from dryrun (`dryrun run SPEC --studio ROBOT`, `studio dryrun SPEC --studio ROBOT`) to the project's robots.

An inner controller: it runs in the simulator's loop, once per scan. dryrun runs a spec's commands in its own
simulator (MuJoCo, Isaac) or on the real robot, and sends every tick's URDF angles with its state to a robot element
with `control: external`, on that robot's `command` topic (fastmq, studio/robot_link.py; dryrun/src/dryrun/view.py).
The studio's robot follows the angles by itself; this controller is the studio's side of the link:

  - it says in the log when a dryrun links to a robot and when it goes;
  - each command as it starts (its name, where it runs), its phases (approach, hold, settle, ready, record, stop,
    finish) at debug level, and its end: done, or the safety monitor's trip (warn: "would stop" in a simulator;
    error: the run was stopped on the robot);
  - the robot's Live panel shows the same (task: the command and where it runs; its phase; the message).

The robot is not simulated here: it holds the last pose dryrun sent (dq = 0), also after dryrun is gone.

params: phases 0 leaves the phases out of the log (the default 1 logs them at debug level).
"""

NAME = "dryrun link"
DESCRIPTION = "logs the dry-runs shown on the project's external robots: each command, its phases, trips, the end"


def reset(io):
    io.memory.clear()


def step(io):
    for rid in io.robots():
        r = io.robot(rid)
        s = r.status
        m = io.memory.setdefault(rid, {"linked": False, "run": None, "state": None, "message": ""})
        if s.get("source") != "dryrun":
            continue
        linked = r.connected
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
