"""The run shown in robot_studio's 3D view, as it happens: `dryrun run SPEC --studio ROBOT [--live [SPEED]]`.

The run loop (sequence.py) hands every tick's state to a View, which sends the robot's URDF angles to the studio's
robot element ROBOT (`control: external` in the project) on its `command` topic: fastmq shared memory, the JSON
message of robot_studio's studio/robot_link.py (topic names, sizes and message are repeated here, so dryrun imports
no studio code):

    {"t": s of the run, "q": {joint: rad}, "dq": {joint: 0}, "grip": false, "ack": t, "status": {...}}

status, in a robot program's form (the studio's robot panel shows it; the inner controller studio:dryrun_link.py
logs it): {"source": "dryrun", "id": the command, "op": "on mujoco" | "on isaac" | "on the robot", "state": the run's
phase (approach, hold, settle, ready, record, stop, finish; done; error when the monitor stopped it), "message": the
safety monitor's first trip ("would stop: ..." in a simulator), "t": s of the run}.

One way: the view never waits for the studio, and no studio, or a slow one, changes nothing in the run. A message
goes at most every `every` s of wall time (the studio's scan, 4 ms), and the last tick always goes. dq = 0, so the
studio does not extrapolate: the robot is where the run was.

The angles: the simulator's own (q_sim), or on the robot the measured angle moved into the URDF's frame (q + shift),
as `dryrun export` writes them.

live: the run is paced to the wall clock at that speed (1 = the robot's speed), so the studio shows a simulated run
as the robot would move; without it a simulated run goes as fast as it can (about 14x real time for ANYmal in
MuJoCo) and the view drops frames. On the robot the run is real time anyway.

Needs fastmq (pip install 'dryrun[studio]', or fastmq from a clone); without it the run goes on unseen, with one
warning.
"""

from __future__ import annotations

import json
import os
import re
import time

import numpy as np

# studio/robot_link.py's sizes: both ends of a topic must use the same (fastmq refuses a mismatch)
MAX_SIZE = 4096
CAPACITY = 64
EVERY = 0.004  # s of wall time between messages: the studio's scan

_views: dict[tuple[str, str], "View"] = {}


def topic(robot: str, kind: str = "command", ns: str | None = None) -> str:
    """studio/robot_link.topic: {ns}_{robot}_{kind}, ns from STUDIO_LINK_NS (default studio)."""
    return re.sub(r"[^A-Za-z0-9_]", "_", f"{ns or os.environ.get('STUDIO_LINK_NS', 'studio')}_{robot}_{kind}")


class View:
    def __init__(self, robot: str, joints: list[str], ns: str | None = None, every: float = EVERY, pub=None,
                 name: str | None = None):
        """name: the fastmq topic, as given (a studio's inner controller studio:dryrun_link.py reads it, by its link
        config); default the robot element's own command topic, {ns}_{robot}_command."""
        if pub is None:
            import fastmq

            name = name or topic(robot, "command", ns)
            fastmq.unlink(name)  # a fresh segment: the studio's reader re-attaches to it
            pub = fastmq.Publisher(name, max_size=MAX_SIZE, capacity=CAPACITY, policy=fastmq.WaitPolicy.NonBlocking)
        self.robot, self.joints, self.every, self.pub = robot, list(joints), float(every), pub
        self.last = -np.inf
        self.sent = 0

    def send(self, t: float, q, status: dict | None = None) -> bool:
        q = [float(x) for x in q]
        msg = {"t": float(t), "q": dict(zip(self.joints, q)), "dq": dict.fromkeys(self.joints, 0.0), "grip": False,
               "ack": float(t)}
        if status is not None:
            msg["status"] = {**status, "t": round(float(t), 4)}
        data = json.dumps(msg, separators=(",", ":")).encode()
        ok = bool(self.pub.publish(data, timeout=0))
        self.sent += ok
        return ok

    def tick(self, t: float, q, final: bool = False, status: dict | None = None) -> bool:
        """This tick's angles, sent when `every` s have passed since the last message, or when final."""
        now = time.monotonic()
        if final or now - self.last >= self.every:
            self.send(t, q, status)
            self.last = now
            return True
        return False


def get(cfg: dict, joints: list[str], log=print) -> View | None:
    """The process's View for cfg {"robot", "ns", "topic"} (one publisher per topic: kept across the commands of a run), or
    None when fastmq is missing or the topic is taken."""
    key = (cfg["robot"], cfg.get("topic") or cfg.get("ns") or "")
    v = _views.get(key)
    if v is not None and v.joints == list(joints):
        return v
    try:
        v = View(cfg["robot"], joints, cfg.get("ns"), float(cfg.get("every", EVERY)), name=cfg.get("topic"))
    except ImportError:
        log("[studio] no live view: fastmq is not installed (pip install 'dryrun[studio]')")
        v = None
    except RuntimeError as e:  # fastmq: another live process writes this topic
        log(f"[studio] no live view of '{cfg['robot']}': {e}")
        v = None
    _views[key] = v
    return v


class Watch:
    """What sequence.run calls each tick: angles to the view, and the pace when live."""

    def __init__(self, cfg: dict, joints: list[str], dt: float, log=print, command: str = "", on: str = "mujoco"):
        self.view = get(cfg, joints, log)
        self.status = {"source": "dryrun", "id": command, "op": "on the robot" if on == "hardware" else f"on {on}",
                       "state": "approach", "message": ""}
        self.shift = np.broadcast_to(np.asarray(cfg.get("shift", 0.0), float), (len(joints),))
        self.dt, self.speed = float(dt), float(cfg.get("live") or 0.0)
        self.wall0 = None
        self.k_sent = None

    def angles(self, st: dict) -> np.ndarray:
        if "q_sim" in st:
            return np.asarray(st["q_sim"], float)
        return np.asarray(st["q"], float) + self.shift

    def __call__(self, k: int, st: dict) -> None:
        if self.speed > 0:  # the k-th tick is due k dt / speed after the first
            now = time.monotonic()
            if self.wall0 is None:
                self.wall0 = now - k * self.dt / self.speed
            wait = self.wall0 + k * self.dt / self.speed - now
            if wait > 0:
                time.sleep(wait)
        if self.view is not None and self.view.tick(k * self.dt, self.angles(st), status=self.status):
            self.k_sent = k

    def phase(self, phase: str) -> None:
        self.status["state"] = phase

    def trip(self, text: str, enforced: bool) -> None:
        """The monitor's first trip: the run stops (on the robot) or would stop (in a simulator)."""
        if not self.status["message"]:
            self.status["message"] = text if enforced else f"would stop: {text}"
        if enforced:
            self.status["state"] = "error"

    def close(self, k: int, st: dict | None, abort: str | None = None) -> None:
        """The run's last state, and its end (done, or error when it was stopped), sent always."""
        if abort and self.status["state"] != "error":
            self.status["state"] = "error"
            self.status["message"] = self.status["message"] or f"stopped: {abort}"
        elif not abort:
            self.status["state"] = "done"
        if self.view is not None and st is not None:
            self.view.tick(k * self.dt, self.angles(st), final=True, status=self.status)
