"""A dry-run played back in the studio's 3D view: a robot program (studio/robot_link.py) that streams an exported run
(`dryrun export FOLDER`: NAME.json, .csv or .npz) to a robot element with `control: external`.

    ~/.venv-studio/bin/python -m studio.dryrun.player PROJECT --robot ID runs/sim/export/chirp.json [--loop]

The simulator sends the robot's state after every scan; the player answers with the recorded angles at that
simulated time (from the time the first state came), so the playback pauses with the simulation and keeps its pace.
It is a project entry like any external robot program, so the web app needs no change:

    controllers:
      - use: dryrun_player
        type: external
        args: [python, -m, studio.dryrun.player, ., --robot, anymal, runs/sim/export/chirp.json, --loop]

Joints of the robot that the run does not have keep their angle; joints are matched by name (--prefix adds one to
the run's names, for a robot element whose joints are prefixed).
"""

from __future__ import annotations

import argparse
import sys
import time
from pathlib import Path

import numpy as np


class Player:
    def __init__(self, robot: str, traj: dict, loop: bool = False, speed: float = 1.0, phases: str = "all",
                 prefix: str = "", link=None, verbose: bool = True):
        if link is None:
            from studio import robot_link as link
        self.name, self.loop, self.speed, self.verbose = robot, loop, speed, verbose
        t, q = np.asarray(traj["time"], float), np.asarray(traj["q"], float)
        if phases == "record" and len(traj.get("phase", [])):
            keep = np.asarray(traj["phase"]) == 4
            t, q = t[keep], q[keep]
        self.t, self.q = t - t[0], q
        self.dq = np.gradient(q, self.t, axis=0) if len(t) > 1 else np.zeros_like(q)
        self.joints = [prefix + j for j in traj["joints"]]
        self.state_r = link.Reader(link.topic(robot, "state"))
        self.cmd_w = link.Writer(link.topic(robot, "command"))
        self.t0 = None
        self.t_last = None

    def sample(self, s: float) -> tuple[np.ndarray, np.ndarray]:
        """The angles and speeds s seconds into the playback (looped or held at the end)."""
        T = self.t[-1]
        if self.loop and T > 0:
            s = s % T
        s = min(max(s, 0.0), T)
        q = np.array([np.interp(s, self.t, self.q[:, j]) for j in range(self.q.shape[1])])
        dq = np.array([np.interp(s, self.t, self.dq[:, j]) for j in range(self.q.shape[1])]) if s < T else 0 * q
        return q, dq

    def tick(self, timeout: float = 0.05) -> bool:
        st = self.state_r.latest(timeout)
        if st is None:
            return False
        t = float(st["t"])
        if self.t0 is None or (self.t_last is not None and t < self.t_last - 1e-6):  # first state, or a restart
            self.t0 = t
            if self.verbose:
                print(f"[{self.name}] playing {self.t[-1]:.2f} s of {len(self.joints)} joints from t = {t:.2f} s",
                      flush=True)
        self.t_last = t
        q, dq = self.sample((t - self.t0) * self.speed)
        self.cmd_w.send({"t": t, "q": dict(zip(self.joints, q.tolist())), "dq": dict(zip(self.joints, dq.tolist())),
                         "grip": False, "ack": t})
        return True

    def run(self) -> None:
        while True:
            if not self.tick():
                time.sleep(0.001)

    def close(self) -> None:
        for ch in (self.state_r, self.cmd_w):
            ch.close()


def main(argv=None) -> int:
    from dryrun.analysis.export import load_trajectory

    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("project", help="the project (folder or project.yaml); only to say which studio it is for")
    ap.add_argument("--robot", required=True, help="the robot element's id (control: external)")
    ap.add_argument("trajectory", help="an exported run: NAME.json, .csv or .npz (dryrun export)")
    ap.add_argument("--loop", action="store_true", help="start again at the end")
    ap.add_argument("--speed", type=float, default=1.0, help="playback speed (default 1)")
    ap.add_argument("--phases", choices=["all", "record"], default="all", help="the whole run, or the command alone")
    ap.add_argument("--prefix", default="", help="added to the run's joint names")
    ap.add_argument("--quiet", action="store_true")
    a = ap.parse_args(argv)
    p = Player(a.robot, load_trajectory(Path(a.trajectory).expanduser()), a.loop, a.speed, a.phases, a.prefix,
               verbose=not a.quiet)
    try:
        p.run()
    except KeyboardInterrupt:
        pass
    finally:
        p.close()
    return 0


if __name__ == "__main__":
    sys.exit(main())
