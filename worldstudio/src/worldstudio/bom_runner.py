"""Moving a CAD model's joints in one of robotnode's simulator runners (MuJoCo, Steel or Isaac), not the studio's in-process MuJoCo.

    simulate_runner(urdf, targets, seconds, kind)  -> the same answer as bom_sim.simulate (joints reached, torque, samples)

The URDF built from the assembly (bom_urdf.py) gets a robotnode config of its own beside it (sim_<kind>.yaml): its driven joints
(a follower, <mimic>, is left to the runner), the runner's implicit drives with bom_sim's gains (the full effort at about 6 degrees
or 2 mm off, kd = 0.06 kp) and the joints' effort limits. It runs in a process of its own, in the runner's Python (Isaac: Isaac
Sim's, ~/.venv-isaac or ISAAC_PY): `python -m worldstudio.bom_runner CONFIG KIND TARGETS_JSON SECONDS` prints one RESULT line.

Not as bom_sim does: the pairs of links touching as built are not excluded in Steel and Isaac, so the runners' own collisions
between links stay off (runner.collision.simulator: false): a self-collision is not reported there.
"""

from __future__ import annotations

import json
import math
import os
import re
import signal
import subprocess
import sys
import threading
import time
import xml.etree.ElementTree as ET
from pathlib import Path

KINDS = ("mujoco", "steel", "isaac")
FULL_EFFORT_AT = {"revolute": math.radians(6.0), "prismatic": 0.002}
DAMPING_RATIO = 0.06


def urdf_joints(urdf: Path) -> tuple[dict, str, float]:
    """({joint: {type, effort, mimic}}, the last link (the tip), the moving mass: every link but the root) of a URDF."""
    root = ET.parse(urdf).getroot()
    info, children = {}, []
    for j in root.findall("joint"):
        if j.get("type") in ("revolute", "continuous", "prismatic"):
            lim, mi = j.find("limit"), j.find("mimic")
            info[j.get("name")] = {"type": "prismatic" if j.get("type") == "prismatic" else "revolute",
                                   "effort": float(lim.get("effort", 10)) if lim is not None else 10.0,
                                   "mimic": mi.get("joint") if mi is not None else None}
            children.append(j.find("child").get("link"))
    kids = {j.find("child").get("link") for j in root.findall("joint")}
    base = [ln for ln in root.findall("link") if ln.get("name") not in kids]   # the root: fixed to the world, not moving
    mass = sum(float(m.get("value", 0)) for ln in root.findall("link") if ln not in base for m in ln.findall("inertial/mass"))
    return info, (children[-1] if children else root.find("link").get("name")), mass


def write_config(urdf: Path, kind: str) -> Path:
    import yaml

    info, tip, _ = urdf_joints(urdf)
    driven = [n for n, x in info.items() if not x["mimic"]]
    if not driven:
        raise ValueError("the model has no driven joint")
    kp = [round(info[n]["effort"] / FULL_EFFORT_AT[info[n]["type"]], 4) for n in driven]
    kd = [round(k * DAMPING_RATIO, 5) for k in kp]
    tag = re.sub(r"[^a-z0-9]", "", urdf.stem.lower())[:20] or "cad"
    cfg = {"robot": {"name": f"{tag}_{kind}", "urdf": urdf.name, "joints": driven, "tip": tip, "initial": [0.0] * len(driven)},
           "link": {k: f"cad_{tag}_{kind}_{k}" for k in ("state", "command", "status", "target", "joint_target")},
           "runner": {"kind": kind, "dt": 0.002, "speed": 1.0, "publish_every": 2,
                      "actuator": {"kind": "implicit", "kp": kp, "kd": kd, "effort_limit": [info[n]["effort"] for n in driven]},
                      "command_timeout": 0.2, "collision": {"simulator": False, "check": "none", "margin": 0.001, "on_hit": "hold"}},
           "controller": {"kind": "task", "path": "joint", "rate": 250, "kp": kp, "kd": kd}}
    out = urdf.parent / f"sim_{kind}.yaml"
    out.write_text("# written by worldstudio.bom_runner: the CAD model in robotnode's runner (rewritten on each run)\n"
                   + yaml.safe_dump(cfg, sort_keys=False, default_flow_style=None, width=120))
    return out


def _python(kind: str) -> str:
    from worldstudio.nodes import node_python

    py = node_python("isaac" if kind == "isaac" else "sim")
    if not py:
        raise RuntimeError("no Isaac Sim Python here (~/.venv-isaac, or set ISAAC_PY)")
    return py


def _kill(p: subprocess.Popen) -> None:
    """The process and those it started (its session): one left holding the output pipe would keep the reader waiting."""
    try:
        os.killpg(p.pid, signal.SIGKILL)
    except (ProcessLookupError, PermissionError):
        p.kill()


def simulate_runner(urdf: Path, targets: dict, seconds: float = 2.0, kind: str = "steel", log=lambda s: None, timeout: float = 900.0) -> dict:
    if kind not in KINDS:
        raise ValueError(f"simulator: {' | '.join(KINDS)}")
    from worldstudio.nodes import environment

    t0 = time.time()
    cfg = write_config(Path(urdf), kind)
    env = environment()
    env["PYTHONPATH"] = os.pathsep.join([str(Path(__file__).resolve().parents[1]), env.get("PYTHONPATH", "")])
    if kind == "isaac":
        env.setdefault("OMNI_KIT_ACCEPT_EULA", "YES")
    if kind == "steel":
        from robotnode.gpu import driver_env

        env = driver_env(env)
    p = subprocess.Popen([_python(kind), "-m", "worldstudio.bom_runner", str(cfg), kind, json.dumps(targets), str(seconds)],
                         stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True, env=env, cwd=str(Path(urdf).parent),
                         start_new_session=True)
    res, tail = None, []
    late = threading.Event()

    def give_up():   # (a timer, not a check at each line: a simulator that hangs prints none)
        late.set()
        _kill(p)

    timer = threading.Timer(timeout, give_up)
    timer.daemon = True
    timer.start()
    try:
        for line in p.stdout:
            if line.startswith("RESULT "):
                res = json.loads(line[7:])
                continue
            tail = (tail + [line.rstrip()])[-30:]
            log(line.rstrip())
        p.wait()   # (still under the timer)
    finally:
        timer.cancel()
        if p.poll() is None:
            _kill(p)
            p.wait(timeout=30)
        p.stdout.close()
    if res is None and late.is_set():
        raise TimeoutError(f"{kind} took over {timeout:.0f} s: stopped" + "".join(f" | {t}" for t in tail[-3:] if t))
    if res is None:
        raise RuntimeError(f"{kind} gave no result (exit {p.returncode}): " + " | ".join(t for t in tail[-6:] if t))
    res["took_s"] = round(time.time() - t0, 2)
    res["config"] = str(cfg)
    return res


def _child(cfg_path: str, kind: str, targets: dict, seconds: float) -> dict:
    """In the runner's Python: the robot made, driven to the targets for `seconds`, sampled."""
    import numpy as np

    from robotnode.config import load
    from robotnode.runner import make_robot

    cfg = load(cfg_path)
    urdf = Path(cfg.robot.urdf) if Path(cfg.robot.urdf).is_absolute() else Path(cfg_path).parent / cfg.robot.urdf
    info, _, mass = urdf_joints(urdf)
    names = list(cfg.robot.joints)
    unit = np.array([math.pi / 180 if info[n]["type"] == "revolute" else 1e-3 for n in names])
    eff = np.array([info[n]["effort"] for n in names])
    kp = np.array([e / FULL_EFFORT_AT[info[n]["type"]] for n, e in zip(names, eff)])
    kd = kp * DAMPING_RATIO
    tl = time.time()
    r = make_robot(cfg, log=lambda s: print(s, flush=True))
    load_s = time.time() - tl
    _, q0, _, _ = r.state()
    q0 = np.asarray(q0, float)
    target = q0 + np.array([float(targets.get(n, 0.0)) for n in names]) * unit
    z = np.zeros(len(names))
    dt = float(cfg.runner.dt)
    steps, every = int(seconds / dt), max(1, round(0.04 / dt))
    samples, peak = [], np.zeros(len(names))
    torque = (lambda: np.abs(np.asarray(r.motor_torque(), float))) if hasattr(r, "motor_torque") else None
    tw = time.time()
    for k in range(steps):
        r.apply(target, z, z, kp, kd)
        r.step()
        if torque is not None:
            try:
                peak = np.maximum(peak, torque())
            except Exception:  # noqa: BLE001  (a runner without it: no torque in the answer)
                torque = None
        if k % every == 0 or k == steps - 1:
            _, q, _, _ = r.state()
            samples.append([round(k * dt, 3)] + [round(float(v), 3) for v in (np.asarray(q, float) - q0) / unit])
    wall = time.time() - tw
    _, q, _, _ = r.state()
    q = (np.asarray(q, float) - q0) / unit
    hold = torque() if torque is not None else None
    out = []
    for i, n in enumerate(names):
        tgt = float(targets.get(n, 0.0))
        out.append({"name": n, "type": info[n]["type"], "target": tgt, "reached": round(float(q[i]), 3), "error": round(float(q[i]) - tgt, 3),
                    "holding_torque": None if hold is None else round(float(hold[i]), 3),
                    "peak_torque": None if torque is None else round(float(peak[i]), 3), "effort": float(eff[i]),
                    "saturated": bool(hold is not None and hold[i] >= eff[i] * 0.98),
                    "limit_while_moving": bool(torque is not None and peak[i] >= eff[i] * 0.98), "follows": None})
    for n, x in info.items():   # the followers: not driven here, not read either
        if x["mimic"]:
            out.append({"name": n, "type": x["type"], "target": None, "reached": None, "error": None, "holding_torque": None,
                        "peak_torque": None, "effort": x["effort"], "saturated": False, "limit_while_moving": False, "follows": x["mimic"]})
    try:
        r.close()
    except Exception:  # noqa: BLE001
        pass
    label = {"mujoco": "MuJoCo (robotnode runner)", "steel": "Steel (robotnode runner)", "isaac": "Isaac Sim (robotnode runner)"}[kind]
    return {"joints": out, "names": names, "samples": samples, "contacts": [], "excluded_as_built": [], "mass_kg": round(mass, 4),
            "seconds": seconds, "real_time": round(seconds / max(wall, 1e-6), 2), "load_s": round(load_s, 1), "simulator": label,
            "self_collision_checked": False}


if __name__ == "__main__":
    a = sys.argv[1:]
    print("RESULT " + json.dumps(_child(a[0], a[1], json.loads(a[2]), float(a[3]))), flush=True)
    sys.stdout.flush()
    os._exit(0)   # (Isaac's app can hang on its way out)
