"""Moving the joints in a simulator: the URDF built from an assembly's joints (bom_urdf.py) driven to joint targets, under gravity.

    simulate(urdf, targets={"j2": 30.0}, seconds=2.0)   -> {joints: [{name, target, reached, error, peak_torque, effort, saturated}],
                                                            contacts, samples: [[t, q...]], mass_kg, seconds, real_time}

MuJoCo, in the studio's process (it is in the studio's Python): the pairs of links touching as built excluded (collision pieces made
overlapping at a joint, or a folded arm's convex pieces), the drives implicit (position actuators, the implicit-fast integrator), their
gains from each joint's effort limit: the full effort at about 6 degrees (or 2 mm) off, damped; the torque capped at the effort, so a
joint that cannot hold its load sags and says so. A follower (<mimic>) is coupled to its leader. Targets are in the page's units
(degrees, mm), the joints' own as built at 0.
"""

from __future__ import annotations

import math
import time
import xml.etree.ElementTree as ET
from pathlib import Path

import numpy as np

FULL_EFFORT_AT = {"revolute": math.radians(6.0), "prismatic": 0.002}   # the error (rad, m) at which a drive gives its full effort
DAMPING_RATIO = 0.06                                                   # kd = kp x this (s)


def simulate(urdf: Path, targets: dict, seconds: float = 2.0, dt: float = 0.002, samples_hz: float = 25.0) -> dict:
    import mujoco

    t0 = time.time()
    root = ET.parse(urdf).getroot()
    info = {}
    for j in root.findall("joint"):
        if j.get("type") in ("revolute", "continuous", "prismatic"):
            lim = j.find("limit")
            mi = j.find("mimic")
            info[j.get("name")] = {"type": "prismatic" if j.get("type") == "prismatic" else "revolute",
                                   "effort": float(lim.get("effort", 10)) if lim is not None else 10.0,
                                   "mimic": (mi.get("joint"), float(mi.get("multiplier", 1)), float(mi.get("offset", 0))) if mi is not None else None}
    spec = mujoco.MjSpec.from_file(str(urdf))
    m = spec.compile()
    d = mujoco.MjData(m)
    mujoco.mj_forward(m, d)
    pairs = sorted({tuple(sorted((m.body(m.geom_bodyid[c.geom1]).name, m.body(m.geom_bodyid[c.geom2]).name))) for c in d.contact[:d.ncon]})
    for a, b in pairs:   # touching as built: not a collision (the world-link pair too: MuJoCo does not filter a child of the world)
        e = spec.add_exclude()
        e.bodyname1, e.bodyname2 = a, b
    driven = [n for n, x in info.items() if not x["mimic"]]
    for n in driven:
        x = info[n]
        kp = x["effort"] / FULL_EFFORT_AT[x["type"]]
        a = spec.add_actuator()
        a.name, a.target, a.trntype = f"drive_{n}", n, mujoco.mjtTrn.mjTRN_JOINT
        a.gaintype, a.biastype = mujoco.mjtGain.mjGAIN_FIXED, mujoco.mjtBias.mjBIAS_AFFINE
        a.gainprm[0] = kp
        a.biasprm[0], a.biasprm[1], a.biasprm[2] = 0.0, -kp, -kp * DAMPING_RATIO
        a.forcelimited = True
        a.forcerange[0], a.forcerange[1] = -x["effort"], x["effort"]
    for n, x in info.items():   # followers: an equality on the joints (q = multiplier x q_leader + offset)
        if x["mimic"] and x["mimic"][0] in info:
            eq = spec.add_equality()
            eq.type = mujoco.mjtEq.mjEQ_JOINT
            eq.name1, eq.name2 = n, x["mimic"][0]
            eq.data[0], eq.data[1] = x["mimic"][2], x["mimic"][1]
    spec.option.integrator = mujoco.mjtIntegrator.mjINT_IMPLICITFAST
    spec.option.timestep = dt
    m = spec.compile()
    d = mujoco.MjData(m)
    jid = {n: mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_JOINT, n) for n in info}
    qadr = {n: int(m.jnt_qposadr[i]) for n, i in jid.items()}
    aid = {n: mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_ACTUATOR, f"drive_{n}") for n in driven}
    unit = {n: (math.pi / 180 if info[n]["type"] == "revolute" else 1e-3) for n in info}
    for n in driven:
        d.ctrl[aid[n]] = float(targets.get(n, 0.0)) * unit[n]
    names = list(info)
    peak = {n: 0.0 for n in names}
    samples, every, steps = [], max(1, round(1.0 / samples_hz / dt)), int(seconds / dt)
    tw = time.time()
    for k in range(steps):
        mujoco.mj_step(m, d)
        for n in driven:
            peak[n] = max(peak[n], abs(float(d.actuator_force[aid[n]])))
        if k % every == 0 or k == steps - 1:
            samples.append([round(float(d.time), 3)] + [round(float(d.qpos[qadr[n]]) / unit[n], 3) for n in names])
    wall = time.time() - tw
    out = []
    for n in names:
        q = float(d.qpos[qadr[n]]) / unit[n]
        tgt = float(targets.get(n, 0.0)) if n in driven else None
        x = info[n]
        hold = abs(float(d.actuator_force[aid[n]])) if n in driven else None
        out.append({"name": n, "type": x["type"], "target": tgt, "reached": round(q, 3), "error": None if tgt is None else round(q - tgt, 3),
                    "holding_torque": None if hold is None else round(hold, 3), "peak_torque": round(peak[n], 3) if n in driven else None,
                    "effort": x["effort"],
                    "saturated": bool(n in driven and hold >= x["effort"] * 0.98),           # at its limit at the end: cannot hold or reach
                    "limit_while_moving": bool(n in driven and peak[n] >= x["effort"] * 0.98),   # (a quick move: the drive at its limit a while)
                    "follows": x["mimic"][0] if x["mimic"] else None})
    mujoco.mj_forward(m, d)
    contacts = sorted({tuple(sorted((m.body(m.geom_bodyid[c.geom1]).name, m.body(m.geom_bodyid[c.geom2]).name))) for c in d.contact[:d.ncon]})
    return {"joints": out, "names": names, "samples": samples, "contacts": [list(c) for c in contacts],
            "excluded_as_built": [list(p) for p in pairs], "mass_kg": round(float(m.body_mass.sum()), 4),
            "seconds": seconds, "real_time": round(seconds / max(wall, 1e-6), 1), "took_s": round(time.time() - t0, 2), "simulator": f"MuJoCo {mujoco.__version__}"}
