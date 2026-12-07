"""Step 6 in MuJoCo: run one command on the robot alone, hung by a fixed base, and record what a real test would.
Runs inside the MuJoCo worker (mujoco and numpy only); the studio sends the arrays (studio/dryrun/run.py).

    {"op": "dryrun", "model": {...}, "actuator": {...}, "start": q (recorded frame), "targets": (steps, joints)}

model: urdf (prepared: absolute paths), joints (names, the order of every array), dt, gravity, base_height, ground,
       integrator, armature / damping / friction (per joint; MuJoCo's dof_armature, dof_damping, dof_frictionloss)
actuator: kind, kp, kd, effort_limit, saturation, velocity_limit, delay_steps, encoder_bias, bias_convention
          pd_dc_motor: studio/dryrun/actuator.py, the torque goes into qfrc_applied; implicit: a position actuator
          per joint (kp, kv = kd, force range +-effort), its force recorded as tau

Recording follows PACE's data_collection.py: sample k is the state before step k, when target k is sent. Arrays:
q (the angle the encoder records), q_sim (the simulated angle, for limits and collisions), dq, tau_pd, tau_clip, tau
(the torque the joint got), friction and limit (the constraint torques of Coulomb friction and of the joint stops in
this step), contact (the largest self-contact normal force, N), dq_next (the speed after the step). Contacts: the
robot's own bodies touching, per pair: first step, steps, largest force.

Self-collisions: MuJoCo's filter (a body never touches its parent) and, besides it, every pair of bodies that already
touch in the start pose is excluded (URDF collision shapes often overlap at the joints); both lists are returned.
"""

from __future__ import annotations

import json
import time
from pathlib import Path

import mujoco
import numpy as np

from studio.dryrun.actuator import DCMotorPD, frames

_CACHE: dict[str, tuple] = {}
INTEGRATORS = {"Euler": mujoco.mjtIntegrator.mjINT_EULER, "implicitfast": mujoco.mjtIntegrator.mjINT_IMPLICITFAST,
               "implicit": mujoco.mjtIntegrator.mjINT_IMPLICIT, "RK4": mujoco.mjtIntegrator.mjINT_RK4}


def _robot_contacts(m, d, ground: int) -> list[tuple[int, int, float, int]]:
    """(body, body, depth, contact index) of the robot's own bodies touching (dist < 0)."""
    out = []
    for i in range(d.ncon):
        c = d.contact[i]
        if c.dist >= 0 or c.exclude:
            continue
        if ground >= 0 and ground in (c.geom1, c.geom2):
            continue
        a, b = int(m.geom_bodyid[c.geom1]), int(m.geom_bodyid[c.geom2])
        out.append((min(a, b), max(a, b), float(-c.dist), i))
    return out


def compile_model(cfg: dict):
    """(model, joint qpos addresses, dof addresses, info); cached by the settings."""
    key = json.dumps(cfg, sort_keys=True, default=str)
    if key in _CACHE:
        return _CACHE[key]
    from studio.workers.mujoco_worker import load_robot

    def make(exclude):
        world = mujoco.MjSpec()
        world.modelname = "dryrun"
        world.compiler.fusestatic = False  # every link stays a body: no mass merged into the world
        world.option.timestep = float(cfg["dt"])
        world.option.gravity = cfg.get("gravity", [0, 0, -9.81])
        world.option.integrator = INTEGRATORS[cfg.get("integrator", "Euler")]
        spec, source_mass, warnings = load_robot(Path(cfg["urdf"]), "fixed")
        frame = world.worldbody.add_frame(pos=[0, 0, float(cfg.get("base_height", 1.0))])
        world.attach(spec, prefix="robot/", frame=frame)
        if cfg.get("ground"):
            world.worldbody.add_geom(name="ground", type=mujoco.mjtGeom.mjGEOM_PLANE, size=[0, 0, 0.05])
        for a, b in exclude:
            world.add_exclude(bodyname1=a, bodyname2=b)
        if cfg.get("implicit"):  # Isaac Lab's ImplicitActuator here: a position actuator per joint, the PD inside
            for name, kp, kd, eff in zip(cfg["joints"], *cfg["implicit"]):  # the step (implicit in kv with implicitfast)
                world.add_actuator(name=f"drive/{name}", target=f"robot/{name}", trntype=mujoco.mjtTrn.mjTRN_JOINT,
                                   gaintype=mujoco.mjtGain.mjGAIN_FIXED, gainprm=[kp] + [0] * 9,
                                   biastype=mujoco.mjtBias.mjBIAS_AFFINE, biasprm=[0, -kp, -kd] + [0] * 7,
                                   forcelimited=1, forcerange=[-eff, eff])
        return world.compile(), source_mass, warnings

    m, source_mass, warnings = make([])
    qadr, dadr, rng, limited = [], [], [], []
    for name in cfg["joints"]:
        jid = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_JOINT, f"robot/{name}")
        if jid < 0:
            raise KeyError(f"the compiled model has no joint '{name}'")
        if int(m.jnt_type[jid]) not in (int(mujoco.mjtJoint.mjJNT_HINGE), int(mujoco.mjtJoint.mjJNT_SLIDE)):
            raise ValueError(f"joint '{name}' is not a hinge or slide")
        qadr.append(int(m.jnt_qposadr[jid]))
        dadr.append(int(m.jnt_dofadr[jid]))
        rng.append(m.jnt_range[jid].tolist() if m.jnt_limited[jid] else [-np.inf, np.inf])
        limited.append(bool(m.jnt_limited[jid]))
    # pairs touching in the start pose: excluded, like the studio's collision checks allow them
    d = mujoco.MjData(m)
    d.qpos[qadr] = np.asarray(cfg["start_sim"], float)
    mujoco.mj_forward(m, d)
    ground = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_GEOM, "ground") if cfg.get("ground") else -1
    start_pairs = sorted({(m.body(a).name, m.body(b).name, depth) for a, b, depth, _ in _robot_contacts(m, d, ground)})
    if start_pairs:
        m, _, _ = make([(a, b) for a, b, _ in start_pairs])
    parent_pairs = sorted({(m.body(b).name.split("/", 1)[-1], m.body(int(m.body_parentid[b])).name.split("/", 1)[-1])
                           for b in range(2, m.nbody) if m.body_parentid[b] > 0})
    # the robot's own collision geoms
    ngeom = sum(1 for g in range(m.ngeom) if (m.geom_contype[g] or m.geom_conaffinity[g]) and g != ground)
    info = {"mujoco": mujoco.__version__, "mass": float(m.body_subtreemass[0]), "source_mass": float(source_mass),
            "warnings": warnings, "range": rng, "limited": limited, "collision_geoms": ngeom,
            "start_pairs": [[a.split("/", 1)[-1], b.split("/", 1)[-1], dep] for a, b, dep in start_pairs],
            "parent_filtered": len(parent_pairs), "integrator": cfg.get("integrator", "Euler"),
            "timestep": float(m.opt.timestep), "gravity": m.opt.gravity.tolist(),
            "body_names": [m.body(b).name.split("/", 1)[-1] for b in range(m.nbody)],
            "default_armature": m.dof_armature[dadr].tolist(), "default_damping": m.dof_damping[dadr].tolist(),
            "default_frictionloss": m.dof_frictionloss[dadr].tolist()}
    _CACHE.clear()  # one dry-run model at a time
    _CACHE[key] = (m, np.array(qadr), np.array(dadr), info, ground)
    return _CACHE[key]


def run(msg: dict) -> dict:
    model, act = msg["model"], msg["actuator"]
    targets = np.asarray(msg["targets"], float)
    nj = len(model["joints"])
    enc_offset, shift = frames(act["encoder_bias"], act["bias_convention"])
    start_sim = np.asarray(msg["start"], float) + shift
    implicit = act.get("kind") == "implicit"
    cfg = {**model, "start_sim": start_sim.round(9).tolist()}
    if implicit:
        cfg["implicit"] = [np.broadcast_to(np.asarray(act[k], float), (nj,)).tolist() for k in ("kp", "kd", "effort_limit")]
    m, qadr, dadr, info, ground = compile_model(cfg)
    act_ids = [mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_ACTUATOR, f"drive/{n}") for n in model["joints"]] if implicit else []
    m.dof_armature[dadr] = model["armature"]
    m.dof_damping[dadr] = model["damping"]
    m.dof_frictionloss[dadr] = model["friction"]
    d = mujoco.MjData(m)
    d.qpos[qadr] = start_sim
    mujoco.mj_forward(m, d)
    motor = DCMotorPD(act["kp"], act["kd"], act["effort_limit"], act["saturation"], act["velocity_limit"],
                      act["delay_steps"], enc_offset)
    n = len(targets)
    rec = {k: np.zeros((n, nj)) for k in ("q_sim", "dq", "tau_pd", "tau_clip", "tau", "friction", "limit", "dq_next")}
    rec["contact"] = np.zeros(n)
    pairs: dict[tuple[int, int], dict] = {}
    dof_index = {int(a): i for i, a in enumerate(dadr)}
    friction_t = int(mujoco.mjtConstraint.mjCNSTR_FRICTION_DOF)
    limit_t = int(mujoco.mjtConstraint.mjCNSTR_LIMIT_JOINT)
    f6 = np.zeros(6)
    blew_up = None
    t0 = time.perf_counter()
    for k in range(n):
        q, dq = d.qpos[qadr].copy(), d.qvel[dadr].copy()
        rec["q_sim"][k], rec["dq"][k] = q, dq
        tau_pd, tau_clip, tau = motor(targets[k], q, dq)
        d.qfrc_applied[:] = 0
        if implicit:  # the drive's target in the simulated frame; its torque is what the actuator gave in the step
            d.ctrl[act_ids] = targets[k] - enc_offset
        else:
            d.qfrc_applied[dadr] = tau
        mujoco.mj_step(m, d)
        if implicit:
            tau_clip = tau = d.actuator_force[act_ids].copy()
        rec["tau_pd"][k], rec["tau_clip"][k], rec["tau"][k] = tau_pd, tau_clip, tau
        rec["dq_next"][k] = d.qvel[dadr]
        # constraint torques of this step (the efc_* arrays are the step's): Coulomb friction, joint stops
        for r in range(d.nefc):
            typ, ident = int(d.efc_type[r]), int(d.efc_id[r])
            if typ == friction_t and ident in dof_index:
                rec["friction"][k, dof_index[ident]] += d.efc_force[r]
            elif typ == limit_t:
                i = dof_index.get(int(m.jnt_dofadr[ident]))
                if i is not None:
                    # the stop pushes back into the range: the side from the joint's position in the range
                    lo, hi = m.jnt_range[ident]
                    sign = 1.0 if q[i] - lo < hi - q[i] else -1.0
                    rec["limit"][k, i] += sign * d.efc_force[r]
        for a, b, depth, i in _robot_contacts(m, d, ground):
            mujoco.mj_contactForce(m, d, i, f6)
            p = pairs.setdefault((a, b), {"first": k, "steps": 0, "force": 0.0, "depth": 0.0})
            p["steps"] += 1
            p["force"] = max(p["force"], float(f6[0]))
            p["depth"] = max(p["depth"], depth)
            rec["contact"][k] = max(rec["contact"][k], float(f6[0]))
        if not np.all(np.isfinite(d.qpos)) or d.warning[mujoco.mjtWarning.mjWARN_BADQACC].number:
            blew_up = k
            for v in rec.values():
                v[k + 1:] = np.nan
            break
    wall = time.perf_counter() - t0
    out = {k: v for k, v in rec.items()}
    out["q"] = rec["q_sim"] - shift
    out["shift"] = shift
    out["contacts"] = [{"bodies": [m.body(a).name.split("/", 1)[-1], m.body(b).name.split("/", 1)[-1]], **p}
                       for (a, b), p in sorted(pairs.items(), key=lambda x: -x[1]["force"])]
    out["blew_up"] = blew_up
    out["info"] = {**info, "wall_s": wall, "steps": n}
    return out
