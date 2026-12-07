"""Step 6 in MuJoCo: run one command on the robot alone, hung by a fixed base, and record what a real test would.
Needs mujoco (and trimesh, Pillow, pycollada to convert meshes: dryrun/urdf/mujoco.py). In robot_studio it runs
inside the MuJoCo worker; standalone, in the `dryrun run --on mujoco` process.

    {"op": "dryrun", "model": {...}, "actuator": {...}, "plan": {...}}    (the plan: dryrun/src/dryrun/sequence.py)

model: urdf (prepared: absolute paths), joints (names, the order of every array), dt, gravity, base_height, ground,
       integrator, armature / damping / friction (per joint; MuJoCo's dof_armature, dof_damping, dof_frictionloss)
actuator: kind, kp, kd, effort_limit, saturation, velocity_limit, delay_steps, encoder_bias, bias_convention
          pd_dc_motor: dryrun/src/dryrun/actuator.py, the torque goes into qfrc_applied; implicit: a position actuator
          per joint (kp, kv = kd, force range +-effort), its force recorded as tau

The run loop (dryrun/src/dryrun/sequence.py) drives MujocoBackend: the way to the pose, the hold, the command, the
finish, the safety monitor; it records the command sent each step (target, dq_target, tau_ff, kp, kd, phase).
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

import os

if not os.environ.get("DISPLAY") and not os.environ.get("WAYLAND_DISPLAY"):
    os.environ.setdefault("MUJOCO_GL", "egl")  # drawing offscreen (the GIFs, the report) without a display
import mujoco  # noqa: E402
import numpy as np

from dryrun.actuator import DCMotorPD, frames

_CACHE: dict[str, tuple] = {}
FRICTION = int(mujoco.mjtConstraint.mjCNSTR_FRICTION_DOF)
LIMIT = int(mujoco.mjtConstraint.mjCNSTR_LIMIT_JOINT)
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
    from dryrun.urdf.mujoco import load_robot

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
    # physics.self_collisions false: no pair of the robot's own bodies collides (the analysis's Pinocchio + Coal
    # check on the URDF's shapes is then the only judge; for meshes MuJoCo collides their convex hulls)
    self_off = not (cfg.get("physics") or {}).get("self_collisions", True)
    every = []
    if self_off:
        bodies = sorted({m.body(int(m.geom_bodyid[g])).name for g in range(m.ngeom)
                         if (m.geom_contype[g] or m.geom_conaffinity[g]) and int(m.geom_bodyid[g]) > 0})
        every = [(a, b) for i, a in enumerate(bodies) for b in bodies[i + 1:]]
        m, _, _ = make(every)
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
        m, _, _ = make(every + [(a, b) for a, b, _ in start_pairs])
    parent_pairs = sorted({(m.body(b).name.split("/", 1)[-1], m.body(int(m.body_parentid[b])).name.split("/", 1)[-1])
                           for b in range(2, m.nbody) if m.body_parentid[b] > 0})
    # the robot's own collision geoms
    ngeom = sum(1 for g in range(m.ngeom) if (m.geom_contype[g] or m.geom_conaffinity[g]) and g != ground)
    info = {"mujoco": mujoco.__version__, "mass": float(m.body_subtreemass[0]), "source_mass": float(source_mass),
            "warnings": warnings, "range": rng, "limited": limited, "collision_geoms": ngeom,
            "start_pairs": [[a.split("/", 1)[-1], b.split("/", 1)[-1], dep] for a, b, dep in start_pairs],
            "parent_filtered": len(parent_pairs), "integrator": cfg.get("integrator", "Euler"),
            "self_collisions": not self_off,
            "timestep": float(m.opt.timestep), "gravity": m.opt.gravity.tolist(),
            "body_names": [m.body(b).name.split("/", 1)[-1] for b in range(m.nbody)],
            "default_armature": m.dof_armature[dadr].tolist(), "default_damping": m.dof_damping[dadr].tolist(),
            "default_frictionloss": m.dof_frictionloss[dadr].tolist()}
    _CACHE.clear()  # one dry-run model at a time
    _CACHE[key] = (m, np.array(qadr), np.array(dadr), info, ground)
    return _CACHE[key]


class MujocoBackend:
    """The robot hung in MuJoCo, one tick a step, for the run loop (dryrun/src/dryrun/sequence.py); also the robot behind
    the hardware emulator (backends/emulator.py)."""

    def __init__(self, model: dict, act: dict, start: np.ndarray):
        self.nj = nj = len(model["joints"])
        self.joints = model["joints"]
        self.enc_offset, self.shift = frames(act["encoder_bias"], act["bias_convention"])
        start_sim = np.asarray(start, float) + self.shift
        self.implicit = act.get("kind") == "implicit"
        cfg = {**model, "start_sim": start_sim.round(9).tolist()}
        if self.implicit:
            cfg["implicit"] = [np.broadcast_to(np.asarray(act[k], float), (nj,)).tolist() for k in ("kp", "kd", "effort_limit")]
        m, self.qadr, self.dadr, self.base_info, self.ground = compile_model(cfg)
        self.m = m
        self.act_ids = [mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_ACTUATOR, f"drive/{n}") for n in model["joints"]] if self.implicit else []
        if self.implicit:
            self.gain0 = m.actuator_gainprm[self.act_ids, 0].copy()
            self.bias0 = m.actuator_biasprm[self.act_ids, :3].copy()
        m.dof_armature[self.dadr] = model["armature"]
        m.dof_damping[self.dadr] = model["damping"]
        m.dof_frictionloss[self.dadr] = model["friction"]
        self.d = mujoco.MjData(m)
        self.d.qpos[self.qadr] = start_sim
        mujoco.mj_forward(m, self.d)
        self.motor = DCMotorPD(act["kp"], act["kd"], act["effort_limit"], act["saturation"], act["velocity_limit"],
                               act["delay_steps"], self.enc_offset)
        self.pairs: dict[tuple[int, int], dict] = {}
        self.dof_index = {int(a): i for i, a in enumerate(self.dadr)}
        self.k = 0
        self.blew_up = None
        self.tau = np.zeros(nj)
        self.f6 = np.zeros(6)
        self.t0 = time.perf_counter()

    def state(self) -> dict:
        q, dq = self.d.qpos[self.qadr].copy(), self.d.qvel[self.dadr].copy()
        return {"q": q - self.shift, "q_enc": q + self.enc_offset, "q_sim": q, "dq": dq, "tau": self.tau.copy()}

    def _set_gains(self, kp, kd) -> None:
        """The implicit drive's gains for this step (the PD inside the step)."""
        m, ids = self.m, self.act_ids
        m.actuator_gainprm[ids, 0] = kp
        m.actuator_biasprm[ids, 1] = -np.asarray(kp)
        m.actuator_biasprm[ids, 2] = -np.asarray(kd)

    def apply(self, c: dict) -> dict:
        m, d, k = self.m, self.d, self.k
        q, dq = d.qpos[self.qadr].copy(), d.qvel[self.dadr].copy()
        tau_pd, tau_clip, tau = self.motor(c["q"], q, dq, c["dq"], c["tau"], c["kp"], c["kd"])
        d.qfrc_applied[:] = 0
        if self.implicit:  # the drive's target in the simulated frame; feed-forward (tau_ff + kd dq*) beside it
            self._set_gains(np.broadcast_to(c["kp"], (self.nj,)), np.broadcast_to(c["kd"], (self.nj,)))
            d.ctrl[self.act_ids] = c["q"] - self.enc_offset
            d.qfrc_applied[self.dadr] = np.asarray(c["tau"]) + np.asarray(c["kd"]) * np.asarray(c["dq"])
        else:
            d.qfrc_applied[self.dadr] = tau
        mujoco.mj_step(m, d)
        if self.implicit:
            tau_clip = tau = d.actuator_force[self.act_ids].copy() + d.qfrc_applied[self.dadr]
        self.tau = np.asarray(tau, float).copy()
        out = {"tau_pd": tau_pd, "tau_clip": tau_clip, "tau": tau, "dq_next": d.qvel[self.dadr].copy(),
               "friction": np.zeros(self.nj), "limit": np.zeros(self.nj), "contact": 0.0}
        # constraint torques of this step (the efc_* arrays are the step's): Coulomb friction, joint stops
        for r in range(d.nefc):
            typ, ident = int(d.efc_type[r]), int(d.efc_id[r])
            if typ == FRICTION and ident in self.dof_index:
                out["friction"][self.dof_index[ident]] += d.efc_force[r]
            elif typ == LIMIT:
                i = self.dof_index.get(int(m.jnt_dofadr[ident]))
                if i is not None:
                    # the stop pushes back into the range: the side from the joint's position in the range
                    lo, hi = m.jnt_range[ident]
                    sign = 1.0 if q[i] - lo < hi - q[i] else -1.0
                    out["limit"][i] += sign * d.efc_force[r]
        for a, b, depth, i in _robot_contacts(m, d, self.ground):
            mujoco.mj_contactForce(m, d, i, self.f6)
            p = self.pairs.setdefault((a, b), {"first": k, "steps": 0, "force": 0.0, "depth": 0.0})
            p["steps"] += 1
            p["force"] = max(p["force"], float(self.f6[0]))
            p["depth"] = max(p["depth"], depth)
            out["contact"] = max(out["contact"], float(self.f6[0]))
        self.k += 1
        if not np.all(np.isfinite(d.qpos)) or d.warning[mujoco.mjtWarning.mjWARN_BADQACC].number:
            self.blew_up = k
            out["stop"] = True
        return out

    def damp(self, kd) -> None:
        """What a stopped robot does: kp = 0, kd; one step (the loop ends after it)."""
        z = np.zeros(self.nj)
        self.apply({"q": self.d.qpos[self.qadr] + self.enc_offset, "dq": z, "tau": z, "kp": z, "kd": kd})

    def close(self) -> dict:
        m = self.m
        return {"shift": self.shift,
                "contacts": [{"bodies": [m.body(a).name.split("/", 1)[-1], m.body(b).name.split("/", 1)[-1]], **p}
                             for (a, b), p in sorted(self.pairs.items(), key=lambda x: -x[1]["force"])],
                "blew_up": self.blew_up,
                "info": {**self.base_info, "wall_s": time.perf_counter() - self.t0, "steps": self.k}}


def run(msg: dict) -> dict:
    """{"op": "dryrun", "model", "actuator", "plan"} (dryrun/src/dryrun/sequence.py): the loop's recording and the
    simulator's own arrays."""
    from dryrun import sequence

    plan = msg["plan"]
    b = MujocoBackend(msg["model"], msg["actuator"], plan["start"])
    out = sequence.run(b, plan, log=lambda *a: None)
    out.update(b.close())
    return out


def render(msg: dict) -> dict:
    """{"op": "dryrun_render", "model": {...} (as for dryrun), "q": (frames, joints) simulated angles, "width", "height",
    "azimuth", "elevation"}: the robot drawn at each row, offscreen (MUJOCO_GL=egl without a display). Returns
    "frames" (frames, height, width, 3) uint8 on a light background, and "camera". The camera looks at the middle of
    the robot's bodies over all the rows, from far enough to keep them all in view."""
    q = np.atleast_2d(np.asarray(msg["q"], float))
    w, h = int(msg.get("width", 480)), int(msg.get("height", 360))
    cfg = {**msg["model"], "start_sim": q[0].round(9).tolist()}
    m, qadr, _, _, ground = compile_model(cfg)
    m.vis.global_.offwidth, m.vis.global_.offheight = max(w, m.vis.global_.offwidth), max(h, m.vis.global_.offheight)
    d = mujoco.MjData(m)
    robot = [b for b in range(1, m.nbody)]
    pts = []
    for row in q[:: max(1, len(q) // 50)]:
        d.qpos[qadr] = row
        mujoco.mj_kinematics(m, d)
        pts.append(d.xpos[robot].copy())
    pts = np.concatenate(pts)
    lo, hi = pts.min(0), pts.max(0)
    cam = mujoco.MjvCamera()
    cam.type = mujoco.mjtCamera.mjCAMERA_FREE
    cam.lookat[:] = (lo + hi) / 2
    cam.distance = float(max(1.2 * np.linalg.norm(hi - lo), 0.5)) * float(msg.get("zoom", 1.0))
    cam.azimuth, cam.elevation = float(msg.get("azimuth", 135.0)), float(msg.get("elevation", -20.0))
    background = np.array(msg.get("background", [246, 246, 244]), np.uint8)
    frames = np.empty((len(q), h, w, 3), np.uint8)
    with mujoco.Renderer(m, h, w) as r:
        for i, row in enumerate(q):
            d.qpos[qadr] = row
            mujoco.mj_forward(m, d)
            r.update_scene(d, cam)
            img = r.render()
            r.enable_segmentation_rendering()
            r.update_scene(d, cam)
            seg = r.render()[..., 0]
            r.disable_segmentation_rendering()
            img = img.copy()
            img[seg < 0] = background
            if ground >= 0:
                img[seg == ground] = (0.85 * background).astype(np.uint8)
            frames[i] = img
    return {"frames": frames, "camera": {"lookat": cam.lookat.tolist(), "distance": cam.distance,
                                         "azimuth": cam.azimuth, "elevation": cam.elevation}}
