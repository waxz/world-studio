"""Step 6 in Isaac Sim (PhysX): run one command on the robot alone, hung by a fixed base, and record what a real test
would. Runs inside the Isaac worker with Isaac Sim started (STUDIO_ISAAC_PHYSX=1); the same message and the same
arrays as studio/workers/dryrun_mujoco.py, so the studio analyses both alike.

The robot: the URDF converted to USD (the worker's converter, NVIDIA's urdf-usd-converter), referenced under
/World/robot, its root fixed to the world (the converter's root joint) base_height above the origin. PhysX settings
as Isaac Lab sets them for an articulation, through the same tensor API (omni.physics.tensors):

  - every revolute joint has a force drive; per joint: armature, joint friction (static = dynamic = friction, and
    the viscous coefficient = damping, PhysX's joint friction model, as PACE writes them through Isaac Lab), the
    joint velocity limit (physics.joint_velocity_limit; default unlimited);
  - actuator "pd_dc_motor" (Isaac Lab's explicit DCMotor / PACE's PaceDCMotor): drive stiffness and damping 0, max
    force unlimited; each step the torque from studio/dryrun/actuator.py goes in as the joint's actuation force;
  - actuator "implicit" (Isaac Lab's ImplicitActuator): drive stiffness kp, damping kd, max force = effort limit; each
    step the target (the encoder bias taken off) goes in as the drive's position target. The torque recorded is
    Isaac Lab's telemetry for it: the PD torque clipped to the effort limit (what the solver applies is not reported);
  - the articulation's solver iterations (physics.position_iterations / velocity_iterations), self-collisions on
    (physics.self_collisions), no sleeping. The pairs of links the studio does not check are filtered (it sends
    them, from Pinocchio: same body, joined by one joint, touching at the start); a link without <inertial> gets 1 g
    (massless in the URDF; PhysX would make its mass from its shapes).

Recorded besides MuJoCo's arrays: joint_force, PhysX's incoming joint force projected on each joint's axis
(get_dof_projected_joint_forces), raw. It is not the torque a sensor at the joint reads (on ANYmal's knees about
2 N m rms where the motor gives 11) and no check uses it. PhysX does not report the torques of joint
friction and of the joint stops apart, so `friction` and `limit` are 0 here and the Pinocchio cross-check's residual
holds them. Contacts: PhysX's contact reports between the robot's own links (impulse / dt).
"""

from __future__ import annotations

import time
from pathlib import Path

import numpy as np

from studio.dryrun.actuator import DCMotorPD, frames

BIG = 1e9


def run(msg: dict, convert, state: dict) -> dict:
    """convert: the worker's URDF -> USD converter. state: the worker's PhysX bookkeeping ({"attached": bool}), so the
    stage it replaces is detached first."""
    import omni.physics.tensors as tensors
    import omni.physx
    import omni.usd
    from pxr import Gf, PhysicsSchemaTools, PhysxSchema, Usd, UsdGeom, UsdPhysics

    model, act, phys = msg["model"], msg["actuator"], msg["model"].get("physics") or {}
    names = model["joints"]
    nj = len(names)
    dt = float(model["dt"])
    targets = np.asarray(msg["targets"], float)
    enc_offset, shift = frames(act["encoder_bias"], act["bias_convention"])
    start_sim = np.asarray(msg["start"], float) + shift
    implicit = act.get("kind") == "implicit"
    entry = convert(Path(model["urdf"]))

    sim = omni.physx.get_physx_simulation_interface()
    physx = omni.physx.get_physx_interface()
    ctx = omni.usd.get_context()
    if state.get("attached"):
        sim.detach_stage()
    ctx.new_stage()
    stage = ctx.get_stage()
    UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.z)
    UsdGeom.SetStageMetersPerUnit(stage, 1.0)
    scene = UsdPhysics.Scene.Define(stage, "/physicsScene")
    g = np.asarray(model.get("gravity", [0, 0, -9.81]), float)
    gn = float(np.linalg.norm(g))
    scene.CreateGravityDirectionAttr(Gf.Vec3f(*(g / gn if gn else np.array([0, 0, -1.0]))))
    scene.CreateGravityMagnitudeAttr(gn)
    px = PhysxSchema.PhysxSceneAPI.Apply(scene.GetPrim())
    px.CreateTimeStepsPerSecondAttr(int(round(1 / dt)))
    px.CreateEnableGPUDynamicsAttr(False)
    px.CreateBroadphaseTypeAttr("MBP")
    root = stage.DefinePrim("/World/robot", "Xform")
    root.GetReferences().AddReference(str(entry))
    UsdGeom.Xformable(root).AddTranslateOp().Set(Gf.Vec3d(0, 0, float(model.get("base_height", 1.0))))
    articulation, bodies = None, {}
    for p in Usd.PrimRange(root):
        if p.HasAPI(UsdPhysics.ArticulationRootAPI):
            articulation = str(p.GetPath())
            a = PhysxSchema.PhysxArticulationAPI.Apply(p)
            a.CreateEnabledSelfCollisionsAttr(bool(phys.get("self_collisions", True)))
            a.CreateSolverPositionIterationCountAttr(int(phys.get("position_iterations", 4)))
            a.CreateSolverVelocityIterationCountAttr(int(phys.get("velocity_iterations", 0)))
            a.CreateSleepThresholdAttr(0.0)
        if p.GetTypeName() == "PhysicsRevoluteJoint":
            drive = UsdPhysics.DriveAPI.Apply(p, "angular")
            drive.CreateTypeAttr("force")
            drive.CreateStiffnessAttr(0.0)
            drive.CreateDampingAttr(0.0)
        if p.HasAPI(UsdPhysics.RigidBodyAPI):
            bodies[p.GetName()] = p
            PhysxSchema.PhysxContactReportAPI.Apply(p).CreateThresholdAttr(0.0)
            PhysxSchema.PhysxRigidBodyAPI.Apply(p).CreateSleepThresholdAttr(0.0)
    if articulation is None:
        raise RuntimeError(f"no articulation root in {entry}")
    # pairs the studio does not check (Pinocchio's rule, the same as MuJoCo's weld groups): links on one rigid body
    # or joined by one joint, counting links welded to them by fixed joints, and pairs touching in the start pose.
    # PhysX filters only links joined directly, and the converter keeps fixed links as bodies of their own: ANYmal's
    # KFE drive (welded to the thigh) then sits 29 mm inside the shank's housing (welded to the shank) all the time
    filtered = []
    for a, b in model.get("filter_pairs") or []:
        if a in bodies and b in bodies and a != b:
            UsdPhysics.FilteredPairsAPI.Apply(bodies[a]).CreateFilteredPairsRel().AddTarget(bodies[b].GetPath())
            filtered.append([a, b])
    # a link without <inertial> is massless in the URDF (MuJoCo, Pinocchio); the converter gives it no MassAPI, and
    # PhysX then makes its mass from its collision shapes at 1000 kg/m^3 (ANYmal's base: 51.7 kg, the robot 103 kg)
    massless = []
    for name, p in bodies.items():
        if not p.HasAPI(UsdPhysics.MassAPI):
            m = UsdPhysics.MassAPI.Apply(p)
            m.CreateMassAttr(1e-3)
            m.CreateDiagonalInertiaAttr(Gf.Vec3f(1e-6, 1e-6, 1e-6))
            massless.append(name)
    if model.get("ground"):
        plane = UsdGeom.Plane.Define(stage, "/World/ground")
        plane.CreateAxisAttr("Z")
        UsdPhysics.CollisionAPI.Apply(plane.GetPrim())
    sim.attach_stage(ctx.get_stage_id())
    state["attached"] = True
    physx.start_simulation()
    physx.update_simulation(dt, 0.0)  # PhysX parses the stage on the first update; the views need it
    view = tensors.create_simulation_view("numpy", ctx.get_stage_id())
    av = view.create_articulation_view(articulation)
    dof_names = list(av.shared_metatype.dof_names)
    missing = [n for n in names if n not in dof_names]
    if missing:
        raise KeyError(f"the USD articulation has no joint {', '.join(missing)} (it has {', '.join(dof_names)})")
    ids = np.array([dof_names.index(n) for n in names])
    nd = len(dof_names)
    idx = np.arange(1, dtype=np.uint32)

    def full(values, fill=0.0):
        out = np.full((1, nd), fill, np.float32)
        out[0, ids] = values
        return out

    arm = np.asarray(model["armature"], float)
    damp = np.asarray(model["damping"], float)
    fric = np.asarray(model["friction"], float)
    av.set_dof_armatures(full(arm), idx)
    props = np.zeros((1, nd, 3), np.float32)
    props[0, ids, 0], props[0, ids, 1], props[0, ids, 2] = fric, fric, damp  # static, dynamic, viscous
    av.set_dof_friction_properties(props, idx)
    vlim = phys.get("joint_velocity_limit")
    av.set_dof_max_velocities(full(BIG if vlim is None else vlim, BIG), idx)
    kp = np.broadcast_to(np.asarray(act["kp"], float), (nj,))
    kd = np.broadcast_to(np.asarray(act["kd"], float), (nj,))
    effort = np.broadcast_to(np.asarray(act["effort_limit"], float), (nj,))
    if implicit:
        av.set_dof_stiffnesses(full(kp), idx)
        av.set_dof_dampings(full(kd), idx)
        av.set_dof_max_forces(full(effort, BIG), idx)
    else:
        av.set_dof_stiffnesses(full(0.0), idx)
        av.set_dof_dampings(full(0.0), idx)
        av.set_dof_max_forces(full(BIG, BIG), idx)
    q0 = full(start_sim)
    av.set_dof_positions(q0, idx)
    av.set_dof_velocities(np.zeros_like(q0), idx)
    av.set_dof_position_targets(q0, idx)
    av.set_dof_actuation_forces(np.zeros_like(q0), idx)
    lim = np.asarray(av.get_dof_limits())[0][ids]
    masses = np.asarray(av.get_masses())[0]
    link_names = [Path(p).name for p in av.link_paths[0]] if hasattr(av, "link_paths") else []

    motor = DCMotorPD(act["kp"], act["kd"], act["effort_limit"], act["saturation"], act["velocity_limit"],
                      act["delay_steps"], enc_offset)
    n = len(targets)
    rec = {k: np.zeros((n, nj)) for k in ("q_sim", "dq", "tau_pd", "tau_clip", "tau", "friction", "limit", "dq_next",
                                           "joint_force")}
    rec["contact"] = np.zeros(n)
    pairs: dict[tuple[str, str], dict] = {}
    decode = PhysicsSchemaTools.intToSdfPath
    sim.get_contact_report()  # drop the reports of the parsing step
    blew_up = None
    t = dt
    t0 = time.perf_counter()
    for k in range(n):
        q = np.asarray(av.get_dof_positions(), float)[0, ids]
        dq = np.asarray(av.get_dof_velocities(), float)[0, ids]
        rec["q_sim"][k], rec["dq"][k] = q, dq
        tau_pd, tau_clip, tau = motor(targets[k], q, dq)
        if implicit:  # Isaac Lab's telemetry for an implicit actuator: the PD torque clipped to the effort limit
            tau_clip = tau = np.clip(tau_pd, -effort, effort)
            av.set_dof_position_targets(full(targets[k] - enc_offset), idx)
        else:
            av.set_dof_actuation_forces(full(tau), idx)
        rec["tau_pd"][k], rec["tau_clip"][k], rec["tau"][k] = tau_pd, tau_clip, tau
        t += dt
        physx.update_simulation(dt, t)
        dq_next = np.asarray(av.get_dof_velocities(), float)[0, ids]
        rec["dq_next"][k] = dq_next
        rec["joint_force"][k] = np.asarray(av.get_dof_projected_joint_forces(), float)[0, ids]
        headers, cdata = sim.get_contact_report()
        step_force: dict[tuple[str, str], float] = {}
        for h in headers:
            if not h.num_contact_data:
                continue
            a, b = Path(str(decode(h.actor0))).name, Path(str(decode(h.actor1))).name
            if a not in bodies or b not in bodies or a == b:  # the ground, or not a link
                continue
            imp = sum(float(np.linalg.norm(cdata[h.contact_data_offset + i].impulse)) for i in range(h.num_contact_data))
            sep = min(cdata[h.contact_data_offset + i].separation for i in range(h.num_contact_data))
            key = (min(a, b), max(a, b))
            step_force[key] = step_force.get(key, 0.0) + imp / dt
            p = pairs.setdefault(key, {"first": k, "steps": 0, "force": 0.0, "depth": 0.0})
            p["depth"] = max(p["depth"], float(-sep))
        for key, f in step_force.items():
            if f > 0:
                pairs[key]["steps"] += 1
                pairs[key]["force"] = max(pairs[key]["force"], f)
                rec["contact"][k] = max(rec["contact"][k], f)
        if not (np.all(np.isfinite(q)) and np.all(np.isfinite(dq_next))):
            blew_up = k
            for v in rec.values():
                v[k + 1:] = np.nan
            break
    wall = time.perf_counter() - t0
    out = dict(rec)
    out["q"] = rec["q_sim"] - shift
    out["shift"] = shift
    out["contacts"] = [{"bodies": list(k), **p} for k, p in sorted(pairs.items(), key=lambda x: -x[1]["force"])
                       if p["steps"]]
    out["blew_up"] = blew_up
    import importlib.metadata as md

    out["info"] = {"simulator": "isaac", "isaacsim": md.version("isaacsim"), "mass": float(masses.sum()),
                   "range": lim.tolist(), "links": link_names, "collision_geoms": None,
                   "start_pairs": [], "filtered_pairs": len(filtered), "massless_links": massless,
                   "integrator": "PhysX TGS", "timestep": dt, "gravity": g.tolist(),
                   "solver_iterations": [int(phys.get("position_iterations", 4)), int(phys.get("velocity_iterations", 0))],
                   "self_collisions": bool(phys.get("self_collisions", True)), "actuator": act.get("kind"),
                   "friction_in_solver": True, "usd": str(entry), "wall_s": wall, "steps": n}
    return out
