"""The robot in Isaac Sim (PhysX), stepped one tick at a time: the same calls as runner/mujoco.py, the same config
(runner.actuator, runner.collision). Needs Isaac Sim's Python (on w1 ~/.venv-isaac, OMNI_KIT_ACCEPT_EULA=YES); Isaac
Sim is started here, headless, when it is not running yet.

The robot is built as dryrun's Isaac backend builds it (dryrun/backends/isaac.py, its settings found against PACE and
Isaac Lab): the URDF converted to USD (robotnode.urdf.usd, NVIDIA's urdf-usd-converter, cached), referenced under
/World/robot, its root fixed to the world at robot.base_pos; dryrun's two fixes (massless links get 1 g, joints from
shapeless links moved to their body); PhysX on the CPU, the articulation's solver iterations as Isaac Lab sets them
(runner.isaac: position_iterations 4, velocity_iterations 0), no sleeping, every revolute joint a force drive. Through
the tensor API (omni.physics.tensors), as Isaac Lab:

  - per joint: armature, joint friction (static = dynamic = friction, viscous = damping: PhysX's joint friction
    model, as PACE writes them through Isaac Lab), no velocity limit in PhysX;
  - actuator implicit (Isaac Lab's ImplicitActuator): drive stiffness kp, damping kd, max force = effort limit; each
    step the target (the encoder bias taken off), the speed target and the feed-forward torque. The gains are
    written only when a command changes them. The torque reported is Isaac Lab's telemetry: the PD torque clipped to
    the effort limit (PhysX does not report what its solver applied);
  - actuator pd_dc_motor: drive stiffness and damping 0, unlimited force; each step robotnode.actuator's DCMotorPD torque goes in
    as the joint's actuation force.

Self-contacts (runner.collision.simulator): off, the articulation's self-collisions off. On, on, with the pairs a
simulator must not collide filtered (robotnode.model's link_filter_pairs, dryrun's rule: links on one rigid body or joined by one joint; PhysX
filters only links joined directly, and the converter keeps fixed links as bodies of their own).
"""

from __future__ import annotations

from pathlib import Path

import numpy as np

from robotnode.config import Config
from robotnode.mechanism import only_mujoco

BIG = 1e9
_APP = None
_ATTACHED = False  # a stage attached to PhysX by an earlier robot in this process: detached before a new one


def app():
    """Isaac Sim, started once in this process (headless); it must come before any omni or pxr import."""
    global _APP
    if _APP is None:
        try:
            import omni.usd  # noqa: F401  (already running: inside Isaac Sim, or started by the caller)

            _APP = "running"
        except ImportError:
            from isaacsim import SimulationApp

            _APP = SimulationApp({"headless": True})
    return _APP


def _rot(quat) -> np.ndarray:
    """The rotation matrix of a quaternion x y z w (PhysX's order)."""
    x, y, z, w = quat
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def add_world(stage, cfg: Config) -> None:
    """The config's world under /World/world: a ground plane at z = 0 and the objects, static colliders (no rigid
    body; collision false: seen, not touched)."""
    from pxr import Gf, UsdGeom, UsdPhysics

    from robotnode.world import rpy_quat

    if cfg.world.ground:
        plane = UsdGeom.Plane.Define(stage, "/World/world/ground")
        plane.CreateAxisAttr("Z")
        plane.CreateWidthAttr(20.0)
        plane.CreateLengthAttr(20.0)
        UsdPhysics.CollisionAPI.Apply(plane.GetPrim())
    for o in cfg.world.objects:
        path = f"/World/world/{o.name}"
        if o.shape == "box":
            g = UsdGeom.Cube.Define(stage, path)
            g.CreateSizeAttr(1.0)
            scale = Gf.Vec3f(*map(float, o.size))
        elif o.shape == "cylinder":
            g = UsdGeom.Cylinder.Define(stage, path)
            g.CreateRadiusAttr(float(o.size[0]))
            g.CreateHeightAttr(float(o.size[1]))
            g.CreateAxisAttr("Z")
            scale = None
        else:
            g = UsdGeom.Sphere.Define(stage, path)
            g.CreateRadiusAttr(float(o.size[0]))
            scale = None
        x = UsdGeom.Xformable(g)
        x.AddTranslateOp().Set(Gf.Vec3d(*map(float, o.pos)))
        w, qx, qy, qz = rpy_quat(o.rpy)
        x.AddOrientOp().Set(Gf.Quatf(float(w), float(qx), float(qy), float(qz)))
        if scale is not None:
            x.AddScaleOp().Set(scale)
        g.CreateDisplayColorAttr([Gf.Vec3f(*map(float, o.color[:3]))])
        if o.collision:
            UsdPhysics.CollisionAPI.Apply(g.GetPrim())
    from robotnode.assets import placed

    for a in placed(cfg.world):  # the asset library's equipment: its parts, static (collision: as the part says)
        for k, prt in enumerate(a["parts"]):
            path = f"/World/world/assets/{a['name']}/p{k}"
            s = prt["size"]
            if prt["type"] == "box":
                g = UsdGeom.Cube.Define(stage, path)
                g.CreateSizeAttr(1.0)
                scale = Gf.Vec3f(*map(float, s))
            elif prt["type"] == "cylinder":
                g = UsdGeom.Cylinder.Define(stage, path)
                g.CreateRadiusAttr(float(s[0]))
                g.CreateHeightAttr(float(s[1]))
                g.CreateAxisAttr("Z")
                scale = None
            elif prt["type"] == "prism":  # a polygon slab (a polygon belt): a mesh, collided as its convex hull (the pieces are convex)
                from robotnode.assets.shapes import prism_mesh

                pts, faces = prism_mesh(prt["verts"], s[0])
                g = UsdGeom.Mesh.Define(stage, path)
                g.CreatePointsAttr([Gf.Vec3f(*map(float, v)) for v in pts])
                g.CreateFaceVertexCountsAttr([3] * len(faces))
                g.CreateFaceVertexIndicesAttr([int(i) for f in faces for i in f])
                if prt["collide"]:
                    UsdPhysics.MeshCollisionAPI.Apply(g.GetPrim()).CreateApproximationAttr("convexHull")
                scale = None
            else:
                g = UsdGeom.Sphere.Define(stage, path)
                g.CreateRadiusAttr(float(s[0]))
                scale = None
            x = UsdGeom.Xformable(g)
            x.AddTranslateOp().Set(Gf.Vec3d(*map(float, prt["pos"])))
            x.AddOrientOp().Set(Gf.Quatf(*map(float, prt["quat"])))
            if scale is not None:
                x.AddScaleOp().Set(scale)
            g.CreateDisplayColorAttr([Gf.Vec3f(*map(float, prt["rgba"][:3]))])
            if not prt["draw"]:
                UsdGeom.Imageable(g).MakeInvisible()
            if prt["collide"]:
                UsdPhysics.CollisionAPI.Apply(g.GetPrim())


class IsaacRobot:
    def __init__(self, cfg: Config, log=print):
        only_mujoco(cfg.robot.urdf, "the Isaac runner")
        if cfg.runner.joint_controller:
            raise ValueError("runner.joint_controller: the MuJoCo runner only, for now (runner.kind mujoco)")
        app()
        import omni.physics.tensors as tensors
        import omni.physx
        import omni.usd
        from pxr import Gf, PhysxSchema, Usd, UsdGeom, UsdPhysics

        from robotnode.actuator import frames, make_motor
        from robotnode.model import link_filter_pairs
        from robotnode.urdf.prepare import prepare
        from robotnode.urdf.usd import convert_urdf
        from robotnode.urdf.usd_fixes import fix_massless, fix_xform_joints
        from robotnode.runner.mujoco import actuator

        self.log = log
        self.names, self.dt = list(cfg.robot.joints), float(cfg.runner.dt)
        nj = len(self.names)
        self.act_cfg = a = actuator(cfg)
        self.implicit = a["kind"] in ("implicit", "stepper")   # (a stepper: its detent stiffness as the drive's)
        self.stepper = None
        if a["kind"] == "stepper":
            from robotnode.actuator import StepperTarget

            self.stepper = StepperTarget(a, float(cfg.runner.dt))
        self.kp, self.kd = a["kp"], a["kd"]
        self.effort = np.asarray(a["effort_limit"], float)
        self.enc_offset, self.shift = frames(a["encoder_bias"], a["bias_convention"])
        opts = {"position_iterations": 4, "velocity_iterations": 0, "approximation": None, "hull_vertex_limit": None,
                **(cfg.runner.isaac or {})}
        self_contacts = cfg.runner.collision.simulator

        prep = prepare(Path(cfg.robot.urdf))
        for w in prep.warnings:
            log(f"[isaac] {w}")
        entry = convert_urdf(prep.urdf)
        self.sim = omni.physx.get_physx_simulation_interface()
        self.physx = omni.physx.get_physx_interface()
        ctx = omni.usd.get_context()
        global _ATTACHED
        if _ATTACHED:
            self.sim.detach_stage()
        ctx.new_stage()
        stage = ctx.get_stage()
        UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.z)
        UsdGeom.SetStageMetersPerUnit(stage, 1.0)
        scene = UsdPhysics.Scene.Define(stage, "/physicsScene")
        scene.CreateGravityDirectionAttr(Gf.Vec3f(0, 0, -1))
        scene.CreateGravityMagnitudeAttr(9.81)
        px = PhysxSchema.PhysxSceneAPI.Apply(scene.GetPrim())
        px.CreateTimeStepsPerSecondAttr(int(round(1 / self.dt)))
        px.CreateEnableGPUDynamicsAttr(False)
        px.CreateBroadphaseTypeAttr("MBP")
        root = stage.DefinePrim("/World/robot", "Xform")
        root.GetReferences().AddReference(str(entry))
        UsdGeom.Xformable(root).AddTranslateOp().Set(Gf.Vec3d(*map(float, cfg.robot.base_pos)))
        add_world(stage, cfg)
        articulation, bodies = None, {}
        for p in Usd.PrimRange(root):
            if p.HasAPI(UsdPhysics.ArticulationRootAPI):
                articulation = str(p.GetPath())
                art = PhysxSchema.PhysxArticulationAPI.Apply(p)
                art.CreateEnabledSelfCollisionsAttr(bool(self_contacts))
                art.CreateSolverPositionIterationCountAttr(int(opts["position_iterations"]))
                art.CreateSolverVelocityIterationCountAttr(int(opts["velocity_iterations"]))
                art.CreateSleepThresholdAttr(0.0)
            if p.GetTypeName() == "PhysicsRevoluteJoint":
                drive = UsdPhysics.DriveAPI.Apply(p, "angular")
                drive.CreateTypeAttr("force")
                drive.CreateStiffnessAttr(0.0)
                drive.CreateDampingAttr(0.0)
            if p.HasAPI(UsdPhysics.MeshCollisionAPI):  # the collision meshes' shape in PhysX (runner.isaac)
                if opts["approximation"]:
                    UsdPhysics.MeshCollisionAPI(p).CreateApproximationAttr(str(opts["approximation"]))
                if opts["hull_vertex_limit"]:
                    PhysxSchema.PhysxConvexHullCollisionAPI.Apply(p).CreateHullVertexLimitAttr(int(opts["hull_vertex_limit"]))
            if p.HasAPI(UsdPhysics.RigidBodyAPI):
                bodies[p.GetName()] = p
                PhysxSchema.PhysxRigidBodyAPI.Apply(p).CreateSleepThresholdAttr(0.0)
                PhysxSchema.PhysxContactReportAPI.Apply(p).CreateThresholdAttr(0.0)  # contacts(): every touch
        if articulation is None:
            raise RuntimeError(f"no articulation root in {entry}")
        self.filtered = []
        if self_contacts:
            # dryrun's pairs, but not those a joint already joins: PhysX filters those itself, and a FilteredPairsAPI
            # on such a pair made it drop more (the UR5e: base_link_inertia-shoulder and shoulder-upper_arm filtered,
            # and the shoulder no longer met the forearm or the wrists; 270 of 1 500 random poses' collisions missed)
            joined = set()
            for p in Usd.PrimRange(root):
                if p.IsA(UsdPhysics.Joint):
                    j = UsdPhysics.Joint(p)
                    b = [str(t).rsplit("/", 1)[-1] for t in (*j.GetBody0Rel().GetTargets(), *j.GetBody1Rel().GetTargets())]
                    if len(b) == 2:
                        joined.add(tuple(sorted(b)))
            self.joined = joined
            for x, y in link_filter_pairs(prep.urdf):
                if x in bodies and y in bodies and x != y and tuple(sorted((x, y))) not in joined:
                    UsdPhysics.FilteredPairsAPI.Apply(bodies[x]).CreateFilteredPairsRel().AddTarget(bodies[y].GetPath())
                    self.filtered.append((x, y))
        fix_massless(root)
        fix_xform_joints(root)
        self.sim.attach_stage(ctx.get_stage_id())
        _ATTACHED = True
        self.physx.start_simulation()
        self.t = 0.0
        self.physx.update_simulation(self.dt, 0.0)  # PhysX parses the stage on the first update; the views need it
        self.view = tensors.create_simulation_view("numpy", ctx.get_stage_id())
        self.av = av = self.view.create_articulation_view(articulation)
        dof_names = list(av.shared_metatype.dof_names)
        missing = [n for n in self.names if n not in dof_names]
        if missing:
            raise KeyError(f"the USD articulation has no joint {', '.join(missing)} (it has {', '.join(dof_names)})")
        self.ids = np.array([dof_names.index(n) for n in self.names])
        self.nd = len(dof_names)
        self.idx = idx = np.arange(1, dtype=np.uint32)
        self.links = [Path(p).name for p in av.link_paths[0]] if hasattr(av, "link_paths") else []
        # every URDF link's prim: a massless fixed link (tool0) is an Xform inside its body, not a PhysX link; its
        # place on that body, from the USD (fixed), for body_pos
        xc = UsdGeom.XformCache()
        self.frames = {}
        self.frame_rot = {}  # a frame's rotation on its body (body frame -> frame)
        for p in Usd.PrimRange(root):
            if p.GetName() in self.frames or not p.IsA(UsdGeom.Xformable):
                continue
            b = p
            while b and b.GetName() not in self.links and b != root:
                b = b.GetParent()
            if b and b.GetName() in self.links:
                rel = xc.GetLocalToWorldTransform(p) * xc.GetLocalToWorldTransform(b).GetInverse()
                self.frames[p.GetName()] = (self.links.index(b.GetName()), np.array(rel.ExtractTranslation(), float))
                rq = rel.ExtractRotationQuat()
                self.frame_rot[p.GetName()] = _rot([*rq.GetImaginary(), rq.GetReal()])  # x y z w

        av.set_dof_armatures(self._full(a["armature"]), idx)
        props = np.zeros((1, self.nd, 3), np.float32)
        props[0, self.ids, 0], props[0, self.ids, 1] = a["friction_static"], a["friction"]
        props[0, self.ids, 2] = a["damping"]
        av.set_dof_friction_properties(props, idx)
        av.set_dof_max_velocities(self._full(np.full(nj, BIG), BIG), idx)
        if self.implicit:
            self.gains = (np.asarray(self.kp, float).copy(), np.asarray(self.kd, float).copy())
            av.set_dof_stiffnesses(self._full(self.gains[0]), idx)
            av.set_dof_dampings(self._full(self.gains[1]), idx)
            av.set_dof_max_forces(self._full(np.where(np.isfinite(self.effort), self.effort, BIG), BIG), idx)
            self.motor = None
        else:
            av.set_dof_stiffnesses(self._full(np.zeros(nj)), idx)
            av.set_dof_dampings(self._full(np.zeros(nj)), idx)
            av.set_dof_max_forces(self._full(np.full(nj, BIG), BIG), idx)
            self.motor = make_motor(a, self.enc_offset, self.dt)
        q0 = self._full(np.asarray(cfg.robot.initial, float) + self.shift)
        av.set_dof_positions(q0, idx)
        av.set_dof_velocities(np.zeros_like(q0), idx)
        av.set_dof_position_targets(q0, idx)
        av.set_dof_actuation_forces(np.zeros_like(q0), idx)
        self.tau = np.zeros(nj)
        self.wrench = None  # (force, torque) per PhysX link: set_wrenches
        self._setup_sensors(cfg)
        self.bodies = set(bodies)
        self._contacts: list = []
        from pxr import PhysicsSchemaTools

        self._decode = PhysicsSchemaTools.intToSdfPath
        self.sim.get_contact_report()  # drop the parsing step's
        import importlib.metadata as md

        self.info = {"isaacsim": md.version("isaacsim"), "mass": float(np.asarray(av.get_masses())[0].sum()),
                     "usd": str(entry), "self_contacts": bool(self_contacts), "filtered_pairs": len(self.filtered)}
        log(f"[isaac] {cfg.robot.name}: Isaac Sim {self.info['isaacsim']}, {self.info['mass']:.2f} kg, actuator "
            f"{a['name']} ({a['kind']}), self-contacts {'on' if self_contacts else 'off'}"
            + (f" ({len(self.joined)} pairs joined by a joint, {len(self.filtered)} more filtered)" if self_contacts else ""))

    def _full(self, values, fill=0.0):
        out = np.full((1, self.nd), fill, np.float32)
        out[0, self.ids] = values
        return out

    def _q(self):
        av = self.av
        return (np.asarray(av.get_dof_positions(), float)[0, self.ids],
                np.asarray(av.get_dof_velocities(), float)[0, self.ids])

    def state(self):
        q, dq = self._q()
        return self.t, q - self.shift, dq, self.tau.copy()

    def apply(self, q, dq, tau_ff, kp, kd) -> None:
        """q (the encoder's angle), dq, tau_ff, kp, kd per joint; q NaN or kp 0: no position term."""
        av, idx = self.av, self.idx
        qs, dqs = self._q()
        if self.stepper is not None:   # as in MuJoCo: the microsteps, the drive's own stiffness; no feed-forward
            q = self.stepper(q)
            kp, kd, tau_ff = self.stepper.kp, self.stepper.kd, np.zeros_like(np.asarray(tau_ff, float))
        pos = np.isfinite(q) & (kp > 0)
        kp = np.where(pos, kp, 0.0)
        target = np.where(pos, q, qs + self.enc_offset)
        tau_pd = kp * (target - (qs + self.enc_offset)) + kd * (dq - dqs) + tau_ff
        if self.implicit:
            if not (np.array_equal(kp, self.gains[0]) and np.array_equal(kd, self.gains[1])):
                av.set_dof_stiffnesses(self._full(kp), idx)
                av.set_dof_dampings(self._full(kd), idx)
                self.gains = (kp.copy(), np.asarray(kd, float).copy())
            av.set_dof_position_targets(self._full(target - self.enc_offset), idx)
            av.set_dof_velocity_targets(self._full(dq), idx)
            av.set_dof_actuation_forces(self._full(tau_ff), idx)
            self.tau = np.clip(tau_pd, -self.effort, self.effort)  # Isaac Lab's telemetry
        else:
            _, _, self.tau = self.motor(target, qs, dqs, dq_target=dq, tau_ff=tau_ff, kp=kp, kd=kd)
            av.set_dof_actuation_forces(self._full(self.tau), idx)

    # ---- sensors: the robot's (force_torque, imu) from the tensor API; the world's beams from PhysX scene queries ----
    def _setup_sensors(self, cfg) -> None:
        from robotnode.assets import world_sensors

        self.sensor_cfg = []
        for sd in cfg.sensors:
            if sd.link not in self.frames:
                raise ValueError(f"sensors: {sd.name}: no link {sd.link} in Isaac (its links: {', '.join(self.links)})")
            k, off = self.frames[sd.link]
            merged = sd.link not in self.links  # a frame PhysX merged into its body (a massless fixed link)
            self.sensor_cfg.append({"cfg": sd, "body": k, "off": off, "R": self.frame_rot.get(sd.link, np.eye(3)),
                                    "merged": merged})
            if merged and sd.kind == "force_torque":
                self.log(f"[isaac] sensor {sd.name}: {sd.link} is merged into {self.links[k]} (PhysX): it reads every "
                         f"external force on {self.links[k]} (its own weight and motion taken out; its turning inertia not)")
        self.beams = world_sensors(cfg.world)
        self._sq = None
        self._mass = np.asarray(self.av.get_masses(), float)[0]
        self._com = np.asarray(self.av.get_coms(), float)[0, :, :3]

    def sensors(self) -> np.ndarray:
        """The config's sensors now, in cfg.sensor_channels() order (as MujocoRobot.sensors): force_torque, the force
        and torque the parent puts on the link (a push on the tool reads opposite to it), in the link's frame; imu,
        acceleration (gravity in: at rest it reads 9.81 m/s^2 up) and turn rate in the link's frame; then the world's
        beams (hits against every collision shape)."""
        out = []
        if self.sensor_cfg:
            av = self.av
            tf = np.asarray(av.get_link_transforms(), float)[0]
            vel = np.asarray(av.get_link_velocities(), float)[0]
            acc = np.asarray(av.get_link_accelerations(), float)[0]
            g = np.array([0.0, 0.0, -9.81])
            F_in = None
            for s in self.sensor_cfg:
                k = s["body"]
                Rb = _rot(tf[k, 3:7])
                Rs = Rb @ s["R"]  # the sensor's frame in the world
                p = tf[k, :3] + Rb @ s["off"]  # its point
                c = tf[k, :3] + Rb @ self._com[k]  # the body's centre of mass
                if s["cfg"].kind == "imu":
                    w, alpha = vel[k, 3:], acc[k, 3:]
                    r = p - c
                    a_p = acc[k, :3] + np.cross(alpha, r) + np.cross(w, np.cross(w, r))
                    out.append(np.r_[Rs.T @ (a_p - g), Rs.T @ w])
                    continue
                if F_in is None:
                    F_in = np.asarray(av.get_link_incoming_joint_force(), float)[0]
                f_b, t_b = Rb @ F_in[k, :3], Rb @ F_in[k, 3:]  # on the body from its parent, the world frame
                if not s["merged"]:
                    out.append(np.r_[Rs.T @ f_b, Rs.T @ t_b])
                    continue
                # the body: F_in + F_ext + m g = m a (at its centre of mass): the outside load, held through the frame
                m = self._mass[k]
                f_ext = m * acc[k, :3] - m * g - f_b
                o = tf[k, :3]  # the joint's (the body's) origin
                t_ext = -t_b - np.cross(c - o, m * g - m * acc[k, :3])  # about o (no turning inertia)
                f_s = -f_ext  # what holds the outside load at the frame
                t_s = -(t_ext - np.cross(p - o, f_ext))  # about the frame's point
                out.append(np.r_[Rs.T @ f_s, Rs.T @ t_s])
        if self.beams:
            from robotnode.assets import beam_values

            if self._sq is None:
                from omni.physx import get_physx_scene_query_interface

                self._sq = get_physx_scene_query_interface()
            for w in self.beams:
                hits = []
                for a, b in w["beams"]:
                    v = np.subtract(b, a)
                    L = float(np.linalg.norm(v))
                    h = self._sq.raycast_closest(tuple(map(float, a)), tuple(map(float, v / L)), L)
                    hits.append(float(h["distance"]) if h.get("hit") else np.nan)
                out.append(np.asarray(beam_values(w["kind"], w["beams"], hits), float))
        return np.concatenate(out) if out else np.zeros(0)

    def set_wrenches(self, wrenches: dict) -> None:
        """External force and torque on links ({link: (force (3,), torque (3,))}, the world frame, at each body's
        centre of mass), in place of the last ones, as MujocoRobot.set_wrenches. PhysX clears an applied force after
        each step: step() applies them again every step (the tensor API's apply_forces_and_torques_at_position). A
        link: a PhysX link, or a frame fixed on one (tool0: its body's). An unknown link: KeyError."""
        ids = {}
        for link in wrenches:
            if link in self.links:
                ids[link] = self.links.index(link)
            elif link in self.frames:
                ids[link] = self.frames[link][0]
            else:
                raise KeyError(f"no link {link} in the simulator (its links: {', '.join(self.links)})")
        f = np.zeros((1, self.av.max_links, 3), np.float32)
        tau = np.zeros_like(f)
        for link, (fl, tl) in wrenches.items():
            f[0, ids[link]] += np.asarray(fl, float)
            tau[0, ids[link]] += np.asarray(tl, float)
        self.wrench = (f, tau) if np.any(f) or np.any(tau) else None

    def link_frame(self, link: str):
        """A link's frame in the world: its origin (3,), rotation (3, 3) and its body's centre of mass (3,), as MujocoRobot.link_frame."""
        if link in self.links:
            k, off, Rk = self.links.index(link), np.zeros(3), np.eye(3)
        elif link in self.frames:
            (k, off), Rk = self.frames[link], np.asarray(self.frame_rot.get(link, np.eye(3)), float)
        else:
            raise KeyError(f"no link {link} in the simulator (its links: {', '.join(self.links)})")
        tf = np.asarray(self.av.get_link_transforms(), float)[0, k]
        R = _rot(tf[3:7])
        return tf[:3] + R @ off, R @ Rk, tf[:3] + R @ np.asarray(self.av.get_coms(), float)[0, k, :3]

    def _apply_wrenches(self) -> None:
        f, tau = self.wrench
        tf = np.asarray(self.av.get_link_transforms(), float)[0]  # (links, 7): position, quaternion x y z w
        com = np.asarray(self.av.get_coms(), float)[0, :, :3]  # in each link's frame
        pos = np.array([tf[k, :3] + _rot(tf[k, 3:7]) @ com[k] for k in range(len(tf))], np.float32)[None]
        self.av.apply_forces_and_torques_at_position(f, tau, pos, self.idx, True)

    def step(self) -> None:
        self.t += self.dt
        if self.wrench is not None:
            self._apply_wrenches()
        self.physx.update_simulation(self.dt, self.t)
        self._contacts = self._read_contacts()

    def body_pos(self, link: str) -> np.ndarray:
        """A link's position in the world: its body's PhysX transform (position, quaternion x y z w), and the link's
        place on that body."""
        if link not in self.frames:
            raise KeyError(link)
        k, off = self.frames[link]
        tf = np.asarray(self.av.get_link_transforms(), float)[0, k]
        return tf[:3] + _rot(tf[3:7]) @ off

    def _read_contacts(self) -> list:
        """The robot's own links touching in the last step, from PhysX's contact reports (as dryrun's Isaac backend
        reads them): (link, link, depth m, force N) per pair, depth the deepest point (-separation), force the
        impulses over dt."""
        headers, data = self.sim.get_contact_report()
        out = {}
        for h in headers:
            if not h.num_contact_data:
                continue
            a, b = Path(str(self._decode(h.actor0))).name, Path(str(self._decode(h.actor1))).name
            if a not in self.bodies or b not in self.bodies or a == b:
                continue
            pts = [data[h.contact_data_offset + i] for i in range(h.num_contact_data)]
            key = tuple(sorted((a, b)))
            depth = max(-min(float(c.separation) for c in pts), 0.0)
            force = sum(float(np.linalg.norm(c.impulse)) for c in pts) / self.dt
            d0, f0 = out.get(key, (0.0, 0.0))
            out[key] = (max(d0, depth), f0 + force)
        return [(a, b, d, f) for (a, b), (d, f) in sorted(out.items())]

    def contacts(self) -> list[tuple[str, str, float]]:
        """The robot's own links touching in the last step: (link, link, depth m), as MujocoRobot.contacts."""
        return [(a, b, d) for a, b, d, _ in self._contacts]

    def close(self) -> None:
        try:
            self.physx.reset_simulation()
        except Exception:
            pass
