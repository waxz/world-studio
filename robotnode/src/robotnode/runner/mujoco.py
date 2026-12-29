"""The robot in MuJoCo: the URDF (robotnode.urdf's import: meshes converted, the visuals' materials), on a fixed base, its
joints driven by the config's actuator (runner.actuator: robotnode.actuator's ActuatorSpec, Isaac Lab's models), as
dryrun's MuJoCo backend drives them (the code copied here, robotnode needs no dryrun):

  implicit     each joint a MuJoCo position actuator: control q* + (kd dq* + tau_ff) / kp, gain kp, bias -kp q - kd dq,
               force range +-effort_limit. The PD is inside the step (implicit in kd with the implicitfast
               integrator), so a stiff servo on a light wrist stays stable at the time step. The default.
  stepper      implicit, as a hybrid stepper: the detent's stiffness (the actuator's kp, robotnode.actuator) whatever gains the
               command carries, the target rounded to the microstep, no feed-forward torque (the driver takes steps only).
  pd_dc_motor  explicit: robotnode.actuator's DCMotorPD each step (PD on the encoder's angle, the DC motor's torque-speed line,
               the effort limit, a torque delay of delay_steps), applied as a joint torque.

Both: the joints' armature, viscous damping and Coulomb friction (dof_armature, dof_damping, dof_frictionloss), the
encoder bias (the angle published is the encoder's: PACE's conventions, robotnode.actuator.frames). A joint commanded
with no target angle (or kp 0) gets only kd's damping and the feed-forward torque.

Linkages, belts, springs (the URDF's, robotnode/mechanism.py): a motor that turns two joints (theta = q1 + n q2) is an actuator on a fixed
tendon of that length: its gains, effort limit, armature, damping and friction are the motor's own, and the joints get tau = G^T u. A
command's target and feed-forward torque are turned into the motors' (G q, G^-T tau). Kind implicit only.

Self-contacts (runner.collision.simulator): off, no pair of the robot's own bodies collides (MuJoCo collides a mesh's
convex hull, so concave links meet where the real ones do not; the runner's Coal check judges instead). On, every pair
but a link and its parent (MuJoCo filters those, but not when the parent is welded to the world, a fixed base's links:
the UR5e's shoulder sits 0.5 mm into base_link_inertia and was locked) and pairs already touching at the start pose.
"""

from __future__ import annotations

from pathlib import Path

import numpy as np

from robotnode.config import Config
from robotnode.mechanism import read


def actuator(cfg: Config) -> dict:
    """The actuator as arrays in joint order (robotnode.actuator's actuator_arrays: a PACE model file read in, the URDF's limits
    where the config has none); runner.kp / runner.kd override its gains."""
    from robotnode.actuator import ActuatorSpec, actuator_arrays

    spec = ActuatorSpec(**{"kind": "implicit", **cfg.runner.actuator})
    effort, velocity = urdf_limits(cfg)
    act = actuator_arrays(spec, list(cfg.robot.joints), effort, velocity, cfg.runner.actuator_folder or Path("."))
    for k in ("kp", "kd"):
        if getattr(cfg.runner, k) is not None:
            act[k] = np.asarray(getattr(cfg.runner, k), float)
    return act


def build_model(robots: list, scene, timestep: float, name: str = "world", log=print):
    """One MuJoCo model: robots [(config, ns, implicit)], each attached under ns/ (its joints, bodies, geoms), its
    actuators ns/servo/<joint> (implicit) and sensors ns/sensor/<name>; scene(spec) adds the rest (the world, the line).
    A robot's own pairs excluded as its runner.collision.simulator says (robots still meet each other, the world and the
    parcels). (model, {ns: {"qa", "da", "act", "info"}})."""
    import mujoco

    from robotnode.urdf.mujoco import load_robot

    loaded = {ns: load_robot(Path(cfg.robot.urdf), "fixed") for cfg, ns, _ in robots}

    def make(exclude):
        world = mujoco.MjSpec()
        world.modelname = name
        world.compiler.fusestatic = False  # every link a body: no mass merged into the world
        world.option.timestep = float(timestep)
        world.option.integrator = mujoco.mjtIntegrator.mjINT_IMPLICITFAST
        for cfg, ns, implicit in robots:
            spec = load_robot(Path(cfg.robot.urdf), "fixed")[0]
            frame = world.worldbody.add_frame(pos=cfg.robot.base_pos)
            world.attach(spec, prefix=f"{ns}/", frame=frame)
            add_sensors(world, cfg, ns)
            if implicit:
                mech = read(cfg.robot.urdf)
                for j in cfg.robot.joints:
                    kind = mujoco.mjtTrn.mjTRN_JOINT
                    if j in mech.couplings:   # this motor turns two joints: its angle is a fixed tendon's length
                        kind, j1, (j2, n) = mujoco.mjtTrn.mjTRN_TENDON, mech.couplings[j][0], mech.pulls[j]
                        t = world.add_tendon(name=f"{ns}/{j}")
                        t.wrap_joint(f"{ns}/{j1}", 1.0)
                        t.wrap_joint(f"{ns}/{j2}", n)
                    world.add_actuator(name=f"{ns}/servo/{j}", target=f"{ns}/{j}", trntype=kind,
                                       gaintype=mujoco.mjtGain.mjGAIN_FIXED, biastype=mujoco.mjtBias.mjBIAS_AFFINE)
        scene(world)
        for x, y in exclude:
            world.add_exclude(bodyname1=x, bodyname2=y)
        return world.compile()

    m = make([])
    exclude, out = [], {}
    for cfg, ns, _ in robots:
        mine = lambda b: m.body(b).name.startswith(f"{ns}/")  # noqa: E731
        bodies = sorted({m.body(int(m.geom_bodyid[g])).name for g in range(m.ngeom)
                         if (m.geom_contype[g] or m.geom_conaffinity[g]) and int(m.geom_bodyid[g]) > 0
                         and mine(int(m.geom_bodyid[g]))})
        if not cfg.runner.collision.simulator:
            exclude += [(x, y) for i, x in enumerate(bodies) for y in bodies[i + 1:]]
        else:
            exclude += [(m.body(int(m.body_parentid[b])).name, m.body(b).name) for b in range(1, m.nbody)
                        if m.body_parentid[b] > 0 and mine(b)]
    m = make(exclude)
    start_all = []
    for cfg, ns, implicit in robots:
        jid = [mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_JOINT, f"{ns}/{j}") for j in cfg.robot.joints]
        missing = [j for j, i in zip(cfg.robot.joints, jid) if i < 0]
        if missing:
            raise ValueError(f"{cfg.robot.urdf}: no joint {', '.join(missing)} in MuJoCo")
        out[ns] = {"qa": np.array([m.jnt_qposadr[i] for i in jid]), "da": np.array([m.jnt_dofadr[i] for i in jid]),
                   "info": {"warnings": loaded[ns][2], "self_contacts": cfg.runner.collision.simulator,
                            "excluded_at_start": []}}
        if cfg.runner.collision.simulator:  # pairs already touching at the start: shapes built overlapping at a joint
            d = mujoco.MjData(m)
            d.qpos[out[ns]["qa"]] = cfg.robot.initial
            mujoco.mj_forward(m, d)
            start = sorted({tuple(sorted((m.body(int(m.geom_bodyid[c.geom1])).name, m.body(int(m.geom_bodyid[c.geom2])).name)))
                            for c in d.contact[:d.ncon] if c.dist < 0 and not c.exclude
                            and m.body(int(m.geom_bodyid[c.geom1])).name.startswith(f"{ns}/")
                            and m.body(int(m.geom_bodyid[c.geom2])).name.startswith(f"{ns}/")})
            if start:
                out[ns]["info"]["excluded_at_start"] = start
                start_all += start
                log(f"[mujoco] {cfg.robot.name}: touching at the start, excluded: {'; '.join(f'{x} - {y}' for x, y in start)}")
    if start_all:
        m = make(exclude + start_all)
    for cfg, ns, implicit in robots:
        r = out[ns]
        r["act"] = (np.array([mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_ACTUATOR, f"{ns}/servo/{j}") for j in cfg.robot.joints])
                    if implicit else None)
        root = [b for b in range(1, m.nbody) if m.body(b).name.startswith(f"{ns}/") and
                not m.body(int(m.body_parentid[b])).name.startswith(f"{ns}/")]
        r["info"]["mass"] = float(sum(m.body_subtreemass[b] for b in root))
        r["bodies"] = np.array([b for b in range(1, m.nbody) if m.body(b).name.startswith(f"{ns}/")], int)
    return m, out


def build(cfg: Config, implicit: bool, log=print):
    """(model, data, qpos addresses, dof addresses, actuator ids or None, info) for the config's robot alone, in its
    world (ns robot/)."""
    import mujoco

    def scene(world):
        add_world(world, cfg)

    m, out = build_model([(cfg, "robot", implicit)], scene, cfg.runner.dt, cfg.robot.name, log)
    r = out["robot"]
    return m, mujoco.MjData(m), r["qa"], r["da"], r["act"], r["info"]


SENSOR_TYPES = {"force_torque": ("FORCE", "TORQUE"), "imu": ("ACCELEROMETER", "GYRO")}


def add_sensors(world, cfg: Config, ns: str = "robot") -> None:
    """The config's sensors: a site at each one's link (its frame), MuJoCo's sensors on it (3 values each)."""
    import mujoco

    for sd in cfg.sensors:
        body = world.body(f"{ns}/{sd.link}")
        if body is None:
            raise ValueError(f"sensors: {sd.name}: no link {sd.link} in MuJoCo")
        site = body.add_site(name=f"{ns}/sensor/{sd.name}", size=[0.005, 0.005, 0.005])
        for part, kind in zip(("a", "b"), SENSOR_TYPES[sd.kind]):
            world.add_sensor(name=f"{ns}/sensor/{sd.name}/{part}", type=getattr(mujoco.mjtSensor, f"mjSENS_{kind}"),
                             objtype=mujoco.mjtObj.mjOBJ_SITE, objname=site.name)


def add_world(world, cfg: Config, assets: bool = True) -> None:
    """The config's world: a ground plane at z = 0 and the objects, fixed geoms of the world body (collision false:
    seen, not touched), and the assets' parts (assets False: left to the line, robotnode cell). MuJoCo's sizes are
    half-lengths."""
    import mujoco

    from robotnode.world import rpy_quat

    if cfg.world.ground:
        world.worldbody.add_geom(name="world/ground", type=mujoco.mjtGeom.mjGEOM_PLANE, size=[0, 0, 0.05],
                                 rgba=[0.35, 0.35, 0.35, 1])
    kinds = {"box": mujoco.mjtGeom.mjGEOM_BOX, "cylinder": mujoco.mjtGeom.mjGEOM_CYLINDER,
             "sphere": mujoco.mjtGeom.mjGEOM_SPHERE}
    for o in cfg.world.objects:
        size = {"box": o.size / 2, "cylinder": [o.size[0], o.size[1] / 2, 0], "sphere": [o.size[0], 0, 0]}[o.shape]
        rgba = list(o.color) + [1.0] * (4 - len(o.color))
        world.worldbody.add_geom(name=f"world/{o.name}", type=kinds[o.shape], size=list(np.pad(size, (0, 3))[:3]),
                                 pos=list(o.pos), quat=list(rpy_quat(o.rpy)), rgba=rgba,
                                 contype=1 if o.collision else 0, conaffinity=1 if o.collision else 0)
    from robotnode.assets import placed

    for a in (placed(cfg.world) if assets else []):  # the asset library's equipment: its parts, fixed in the world
        for k, p in enumerate(a["parts"]):
            s = p["size"]
            rgba = (list(p["rgba"]) + [1.0])[:4] if p["draw"] else [0, 0, 0, 0]
            hit = {"contype": 1 if p["collide"] else 0, "conaffinity": 1 if p["collide"] else 0}
            if p["type"] in ("prism", "mesh"):  # a polygon slab, a mesh from a file: collided as its hull (the pieces are convex)
                from robotnode.assets.shapes import part_mesh

                pts, faces = part_mesh(p)
                mesh = world.add_mesh(name=f"asset/{a['name']}/{k}_mesh")
                mesh.inertia = mujoco.mjtMeshInertia.mjMESH_INERTIA_SHELL  # (fixed in the world: any surface will do, an open one too)
                mesh.uservert, mesh.userface = pts.ravel().tolist(), faces.ravel().tolist()
                world.worldbody.add_geom(name=f"asset/{a['name']}/{k}", type=mujoco.mjtGeom.mjGEOM_MESH, meshname=mesh.name,
                                         pos=p["pos"], quat=p["quat"], rgba=rgba, **hit)
                continue
            size = {"box": [s[0] / 2, s[1] / 2, s[2] / 2], "cylinder": [s[0], s[1] / 2, 0], "sphere": [s[0], 0, 0]}[p["type"]]
            world.worldbody.add_geom(name=f"asset/{a['name']}/{k}", type=kinds[p["type"]], size=size, pos=p["pos"],
                                     quat=p["quat"], rgba=rgba, **hit)


class MujocoRobot:
    def __init__(self, cfg: Config, log=print, shared: dict | None = None):
        """shared: one of robotnode cell's robots {"m", "d", "ns", "built": build_model's for ns}: the model is the
        cell's, stepped by the cell (step() does nothing), its names under ns/."""
        import mujoco

        from robotnode.actuator import frames, make_motor

        self.mj = mujoco
        self.act_cfg = a = actuator(cfg)
        self.custom = None  # runner.joint_controller: your torque law (plugins.py), explicit: no MuJoCo actuators
        if cfg.runner.joint_controller:
            from robotnode.plugins import load

            base = cfg.folder
            self.custom = load(cfg.runner.joint_controller, base)(cfg, list(cfg.robot.joints))
            if hasattr(self.custom, "reset"):
                self.custom.reset()
            log(f"[mujoco] joint controller: {cfg.runner.joint_controller} (the torque each step, clipped to the "
                "effort limits)")
        self.implicit = a["kind"] in ("implicit", "stepper") and self.custom is None
        self.stepper = a["kind"] == "stepper" and self.custom is None
        if self.stepper:
            from robotnode.actuator import StepperTarget

            self.stepper = StepperTarget(a, float(cfg.runner.dt))
        if shared is None:
            self.ns, self.shared = "robot", False
            self.m, self.d, self.qa, self.da, self.act, self.info = build(cfg, self.implicit, log)
        else:
            if shared["implicit"] != self.implicit:
                raise ValueError(f"{cfg.robot.name}: the cell built it {'implicit' if shared['implicit'] else 'explicit'}")
            self.ns, self.shared = shared["ns"], True
            r = shared["built"]
            self.m, self.d, self.qa, self.da, self.act, self.info = shared["m"], shared["d"], r["qa"], r["da"], r["act"], r["info"]
        self._act = np.asarray(self.act if self.implicit else [], int)
        self._bodies = np.array([b for b in range(1, self.m.nbody) if self.m.body(b).name.startswith(f"{self.ns}/")], int)
        for w in self.info["warnings"]:
            log(f"[mujoco] {w}")
        self.names, self.dt = list(cfg.robot.joints), float(cfg.runner.dt)
        from robotnode.assets import world_sensors

        self._beams = world_sensors(cfg.world)  # the world's IR sensors and laser banners
        self._rays = [(w["kind"], w["beams"], [(np.asarray(a, float), np.subtract(b, a) / float(np.linalg.norm(np.subtract(b, a))))
                                               for a, b in w["beams"]]) for w in self._beams]   # each beam's start and direction
        self._cast = {} if shared is None else shared.setdefault("cast", {})   # the beams' values now (sensors): one for a cell's robots
        self._sensor_ids = [mujoco.mj_name2id(self.m, mujoco.mjtObj.mjOBJ_SENSOR, f"{self.ns}/sensor/{sd.name}/{p}")
                            for sd in cfg.sensors for p in ("a", "b")]
        self.kp, self.kd = a["kp"], a["kd"]  # the runner's gains when a command has none
        self.effort = a["effort_limit"]
        self.mech = read(cfg.robot.urdf)
        self.G = self.mech.motor_matrix(cfg.robot.joints)   # motor angles = G q (None: each motor its own joint)
        if self.G is not None:
            if a["kind"] != "implicit" or self.custom is not None or np.any(np.asarray(a["encoder_bias"], float)):
                raise ValueError("coupled motors (a linkage or belt over two joints): actuator kind implicit only, no joint_controller, "
                                 "no encoder_bias")
            self.Gti = np.linalg.inv(self.G.T)
        self.enc_offset, self.shift = frames(a["encoder_bias"], a["bias_convention"])
        m = self.m
        m.dof_armature[self.da] = a["armature"]
        m.dof_damping[self.da] = a["damping"]
        m.dof_frictionloss[self.da] = a["friction_static"]   # (at rest; a turning joint: _stribeck)
        self._rub, self._rub0 = None, None
        self._rub_at, self._rub_flat = None, False   # _stribeck: the pair last looked at, whether its two frictions are equal
        # Coulomb's dry friction: MuJoCo's default soft constraint (solref 0.02 s) makes a joint's friction grow with its speed like a heavy
        # damper below a speed set by its inertia, so an arm crept for seconds toward its rest and a light wrist turning slowly felt a fraction
        # of its friction. A stiff constraint (2 steps) makes it stick below the friction and slip at full friction above, as the analyses take
        # it (the Drive study's back-drive, drive_verify's breakaway). Joint limits keep theirs (jnt_solref).
        m.dof_solref[self.da] = [2.0 * float(m.opt.timestep), 1.0]
        m.dof_solimp[self.da] = [0.9999, 0.9999, 0.001, 0.5, 2.0]
        if self.G is not None:   # a coupled motor's rotor and friction turn with the motor, not with its joint
            for k, j in enumerate(cfg.robot.joints):
                if j in self.mech.couplings:
                    t = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_TENDON, f"{self.ns}/{j}")
                    m.tendon_armature[t], m.tendon_damping[t], m.tendon_frictionloss[t] = a["armature"][k], a["damping"][k], a["friction_static"][k]
                    m.tendon_solref_fri[t], m.tendon_solimp_fri[t] = [2.0 * float(m.opt.timestep), 1.0], [0.9999, 0.9999, 0.001, 0.5, 2.0]
                    m.dof_armature[self.da[k]] = m.dof_damping[self.da[k]] = m.dof_frictionloss[self.da[k]] = 0.0
        self._followers = []   # (qpos, leader's qpos, multiplier, offset): put where the leader says at a start or a reset
        for f in self.mech.led(cfg.robot.joints):
            lead, mul, off = self.mech.followers[f]
            i = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_JOINT, f"{self.ns}/{f}")
            self._followers.append((int(m.jnt_qposadr[i]), int(self.qa[self.names.index(lead)]), mul, off, int(m.jnt_dofadr[i])))
        for i in range(m.neq):   # the loops' pins and the belts' teeth: as stiff as the step allows
            if (m.equality(i).name or "").startswith(f"{self.ns}/loop/") or self._ties_follower(i):
                m.eq_solref[i], m.eq_solimp[i] = [2.0 * float(m.opt.timestep), 1.0], [0.9999, 0.9999, 0.001, 0.5, 2.0]
        if self.implicit:
            for k, i in enumerate(self.act):
                if np.isfinite(self.effort[k]):
                    m.actuator_forcelimited[i] = 1
                    m.actuator_forcerange[i] = [-self.effort[k], self.effort[k]]
            self.motor = None
        else:
            self.motor = make_motor(a, self.enc_offset, self.dt)
        self.tau = np.zeros(len(self.names))
        self.d.qpos[self.qa] = np.asarray(cfg.robot.initial, float) + self.shift  # initial: the encoder's angles
        self._place_followers()
        mujoco.mj_forward(self.m, self.d)
        held = self._hold_passive()
        if held:
            log(f"[mujoco] {', '.join(held)}: not driven by the config, held where the controller's model has them (0, a stiff damped spring)")
        if not self.implicit:  # explicit damping is stable while kd dt / I < 2 (I: the joint's inertia + armature)
            M = np.zeros((m.nv, m.nv))
            mujoco.mj_fullM(m, self.d, M)
            ratio = a["kd"] * self.dt / np.diag(M)[self.da]
            bad = [f"{j} {r:.2g}" for j, r in zip(self.names, ratio) if r > 1.0]
            if bad:
                log(f"[mujoco] explicit PD: kd dt / inertia over 1 ({', '.join(bad)}; unstable over 2, the torque "
                    f"chatters between its limits): give the joints their armature, a smaller dt, or kind implicit")
        log(f"[mujoco] {cfg.robot.name}: {self.info['mass']:.2f} kg, actuator {a['name']} ({a['kind']}), "
            f"self-contacts {'on' if self.info['self_contacts'] else 'off'}")

    def _ties_follower(self, i: int) -> bool:
        m = self.m
        return int(m.eq_type[i]) == int(self.mj.mjtEq.mjEQ_JOINT) and int(m.jnt_dofadr[m.eq_obj1id[i]]) in {f[4] for f in self._followers}

    def _place_followers(self) -> None:
        for qa, lead, mul, off, dof in self._followers:
            self.d.qpos[qa], self.d.qvel[dof] = mul * self.d.qpos[lead] + off, 0.0

    def loop_error(self) -> dict[str, float]:
        """How far the two points of each closed loop are apart now (m): the simulator's constraint error."""
        out = {}
        for x in self.mech.loops:
            a, b = (self.d.site(f"{self.ns}/loop/{x['name']}/{k}").xpos for k in "ab")
            out[x["name"]] = float(np.linalg.norm(a - b))
        return out

    def motor_torque(self) -> np.ndarray:
        """Each motor's torque at its gearbox output, N m (joint order; a coupled motor's is not its joint's)."""
        return self.d.actuator_force[self.act].copy() if self.implicit else self.tau.copy()

    def _hold_passive(self) -> list[str]:
        """The robot's joints the config does not drive (a gripper's fingers): held at 0 (inside their range), where the controller's and the
        analyses' model (Pinocchio's reduced model) locks them, by a stiff critically damped spring (about 0.25/dt rad/s). Left free they
        would slide as the arm moves and rest at their limits, and the arm's measured torque would differ from what the model says."""
        import mujoco

        m, d = self.m, self.d
        mine = set(int(b) for b in self._bodies)
        driven = set(int(x) for x in np.atleast_1d(self.da))
        diag = np.zeros(m.nv)
        for c in range(m.nv):   # the mass matrix's diagonal (M e_c)
            e, out = np.zeros(m.nv), np.zeros(m.nv)
            e[c] = 1.0
            mujoco.mj_mulM(m, d, out, e)
            diag[c] = out[c]
        w = 0.25 / float(m.opt.timestep)
        held = []
        for j in range(m.njnt):
            if int(m.jnt_bodyid[j]) not in mine or int(m.jnt_type[j]) not in (2, 3):   # slide, hinge
                continue
            dof, qa = int(m.jnt_dofadr[j]), int(m.jnt_qposadr[j])
            if dof in driven or dof in {f[4] for f in self._followers}:   # a follower moves with its leader
                continue
            x0 = float(np.clip(0.0, *m.jnt_range[j])) if m.jnt_limited[j] else 0.0
            mi = max(float(diag[dof]), 1e-6)
            m.jnt_stiffness[j] = mi * w * w
            m.qpos_spring[qa] = x0
            m.dof_damping[dof] = 2.0 * mi * w
            d.qpos[qa], d.qvel[dof] = x0, 0.0
            held.append(m.joint(j).name.split("/")[-1])
        if held:
            mujoco.mj_forward(m, d)
        return held

    def state(self):
        d = self.d
        tau = d.actuator_force[self.act] if self.implicit else self.tau
        tau = (tau if self.G is None else self.G.T @ tau) + (d.qfrc_applied[self.da] if self.implicit else 0.0)
        return float(d.time), d.qpos[self.qa] - self.shift, d.qvel[self.da].copy(), np.array(tau, float)

    def set_state(self, q: np.ndarray) -> None:
        """The joints put at q (the encoder's angles), at rest: a reset, not a motion."""
        self._cast.clear()   # the arm stands elsewhere: the beams again
        self.d.qpos[self.qa] = np.asarray(q, float) + self.shift
        self.d.qvel[self.da] = 0.0
        self._place_followers()
        if self.motor is not None and hasattr(self.motor, "reset"):
            self.motor.reset()
        self.mj.mj_forward(self.m, self.d)

    def sensors(self) -> np.ndarray:
        """The config's sensors now, in cfg.sensor_channels() order: the robot's (MuJoCo's: the site's frame;
        force_torque: from the link to its parent), then the world's beams (mj_ray against every geom)."""
        out = []
        for name in self._sensor_ids:
            a = self.m.sensor_adr[name]
            out.append(self.d.sensordata[a:a + 3])
        if self._beams:
            t = float(self.d.time)
            if not self.shared or self._cast.get("t") != t or self._cast.get("beams") != self._beams:
                self._cast.update(t=t, beams=self._beams, values=self._cast_beams())   # (a cell's robots: one world, cast once a step)
            out.append(self._cast["values"])
        return np.concatenate(out) if out else np.zeros(0)

    def _cast_beams(self) -> np.ndarray:
        from robotnode.assets import beam_values

        gid, out = np.zeros(1, np.int32), []
        for kind, beams, rays in self._rays:
            hits = [self.mj.mj_ray(self.m, self.d, a, u, None, 1, -1, gid) for a, u in rays]
            out += beam_values(kind, beams, [float(h) if h >= 0 else np.nan for h in hits])
        return np.asarray(out, float)

    def apply(self, q, dq, tau_ff, kp, kd) -> None:
        """q (the encoder's angle), dq, tau_ff, kp, kd per joint; q NaN or kp 0: no position term."""
        m, d = self.m, self.d
        self._stribeck()
        if self.stepper:   # open loop: the steps to the commanded angle, held by the detent; the command's gains and torque unused
            q = self.stepper(q)
            kp, kd, tau_ff = self.stepper.kp, self.stepper.kd, np.zeros_like(tau_ff)
        if self.G is not None:   # the joints' command as the motors': angles G q (NaN where a joint has none), torques G^-T tau
            q, dq, tau_ff = self.G @ q, self.G @ dq, self.Gti @ tau_ff
        pos = np.isfinite(q) & (kp > 0)
        if self.implicit:
            a, push = self._act, kd * dq + tau_ff
            gain = np.where(pos, kp, 0.0)
            m.actuator_gainprm[a, 0] = gain
            m.actuator_biasprm[a, 0], m.actuator_biasprm[a, 1], m.actuator_biasprm[a, 2] = 0.0, -gain, -kd
            d.ctrl[a] = np.where(pos, q - self.enc_offset + push / np.where(pos, kp, 1.0), 0.0)   # (no position term: 0, the torque below)
            rest = np.where(pos, 0.0, push)
            d.qfrc_applied[self.da] = rest if self.G is None else self.G.T @ rest
            return
        qs, dqs = d.qpos[self.qa], d.qvel[self.da]
        if self.custom is not None:
            from robotnode.link import Command

            cmd = Command(t=float(d.time), q=np.where(pos, q, np.nan), dq=dq, tau_ff=tau_ff, kp=kp, kd=kd, wall=0.0)
            tau = np.asarray(self.custom(float(d.time), qs + self.enc_offset, dqs.copy(), cmd), float)
            if tau.shape != (len(self.names),) or not np.all(np.isfinite(tau)):
                raise ValueError(f"runner.joint_controller returned {tau!r}: one finite torque per joint")
            self.tau = np.clip(tau, -self.effort, self.effort)
            d.qfrc_applied[self.da] = self.tau
            return
        target = np.where(pos, q, qs + self.enc_offset)
        _, _, self.tau = self.motor(target, qs, dqs, dq_target=dq, tau_ff=tau_ff, kp=np.where(pos, kp, 0.0), kd=kd)
        d.qfrc_applied[self.da] = self.tau

    def step(self) -> None:
        if not self.shared:  # (in robotnode cell the cell steps every robot and the line at once)
            self.mj.mj_step(self.m, self.d)

    def contacts(self) -> list[tuple[str, str, float]]:
        """The robot's own bodies touching now: (body, body, depth m)."""
        m, d = self.m, self.d
        mine = set(self._bodies.tolist())
        return [(m.body(int(m.geom_bodyid[c.geom1])).name, m.body(int(m.geom_bodyid[c.geom2])).name, float(-c.dist))
                for c in d.contact[:d.ncon] if c.dist < 0 and not c.exclude
                and int(m.geom_bodyid[c.geom1]) in mine and int(m.geom_bodyid[c.geom2]) in mine]

    def world_contacts(self) -> list[tuple[str, str, float]]:
        """The robot touching the world's objects or the ground: (link, object, depth m)."""
        m, d = self.m, self.d
        mine = set(self._bodies.tolist())
        out = []
        for c in d.contact[:d.ncon]:
            if c.dist >= 0:
                continue
            g = [c.geom1, c.geom2]
            w = [k for k in (0, 1) if m.geom_bodyid[g[k]] == 0]
            if len(w) == 1 and int(m.geom_bodyid[g[1 - w[0]]]) in mine:
                out.append((m.body(int(m.geom_bodyid[g[1 - w[0]]])).name.split("/", 1)[-1],
                            m.geom(int(g[w[0]])).name.split("/", 1)[-1], float(-c.dist)))
        return out

    def body_pos(self, link: str) -> np.ndarray:
        """A link's position in the world (a check on the controller's kinematics)."""
        b = self.mj.mj_name2id(self.m, self.mj.mjtObj.mjOBJ_BODY, f"{self.ns}/{link}")
        if b < 0:
            raise KeyError(link)
        return self.d.xpos[b].copy()

    def link_frame(self, link: str):
        """A link's frame in the world: its origin (3,), rotation (3, 3) and centre of mass (3,): a force at a point of the link
        is a force and a torque about the centre of mass (xfrc_applied's point). An unknown link: KeyError."""
        b = self.mj.mj_name2id(self.m, self.mj.mjtObj.mjOBJ_BODY, f"{self.ns}/{link}")
        if b < 0:
            raise KeyError(f"no body {link} in the simulator (links fixed to their parent are merged)")
        return self.d.xpos[b].copy(), self.d.xmat[b].reshape(3, 3).copy(), self.d.xipos[b].copy()

    def point_motion(self, link: str, point, u) -> tuple[float, float | None]:
        """A point of a link (world, m) along the unit direction u: its speed (m/s) and its apparent mass (kg), 1 / (a M^-1 a) with a = J^T u,
        the rotors' inertia in M; None where a force along u cannot move it."""
        m, d = self.m, self.d
        b = self.mj.mj_name2id(m, self.mj.mjtObj.mjOBJ_BODY, f"{self.ns}/{link}")
        J, w = np.zeros((3, m.nv)), np.zeros((1, m.nv))
        self.mj.mj_jac(m, d, J, None, np.asarray(point, float), b)
        a = np.asarray(u, float) @ J
        self.mj.mj_solveM(m, d, w, a[None])
        aw = float(a @ w[0])
        return float(a @ d.qvel), 1.0 / aw if aw > 1e-9 else None

    V_STICK = 0.01   # rad/s: about this fast a joint has left its static friction and drags with the dynamic one

    def _stribeck(self) -> None:
        """MuJoCo has one dry friction a joint. Where the static and the dynamic one differ, it is set each step from the joint's speed v:
        dynamic + (static - dynamic) exp(-(v / V_STICK)^2), the Stribeck curve."""
        if self._rub0 is None:   # the actuator's, once
            a = self.act_cfg
            self._rub0 = self._rub = (np.asarray(a["friction_static"], float), np.asarray(a["friction"], float))
        s, k = self._rub
        if self._rub is not self._rub_at:   # set anew (a friction test): is there anything to do each step?
            self._rub_at, self._rub_flat = self._rub, np.array_equal(s, k)
        if self._rub_flat:
            return
        v = self.d.qvel[self.da] if self.G is None else self.G @ self.d.qvel[self.da]
        self._set_loss(k + (s - k) * np.exp(-((v / self.V_STICK) ** 2)))

    def _set_loss(self, f) -> None:
        m = self.m
        for k, j in enumerate(self.names):
            if self.G is not None and j in self.mech.couplings:   # a coupled motor's: on its tendon
                m.tendon_frictionloss[self.mj.mj_name2id(m, self.mj.mjtObj.mjOBJ_TENDON, f"{self.ns}/{j}")] = f[k]
            else:
                m.dof_frictionloss[self.da[k]] = f[k]

    def set_friction(self, static, dynamic=None) -> None:
        """The drives' dry friction (N m per joint) instead of the actuator's: static, and dynamic (none: the same); static None: the actuator's again."""
        self._stribeck()
        self._rub = self._rub0 if static is None else (np.asarray(static, float), np.asarray(static if dynamic is None else dynamic, float))
        self._set_loss(self._rub[0])

    def carry(self) -> None:
        """This step without the drives: only the arm's own weight (and its springs' pull) is carried, so its joints' friction alone holds it."""
        m, d = self.m, self.d
        for a in (self.act if self.implicit else ()):
            m.actuator_gainprm[a, 0], m.actuator_biasprm[a, :3], d.ctrl[a] = 0.0, 0.0, 0.0
        self.tau = np.zeros(len(self.names))
        d.qfrc_applied[self.da] = (d.qfrc_bias - d.qfrc_spring - d.qfrc_gravcomp)[self.da]

    def push_torque(self, link: str, point, force) -> np.ndarray:
        """The torque (N m per joint) a force (N, world) at a point of a link (world, m) puts on the joints."""
        b, out = self.mj.mj_name2id(self.m, self.mj.mjtObj.mjOBJ_BODY, f"{self.ns}/{link}"), np.zeros(self.m.nv)
        self.mj.mj_applyFT(self.m, self.d, np.asarray(force, float), np.zeros(3), np.asarray(point, float), b, out)
        return out[self.da]

    def set_wrenches(self, wrenches: dict) -> None:
        """External force and torque on links ({link: (force (3,), torque (3,))}, the world frame, at each body's
        centre of mass), in place of the last ones: MuJoCo's xfrc_applied. An unknown link: KeyError."""
        ids = {}
        for link in wrenches:
            b = self.mj.mj_name2id(self.m, self.mj.mjtObj.mjOBJ_BODY, f"{self.ns}/{link}")
            if b < 0:
                raise KeyError(f"no body {link} in the simulator (links fixed to their parent are merged)")
            ids[link] = b
        self.d.xfrc_applied[self._bodies] = 0.0  # its own bodies only (a cell: the others' and the parcels' stay)
        for link, (f, tau) in wrenches.items():
            self.d.xfrc_applied[ids[link], :3] += np.asarray(f, float)
            self.d.xfrc_applied[ids[link], 3:] += np.asarray(tau, float)

    def close(self) -> None:
        pass


def urdf_limits(cfg: Config) -> tuple[np.ndarray, np.ndarray]:
    """The URDF's effort (N m) and velocity (rad/s) limits in joint order (inf where it has none)."""
    import xml.etree.ElementTree as ET

    eff, vel = {}, {}
    for j in ET.parse(cfg.robot.urdf).getroot().iterfind("joint"):
        e = j.find("limit")
        if e is not None:
            if e.get("effort"):
                eff[j.get("name")] = float(e.get("effort"))
            if e.get("velocity"):
                vel[j.get("name")] = float(e.get("velocity"))
    return (np.array([eff.get(j, np.inf) for j in cfg.robot.joints]),
            np.array([vel.get(j, np.inf) for j in cfg.robot.joints]))
