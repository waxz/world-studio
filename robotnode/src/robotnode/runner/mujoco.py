"""The robot in MuJoCo: the URDF (robotnode.urdf's import: meshes converted, the visuals' materials), on a fixed base, its
joints driven by the config's actuator (runner.actuator: robotnode.actuator's ActuatorSpec, Isaac Lab's models), as
dryrun's MuJoCo backend drives them (the code copied here, robotnode needs no dryrun):

  implicit     each joint a MuJoCo position actuator: control q* + (kd dq* + tau_ff) / kp, gain kp, bias -kp q - kd dq,
               force range +-effort_limit. The PD is inside the step (implicit in kd with the implicitfast
               integrator), so a stiff servo on a light wrist stays stable at the time step. The default.
  pd_dc_motor  explicit: robotnode.actuator's DCMotorPD each step (PD on the encoder's angle, the DC motor's torque-speed line,
               the effort limit, a torque delay of delay_steps), applied as a joint torque.

Both: the joints' armature, viscous damping and Coulomb friction (dof_armature, dof_damping, dof_frictionloss), the
encoder bias (the angle published is the encoder's: PACE's conventions, robotnode.actuator.frames). A joint commanded
with no target angle (or kp 0) gets only kd's damping and the feed-forward torque.

Self-contacts (runner.collision.simulator): off, no pair of the robot's own bodies collides (MuJoCo collides a mesh's
convex hull, so concave links meet where the real ones do not; the runner's Coal check judges instead). On, every pair
but a link and its parent (MuJoCo filters those, but not when the parent is welded to the world, a fixed base's links:
the UR5e's shoulder sits 0.5 mm into base_link_inertia and was locked) and pairs already touching at the start pose.
"""

from __future__ import annotations

from pathlib import Path

import numpy as np

from robotnode.config import Config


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


def build(cfg: Config, implicit: bool, log=print):
    """(model, data, qpos addresses, dof addresses, actuator ids or None, info) for the config's robot."""
    import mujoco

    from robotnode.urdf.mujoco import load_robot

    def make(exclude):
        world = mujoco.MjSpec()
        world.modelname = cfg.robot.name
        world.compiler.fusestatic = False  # every link a body: no mass merged into the world
        world.option.timestep = cfg.runner.dt
        world.option.integrator = mujoco.mjtIntegrator.mjINT_IMPLICITFAST
        spec, _, warnings = load_robot(Path(cfg.robot.urdf), "fixed")
        frame = world.worldbody.add_frame(pos=cfg.robot.base_pos)
        world.attach(spec, prefix="robot/", frame=frame)
        add_world(world, cfg)
        add_sensors(world, cfg)
        for a, b in exclude:
            world.add_exclude(bodyname1=a, bodyname2=b)
        if implicit:
            for j in cfg.robot.joints:
                world.add_actuator(name=f"servo/{j}", target=f"robot/{j}", trntype=mujoco.mjtTrn.mjTRN_JOINT,
                                   gaintype=mujoco.mjtGain.mjGAIN_FIXED, biastype=mujoco.mjtBias.mjBIAS_AFFINE)
        return world.compile(), warnings

    m, warnings = make([])
    robot = sorted({m.body(int(m.geom_bodyid[g])).name for g in range(m.ngeom)
                    if (m.geom_contype[g] or m.geom_conaffinity[g]) and int(m.geom_bodyid[g]) > 0})
    if not cfg.runner.collision.simulator:
        exclude = [(a, b) for i, a in enumerate(robot) for b in robot[i + 1:]]
    else:
        exclude = [(m.body(int(m.body_parentid[b])).name, m.body(b).name) for b in range(2, m.nbody)
                   if m.body_parentid[b] > 0]
    m, _ = make(exclude)
    jid = [mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_JOINT, f"robot/{j}") for j in cfg.robot.joints]
    missing = [j for j, i in zip(cfg.robot.joints, jid) if i < 0]
    if missing:
        raise ValueError(f"{cfg.robot.urdf}: no joint {', '.join(missing)} in MuJoCo")
    qa = np.array([m.jnt_qposadr[i] for i in jid])
    da = np.array([m.jnt_dofadr[i] for i in jid])
    start = []
    if cfg.runner.collision.simulator:  # pairs already touching at the start: shapes built overlapping at a joint
        d = mujoco.MjData(m)
        d.qpos[qa] = cfg.robot.initial
        mujoco.mj_forward(m, d)
        start = sorted({tuple(sorted((m.body(int(m.geom_bodyid[c.geom1])).name, m.body(int(m.geom_bodyid[c.geom2])).name)))
                        for c in d.contact[:d.ncon] if c.dist < 0 and not c.exclude})
        if start:
            m, _ = make(exclude + start)
            log(f"[mujoco] touching at the start, excluded: {'; '.join(f'{a} - {b}' for a, b in start)}")
    act = (np.array([mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_ACTUATOR, f"servo/{j}") for j in cfg.robot.joints])
           if implicit else None)
    info = {"warnings": warnings, "self_contacts": cfg.runner.collision.simulator, "excluded_at_start": start,
            "mass": float(m.body_subtreemass[0])}
    return m, mujoco.MjData(m), qa, da, act, info


SENSOR_TYPES = {"force_torque": ("FORCE", "TORQUE"), "imu": ("ACCELEROMETER", "GYRO")}


def add_sensors(world, cfg: Config) -> None:
    """The config's sensors: a site at each one's link (its frame), MuJoCo's sensors on it (3 values each)."""
    import mujoco

    for sd in cfg.sensors:
        body = world.body(f"robot/{sd.link}")
        if body is None:
            raise ValueError(f"sensors: {sd.name}: no link {sd.link} in MuJoCo")
        site = body.add_site(name=f"sensor/{sd.name}", size=[0.005, 0.005, 0.005])
        for part, kind in zip(("a", "b"), SENSOR_TYPES[sd.kind]):
            world.add_sensor(name=f"sensor/{sd.name}/{part}", type=getattr(mujoco.mjtSensor, f"mjSENS_{kind}"),
                             objtype=mujoco.mjtObj.mjOBJ_SITE, objname=site.name)


def add_world(world, cfg: Config) -> None:
    """The config's world: a ground plane at z = 0 and the objects, fixed geoms of the world body (collision false:
    seen, not touched). MuJoCo's sizes are half-lengths."""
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

    for a in placed(cfg.world):  # the asset library's equipment: its parts, fixed in the world
        for k, p in enumerate(a["parts"]):
            s = p["size"]
            size = {"box": [s[0] / 2, s[1] / 2, s[2] / 2], "cylinder": [s[0], s[1] / 2, 0], "sphere": [s[0], 0, 0]}[p["type"]]
            rgba = (list(p["rgba"]) + [1.0])[:4] if p["draw"] else [0, 0, 0, 0]
            world.worldbody.add_geom(name=f"asset/{a['name']}/{k}", type=kinds[p["type"]], size=size, pos=p["pos"],
                                     quat=p["quat"], rgba=rgba, contype=1 if p["collide"] else 0,
                                     conaffinity=1 if p["collide"] else 0)


class MujocoRobot:
    def __init__(self, cfg: Config, log=print):
        import mujoco

        from robotnode.actuator import DCMotorPD, frames

        self.mj = mujoco
        self.act_cfg = a = actuator(cfg)
        self.custom = None  # runner.joint_controller: your torque law (plugins.py), explicit: no MuJoCo actuators
        if cfg.runner.joint_controller:
            from robotnode.plugins import load

            base = cfg.path.parent if cfg.path else None
            self.custom = load(cfg.runner.joint_controller, base)(cfg, list(cfg.robot.joints))
            if hasattr(self.custom, "reset"):
                self.custom.reset()
            log(f"[mujoco] joint controller: {cfg.runner.joint_controller} (the torque each step, clipped to the "
                "effort limits)")
        self.implicit = a["kind"] == "implicit" and self.custom is None
        self.m, self.d, self.qa, self.da, self.act, self.info = build(cfg, self.implicit, log)
        for w in self.info["warnings"]:
            log(f"[mujoco] {w}")
        self.names, self.dt = list(cfg.robot.joints), float(cfg.runner.dt)
        from robotnode.assets import world_sensors

        self._beams = world_sensors(cfg.world)  # the world's IR sensors and laser banners
        self._sensor_ids = [mujoco.mj_name2id(self.m, mujoco.mjtObj.mjOBJ_SENSOR, f"sensor/{sd.name}/{p}")
                            for sd in cfg.sensors for p in ("a", "b")]
        self.kp, self.kd = a["kp"], a["kd"]  # the runner's gains when a command has none
        self.effort = a["effort_limit"]
        self.enc_offset, self.shift = frames(a["encoder_bias"], a["bias_convention"])
        m = self.m
        m.dof_armature[self.da] = a["armature"]
        m.dof_damping[self.da] = a["damping"]
        m.dof_frictionloss[self.da] = a["friction"]
        if self.implicit:
            for k, i in enumerate(self.act):
                if np.isfinite(self.effort[k]):
                    m.actuator_forcelimited[i] = 1
                    m.actuator_forcerange[i] = [-self.effort[k], self.effort[k]]
            self.motor = None
        else:
            self.motor = DCMotorPD(a["kp"], a["kd"], a["effort_limit"], a["saturation"], a["velocity_limit"],
                                   a["delay_steps"], self.enc_offset)
        self.tau = np.zeros(len(self.names))
        self.d.qpos[self.qa] = np.asarray(cfg.robot.initial, float) + self.shift  # initial: the encoder's angles
        mujoco.mj_forward(self.m, self.d)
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

    def state(self):
        d = self.d
        tau = d.actuator_force[self.act] + d.qfrc_applied[self.da] if self.implicit else self.tau
        return float(d.time), d.qpos[self.qa] - self.shift, d.qvel[self.da].copy(), np.array(tau, float)

    def sensors(self) -> np.ndarray:
        """The config's sensors now, in cfg.sensor_channels() order: the robot's (MuJoCo's: the site's frame;
        force_torque: from the link to its parent), then the world's beams (mj_ray against every geom)."""
        out = []
        for name in self._sensor_ids:
            a = self.m.sensor_adr[name]
            out.append(self.d.sensordata[a:a + 3])
        if self._beams:
            from robotnode.assets import beam_values

            gid = np.zeros(1, np.int32)
            for w in self._beams:
                hits = []
                for a, b in w["beams"]:
                    v = np.subtract(b, a)
                    L = float(np.linalg.norm(v))
                    d = self.mj.mj_ray(self.m, self.d, np.asarray(a, float), v / L, None, 1, -1, gid)
                    hits.append(float(d) if d >= 0 else np.nan)
                out.append(np.asarray(beam_values(w["kind"], w["beams"], hits), float))
        return np.concatenate(out) if out else np.zeros(0)

    def apply(self, q, dq, tau_ff, kp, kd) -> None:
        """q (the encoder's angle), dq, tau_ff, kp, kd per joint; q NaN or kp 0: no position term."""
        m, d = self.m, self.d
        pos = np.isfinite(q) & (kp > 0)
        if self.implicit:
            for k, a in enumerate(self.act):
                if pos[k]:
                    m.actuator_gainprm[a, 0] = kp[k]
                    m.actuator_biasprm[a, :3] = [0.0, -kp[k], -kd[k]]
                    d.ctrl[a] = q[k] - self.enc_offset[k] + (kd[k] * dq[k] + tau_ff[k]) / kp[k]
                else:
                    m.actuator_gainprm[a, 0] = 0.0
                    m.actuator_biasprm[a, :3] = [0.0, 0.0, -kd[k]]
                    d.ctrl[a] = 0.0
            d.qfrc_applied[self.da] = np.where(pos, 0.0, kd * dq + tau_ff)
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
        self.mj.mj_step(self.m, self.d)

    def contacts(self) -> list[tuple[str, str, float]]:
        """The robot's own bodies touching now: (body, body, depth m)."""
        m, d = self.m, self.d
        return [(m.body(int(m.geom_bodyid[c.geom1])).name, m.body(int(m.geom_bodyid[c.geom2])).name, float(-c.dist))
                for c in d.contact[:d.ncon] if c.dist < 0 and not c.exclude
                and m.geom_bodyid[c.geom1] > 0 and m.geom_bodyid[c.geom2] > 0]

    def world_contacts(self) -> list[tuple[str, str, float]]:
        """The robot touching the world's objects or the ground: (link, object, depth m)."""
        m, d = self.m, self.d
        out = []
        for c in d.contact[:d.ncon]:
            if c.dist >= 0:
                continue
            g = [c.geom1, c.geom2]
            w = [k for k in (0, 1) if m.geom_bodyid[g[k]] == 0]
            if len(w) == 1:
                out.append((m.body(int(m.geom_bodyid[g[1 - w[0]]])).name.split("/", 1)[-1],
                            m.geom(int(g[w[0]])).name.split("/", 1)[-1], float(-c.dist)))
        return out

    def body_pos(self, link: str) -> np.ndarray:
        """A link's position in the world (a check on the controller's kinematics)."""
        b = self.mj.mj_name2id(self.m, self.mj.mjtObj.mjOBJ_BODY, f"robot/{link}")
        if b < 0:
            raise KeyError(link)
        return self.d.xpos[b].copy()

    def set_wrenches(self, wrenches: dict) -> None:
        """External force and torque on links ({link: (force (3,), torque (3,))}, the world frame, at each body's
        centre of mass), in place of the last ones: MuJoCo's xfrc_applied. An unknown link: KeyError."""
        ids = {}
        for link in wrenches:
            b = self.mj.mj_name2id(self.m, self.mj.mjtObj.mjOBJ_BODY, f"robot/{link}")
            if b < 0:
                raise KeyError(f"no body {link} in the simulator (links fixed to their parent are merged)")
            ids[link] = b
        self.d.xfrc_applied[:] = 0.0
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
