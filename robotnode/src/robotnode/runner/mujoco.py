"""The robot in MuJoCo: the URDF (dryrun's import: meshes converted, the visuals' materials), on a fixed base, each
joint driven like a robot's servo.

Each joint's command tau = kp (q* - q) + kd (dq* - dq) + tau_ff is a MuJoCo position actuator: control
q* + (kd dq* + tau_ff) / kp, gain kp, bias -kp q - kd dq, clamped to the joint's effort limit. So the damping is in
the actuator, which the implicitfast integrator treats implicitly: a stiff servo on a light wrist stays stable at
the time step. A joint with no target angle (or kp 0) gets kd's damping and the torque as an applied force.
"""

from __future__ import annotations

from pathlib import Path

import numpy as np

from robotnode.config import Config


def build(cfg: Config):
    """(model, data, qpos addresses, dof addresses, actuator ids) for the config's robot."""
    import mujoco

    from dryrun.urdf.mujoco import load_robot

    world = mujoco.MjSpec()
    world.modelname = cfg.robot.name
    world.compiler.fusestatic = False
    world.option.timestep = cfg.runner.dt
    world.option.integrator = mujoco.mjtIntegrator.mjINT_IMPLICITFAST
    spec, _, warnings = load_robot(Path(cfg.robot.urdf), "fixed")
    frame = world.worldbody.add_frame(pos=cfg.robot.base_pos)
    world.attach(spec, prefix="robot/", frame=frame)
    for j in cfg.robot.joints:
        a = world.add_actuator(name=f"servo/{j}", target=f"robot/{j}", trntype=mujoco.mjtTrn.mjTRN_JOINT)
        a.gaintype = mujoco.mjtGain.mjGAIN_FIXED
        a.biastype = mujoco.mjtBias.mjBIAS_AFFINE
    # No contact between a link and its parent. MuJoCo filters parent-child pairs, but not when the parent is welded
    # to the world (a fixed base's links): the UR5e's shoulder sits 0.5 mm into base_link_inertia and was locked.
    m = world.compile()
    for b in range(2, m.nbody):
        p = m.body_parentid[b]
        if p > 0:
            world.add_exclude(bodyname1=m.body(p).name, bodyname2=m.body(b).name)
    m = world.compile()
    d = mujoco.MjData(m)
    jid = [mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_JOINT, f"robot/{j}") for j in cfg.robot.joints]
    missing = [j for j, i in zip(cfg.robot.joints, jid) if i < 0]
    if missing:
        raise ValueError(f"{cfg.robot.urdf}: no joint {', '.join(missing)} in MuJoCo")
    qa = np.array([m.jnt_qposadr[i] for i in jid])
    da = np.array([m.jnt_dofadr[i] for i in jid])
    act = np.array([mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_ACTUATOR, f"servo/{j}") for j in cfg.robot.joints])
    return m, d, qa, da, act, warnings


class MujocoRobot:
    def __init__(self, cfg: Config, log=print):
        import mujoco

        self.mj = mujoco
        self.m, self.d, self.qa, self.da, self.act, warnings = build(cfg)
        for w in warnings:
            log(f"[mujoco] {w}")
        self.names, self.dt = list(cfg.robot.joints), float(cfg.runner.dt)
        effort = []
        for j in cfg.robot.joints:  # the URDF's effort limit, as the actuator's force range
            jid = mujoco.mj_name2id(self.m, mujoco.mjtObj.mjOBJ_JOINT, f"robot/{j}")
            lim = self.m.jnt_actfrcrange[jid] if self.m.jnt_actfrclimited[jid] else None
            effort.append(np.inf if lim is None else float(lim[1]))
        self.effort = _urdf_effort(cfg) if not np.isfinite(effort).any() else np.array(effort)
        for k, a in enumerate(self.act):
            if np.isfinite(self.effort[k]):
                self.m.actuator_forcelimited[a] = 1
                self.m.actuator_forcerange[a] = [-self.effort[k], self.effort[k]]
        self.d.qpos[self.qa] = cfg.robot.initial
        mujoco.mj_forward(self.m, self.d)

    def state(self):
        d = self.d
        return float(d.time), d.qpos[self.qa].copy(), d.qvel[self.da].copy(), d.actuator_force[self.act].copy()

    def apply(self, q, dq, tau_ff, kp, kd) -> None:
        m, d = self.m, self.d
        pos = np.isfinite(q) & (kp > 0)
        for k, a in enumerate(self.act):
            if pos[k]:
                m.actuator_gainprm[a, 0] = kp[k]
                m.actuator_biasprm[a, :3] = [0.0, -kp[k], -kd[k]]
                d.ctrl[a] = q[k] + (kd[k] * dq[k] + tau_ff[k]) / kp[k]
            else:
                m.actuator_gainprm[a, 0] = 0.0
                m.actuator_biasprm[a, :3] = [0.0, 0.0, -kd[k]]
                d.ctrl[a] = 0.0
        d.qfrc_applied[self.da] = np.where(pos, 0.0, kd * dq + tau_ff)

    def step(self) -> None:
        self.mj.mj_step(self.m, self.d)

    def body_pos(self, link: str) -> np.ndarray:
        """A link's position in the world (a check on the controller's kinematics)."""
        b = self.mj.mj_name2id(self.m, self.mj.mjtObj.mjOBJ_BODY, f"robot/{link}")
        if b < 0:
            raise KeyError(link)
        return self.d.xpos[b].copy()

    def close(self) -> None:
        pass


def _urdf_effort(cfg: Config) -> np.ndarray:
    import xml.etree.ElementTree as ET

    lim = {}
    for j in ET.parse(cfg.robot.urdf).getroot().iterfind("joint"):
        e = j.find("limit")
        if e is not None and e.get("effort"):
            lim[j.get("name")] = float(e.get("effort"))
    return np.array([lim.get(j, np.inf) for j in cfg.robot.joints])
