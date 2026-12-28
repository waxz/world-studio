"""The robot in Steel: Skild AI's GPU rigid-body solver inside NVIDIA's Newton (newton.solvers.SolverSteel, experimental in
Newton 1.9), on the URDF with a fixed base, the joints driven by the configured actuator, as runner/mujoco.py and isaac.py.

    runner:
      kind: steel
      dt: 0.002
      steel:                     # options (all optional)
        device: cuda:0           # (default: cuda:0 when Warp sees a CUDA card, else cpu: the CPU core solve lacks joint friction)
        substeps: 1              # Steel steps a runner step
        gap: 0.005               # m: contacts are made this far ahead of a touch (Newton's default: 0.1)
        iterations: null         # SolverSteel's sweep iterations (null: its default)
        options: {}              # any other SolverSteel arguments, as they are

The actuator, as the other simulators read it (runner/mujoco.py actuator()):
  implicit (and stepper)   Steel's own joint drive: position and velocity targets with the command's kp and kd, its tau_ff as a joint
                           force; the effort limit is Newton's joint_effort_limit (Steel clamps the drive's explicit part, docs FAQ)
  pd_dc_motor, mit         robotnode's own torque law (actuator.make_motor: the DC line, the MIT drive's quantising and latency) each
                           step, applied as a joint force; Steel's drive off
  armature, damping, friction  Newton's joint_armature, joint_damping, joint_friction (friction rows only when one is above 0)
The world: the ground (a plane) and its objects (boxes, cylinders, spheres, static). Not yet: the asset library's equipment, the
robot's sensors (force-torque, IMU, beams: read as 0), external pushes (the disturb task is refused), loops, couplings and springs
(refused, as Isaac does)."""
from __future__ import annotations

from pathlib import Path

import numpy as np

from robotnode.config import Config
from robotnode.mechanism import only_mujoco


class SteelRobot:
    def __init__(self, cfg: Config, log=print):
        only_mujoco(cfg.robot.urdf, "the Steel runner")
        if cfg.runner.joint_controller:
            raise ValueError("runner.joint_controller: the MuJoCo runner only, for now (runner.kind mujoco)")
        import warp as wp

        import newton
        from newton.solvers import SolverSteel

        from robotnode.actuator import frames, make_motor
        from robotnode.runner.mujoco import actuator
        from robotnode.urdf.prepare import prepare

        wp.config.quiet = True
        self.wp, self.newton, self.log = wp, newton, log
        opts = dict(cfg.runner.steel or {})
        self.names, self.dt = list(cfg.robot.joints), float(cfg.runner.dt)
        self.substeps = max(1, int(opts.get("substeps", 1)))
        dev = str(opts.get("device") or ("cuda:0" if wp.is_cuda_available() else "cpu"))
        n = len(self.names)
        self.act_cfg = a = actuator(cfg)
        self.implicit = a["kind"] in ("implicit", "stepper")
        self.stepper = None
        if a["kind"] == "stepper":
            from robotnode.actuator import StepperTarget

            self.stepper = StepperTarget(a, self.dt)
        self.kp, self.kd = a["kp"], a["kd"]   # (the runner holds with these before the first command)
        self.effort = np.asarray(a["effort_limit"], float)
        self.enc_offset, self.shift = frames(a["encoder_bias"], a["bias_convention"])
        self.motor = None if self.implicit else make_motor(a, self.enc_offset, self.dt)

        prep = prepare(Path(cfg.robot.urdf))
        for w in prep.warnings:
            log(f"[steel] {w}")
        b = newton.ModelBuilder(gravity=(0.0, 0.0, -9.81))
        # contacts are made this far ahead of a touch (Newton's default 0.1 m gave 280 rows between a standing arm and the
        # ground, every step); 5 mm at 1 ms catches a surface coming at 5 m/s
        b.rigid_gap = float(opts.get("gap", 0.005))
        base = [float(x) for x in cfg.robot.base_pos]
        b.add_urdf(str(prep.urdf), xform=wp.transform(base, wp.quat_identity()), floating=False,
                   enable_self_collisions=bool(cfg.runner.collision.simulator))
        labels = [str(s).split("/")[-1] for s in b.joint_label]
        missing = [j for j in self.names if j not in labels]
        if missing:
            raise ValueError(f"robot.joints: {', '.join(missing)} not in {Path(cfg.robot.urdf).name} (Newton read: {', '.join(labels)})")
        jidx = [labels.index(j) for j in self.names]
        self.bodies = [str(s).split("/")[-1] for s in b.body_label]
        # the base is fixed to the world: its collision shapes would only rest on the ground (a contact row each, every step)
        root = int(b.joint_child[labels.index(next(s for s in labels if b.joint_parent[labels.index(s)] == -1))])
        off = int(newton.ShapeFlags.COLLIDE_SHAPES)
        for k, body in enumerate(b.shape_body):
            if int(body) == root:
                b.shape_flags[k] = int(b.shape_flags[k]) & ~off
        self._world(b, cfg)
        self.model = m = b.finalize(device=dev)
        qs, ds = m.joint_q_start.numpy(), m.joint_qd_start.numpy()
        self.qi = np.array([qs[j] for j in jidx])
        self.di = np.array([ds[j] for j in jidx])
        # the drives: Steel's (implicit) or none (the explicit motor's torque as a joint force), the actuator's passive terms
        mode, ke, kd = m.joint_target_mode.numpy(), m.joint_target_ke.numpy(), m.joint_target_kd.numpy()
        mode[self.di] = int(newton.JointTargetMode.POSITION_VELOCITY if self.implicit else newton.JointTargetMode.EFFORT)
        ke[self.di], kd[self.di] = (a["kp"], a["kd"]) if self.implicit else (0.0, 0.0)
        m.joint_target_mode.assign(mode)
        m.joint_target_ke.assign(ke.astype(np.float32))
        m.joint_target_kd.assign(kd.astype(np.float32))
        self.gains = (np.asarray(a["kp"], float).copy(), np.asarray(a["kd"], float).copy())
        for name, key in (("joint_armature", "armature"), ("joint_damping", "damping"), ("joint_friction", "friction")):
            arr = getattr(m, name).numpy()
            arr[self.di] = np.broadcast_to(np.asarray(a.get(key, 0.0), float), (n,))
            getattr(m, name).assign(arr.astype(np.float32))
        eff = m.joint_effort_limit.numpy()
        eff[self.di] = np.where(np.isfinite(self.effort), self.effort, 1e9)
        m.joint_effort_limit.assign(eff.astype(np.float32))
        q = m.joint_q.numpy()
        q[self.qi] = np.asarray(cfg.robot.initial if cfg.robot.initial is not None else np.zeros(n), float) - self.shift
        m.joint_q.assign(q)
        friction = bool(np.any(np.asarray(a.get("friction", 0.0), float) > 0))
        sopts = {"enable_joint_limits": True, "enable_joint_friction": friction and dev != "cpu", **dict(opts.get("options") or {})}
        if opts.get("iterations") is not None:
            sopts["iterations"] = int(opts["iterations"])
        self.solver = SolverSteel(m, **sopts)
        self.collide = bool(cfg.world.ground or cfg.world.objects or cfg.runner.collision.simulator)
        self.pipeline = newton.CollisionPipeline(m) if self.collide else None
        self.contacts_buf = self.pipeline.contacts() if self.collide else None
        self.s0, self.s1, self.ctl = m.state(), m.state(), m.control()
        newton.eval_fk(m, m.joint_q, m.joint_qd, self.s0)
        self.graph = None
        self.t = 0.0
        self.tau = np.zeros(n)
        self._tq, self._tqd, self._f = m.control().joint_target_q.numpy(), m.control().joint_target_qd.numpy(), np.zeros(m.joint_dof_count)
        self._tq[self.di] = q[self.qi]
        self._read()
        self.sensor_count = len(cfg.sensor_channels()) if hasattr(cfg, "sensor_channels") else 0
        if cfg.sensors:
            log(f"[steel] the robot's sensors ({', '.join(s.name for s in cfg.sensors)}) are not read in Steel yet: they report 0")
        if cfg.world.assets:
            log(f"[steel] the world's assets ({len(cfg.world.assets)}) are not built in Steel yet: only the ground and the objects")
        log(f"[steel] {cfg.robot.name}: {float(m.body_mass.numpy().sum()):.2f} kg, {n} joints driven ({a['kind']}), on {dev}"
            + (", self-contacts on" if cfg.runner.collision.simulator else ""))

    def _world(self, b, cfg) -> None:
        """The ground and the world's static objects (boxes, cylinders, spheres)."""
        wp = self.wp
        from robotnode.world import rpy_quat

        if cfg.world.ground:
            b.add_ground_plane()
        for o in cfg.world.objects:
            q = rpy_quat(o.rpy)   # w x y z
            x = wp.transform([float(v) for v in o.pos], wp.quat(float(q[1]), float(q[2]), float(q[3]), float(q[0])))
            sc = self.newton.ModelBuilder.ShapeConfig(has_shape_collision=bool(o.collision))
            s = [float(v) for v in o.size]
            if o.shape == "box":
                b.add_shape_box(-1, xform=x, hx=s[0] / 2, hy=s[1] / 2, hz=s[2] / 2, cfg=sc)
            elif o.shape == "cylinder":
                b.add_shape_cylinder(-1, xform=x, radius=s[0], half_height=s[1] / 2, cfg=sc)
            else:
                b.add_shape_sphere(-1, xform=x, radius=s[0], cfg=sc)

    def _read(self) -> None:
        q, dq = self.s0.joint_q.numpy(), self.s0.joint_qd.numpy()
        self.q, self.dq = q[self.qi].astype(float), dq[self.di].astype(float)

    # ---- the runner's calls ------------------------------------------------------------------------------------------
    def state(self):
        return self.t, self.q - self.shift + 0.0, self.dq.copy(), self.tau.copy()

    def set_state(self, q: np.ndarray) -> None:
        """The joints at q (a reset), at rest."""
        jq, jqd = self.model.joint_q.numpy(), self.model.joint_qd.numpy()
        jq[self.qi] = np.asarray(q, float) - self.shift
        jqd[:] = 0.0
        self.s0.joint_q.assign(jq.astype(np.float32))
        self.s0.joint_qd.assign(jqd.astype(np.float32))
        self.newton.eval_fk(self.model, self.s0.joint_q, self.s0.joint_qd, self.s0)
        self._tq[self.di] = jq[self.qi]
        self._read()

    def sensors(self) -> np.ndarray:
        return np.zeros(self.sensor_count)

    def apply(self, q, dq, tau_ff, kp, kd) -> None:
        """q (the encoder's angle), dq, tau_ff, kp, kd per joint; q NaN or kp 0: no position term."""
        n = len(self.names)
        q, dq, tau_ff = (np.broadcast_to(np.asarray(x, float), (n,)) for x in (q, dq, tau_ff))
        kp, kd = (np.broadcast_to(np.asarray(x, float), (n,)) for x in (kp, kd))
        if self.stepper is not None:
            q = self.stepper(q)
            kp, kd, tau_ff = self.stepper.kp, self.stepper.kd, np.zeros(n)
        qs = self.q
        pos = np.isfinite(q) & (kp > 0)
        kp_eff = np.where(pos, kp, 0.0)
        target = np.where(pos, q, qs + self.enc_offset)
        tau_pd = kp_eff * (target - (qs + self.enc_offset)) + kd * (dq - self.dq) + tau_ff
        if self.implicit:
            if not (np.array_equal(kp_eff, self.gains[0]) and np.array_equal(kd, self.gains[1])):
                ke, kdd = self.model.joint_target_ke.numpy(), self.model.joint_target_kd.numpy()
                ke[self.di], kdd[self.di] = kp_eff, kd
                self.model.joint_target_ke.assign(ke.astype(np.float32))
                self.model.joint_target_kd.assign(kdd.astype(np.float32))
                self.gains = (kp_eff.copy(), np.asarray(kd, float).copy())
            self._tq[self.di] = target - self.enc_offset
            self._tqd[self.di] = dq
            self._f[self.di] = np.clip(tau_ff, -self.effort, self.effort)
            self.tau = np.clip(tau_pd, -self.effort, self.effort)   # what the drive gives (Isaac Lab's telemetry)
        else:
            _, _, self.tau = self.motor(target, qs, self.dq, dq_target=dq, tau_ff=tau_ff, kp=kp_eff, kd=kd)
            self._f[self.di] = self.tau
        self.ctl.joint_target_q.assign(self._tq.astype(np.float32))
        self.ctl.joint_target_qd.assign(self._tqd.astype(np.float32))
        self.ctl.joint_f.assign(self._f.astype(np.float32))

    def _substeps(self) -> None:
        """One runner step of Steel steps, from s0 into s0 (the buffers alternate; an odd count copies back): what the graph records."""
        h = self.dt / self.substeps
        a, b = self.s0, self.s1
        for _ in range(self.substeps):
            if self.collide:
                self.pipeline.collide(a, self.contacts_buf)
            self.solver.step(a, b, self.ctl, self.contacts_buf if self.collide else None, h)
            a, b = b, a
        if a is not self.s0:
            self.s0.assign(a)

    def step(self) -> None:
        """On a CUDA card the substeps run as one CUDA graph, recorded at the second step (the first allocates what it needs):
        the kernels' launches cost more than the solve on a single robot (12 ms against 1.5 ms a step, 2026-12-25)."""
        wp = self.wp
        if self.graph not in (None, False):
            wp.capture_launch(self.graph)
        elif self.model.device.is_cuda and self.t > 0.0 and self.graph is not False:
            try:
                with wp.ScopedCapture(device=self.model.device) as cap:
                    self._substeps()
                self.graph = cap.graph
                wp.capture_launch(self.graph)
            except Exception as e:  # noqa: BLE001  (a step that cannot be captured: launched kernel by kernel)
                self.graph = False
                self.log(f"[steel] no CUDA graph ({type(e).__name__}: {e}): kernel by kernel")
                self._substeps()
        else:
            self._substeps()
        self.t += self.dt
        self._read()

    def contacts(self) -> list[tuple[str, str, float]]:
        return []

    def close(self) -> None:
        pass
