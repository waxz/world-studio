"""The studio's page (viser): the robot from its URDF at its base, the world's objects and the ground, the controller's
points and its planned tool path, the tool frame; a side panel with the link's status, the pose, the clearances, the
verify report and what to show.

The pose shown:
  follow the link   the runner's measured state, as it comes (live.py)
  sliders           the joint sliders; "drive the robot" also sends them to the runner as commands (live.Driver: the
                    command topic is taken only while no controller writes it, and the command moves toward the
                    sliders at controller.max_speed)

Clearance: the closest pair of the robot's own links and the closest link to a world object, at the pose shown (Coal on
the URDF's shapes, as verify does), a few times a second.
"""

from __future__ import annotations

import threading
import time
from pathlib import Path

import numpy as np

from robotnode.config import Config

FOLLOW, SLIDERS = "Follow the link", "Sliders"


def _rgb(c) -> tuple[int, int, int]:
    c = list(c)[:3]
    return tuple(int(round(255 * min(max(float(v), 0.0), 1.0))) for v in c)


class Studio:
    def __init__(self, cfg: Config, host: str = "127.0.0.1", port: int = 8092, live=None, bus=None,
                 verify_now: bool = False, log=print):
        import viser
        from viser.extras import ViserUrdf

        from dryrun.analysis.model import RobotModel
        from robotnode.control.kinematics import Kinematics

        self.cfg, self.log, self.bus = cfg, log, bus
        self.live = live
        self.driver = None
        self.report = None
        self._verifying = False
        self.server = viser.ViserServer(host=host, port=port, label=f"worldstudio: {cfg.robot.name}", verbose=False)
        self.port = self.server.get_port()
        s = self.server.scene

        # the model (Pinocchio + Coal) for the tool frame, the plan and the clearances
        self.model = RobotModel.load(cfg.robot.urdf, "all")
        self.kin = Kinematics(cfg.robot.urdf, list(cfg.robot.joints), cfg.robot.tip) if cfg.robot.tip else None
        self.joints = {j.name: j for j in self.model.joints}
        self.q0 = np.asarray(cfg.robot.initial, float)
        self.q_shown = self.q0.copy()

        # the scene
        s.set_up_direction("+z")
        self.base = np.asarray(cfg.robot.base_pos, float)
        # the camera starts near the robot, not at the whole grid
        cam = self.server.initial_camera
        cam.look_at = tuple(self.base + [0.2, 0.0, 0.2])
        cam.position = tuple(self.base + [1.6, -1.4, 1.1])
        self.ground = s.add_grid("/ground", width=4.0, height=4.0, cell_size=0.1, section_size=1.0,
                                 visible=cfg.world.ground)
        s.add_frame("/robot", show_axes=False, position=tuple(self.base))
        self.urdf = ViserUrdf(self.server, Path(cfg.robot.urdf), root_node_name="/robot/model",
                              load_collision_meshes=True)
        self.urdf.show_collision = False
        urdf_names = list(self.urdf.get_actuated_joint_names())
        self._urdf_index = [urdf_names.index(j) for j in cfg.robot.joints]
        self._urdf_q = np.zeros(len(urdf_names))
        self.world = self._world()
        self.points = self._points()
        self.plan_path = self._plan_path()
        self.tip = s.add_frame("/robot/tip", axes_length=0.08, axes_radius=0.004, visible=self.kin is not None)
        self.show(self.q0)

        self._gui(verify_now)

    # ---- the scene ----
    def _world(self) -> list:
        from robotnode.world import rpy_quat

        s, out = self.server.scene, []
        for o in self.cfg.world.objects:
            name, kw = f"/world/{o.name}", dict(color=_rgb(o.color), position=tuple(np.asarray(o.pos, float)),
                                                 wxyz=tuple(rpy_quat(o.rpy)))
            if o.shape == "box":
                out.append(s.add_box(name, dimensions=tuple(np.asarray(o.size, float)), **kw))
            elif o.shape == "cylinder":
                out.append(s.add_cylinder(name, radius=float(o.size[0]), height=float(o.size[1]), **kw))
            else:
                out.append(s.add_icosphere(name, radius=float(o.size[0]), **kw))
        return out

    def _points(self) -> list:
        s, out = self.server.scene, []
        for k, p in enumerate(self.cfg.controller.points):
            pos = tuple(np.asarray(p.pos, float))
            out.append(s.add_icosphere(f"/robot/points/p{k}", radius=0.012, color=(230, 120, 20), position=pos))
            out.append(s.add_label(f"/robot/points/p{k}/label", f"point {k + 1}", position=(0.0, 0.0, 0.03)))
        return out

    def _plan_path(self):
        """The tool's path along the controller's plan (reach), or None."""
        if self.kin is None or self.cfg.controller.kind != "reach" or not self.cfg.controller.points:
            return None
        from worldstudio.verify import plan_poses

        try:
            _, Q, _ = plan_poses(self.cfg, 0.02)
        except Exception as e:
            self.log(f"[studio] no plan to show: {e}")
            return None
        P = np.array([self.kin.tip_pose(q)[0] for q in Q])
        seg = np.stack([P[:-1], P[1:]], axis=1)
        return self.server.scene.add_line_segments("/robot/plan", seg, colors=(40, 110, 220), thickness=0.004)

    def show(self, q) -> None:
        """The robot at q (robot order)."""
        q = np.asarray(q, float)
        if not np.all(np.isfinite(q)):
            return
        self.q_shown = q.copy()
        self._urdf_q[self._urdf_index] = q
        self.urdf.update_cfg(self._urdf_q)
        if self.kin is not None:
            import pinocchio as pin

            p, R = self.kin.tip_pose(q)
            quat = pin.Quaternion(R)  # x, y, z, w
            self.tip.position = tuple(p)
            self.tip.wxyz = (quat.w, quat.x, quat.y, quat.z)

    # ---- the panel ----
    def _gui(self, verify_now: bool) -> None:
        g, cfg = self.server.gui, self.cfg
        g.configure_theme(control_width="large")
        g.add_markdown(f"**{cfg.robot.name}**: {Path(cfg.robot.urdf).name}, {len(cfg.robot.joints)} joints, "
                       f"{self.model.mass():.2f} kg (compiled)  \n{cfg.path or ''}")
        with g.add_folder("Link"):
            self.link_md = g.add_markdown("_starting_")
        with g.add_folder("Pose"):
            self.mode = g.add_dropdown("Pose from", [FOLLOW, SLIDERS], initial_value=FOLLOW if self.live else SLIDERS)
            self.sliders = []
            for name, v in zip(cfg.robot.joints, self.q0):
                j = self.joints[name]
                lo = j.lower if np.isfinite(j.lower) else -np.pi
                hi = j.upper if np.isfinite(j.upper) else np.pi
                self.sliders.append(g.add_slider(name, min=float(lo), max=float(hi), step=0.001, initial_value=float(v)))
            self.b_initial = g.add_button("Initial pose")
            self.b_copy = g.add_button("Sliders to the robot's pose")
            self.drive = g.add_checkbox("Drive the robot (commands)", False,
                                        hint="Send the sliders to the runner on the command topic, at most "
                                             f"{cfg.controller.max_speed:g} rad/s; only while no controller runs")
            self.drive_md = g.add_markdown("")
        with g.add_folder("Clearance"):
            self.clear_md = g.add_markdown("_none yet_")
        with g.add_folder("Verify", expand_by_default=False):
            self.b_verify = g.add_button("Verify the model")
            self.verify_md = g.add_markdown("_not run_")
        with g.add_folder("Show", expand_by_default=False):
            self.c_visual = g.add_checkbox("Visual meshes", True)
            self.c_collision = g.add_checkbox("Collision shapes", False)
            self.c_world = g.add_checkbox("World", True)
            self.c_points = g.add_checkbox("Points", True)
            self.c_plan = g.add_checkbox("Planned tool path", True)
            self.c_tip = g.add_checkbox("Tool frame", True)

        def sliders_q():
            return np.array([sl.value for sl in self.sliders], float)

        def set_sliders(q):
            for sl, v in zip(self.sliders, q):
                sl.value = float(np.clip(v, sl.min, sl.max))

        self.sliders_q = sliders_q

        @self.mode.on_update
        def _(_):
            if self.mode.value == SLIDERS:
                set_sliders(self.q_shown)  # from the pose shown: no jump
            elif self.drive.value:
                self.drive.value = False

        for sl in self.sliders:
            @sl.on_update
            def _(_):
                if self.mode.value == SLIDERS:
                    self.show(sliders_q())

        @self.b_initial.on_click
        def _(_):
            self.mode.value = SLIDERS
            set_sliders(self.q0)
            self.show(self.q0)

        @self.b_copy.on_click
        def _(_):
            snap = self.live.snapshot() if self.live else None
            if snap and snap["q"] is not None:
                self.mode.value = SLIDERS
                set_sliders(snap["q"])
                self.show(snap["q"])

        @self.drive.on_update
        def _(_):
            self._set_drive(self.drive.value)

        @self.b_verify.on_click
        def _(_):
            self.run_verify()

        self.c_visual.on_update(lambda _: setattr(self.urdf, "show_visual", self.c_visual.value))
        self.c_collision.on_update(lambda _: setattr(self.urdf, "show_collision", self.c_collision.value))

        @self.c_world.on_update
        def _(_):
            for h in self.world:
                h.visible = self.c_world.value
            self.ground.visible = self.c_world.value and self.cfg.world.ground

        @self.c_points.on_update
        def _(_):
            for h in self.points:
                h.visible = self.c_points.value

        @self.c_plan.on_update
        def _(_):
            if self.plan_path is not None:
                self.plan_path.visible = self.c_plan.value

        self.c_tip.on_update(lambda _: setattr(self.tip, "visible", self.c_tip.value and self.kin is not None))
        if self.live is None:
            self.drive.disabled = True
            self.b_copy.disabled = True
        if verify_now:
            self.run_verify()

    def _set_drive(self, on: bool) -> None:
        from worldstudio.live import Driver, DriverRefused

        if not on:
            if self.driver is not None:
                self.driver.close()
                self.driver = None
                self.drive_md.content = "_not driving_"
            return
        if self.live is None or self.live.snapshot()["q"] is None:
            self.drive_md.content = "⚠️ no state from the robot: nothing to drive"
            self.drive.value = False
            return
        try:
            self.driver = Driver(self.cfg, self.bus)
        except DriverRefused as e:
            self.drive_md.content = f"⚠️ {e}"
            self.drive.value = False
            return
        if self.mode.value != SLIDERS:
            self.mode.value = SLIDERS
        self.drive_md.content = f"driving: commands on {self.cfg.link.command}"

    def run_verify(self) -> None:
        if self._verifying:
            return
        self._verifying = True
        self.verify_md.content = "_verifying…_"

        def work():
            from worldstudio.verify import verify

            try:
                self.report = verify(self.cfg)
                self.verify_md.content = self.report.markdown()
                self.log("[verify]\n" + self.report.text())
            except Exception as e:
                self.verify_md.content = f"❌ verify failed: {e}"
            finally:
                self._verifying = False

        threading.Thread(target=work, daemon=True).start()

    # ---- the loop ----
    def _link_text(self) -> str:
        if self.live is None:
            return "_no link (--no-link)_"
        s = self.live.snapshot()
        lines = []
        if s["connected"] and s["t"] is None:
            lines.append(f"🟢 **{s['topic']}**: a runner is writing, no state read yet")
        elif s["connected"]:
            lines.append(f"🟢 **{s['topic']}**: {s['rate']:.0f} states/s, t {s['t']:.3f} s"
                         + (f", missed {s['missed']}" if s["missed"] else ""))
        elif s["frames"]:
            lines.append(f"🟡 **{s['topic']}**: the runner has stopped (last t {s['t']:.3f} s)")
        else:
            lines.append(f"⚪ **{s['topic']}**: no runner yet")
        st = s["status"]
        if st is not None:
            lines.append(f"run: **{st['state']}**, {st['phase']}, command {st['command_index'] + 1} of "
                         f"{st['commands']} ({st['command']})" + (f" on {st['where']}" if st["where"] else "")
                         + (f"  \n⚠️ {st['message']}" if st["message"] else ""))
        if s["note"]:
            lines.append(f"⚠️ {s['note']}")
        return "  \n".join(lines)

    def _clearance_text(self, q) -> str:
        from worldstudio.verify import WorldShapes, self_distances

        margin = self.cfg.runner.collision.margin
        out = []
        if self.model.geom is not None:
            d = self_distances(self.model, self.cfg, q)
            if d:
                a, b, x = d[0]
                out.append(f"{'❌' if x <= 0 else '⚠️' if x < margin else '✅'} self: {a} - {b} **{x * 1e3:.1f} mm**")
            if self.cfg.world.objects or self.cfg.world.ground:
                if not hasattr(self, "_shapes"):
                    self._shapes = WorldShapes(self.cfg, self.model)
                w = sorted(self._shapes.distances(q), key=lambda x: x[2])
                if w:
                    a, b, x = w[0]
                    out.append(f"{'❌' if x <= 0 else '⚠️' if x < margin else '✅'} world: {a} - {b} "
                               f"**{x * 1e3:.1f} mm**")
        if self.kin is not None:
            p, _ = self.kin.tip_pose(q)
            out.append(f"tool {self.cfg.robot.tip}: ({p[0]:.3f}, {p[1]:.3f}, {p[2]:.3f}) m in the base frame")
        return "  \n".join(out) or "_no shapes_"

    def step(self) -> None:
        """One update: the pose shown, the drive, and (rate-limited) the panel."""
        if self.mode.value == FOLLOW and self.live is not None:
            s = self.live.snapshot()
            if s["q"] is not None and s["frames"] != getattr(self, "_shown_frames", None):
                self._shown_frames = s["frames"]
                self.show(s["q"])
        if self.driver is not None:
            self.driver.step(self.sliders_q(), self.live)
        now = time.monotonic()
        if now - getattr(self, "_panel_at", 0.0) > 0.2:
            self._panel_at = now
            self.link_md.content = self._link_text()
            if self.mode.value == FOLLOW:  # the sliders show the pose followed (they move nothing in this mode)
                for sl, v in zip(self.sliders, self.q_shown):
                    v = float(np.clip(v, sl.min, sl.max))
                    if abs(sl.value - v) > 5e-4:
                        sl.value = v
            self.clear_md.content = self._clearance_text(self.q_shown)

    def run(self, fps: float = 30.0, stop=None) -> None:
        try:
            failed = None
            while stop is None or not stop():
                t = time.monotonic()
                try:
                    self.step()
                except Exception as e:  # the page stays up: say it once a kind
                    if repr(e) != failed:
                        failed = repr(e)
                        self.log(f"[studio] step failed: {e!r}")
                time.sleep(max(0.0, 1.0 / fps - (time.monotonic() - t)))
        except KeyboardInterrupt:
            pass
        finally:
            self.close()

    def close(self) -> None:
        if self.driver is not None:
            self.driver.close()
            self.driver = None
        if self.live is not None:
            self.live.stop()
        self.server.stop()
