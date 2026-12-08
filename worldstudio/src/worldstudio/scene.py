"""The 3D view (viser): the robot from its URDF at its base, the world's objects and the ground, the controller's points
and its planned tool path, the tool frame, a transform gizmo on the selected world object and the IK target; more
robots (more configs) at their own bases; for teleoperation, a target frame to drag and the tool's path as it went.

Only the 3D view: the panel is the web page (web.py, app.py). viser's own control panel is hidden.
"""

from __future__ import annotations

from pathlib import Path

import numpy as np

from robotnode.config import Config


def rgb(c) -> tuple[int, int, int]:
    c = list(c)[:3]
    return tuple(int(round(255 * min(max(float(v), 0.0), 1.0))) for v in c)


def quat_rpy(wxyz) -> np.ndarray:
    """roll, pitch, yaw (rad, the URDF's fixed-axis x-y-z) of a quaternion (w, x, y, z)."""
    w, x, y, z = (float(v) for v in wxyz)
    roll = np.arctan2(2 * (w * x + y * z), 1 - 2 * (x * x + y * y))
    pitch = np.arcsin(np.clip(2 * (w * y - z * x), -1.0, 1.0))
    yaw = np.arctan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))
    return np.array([roll, pitch, yaw])


class Scene:
    def __init__(self, cfg: Config, kin=None, host: str = "127.0.0.1", port: int = 0, log=print):
        import viser
        from viser.extras import ViserUrdf

        self.cfg, self.kin, self.log = cfg, kin, log
        import contextlib
        import io

        with contextlib.redirect_stdout(io.StringIO()):  # viser's banner names its internal port: only the page's counts
            self.server = viser.ViserServer(host=host, port=port, label=f"worldstudio: {cfg.robot.name}", verbose=False)
        self.port = self.server.get_port()
        self.server.gui.configure_theme(show_share_button=False, brand_color=(37, 99, 235))
        self.server.gui.main_panel.minimize()  # the controls live in the web page
        s = self.server.scene
        s.set_up_direction("+z")
        self.base = np.asarray(cfg.robot.base_pos, float)
        cam = self.server.initial_camera  # near the robot, not the whole grid
        cam.look_at = tuple(self.base + [0.2, 0.0, 0.2])
        cam.position = tuple(self.base + [1.6, -1.4, 1.1])
        self.display = {"visual": True, "collision": False, "world": True, "points": True, "plan": True, "tip": True}
        self.ground = s.add_grid("/ground", width=4.0, height=4.0, cell_size=0.1, section_size=1.0,
                                 visible=cfg.world.ground)
        s.add_frame("/robot", show_axes=False, position=tuple(self.base))
        self.urdf = ViserUrdf(self.server, Path(cfg.robot.urdf), root_node_name="/robot/model",
                              load_collision_meshes=True)
        self.urdf.show_collision = False
        names = list(self.urdf.get_actuated_joint_names())
        self._urdf_index = [names.index(j) for j in cfg.robot.joints]
        self._urdf_q = np.zeros(len(names))
        self.objects: dict[str, object] = {}
        self.gizmo = None  # (name, handle) on the selected world object
        self.target = None  # the IK target's handle
        self.on_gizmo = None  # f(name, pos, rpy) when the selected object is dragged
        self.on_target = None  # f(pos, wxyz) when the IK target is dragged
        self.on_teleop = None  # f(robot name, pos, wxyz) when a teleop target is dragged
        self.extra: dict[str, dict] = {}  # more robots: name -> {"urdf", "index", "q"}
        self.teleop_targets: dict[str, object] = {}
        self.trails: dict[str, object] = {}
        self.rebuild_world()
        self.points: list = []
        self.set_points()
        self.plan_path = None
        self.tip = s.add_frame("/robot/tip", axes_length=0.08, axes_radius=0.004, visible=kin is not None)

    # ---- the world ----
    def rebuild_world(self) -> None:
        from robotnode.world import rpy_quat

        s = self.server.scene
        for h in self.objects.values():
            h.remove()
        self.objects = {}
        for o in self.cfg.world.objects:
            name, kw = f"/world/{o.name}", dict(color=rgb(o.color), position=tuple(np.asarray(o.pos, float)),
                                                 wxyz=tuple(rpy_quat(o.rpy)), visible=self.display["world"])
            if o.shape == "box":
                h = s.add_box(name, dimensions=tuple(np.asarray(o.size, float)), **kw)
            elif o.shape == "cylinder":
                h = s.add_cylinder(name, radius=float(o.size[0]), height=float(o.size[1]), **kw)
            else:
                h = s.add_icosphere(name, radius=float(o.size[0]), **kw)
            self.objects[o.name] = h
        self.ground.visible = self.display["world"] and self.cfg.world.ground
        if self.gizmo is not None:  # the gizmo follows the object (moved, renamed away: off)
            name = self.gizmo[0]
            self.select_object(name if name in self.objects else None)

    def select_object(self, name: str | None) -> None:
        """A transform gizmo on this world object (None: off). Dragging it calls on_gizmo(name, pos, rpy)."""
        from robotnode.world import rpy_quat

        o = next((o for o in self.cfg.world.objects if o.name == name), None)
        if self.gizmo is not None and (o is None or self.gizmo[0] != name):
            self.gizmo[1].remove()
            self.gizmo = None
        if o is None:
            return
        if self.gizmo is not None:  # the same object: moved to where it now is
            self.gizmo[1].position, self.gizmo[1].wxyz = tuple(np.asarray(o.pos, float)), tuple(rpy_quat(o.rpy))
            return
        h = self.server.scene.add_transform_controls("/gizmo", scale=0.25, position=tuple(np.asarray(o.pos, float)),
                                                     wxyz=tuple(rpy_quat(o.rpy)))
        self.gizmo = (name, h)

        @h.on_update
        def _(_):
            obj = self.objects.get(name)
            if obj is not None:
                obj.position, obj.wxyz = h.position, h.wxyz
            if self.on_gizmo:
                self.on_gizmo(name, np.asarray(h.position, float), quat_rpy(h.wxyz))

    # ---- the controller's points and plan ----
    def set_points(self) -> None:
        s = self.server.scene
        for h in self.points:
            h.remove()
        self.points = []
        for k, p in enumerate(self.cfg.controller.points):
            pos = tuple(np.asarray(p.pos, float))
            self.points.append(s.add_icosphere(f"/robot/points/p{k}", radius=0.012, color=(230, 120, 20), position=pos,
                                               visible=self.display["points"]))
            self.points.append(s.add_label(f"/robot/points/p{k}/label", f"point {k + 1}", position=(0.0, 0.0, 0.03),
                                           visible=self.display["points"]))

    def set_plan(self, tool_path: np.ndarray | None) -> None:
        if self.plan_path is not None:
            self.plan_path.remove()
            self.plan_path = None
        if tool_path is not None and len(tool_path) > 1:
            seg = np.stack([tool_path[:-1], tool_path[1:]], axis=1)
            self.plan_path = self.server.scene.add_line_segments("/robot/plan", seg, colors=(40, 110, 220),
                                                                 thickness=0.004, visible=self.display["plan"])

    # ---- the IK target ----
    def show_target(self, on: bool, pos=None, wxyz=None) -> None:
        """The IK target's gizmo, in the robot's base frame. Dragging it calls on_target(pos, wxyz)."""
        if not on:
            if self.target is not None:
                self.target.remove()
                self.target = None
            return
        if self.target is None:
            self.target = self.server.scene.add_transform_controls("/robot/target", scale=0.15)
            h = self.target

            @h.on_update
            def _(_):
                if self.on_target:
                    self.on_target(np.asarray(h.position, float), np.asarray(h.wxyz, float))
        if pos is not None:
            self.target.position = tuple(float(v) for v in pos)
        if wxyz is not None:
            self.target.wxyz = tuple(float(v) for v in wxyz)

    # ---- the robot ----
    def show(self, q) -> None:
        """The robot at q (robot order)."""
        q = np.asarray(q, float)
        if not np.all(np.isfinite(q)):
            return
        self._urdf_q[self._urdf_index] = q
        self.urdf.update_cfg(self._urdf_q)
        if self.kin is not None:
            import pinocchio as pin

            p, R = self.kin.tip_pose(q)
            quat = pin.Quaternion(R)
            self.tip.position = tuple(p)
            self.tip.wxyz = (quat.w, quat.x, quat.y, quat.z)

    # ---- more robots, teleoperation ----
    def root(self, name: str) -> str:
        """The scene path of a robot's base frame."""
        return "/robot" if name == self.cfg.robot.name else f"/robots/{name}"

    def add_robot(self, cfg: Config) -> None:
        """Another robot (another config) at its own base."""
        from viser.extras import ViserUrdf

        name = cfg.robot.name
        if name == self.cfg.robot.name or name in self.extra:
            raise ValueError(f"two robots named {name}")
        self.server.scene.add_frame(self.root(name), show_axes=False, position=tuple(np.asarray(cfg.robot.base_pos, float)))
        urdf = ViserUrdf(self.server, Path(cfg.robot.urdf), root_node_name=f"{self.root(name)}/model",
                         load_collision_meshes=False)
        names = list(urdf.get_actuated_joint_names())
        self.extra[name] = {"urdf": urdf, "index": [names.index(j) for j in cfg.robot.joints], "q": np.zeros(len(names))}
        self.show_robot(name, cfg.robot.initial)

    def show_robot(self, name: str, q) -> None:
        if name == self.cfg.robot.name:
            return self.show(q)
        r = self.extra[name]
        q = np.asarray(q, float)
        if np.all(np.isfinite(q)):
            r["q"][r["index"]] = q
            r["urdf"].update_cfg(r["q"])

    def show_teleop_target(self, name: str, on: bool, pos=None, wxyz=None) -> None:
        """The teleop target of this robot (its base frame): a gizmo to drag; on_teleop(name, pos, wxyz) when moved."""
        h = self.teleop_targets.get(name)
        if not on:
            if h is not None:
                h.remove()
                del self.teleop_targets[name]
            return
        if h is None:
            h = self.server.scene.add_transform_controls(f"{self.root(name)}/teleop_target", scale=0.18,
                                                         line_width=3.0)
            self.teleop_targets[name] = h

            @h.on_update
            def _(_):
                if self.on_teleop:
                    self.on_teleop(name, np.asarray(h.position, float), np.asarray(h.wxyz, float))
        if pos is not None:
            h.position = tuple(float(v) for v in pos)
        if wxyz is not None:
            h.wxyz = tuple(float(v) for v in wxyz)

    def set_trail(self, name: str, points) -> None:
        """The tool's path as it went (the base frame), or None: off."""
        old = self.trails.pop(name, None)
        if old is not None:
            old.remove()
        if points is None or len(points) < 2:
            return
        P = np.asarray(points, float)
        seg = np.stack([P[:-1], P[1:]], axis=1)
        self.trails[name] = self.server.scene.add_line_segments(f"{self.root(name)}/trail", seg, colors=(37, 125, 224),
                                                                thickness=0.006)

    def set_arrow(self, name: str, key, pos, force) -> None:
        """A force as an arrow ending at pos (a robot's base frame): 1 cm a newton, at most 40 cm; None: removed."""
        if not hasattr(self, "_arrows"):
            self._arrows = {}
        k = (name, key)
        old = self._arrows.pop(k, None)
        if old is not None:
            for h in old:
                h.remove()
        if pos is None or force is None or not np.any(force):
            return
        f = np.asarray(force, float)
        L = min(0.01 * float(np.linalg.norm(f)), 0.4)
        d = f / np.linalg.norm(f)
        tail = np.asarray(pos, float) - d * L
        side = np.cross(d, [0, 0, 1.0]) if abs(d[2]) < 0.9 else np.cross(d, [1.0, 0, 0])
        side = side / np.linalg.norm(side) * 0.02
        head = [[pos - d * 0.04 + side, pos], [pos - d * 0.04 - side, pos]]
        seg = np.array([[tail, pos], *head])
        root = self.root(name)
        self._arrows[k] = [self.server.scene.add_line_segments(f"{root}/disturb_{key}", seg, colors=(220, 38, 38),
                                                               thickness=0.006)]

    def ghost(self, name: str, cfg, q) -> None:
        """A see-through copy of a robot at q (a designed pose: a replay's initial state, a moment of it); None: hidden."""
        from viser.extras import ViserUrdf

        if not hasattr(self, "_ghosts"):
            self._ghosts = {}
        g = self._ghosts.get(name)
        if q is None:
            if g is not None:
                g["urdf"].show_visual = False
            return
        if g is None:
            urdf = ViserUrdf(self.server, Path(cfg.robot.urdf), root_node_name=f"{self.root(name)}/ghost",
                             mesh_color_override=(0.35, 0.6, 1.0, 0.35), load_collision_meshes=False)
            names = list(urdf.get_actuated_joint_names())
            g = self._ghosts[name] = {"urdf": urdf, "index": [names.index(j) for j in cfg.robot.joints],
                                      "q": np.zeros(len(names))}
        g["urdf"].show_visual = True
        q = np.asarray(q, float)
        if np.all(np.isfinite(q)):
            g["q"][g["index"]] = q
            g["urdf"].update_cfg(g["q"])

    def set_display(self, **kw) -> dict:
        for k, v in kw.items():
            if k not in self.display:
                raise ValueError(f"display: no {k} ({', '.join(self.display)})")
            self.display[k] = bool(v)
        d = self.display
        self.urdf.show_visual = d["visual"]
        self.urdf.show_collision = d["collision"]
        for h in self.objects.values():
            h.visible = d["world"]
        self.ground.visible = d["world"] and self.cfg.world.ground
        for h in self.points:
            h.visible = d["points"]
        if self.plan_path is not None:
            self.plan_path.visible = d["plan"]
        self.tip.visible = d["tip"] and self.kin is not None
        return dict(d)

    def set_view(self, view: str) -> None:
        """Every browser's camera: top, front, side or iso, around the robot."""
        c = self.base + [0.2, 0.0, 0.25]
        at = {"top": [0.0, -0.01, 2.2], "front": [2.0, 0.0, 0.3], "side": [0.0, -2.0, 0.3], "iso": [1.6, -1.4, 1.1]}
        if view not in at:
            raise ValueError(f"view: {view} ({', '.join(at)})")
        for client in self.server.get_clients().values():
            client.camera.position = tuple(c + at[view])
            client.camera.look_at = tuple(c)

    def guard_viser(self, secret: str) -> bool:
        """Only the page (through web.py's proxy, which adds X-Studio-Proxy) may open the 3D view's websocket: viser's
        internal port has no sign-in of its own. Copied from studio/app.py."""
        import hmac

        infra = getattr(self.server, "_websock_server", None)
        conns, cbs = getattr(infra, "_live_connections", None), getattr(infra, "_client_connect_cb", None)
        if not isinstance(conns, dict) or not isinstance(cbs, list):
            self.log("[worldstudio] this viser cannot check who opens the 3D view: its internal port is open to this "
                     "machine")
            return False

        async def check(client) -> None:
            c = conns.get(getattr(client, "client_id", None))
            if c is None:
                return
            got = (c.request.headers.get("X-Studio-Proxy") if getattr(c, "request", None) is not None else None) or ""
            if not hmac.compare_digest(got.encode(), secret.encode()):
                await c.close(1008, "the 3D view opens through the worldstudio page")

        cbs.insert(0, check)
        return True

    def close(self) -> None:
        self.server.stop()
