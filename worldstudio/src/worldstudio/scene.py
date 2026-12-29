"""The 3D view (viser): the project's robots from their URDFs at their bases (each with its tool frame, its controller's
points and planned tool path), the world's objects and the ground, a transform gizmo on the selected world object and
an IK target; for teleoperation, a target frame to drag and the tool's path as it went.

Only the 3D view: the panel is the web page (web.py, app.py). viser's own control panel is hidden.
"""

from __future__ import annotations

from pathlib import Path

import numpy as np

from robotnode.config import Config


PARKED_Z = -100.0  # m: a parcel not on the line, in the batch (out of sight)
# a unit box (1 m a side, centred): the parcels' batched mesh, scaled to each parcel's size
UNIT_BOX = (np.array([[x, y, z] for x in (-0.5, 0.5) for y in (-0.5, 0.5) for z in (-0.5, 0.5)], np.float32),
            np.array([[0, 1, 3], [0, 3, 2], [4, 6, 7], [4, 7, 5], [0, 4, 5], [0, 5, 1],
                      [2, 3, 7], [2, 7, 6], [0, 2, 6], [0, 6, 4], [1, 5, 7], [1, 7, 3]], np.uint32))


# the floor: a pale plane that takes the shadows, quiet grid lines (a section line every metre)
FLOOR = dict(cell_color=(218, 223, 230), section_color=(168, 176, 188), plane_color=(244, 246, 249), plane_opacity=0.92,
             shadow_opacity=0.28, fade_distance=60.0)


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


COIL = 120   # line pieces of a balancer's coil


def coil(a, b, turns: int = 12, radius: float = 0.007) -> np.ndarray:
    """A helix from a to b with straight ends: COIL x 2 x 3 points."""
    a, b = np.asarray(a, float), np.asarray(b, float)
    d = b - a
    n = d / max(float(np.linalg.norm(d)), 1e-9)
    e1 = np.cross(n, [0.0, 1.0, 0.0] if abs(n[1]) < 0.9 else [1.0, 0.0, 0.0])
    e1 /= np.linalg.norm(e1)
    t = np.linspace(0.0, 1.0, COIL + 1)
    w = np.clip((np.minimum(t, 1 - t) - 0.1) / 0.02, 0.0, 1.0) * radius   # the ends run on the axis
    f = 2 * np.pi * turns * t
    P = a + t[:, None] * d + w[:, None] * (np.cos(f)[:, None] * e1 + np.sin(f)[:, None] * np.cross(n, e1))
    return np.stack([P[:-1], P[1:]], axis=1).astype(np.float32)


PULL_COLORS = ((8, 60, 235), (150, 6, 160), (225, 0, 70))   # a balancer's coil (linear light): slack, half, the most it pulls: blue, purple, pink


def pull_color(x: float) -> tuple[int, int, int]:
    """The coil's colour at a share x of its most pull (a colour of its own: the rings' green, orange and red speak of the motors)."""
    x = float(np.clip(x, 0.0, 1.0)) * 2
    a, b = (np.array(PULL_COLORS[i], float) for i in ((0, 1) if x <= 1 else (1, 2)))
    return tuple(int(v) for v in np.round(a + (b - a) * (x if x <= 1 else x - 1)))


def pull_arrows(a, b, pull: float) -> np.ndarray:
    """The spring's force on its two ends, as arrows (6 x 2 x 3 points) that end at a and b and point inward: 0.5 mm a newton, at most 15 cm."""
    a, b = np.asarray(a, float), np.asarray(b, float)
    d = (b - a) / max(float(np.linalg.norm(b - a)), 1e-9)
    side = np.cross(d, [0.0, 1.0, 0.0] if abs(d[1]) < 0.9 else [1.0, 0.0, 0.0])
    side /= np.linalg.norm(side)
    L = min(0.0005 * max(pull, 0.0), 0.15)
    H, out = min(0.02, 0.5 * L), []
    for p, u in ((a, d), (b, -d)):
        out += [[p - L * u, p], [p, p - H * u + 0.5 * H * side], [p, p - H * u - 0.5 * H * side]]
    return np.array(out, np.float32)


RING = 48   # line pieces of a joint's torque ring
# as the viewer takes a line's colours: linear light, so darker numbers than they look (a CSS 22, 163, 74 green is 2, 93, 17 here)
RING_COLORS = {"idle": (80, 90, 105), "ok": (2, 93, 17), "mid": (235, 88, 1), "bad": (190, 3, 3)}


def load_level(x: float | None) -> str:
    """A torque's share of the motor's rated (continuous) torque, as a colour's name: ok below 50 %, mid to 100 %, bad above."""
    return "idle" if x is None else "ok" if x < 0.5 else "mid" if x <= 1.0 else "bad"


def ring(x: float | None, radius: float) -> tuple[np.ndarray, np.ndarray]:
    """A ring about z from x, filled to the share x (1 and more: all of it) in its colour, the rest pale: points (RING, 2, 3), colours (RING, 2, 3)."""
    f = np.linspace(0.0, 2 * np.pi, RING + 1)
    P = radius * np.stack([np.cos(f), np.sin(f), 0 * f], axis=1)
    n = 0 if x is None else int(np.clip(np.ceil(x * RING), 1, RING))
    C = np.empty((RING, 2, 3), np.uint8)
    C[:n], C[n:] = RING_COLORS[load_level(x)], (140, 146, 156)
    return np.stack([P[:-1], P[1:]], axis=1).astype(np.float32), C


class Scene:
    """The project's robots (each at its base, /robots/<name>) and its world (/world, the world frame)."""

    def __init__(self, world, host: str = "127.0.0.1", port: int = 0, log=print, label: str = "worldstudio"):
        import viser

        self.world, self.log = world, log
        import contextlib
        import io

        with contextlib.redirect_stdout(io.StringIO()):  # viser's banner names its internal port: only the page's counts
            self.server = viser.ViserServer(host=host, port=port, label=label, verbose=False)
        self.port = self.server.get_port()
        self.server.gui.configure_theme(show_share_button=False, brand_color=(37, 99, 235), show_logo=False)
        self.server.gui.main_panel.minimize()  # the controls live in the web page
        s = self.server.scene
        s.set_up_direction("+z")
        # lighting that gives form and soft shadows (offline: no environment map): a sky/ground fill, a key light
        s.configure_default_lights(enabled=True, cast_shadow=True)
        s.add_light_hemisphere("/lights/fill", sky_color=(238, 244, 255), ground_color=(120, 126, 138), intensity=0.55)
        s.add_light_directional("/lights/key", color=(255, 250, 240), intensity=1.1, cast_shadow=True,
                                position=(4.0, -3.0, 6.0))
        self.display = {"visual": True, "collision": False, "world": True, "points": True, "plan": True, "tip": True, "torque": True,
                        "names": True, "budget": True}   # the joints' names; the numbers: each joint's share of its rated torque, a spring's pull
        self.ground = s.add_grid("/ground", width=6.0, height=6.0, cell_size=0.1, section_size=1.0,
                                 visible=world.ground, **FLOOR)
        self.robots: dict[str, dict] = {}  # name -> {"cfg", "kin", "urdf", "index", "q", "tip", "points", "plan"}
        self.objects: dict[str, object] = {}
        self.gizmo = None  # (name, handle) on the selected world object
        self.target = None  # the IK target's handle
        self.target_robot = None  # whose
        self.base_handle = None  # (robot, handle) at the chosen robot's base (Edit)
        self.base_at = None  # where its base was when the handle last had it
        self.on_base = None  # f(robot, pos) when it is dragged
        self.on_gizmo = None  # f(name, pos, rpy) when the selected object is dragged
        self.on_target = None  # f(robot name, pos, wxyz) when the IK target is dragged
        self.on_teleop = None  # f(robot name, pos, wxyz) when a teleop target is dragged
        self.on_press = None  # f(asset, button) when a panel's button is clicked in the 3D view
        self.on_pick_robot = None  # f(robot, node path) when a robot is clicked in the 3D view
        self.on_pick = None  # f(kind, name) when an asset (or object) is clicked in the 3D view
        self.teleop_targets: dict[str, object] = {}
        self.trails: dict[str, object] = {}
        self.rebuild_world()

    def center(self) -> np.ndarray:
        """Between the robots' bases (the camera looks there)."""
        if not self.robots:
            return np.zeros(3)
        return np.mean([np.asarray(r["cfg"].robot.base_pos, float) for r in self.robots.values()], axis=0)

    def frame_camera(self) -> None:
        c = self.center()
        spread = max([np.linalg.norm(np.asarray(r["cfg"].robot.base_pos, float)[:2] - c[:2]) for r in self.robots.values()]
                     + [0.0])
        k = 1.0 + spread / 1.2
        cam = self.server.initial_camera
        cam.look_at = tuple(c + [0.2, 0.0, 0.2])
        cam.position = tuple(c + np.array([1.6, -1.4, 1.1]) * k)

    def fit_ground(self, extent) -> None:
        """The floor's grid over the floor plan and the robots (at least 6 m square; 0.1 m cells, 1 m on a big plan)."""
        pts = [np.asarray(r["cfg"].robot.base_pos, float)[:2] for r in self.robots.values()] + [np.zeros(2)]
        if extent is not None:
            pts += [np.asarray(extent[0], float), np.asarray(extent[1], float)]
        P = np.array(pts)
        lo, hi = P.min(axis=0) - 1.0, P.max(axis=0) + 1.0
        w, h = max(float(hi[0] - lo[0]), 6.0), max(float(hi[1] - lo[1]), 6.0)
        key = (round(w, 1), round(h, 1), *np.round((lo + hi) / 2, 1))
        if key == getattr(self, "_ground_key", None):
            return
        self._ground_key = key
        big = max(w, h) > 30
        self.ground.remove()
        self.ground = self.server.scene.add_grid("/ground", width=w, height=h, cell_size=1.0 if big else 0.1,
                                                 section_size=10.0 if big else 1.0, position=(*((lo + hi) / 2), 0.0),
                                                 visible=self.world.ground, **FLOOR)

    def frame_extent(self, extent) -> None:
        """The opening camera over a floor extent ((lo, hi) in x, y): from the side, above, all of it in view."""
        lo, hi = (np.asarray(v, float) for v in extent)
        c = np.array([*(lo + hi) / 2, 0.0])
        half = max(float(np.max(hi - lo)) / 2, 1.0)
        d = np.array([1.6, -1.4, 1.1]) / np.linalg.norm([1.6, -1.4, 1.1])
        cam = self.server.initial_camera
        cam.look_at = tuple(c)
        cam.position = tuple(c + d * 1.15 * half / np.tan(np.radians(25)))

    # ---- the world ----
    def set_world(self, world) -> None:
        self.world = world
        self.rebuild_world()

    def rebuild_world(self) -> None:
        from robotnode.world import rpy_quat

        s = self.server.scene
        for h in self.objects.values():
            h.remove()
        self.objects = {}
        for o in self.world.objects:
            name, kw = f"/world/{o.name}", dict(color=rgb(o.color), position=tuple(np.asarray(o.pos, float)),
                                                 wxyz=tuple(rpy_quat(o.rpy)), visible=self.display["world"] and not getattr(self, "hidden", False))
            if o.shape == "box":
                h = s.add_box(name, dimensions=tuple(np.asarray(o.size, float)), **kw)
            elif o.shape == "cylinder":
                h = s.add_cylinder(name, radius=float(o.size[0]), height=float(o.size[1]), **kw)
            else:
                h = s.add_icosphere(name, radius=float(o.size[0]), **kw)
            self.objects[o.name] = h
            if self.on_pick is not None:
                h.on_click(lambda _e, _n=o.name: self.on_pick("object", _n))
        self.ground.visible = self.display["world"] and self.world.ground and not getattr(self, "hidden", False)
        self.rebuild_assets()
        if self.gizmo is not None:  # the gizmo follows the object (moved, renamed away: off)
            name = self.gizmo[0]
            self.select_object(name if name in self.objects or name in self.asset_nodes else None)

    def rebuild_assets(self) -> None:
        """The world's assets (robotnode/assets): their drawn parts, and their sensors' beams."""
        from robotnode.assets import placed, world_sensors
        from robotnode.world import rpy_quat

        s = self.server.scene
        for hs in getattr(self, "asset_nodes", {}).values():
            hs[0].remove()  # the asset's frame: its parts with it
        for h in getattr(self, "beam_nodes", {}).values():
            h.remove()
        self.asset_nodes, self.beam_nodes = {}, {}
        self.led_nodes, self._led_sig = {}, None  # {asset: {lamp: (handle, dim rgb, lit rgb)}}
        self.beam_sensors = {w["name"]: w for w in world_sensors(self.world)}
        self._beam_sig = None
        for a, wa in zip(placed(self.world), self.world.assets):
            # the parts under a frame at the asset's pose: a gizmo moves the frame (the parts with it)
            root = s.add_frame(f"/assets/{a['name']}", show_axes=False, position=tuple(map(float, wa.pos)),
                               wxyz=tuple(float(v) for v in rpy_quat(wa.rpy)), visible=self.display["world"] and not getattr(self, "hidden", False))
            from robotnode.assets import resolve

            hs = [root]
            groups = []
            for k, p in enumerate(resolve(wa)["parts"]):
                if not p["draw"]:
                    continue
                kw = dict(color=rgb(p["rgba"]), position=tuple(p["pos"]), wxyz=tuple(p["quat"]))
                path = f"/assets/{a['name']}/p{k}"
                if p["type"] == "box":
                    hs.append(s.add_box(path, dimensions=tuple(p["size"][:3]), **kw))
                elif p["type"] == "cylinder":
                    hs.append(s.add_cylinder(path, radius=float(p["size"][0]), height=float(p["size"][1]), **kw))
                elif p["type"] in ("prism", "mesh"):  # a polygon slab (a polygon belt's surface), a mesh from a file
                    from robotnode.assets.shapes import part_mesh

                    pts, faces = part_mesh(p)
                    hs.append(s.add_mesh_simple(path, pts.astype(np.float32), faces.astype(np.uint32), **kw))
                else:
                    hs.append(s.add_icosphere(path, radius=float(p["size"][0]), **kw))
                pname = p["name"][:-len(str(k))] if p["name"].endswith(str(k)) else p["name"]  # the generator adds the part's index
                if pname.startswith("led_"):  # a panel's lamp: dim, lit where the PLC says
                    c = tuple(min(255, max(0, int((v - 25.5) / 0.35))) for v in rgb(p["rgba"]))
                    self.led_nodes.setdefault(a["name"], {})[pname[4:]] = (hs[-1], rgb(p["rgba"]), c)
                if p.get("group"):  # a moving part (a pusher's plate, a carriage, a wheel): robotnode line moves it
                    groups.append(hs[-1])
                if self.on_pick is not None:  # a click on it chooses the asset; on a panel's button, once chosen, it presses it
                    if pname.startswith("button_") and self.on_press is not None:
                        hs[-1].on_click(lambda _e, _n=a["name"], _b=pname[7:]: self.on_press(_n, _b))
                    else:
                        hs[-1].on_click(lambda _e, _n=a["name"]: self.on_pick("asset", _n))
            self.asset_nodes[a["name"]] = hs
            self.group_nodes = getattr(self, "group_nodes", {})
            self.group_nodes[a["name"]] = groups
            for h in groups:  # the line draws its own while it runs
                h.visible = a["name"] not in getattr(self, "line_elements", set())
        self.set_beam_states({})

    # ---- robotnode line: the parcels and the moving parts where it says ----
    def set_line_scene(self, scene: dict) -> None:
        """The line's parcels (boxes, hidden until spawned) and moving parts, made once a scene."""
        for h in getattr(self, "line_nodes", {}).values():
            h.remove()
        if getattr(self, "parcel_batch", None) is not None:
            self.parcel_batch.remove()
        self._line_shown = {}   # part -> what set_line_bodies last showed of it
        self.line_nodes = {}
        s = self.server.scene
        # the parcels: one batched box mesh (a unit cube scaled to each), its poses sent as two arrays a frame (a node
        # each would be two messages a parcel a frame: hundreds of parcels)
        parcels = scene.get("parcels", [])
        self.parcel_index = {p["name"]: k for k, p in enumerate(parcels)}
        self.parcel_batch = None
        if parcels:
            n = len(parcels)
            self._parcel_pos = np.tile([0.0, 0.0, PARKED_Z], (n, 1))
            self._parcel_wxyz = np.tile([1.0, 0.0, 0.0, 0.0], (n, 1))
            self.parcel_batch = s.add_batched_meshes_simple(
                "/line/parcels", UNIT_BOX[0], UNIT_BOX[1], batched_wxyzs=self._parcel_wxyz, batched_positions=self._parcel_pos,
                batched_scales=np.array([p["size"] for p in parcels], float),
                batched_colors=np.array([rgb(p["rgba"]) for p in parcels], np.uint8), lod="off")
        files = {}   # the assets with a mesh that moves: their own parts (the line's scene only names the part)
        for p in scene.get("moving", []):
            sz = p["size"]
            path = f"/line/{p['name']}"
            if p["type"] == "mesh":
                from robotnode.assets import resolve
                from robotnode.assets.shapes import part_mesh

                name = p["element"]
                if name not in files:
                    wa = next((a for a in self.world.assets if a.name == name), None)
                    files[name] = resolve(wa)["parts"] if wa is not None else []
                part = files[name][p["index"]] if p.get("index", -1) in range(len(files[name])) else None
                if part is None or part["type"] != "mesh":   # (the asset was changed since the line started)
                    continue
                pts, faces = part_mesh(part)
                h = s.add_mesh_simple(path, pts.astype(np.float32), faces.astype(np.uint32), color=rgb(p["rgba"]))
            elif p["type"] == "box":
                h = s.add_box(path, dimensions=tuple(sz[:3]), color=rgb(p["rgba"]))
            elif p["type"] == "cylinder":
                h = s.add_cylinder(path, radius=float(sz[0]), height=float(sz[1]), color=rgb(p["rgba"]))
            else:
                h = s.add_icosphere(path, radius=float(sz[0]), color=rgb(p["rgba"]))
            self.line_nodes[p["name"]] = h
            if self.on_pick is not None and p.get("element"):  # the part the line moves (a belt's top, a plate): a click chooses its asset
                h.on_click(lambda _e, _n=p["element"]: self.on_pick("asset", _n))
        self.line_elements = {p["element"] for p in scene.get("moving", [])}
        for name, hs in getattr(self, "group_nodes", {}).items():  # the static copies of what moves: hidden
            for h in hs:
                h.visible = name not in self.line_elements

    def set_line_bodies(self, bodies: dict) -> None:
        idx, batch = getattr(self, "parcel_index", {}), getattr(self, "parcel_batch", None)
        moved, hidden, shown = False, getattr(self, "hidden", False), getattr(self, "_line_shown", {})
        for name, (on, pos, wxyz) in bodies.items():
            k = idx.get(name)
            if k is not None:  # a parcel: into the batch's arrays (parked out of sight when it is not on the line)
                self._parcel_pos[k] = pos if on else (0.0, 0.0, PARKED_Z)
                self._parcel_wxyz[k] = wxyz if on else (1.0, 0.0, 0.0, 0.0)
                moved = True
                continue
            h = getattr(self, "line_nodes", {}).get(name)
            if h is None:
                continue
            now = (h, on, pos, wxyz, hidden)
            if shown.get(name) == now:   # as it is shown already (most parts stand still): viser's own comparison is slow
                continue
            if on:
                h.position, h.wxyz = tuple(map(float, pos)), tuple(map(float, wxyz))
            if h.visible != (bool(on) and not hidden):
                h.visible = bool(on) and not hidden
            shown[name] = now
        if moved and batch is not None:
            batch.batched_positions = self._parcel_pos.copy()
            batch.batched_wxyzs = self._parcel_wxyz.copy()

    def set_led_states(self, units: dict) -> None:
        """Every panel's, tower's lamps: bright where the unit says lit ({asset: {"leds": {lamp: bool}}})."""
        lit = {a: dict((u or {}).get("leds") or {}) for a, u in units.items() if a in self.led_nodes}
        if lit == self._led_sig:
            return
        self._led_sig = lit
        for a, lamps in self.led_nodes.items():
            for n, (h, dim, on) in lamps.items():
                h.color = on if lit.get(a, {}).get(n) else dim

    def set_beam_states(self, values: dict, stale: frozenset | set = frozenset()) -> None:
        """Every sensor's beams: red where the sensor says blocked (link.sensors' values), green clear."""
        states = {}
        for name, w in getattr(self, "beam_sensors", {}).items():
            n = len(w["beams"])
            if w["kind"] == "ir_sensor":
                states[name] = [values.get(f"{name}.blocked", 0.0) > 0.5]
            else:
                states[name] = [values.get(f"{name}.b{k:02d}", 0.0) > 0.5 for k in range(n)]
        sig = repr(sorted(states.items())) + str(self.display["world"]) + repr(sorted(stale))
        if sig == getattr(self, "_beam_sig", None):
            return
        self._beam_sig = sig
        for name, w in self.beam_sensors.items():
            old = self.beam_nodes.pop(name, None)
            if old is not None:
                old.remove()
            seg = np.array([[a, b] for a, b in w["beams"]], float)
            cols = np.array([[(150, 150, 150)] * 2 if name in stale else [(220, 38, 38)] * 2 if blk else [(34, 197, 94)] * 2
                             for blk in states[name]], np.uint8)   # grey: the running line has other beams than these
            self.beam_nodes[name] = self.server.scene.add_line_segments(f"/beams/{name}", seg, colors=cols,
                                                                         line_width=2.0, visible=self.display["world"])

    def select_object(self, name: str | None) -> None:
        """A transform gizmo on this world object (None: off). Dragging it calls on_gizmo(name, pos, rpy)."""
        from robotnode.world import rpy_quat

        o = next((o for o in [*self.world.objects, *getattr(self.world, "assets", [])] if o.name == name), None)
        if self.gizmo is not None and (o is None or self.gizmo[0] != name):
            self.gizmo[1].remove()
            self.gizmo = None
        if o is None:
            return
        if self.gizmo is not None:  # the same object: moved to where it now is
            self.gizmo[1].position, self.gizmo[1].wxyz = tuple(np.asarray(o.pos, float)), tuple(rpy_quat(o.rpy))
            return
        size = float(np.max(o.size)) if hasattr(o, "size") else 1.0   # (equipment: metres)
        h = self.server.scene.add_transform_controls("/gizmo", scale=min(max(0.4 * size, 0.25), 0.6), line_width=3.0, depth_test=False, position=tuple(np.asarray(o.pos, float)),
                                                     wxyz=tuple(rpy_quat(o.rpy)))   # over all: its middle is inside the object
        self.gizmo = (name, h)

        @h.on_update
        def _(_):
            at = self.on_gizmo(name, np.asarray(h.position, float), quat_rpy(h.wxyz)) if self.on_gizmo else None
            at = h.position if at is None else tuple(at)   # by the grid's steps
            obj = self.objects.get(name)
            if obj is not None:
                obj.position, obj.wxyz = at, h.wxyz
            node = getattr(self, "asset_nodes", {}).get(name)
            if node:  # an asset: its frame (the parts with it)
                node[0].position, node[0].wxyz = at, h.wxyz

        @h.on_drag_end
        def _(_):   # the arrows onto it
            if self.gizmo is not None and self.gizmo[1] is h:
                self.select_object(name)

    # ---- the robots ----
    def root(self, name: str) -> str:
        """The scene path of a robot's base frame."""
        return f"/robots/{name}"

    def add_robot(self, cfg: Config, kin=None) -> None:
        """A robot at its base: its URDF (visual and collision meshes), its tool frame, its controller's points."""
        from viser.extras import ViserUrdf

        name = cfg.robot.name
        if name in self.robots:
            raise ValueError(f"two robots named {name}")
        s = self.server.scene
        base = s.add_frame(self.root(name), show_axes=False, position=tuple(np.asarray(cfg.robot.base_pos, float)),
                           visible=not getattr(self, "hidden", False))
        urdf = ViserUrdf(self.server, _urdf_source(Path(cfg.robot.urdf)), root_node_name=f"{self.root(name)}/model",
                         load_collision_meshes=True)
        urdf.show_visual = self.display["visual"]
        urdf.show_collision = self.display["collision"]
        for m in getattr(urdf, "_meshes", []):  # a click on the robot chooses the link it hit
            m.on_click(lambda _e, _r=name, _p=m.name: self.on_pick_robot(_r, _p) if self.on_pick_robot else None)
        names = list(urdf.get_actuated_joint_names())
        tip = s.add_frame(f"{self.root(name)}/tip", axes_length=0.08, axes_radius=0.004,
                          visible=kin is not None and self.display["tip"])
        self.robots[name] = {"cfg": cfg, "kin": kin, "urdf": urdf, "base": base,
                             "index": [names.index(j) for j in cfg.robot.joints], "q": np.zeros(len(names)),
                             "tip": tip, "points": [], "plan": None}
        s.add_label(f"{self.root(name)}/label", name, position=(0.0, 0.0, 1.1), anchor="bottom-center",
                    font_screen_scale=1.2, depth_test=False)  # the robot's name over its base
        if kin is not None:
            self.robots[name]["pull_max"] = kin.pull_max()
            for b in kin.mech.balancers:   # its coil, drawn anew at every pose
                self.robots[name].setdefault("arrows", []).append(s.add_line_segments(
                    f"{self.root(name)}/balancer/{b['name']}/force", np.zeros((6, 2, 3), np.float32), colors=PULL_COLORS[0], thickness=0.006,
                    visible=self.display["torque"]))
                self.robots[name].setdefault("coils", []).append(s.add_line_segments(
                    f"{self.root(name)}/balancer/{b['name']}", np.zeros((COIL, 2, 3), np.float32), colors=PULL_COLORS[0], line_width=3.0))
                self.robots[name].setdefault("pulls", []).append([s.add_label(
                    f"{self.root(name)}/balancer/{b['name']}/pull", "", anchor="bottom-center", font_screen_scale=0.9, depth_test=False,
                    visible=self.display["budget"]), None])
            self._add_rings(name, kin)
        self.set_points(name)
        self.show_robot(name, cfg.robot.initial)
        self.frame_camera()

    def _add_rings(self, name: str, kin) -> None:
        """A ring about each driven joint's axis: how much of its motor's rated torque it gives (set_loads)."""
        import pinocchio as pin

        s, r, data = self.server.scene, self.robots[name], kin.model.createData()
        radius = float(np.clip(0.11 * (kin.reach or 0.6), 0.03, 0.12))
        r["rings"], r["ring_data"] = [], data
        for k, i in enumerate(kin.order):
            J = np.asarray(pin.computeJointJacobian(kin.model, data, pin.neutral(kin.model), i)).reshape(6, -1)[:, kin.model.joints[i].idx_v]   # in the joint's own frame (6 x nv: a one-joint robot's comes back flat)
            axis = J[3:] if np.linalg.norm(J[3:]) > 0.5 else J[:3]
            turn = pin.Quaternion.FromTwoVectors(np.array([0.0, 0.0, 1.0]), axis / np.linalg.norm(axis)).toRotationMatrix()
            path = f"{self.root(name)}/torque/{k + 1}"
            P, C = ring(None, radius)
            frame = s.add_frame(path, show_axes=False)   # carries both: the label may show without its ring
            h = s.add_line_segments(f"{path}/ring", P, colors=C, thickness=0.13 * radius, visible=self.display["torque"])
            label = s.add_label(f"{path}/label", f"J{k + 1}", position=(0.0, 0.0, 0.0), anchor="center-center", font_screen_scale=0.8,
                                depth_test=False, visible=self.display["names"])
            r["rings"].append({"frame": frame, "h": h, "label": label, "joint": i, "turn": turn, "radius": radius, "shown": None})

    def set_loads(self, name: str, loads) -> None:
        """Each joint's torque as a share of its motor's rated torque (None: not known). Sent only where the shown percent changed."""
        if not (self.display["torque"] or self.display["budget"]):
            return
        for k, g in enumerate(self.robots[name].get("rings", [])):
            x = None if loads is None else loads[k]
            pct = None if x is None or not np.isfinite(x) else int(round(100 * x))
            if g["shown"] == (pct,):
                continue
            g["shown"] = (pct,)
            _, C = ring(None if pct is None else pct / 100, g["radius"])
            g["h"].colors = C
            self._ring_label(k, g)

    def _ring_label(self, k: int, g: dict) -> None:
        """A joint's label: its name, its percent, both or none (display names, budget)."""
        pct = g["shown"][0] if g["shown"] and self.display["budget"] else None
        parts = ([f"J{k + 1}"] if self.display["names"] else []) + ([] if pct is None else [f"{pct}%"])
        if parts and g["label"].text != " ".join(parts):
            g["label"].text = " ".join(parts)
        g["label"].visible = bool(parts) and (pct is None or pct >= 5)   # a joint that gives next to nothing: its ring alone

    def set_kin(self, name: str, kin, draft: bool = False) -> None:
        """The robot's model read again (a spring changed): its springs drawn by it. draft: a spring tried on the Springs card, not in the file."""
        r = self.robots[name]
        if r["kin"] is None or kin is None:
            return
        r["kin"], r["pull_max"], r["draft"] = kin, kin.pull_max(), draft
        self.show_robot(name, r["q"][r["index"]])

    def set_base(self, name: str, pos) -> None:
        self.robots[name]["base"].position = tuple(float(v) for v in pos)

    def show_base_handle(self, name: str | None) -> None:
        """Arrows at this robot's base to move where it stands (None: off): on_base(name, pos). A base has no turn: no rings."""
        if self.base_handle is not None and self.base_handle[0] != name:
            self.base_handle[1].remove()
            self.base_handle = None
        if name is None:
            return
        at = tuple(float(v) for v in self.robots[name]["base"].position)
        if self.base_handle is not None:
            if at != self.base_at:   # moved by its numbers. (By a drag: the arrows are there already, perhaps further on by now)
                self.base_handle[1].position = self.base_at = at
            return
        h = self.server.scene.add_transform_controls("/robot_base", scale=0.3, line_width=4.0, disable_rotations=True, depth_test=False, position=at)
        self.base_handle, self.base_at = (name, h), at

        @h.on_update
        def _(_):
            if self.on_base:
                self.on_base(name, np.asarray(h.position, float))

        @h.on_drag_end
        def _(_):   # the robot went by grid steps: the arrows onto it
            if self.base_handle is not None and self.base_handle[1] is h:
                h.position = self.base_at = tuple(float(v) for v in self.robots[name]["base"].position)

    def show_robot(self, name: str, q) -> None:
        """A robot at q (its config's joint order), its tool frame with it."""
        r = self.robots[name]
        q = np.asarray(q, float)
        if not np.all(np.isfinite(q)):
            return
        r["q"][r["index"]] = q
        r["urdf"].update_cfg(r["q"])
        if r["kin"] is not None:
            import pinocchio as pin

            for i, (h, (a, b, _, pull, _)) in enumerate(zip(r.get("coils", []), r["kin"].balancers(q))):
                h.points = coil(a, b)
                c = np.array(pull_color(pull / max(r["pull_max"][i], 1e-9)), np.uint8)
                h.colors = np.broadcast_to(c, (COIL, 2, 3))
                if self.display["torque"]:
                    r["arrows"][i].points, r["arrows"][i].colors = pull_arrows(a, b, pull), np.broadcast_to(c, (6, 2, 3))
            if self.display["budget"]:   # the spring's pull, and the most it gives one joint
                for g, x in zip(r.get("pulls", []), r["kin"].spring_loads(q)):
                    text = f"{'new ' if r.get('draft') else ''}spring {x['pull']:.0f} N, {x['tau']:+.1f} N m on J{x['joint'] + 1}"
                    if g[1] != text:
                        g[0].text = g[1] = text
                    g[0].position = tuple((x["a"] + x["b"]) / 2 + [0.0, 0.0, 0.07])   # above the coil
            if r.get("rings") and any(self.display[k] for k in ("torque", "names", "budget")):
                kin, data = r["kin"], r["ring_data"]
                pin.forwardKinematics(kin.model, data, kin._q(q))
                for g in r["rings"]:
                    M = data.oMi[g["joint"]]
                    w = pin.Quaternion(M.rotation @ g["turn"])
                    g["frame"].position, g["frame"].wxyz = tuple(M.translation), (w.w, w.x, w.y, w.z)
            p, R = (r.get("tip_kin") or r["kin"]).tip_pose(q)
            quat = pin.Quaternion(R)
            r["tip"].position = tuple(p)
            r["tip"].wxyz = (quat.w, quat.x, quat.y, quat.z)

    def set_tip_kin(self, name: str, kin, frame: str | None = None) -> None:
        """The tool frame drawn at another end-effector (kin: its Kinematics; None: the config's tip again)."""
        r = self.robots.get(name)
        if r is None:
            return
        r["tip_kin"] = kin
        self.show_robot(name, r["q"][r["index"]].copy())   # (redrawn where it is)

    # ---- a robot's controller points and plan ----
    def set_points(self, name: str) -> None:
        r = self.robots[name]
        s = self.server.scene
        for h in r["points"]:
            h.remove()
        r["points"] = []
        for k, p in enumerate(r["cfg"].controller.points):
            pos = tuple(np.asarray(p.pos, float))
            path = f"{self.root(name)}/points/p{k}"
            r["points"].append(s.add_icosphere(path, radius=0.012, color=(230, 120, 20), position=pos,
                                               visible=self.display["points"]))
            r["points"].append(s.add_label(f"{path}/label", f"point {k + 1}", position=(0.0, 0.0, 0.03),
                                           visible=self.display["points"]))

    def set_plan(self, name: str, tool_path: np.ndarray | None) -> None:
        r = self.robots[name]
        if r["plan"] is not None:
            r["plan"].remove()
            r["plan"] = None
        if tool_path is not None and len(tool_path) > 1:
            seg = np.stack([tool_path[:-1], tool_path[1:]], axis=1)
            r["plan"] = self.server.scene.add_line_segments(f"{self.root(name)}/plan", seg, colors=(40, 110, 220),
                                                            thickness=0.004, visible=self.display["plan"])

    # ---- the IK target (one robot's at a time) ----
    def show_target(self, name: str | None, on: bool, pos=None, wxyz=None) -> None:
        """The IK target's gizmo, in this robot's base frame. Dragging it calls on_target(name, pos, wxyz)."""
        if self.target is not None and (not on or name != self.target_robot):
            self.target.remove()
            self.target, self.target_robot = None, None
        if not on:
            return
        if self.target is None:
            self.target = self.server.scene.add_transform_controls(f"{self.root(name)}/target", scale=0.15, depth_test=False)
            self.target_robot = name
            h = self.target

            @h.on_update
            def _(_):
                if self.on_target:
                    self.on_target(name, np.asarray(h.position, float), np.asarray(h.wxyz, float))
        if pos is not None:
            self.target.position = tuple(float(v) for v in pos)
        if wxyz is not None:
            self.target.wxyz = tuple(float(v) for v in wxyz)

    # ---- teleoperation ----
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
                                                         line_width=3.0, depth_test=False)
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

    def set_arrow(self, name: str, key, pos, force, color=(220, 38, 38), scale: float = 0.01, label: str = "") -> None:
        """A force as an arrow ending at pos (a robot's base frame): `scale` m a newton (1 cm), at most 40 cm, `label` at its tail; None: removed."""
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
        L = min(scale * float(np.linalg.norm(f)), 0.4)
        d = f / np.linalg.norm(f)
        tail = np.asarray(pos, float) - d * L
        side = np.cross(d, [0, 0, 1.0]) if abs(d[2]) < 0.9 else np.cross(d, [1.0, 0, 0])
        side = side / np.linalg.norm(side) * 0.02
        head = [[pos - d * 0.04 + side, pos], [pos - d * 0.04 - side, pos]]
        seg = np.array([[tail, pos], *head])
        root = self.root(name)
        self._arrows[k] = [self.server.scene.add_line_segments(f"{root}/disturb_{key}", seg, colors=tuple(color),
                                                               thickness=0.006)]
        if label:
            self._arrows[k].append(self.server.scene.add_label(f"{root}/disturb_{key}_label", label, position=tuple(tail)))

    def set_mark(self, name: str, at) -> None:
        """The point a push acts on: (link origin, point, link rotation), a robot's base frame: a small axis frame there
        (the link's own axes: x red, y green, z blue, the offset's frame) and a thin line from the origin to it; None: removed."""
        import viser.transforms as vtf

        if not hasattr(self, "_marks"):
            self._marks = {}
        for h in self._marks.pop(name, []):
            h.remove()
        if at is None:
            return
        o, p, R = (np.asarray(x, float) for x in at)
        root = self.root(name)
        hs = [self.server.scene.add_frame(f"{root}/push_point", axes_length=0.05, axes_radius=0.0025, origin_radius=0.006,
                                          position=tuple(p), wxyz=tuple(float(v) for v in vtf.SO3.from_matrix(R).wxyz))]
        if np.linalg.norm(p - o) > 1e-4:
            hs.append(self.server.scene.add_line_segments(f"{root}/push_lever", np.array([[o, p]]), colors=(220, 38, 38), line_width=2.0))
        self._marks[name] = hs

    def sample_cloud(self, name: str, pts, colors, size: float = 0.01) -> None:
        """Points in a robot's base frame (the load test's sampled tool positions), coloured; None: removed."""
        r = self.robots[name]
        old = r.get("cloud")
        if old is not None:
            old.remove()
            r["cloud"] = None
        if pts is None or len(pts) == 0:
            return
        r["cloud"] = self.server.scene.add_point_cloud(f"{self.root(name)}/loadtest_cloud", points=np.asarray(pts, np.float32),
                                                       colors=np.asarray(colors, np.uint8), point_size=size, point_shape="circle")

    GHOST_COLORS = {"ghost": (0.35, 0.6, 1.0, 0.35), "preview": (1.0, 0.62, 0.2, 0.4), "loadtest": (0.2, 0.8, 0.4, 0.45),
                    "shadow": (0.75, 0.35, 0.95, 0.32), "push": (0.55, 0.6, 0.7, 0.35), "pushtest": (0.95, 0.45, 0.1, 0.45), "bench": (0.1, 0.55, 0.85, 0.5)}

    def ghost(self, name: str, cfg, q, key: str = "ghost") -> None:
        """A see-through copy of a robot at q; None: hidden. key "ghost": a designed pose (a replay's initial state, a
        moment of it; blue); "preview": the sliders' pose (orange)."""
        from viser.extras import ViserUrdf

        if not hasattr(self, "_ghosts"):
            self._ghosts = {}
        gk = name if key == "ghost" else (name, key)
        g = self._ghosts.get(gk)
        if q is None:
            if g is not None:
                g["urdf"].show_visual = False
            return
        if g is not None and g["path"] != str(cfg.robot.urdf):   # another design under the same key (the benchmark's)
            g["urdf"].remove()
            g = None
        if g is None:
            urdf = ViserUrdf(self.server, Path(cfg.robot.urdf), root_node_name=f"{self.root(name)}/{key}",
                             mesh_color_override=self.GHOST_COLORS.get(key, (0.6, 0.6, 0.6, 0.35)),
                             load_collision_meshes=False)
            names = list(urdf.get_actuated_joint_names())
            g = self._ghosts[gk] = {"urdf": urdf, "path": str(cfg.robot.urdf), "index": [names.index(j) for j in cfg.robot.joints],
                                      "q": np.zeros(len(names))}
        g["urdf"].show_visual = True
        q = np.asarray(q, float)
        if np.all(np.isfinite(q)):
            g["q"][g["index"]] = q
            g["urdf"].update_cfg(g["q"])

    def set_hidden(self, on: bool) -> None:
        """The robots, the world and the floor out of the view (or back) with a switch each: their frames' visibility, so
        nothing is rebuilt or re-sent mesh by mesh (the CAD parts are looked at, then the simulator again, quickly)."""
        on = bool(on)
        self.hidden = on   # (the redraws that follow keep it: the world rebuilt, the display changed, the line's moving parts)
        for r in self.robots.values():
            r["base"].visible = not on
        for h in getattr(self, "line_nodes", {}).values():
            h.visible = False if on else h.visible
        if getattr(self, "parcel_batch", None) is not None:
            self.parcel_batch.visible = not on
        for h in self.objects.values():
            h.visible = not on and self.display["world"]
        for hs in getattr(self, "asset_nodes", {}).values():
            hs[0].visible = not on and self.display["world"]
        for h in getattr(self, "beam_nodes", {}).values():
            h.visible = not on and self.display["world"]
        self.ground.visible = not on and self.display["world"] and self.world.ground

    def set_display(self, **kw) -> dict:
        for k, v in kw.items():
            if k not in self.display:
                raise ValueError(f"display: no {k} ({', '.join(self.display)})")
            self.display[k] = bool(v)
        d = self.display
        for r in self.robots.values():
            r["urdf"].show_visual = d["visual"]
            r["urdf"].show_collision = d["collision"]
            for h in r["points"]:
                h.visible = d["points"]
            if r["plan"] is not None:
                r["plan"].visible = d["plan"]
            r["tip"].visible = d["tip"] and r["kin"] is not None
            for k, g in enumerate(r.get("rings", [])):
                g["h"].visible = d["torque"]
                self._ring_label(k, g)
            for g in r.get("pulls", []):
                g[0].visible = d["budget"]
            for h in r.get("arrows", []):
                h.visible = d["torque"]
            if any(kw.get(k) for k in ("torque", "names", "budget")):   # they stood still while hidden
                self.show_robot(r["cfg"].robot.name, r["q"][r["index"]])
        w = d["world"] and not getattr(self, "hidden", False)   # (out of the view while the CAD parts are looked at)
        for h in self.objects.values():
            h.visible = w
        for hs in getattr(self, "asset_nodes", {}).values():
            hs[0].visible = w
        for h in getattr(self, "beam_nodes", {}).values():
            h.visible = w
        self.ground.visible = w and self.world.ground
        return dict(d)

    def set_view(self, view: str, name: str | None = None, extent=None) -> None:
        """Every browser's camera: top, front, side or iso, around a robot (None: the whole cell); extent ((lo, hi) on
        the floor: the floor plan, the equipment, the robots): the cell framed to fit it."""
        at = {"top": [0.0, -0.01, 2.2], "front": [2.0, 0.0, 0.3], "side": [0.0, -2.0, 0.3], "iso": [1.6, -1.4, 1.1]}
        if view not in at:
            raise ValueError(f"view: {view} ({', '.join(at)})")
        if name not in self.robots and extent is not None:  # the whole of it in view (a vertical field of view ~50°)
            lo, hi = (np.asarray(v, float) for v in extent)
            c = np.array([*(lo + hi) / 2, 0.0])
            half = max(float(np.max(hi - lo)) / 2, 1.0)
            k = 1.15 * half / np.tan(np.radians(25)) / float(np.linalg.norm(at[view]))
            for client in self.server.get_clients().values():
                client.camera.position = tuple(c + np.asarray(at[view]) * k)
                client.camera.look_at = tuple(c)
            return
        c = (np.asarray(self.robots[name]["cfg"].robot.base_pos, float) if name in self.robots else self.center()) \
            + [0.2, 0.0, 0.25]
        k = 1.0 if name in self.robots else 1.0 + max(
            [np.linalg.norm(np.asarray(r["cfg"].robot.base_pos, float)[:2] - c[:2]) for r in self.robots.values()] + [0.0]) / 1.2
        for client in self.server.get_clients().values():
            client.camera.position = tuple(c + np.asarray(at[view]) * k)
            client.camera.look_at = tuple(c)

    def camera_of(self, view: str) -> dict | None:
        """One page's own camera (its view's id: web.py's split_view), or None: not connected, or its camera not known yet."""
        conns = getattr(getattr(self.server, "_websock_server", None), "_live_connections", None) or {}
        for i, client in self.server.get_clients().items():
            req = getattr(conns.get(i), "request", None)
            if req is not None and req.headers.get("X-Studio-View") == view:
                try:
                    c = client.camera
                    return {k: [round(float(x), 4) for x in getattr(c, k)] for k in ("position", "look_at", "up_direction")}
                except Exception:  # noqa: BLE001 - no camera message from it yet
                    return None
        return None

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
                # viser goes on to read the messages that came before the close: an exception here ends its handler first
                getattr(infra, "_client_state_from_id", {}).pop(client.client_id, None)
                conns.pop(client.client_id, None)
                raise ConnectionRefusedError("the 3D view's port was opened without the page's proxy: refused")

        cbs.insert(0, check)
        return True

    def close(self) -> None:
        self.server.stop()


def _urdf_source(path: Path):
    """The URDF for the viewer. A visual or collision named like a link (`<visual name="base_link">` on base_link) makes the viewer
    replace the link's frame with the mesh, and the joints above it then cannot move ("removed FrameHandle"): such names are
    given a suffix in a copy read from memory (the file is not touched; meshes are found beside the original)."""
    import io
    import xml.etree.ElementTree as ET
    from functools import partial

    try:
        root = ET.parse(path).getroot()
        links = {l.get("name") for l in root.findall("link")}
        hit = False
        for l in root.findall("link"):
            for tag in ("visual", "collision"):
                for v in l.findall(tag):
                    if v.get("name") in links:
                        v.set("name", f"{v.get('name')}_{tag}")
                        hit = True
        if not hit:
            return path
        import yourdfpy
        return yourdfpy.URDF.load(io.StringIO(ET.tostring(root, encoding="unicode")), load_collision_meshes=True,
                                  filename_handler=partial(yourdfpy.filename_handler_magic, dir=path.parent))
    except Exception:  # noqa: BLE001 - whatever the file is, the viewer reads it as before
        return path
