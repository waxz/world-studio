"""robotnode line in Steel (Skild AI's GPU solver in NVIDIA's Newton): the same line as flow.py's MuJoCo one. Chosen by the project's
`line: {simulator: steel}` (or `robotnode line PROJECT --simulator steel`); the topics, the scene and the state are robotnode line's
(line.py), so the studio draws and reads it the same, and the line's PLC programs and fieldbus run as they are.

What is flow.py's, used as it is: the units (Unit: frames, numbers, motors, surface velocities, state), the parcels' pools
(pool_specs), the controllers' io (ControllerIO, so controls.py's blocks and a project's step(io) work), the commands (Flow.command),
the moving parts' placement (as Unit.place_mocap). What is Steel's here:

  conveyors      static surfaces (belts, rollers, curves, polygon belts, a diverter's belt) carried by the kinematic traction on the
                 card: a parcel touching a surface takes its velocity (each its share), eased in over the unit's catch_up, turned
                 with a curve, kept upright; a wheel sorter's per wheel (its row's steer, its own speed). A belt's drums carry
                 too, and each free end of a flat surface gets a rounded nose (a carrying cylinder: _noses), so a parcel rides up onto
                 the next conveyor instead of running into its end face (Steel's stiff contacts stop it there; MuJoCo's soft ones not)
  moving parts   a diverter's plate, an elevator's carriage (its deck a conveying surface), a wheel sorter's wheels, the moving
                 links of an asset from files (where their motors are: nothing holds them back, unlike MuJoCo's): kinematic
                 bodies, one a part as MuJoCo's mocap bodies, placed by their motors every scan and moved there step by step in
                 their joint coordinates (Steel's state); a parcel a plate pushes is left to the push
  sources, chutes, sensors   flow.py's rules on the processor every scan (the parcels' poses read back once a scan); a top-down
                 laser banner measures the parcel under it (flow.py _measure)
Not here (the line refuses them: simulator mujoco): pallets and the robots that pick from them, the friction traction, stacking chutes.

Contacts: a conveying surface's friction is minus a parcel's, and Steel takes the mean of a pair's (Newton 1.9): parcel on surface 0
(the traction alone carries), parcel on parcel and on the frames as MuJoCo has them.
Seams (_top_face, the kernel seams): the collision also reports a parcel sliding along a surface against the hidden end face of the next
one at the same height (a curve is 18 overlapping boxes). Steel's stiff contacts stop a parcel there: it stubbed, jumped 6 mm at each seam,
drifted onto the side frame and now and then fell off. Contacts of a conveying surface that push sideways on a parcel resting at that
surface's top are taken out before the solver sees them (line.seam_filter: false leaves them in, to compare).
Parked parcels wait in a grid high above the line, held there every step."""
from __future__ import annotations

import os
import time
from pathlib import Path

import numpy as np

UNSUPPORTED = {"pallet"}
PARK_Z = 100.0
SEAM_DEPTH = 0.006   # m: a parcel's lowest point this little under a surface's top still counts as resting on it (seams)
SEAM_COS = 0.95      # a contact within 18 deg of the surface's normal carries the parcel; more sideways, it is an end face's
KIND_UNIFORM, KIND_CURVE, KIND_WHEELS = 0, 1, 2


def _xyzw(q_wxyz):
    return [float(q_wxyz[1]), float(q_wxyz[2]), float(q_wxyz[3]), float(q_wxyz[0])]


class _Data:
    """What flow.py's ControllerIO and Flow.command read of MuJoCo's data: the time, the bodies' centres (xipos)."""

    def __init__(self, nbody: int):
        self.time = 0.0
        self.xipos = np.zeros((nbody, 3))


def _qmul(a, b) -> list[float]:
    """Quaternion product a b (w x y z)."""
    aw, ax, ay, az = a
    bw, bx, by, bz = b
    return [aw * bw - ax * bx - ay * by - az * bz, aw * bx + ax * bw + ay * bz - az * by,
            aw * by - ax * bz + ay * bw + az * bx, aw * bz + ax * by - ay * bx + az * bw]


def _qmat(q) -> np.ndarray:
    w, x, y, z = q
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def _top_face(sh: dict, up) -> tuple[np.ndarray, np.ndarray]:
    """A conveying surface's top: (its normal, a point on it), in the frame sh's pos and quat are in. up: the unit's own up there. A box's top
    is its face nearest up (a tilted belt's: tilted); a cylinder's or a prism's its highest point along up."""
    R, c, up = _qmat(sh["quat"]), np.asarray(sh["pos"], float), np.asarray(up, float)
    if sh["type"] == "box":
        k = int(np.argmax(np.abs(R.T @ up)))
        n = R[:, k] * np.sign(R[:, k] @ up)
        return n, c + n * float(sh["size"][k]) / 2
    if sh["type"] == "cylinder":   # its axis: the shape's own z; size: radius, length
        a = float(np.clip(abs(R[:, 2] @ up), 0.0, 1.0))
        return up, c + up * (float(sh["size"][0]) * np.sqrt(1 - a * a) + float(sh["size"][1]) / 2 * a)
    if sh["type"] == "sphere":
        return up, c + up * float(sh["size"][0])
    n = R[:, 2] * (1.0 if R[:, 2] @ up >= 0 else -1.0)   # a prism: its outline in the shape's x y, its thickness along z
    return n, c + n * float(sh["size"][0]) / 2


def _noses(parts: list[dict]) -> list[dict]:
    """Rounded noses for a conveyor's flat surfaces: a cylinder (the belt's half thickness, its width long) across each end of a surface
    box that no other surface box of the unit carries on from (a curve's segments overlap: only its first and last ends). In Steel a parcel
    rests about a millimetre into the belt under it and runs square into the next conveyor's end face at the same height (MuJoCo's soft
    contact slides over it); a real belt turns over a drum or a nose bar there, and the parcel rides up onto it."""
    boxes = [sh for sh in parts if sh.get("role") == "surface" and sh["type"] == "box" and not sh.get("group") and sh.get("collide", True)]
    frames = [(np.asarray(sh["pos"], float), _qmat(sh["quat"]), np.asarray(sh["size"], float) / 2) for sh in boxes]
    out = []
    for sh, (c, R, h) in zip(boxes, frames):
        for side in (-1.0, 1.0):
            e = c + R @ np.array([side * h[0], 0.0, 0.0])
            covered = any(o is not sh and abs((Ro.T @ (e - co))[0]) <= ho[0] + 0.005 and abs((Ro.T @ (e - co))[1]) <= ho[1]
                          for o, (co, Ro, ho) in zip(boxes, frames))
            if not covered:
                out.append({"name": f"{sh['name'].rsplit('/', 1)[0]}/nose{len(out)}", "type": "cylinder", "size": [float(h[2]), float(2 * h[1]), 0.0],
                            "pos": e.tolist(), "quat": _qmul(sh["quat"], [0.7071068, 0.7071068, 0.0, 0.0]), "draw": False})
    return out


class _Contacts:
    """The (parcel, conveyor) pairs of the last scan (flow.py's Pairs, for Unit.touch), read from the card when first asked for."""

    def __init__(self, flow):
        self.flow, self.n, self.on, self._src = flow, 0, None, (np.zeros(0, np.int64), np.zeros(0, np.int32))

    def fresh(self, on: np.ndarray) -> None:
        self.n, self.on, self._src = self.n + 1, on, None

    @property
    def src(self) -> tuple[np.ndarray, np.ndarray]:
        if self._src is None:
            self._src = self.flow._pairs_now(self.on)
        return self._src


class SteelFlow:
    """The flow on a Newton model, stepped by Steel."""

    def __init__(self, world, opts: dict, base: Path | None = None, log=print):
        import warp as wp

        import newton
        from newton.solvers import SolverSteel

        from robotnode.assets.shapes import expand, prism_mesh
        from robotnode.flow import flow as fl
        from robotnode.flow.line import elements

        wp.config.quiet = True
        self.wp, self.newton, self.log, self.fl = wp, newton, log, fl
        if str(opts.get("traction", "kinematic")) != "kinematic":
            raise ValueError("line.simulator steel: the kinematic traction only (traction: kinematic)")
        els = elements(world)
        bad = sorted({e["kind"] for e in els if e["type"] == "generator" and (e["kind"] in UNSUPPORTED or e["kind"] not in fl.FLOW_KINDS)})
        if bad:
            raise ValueError(f"line.simulator steel: {', '.join(bad)} not in Steel yet: simulator: mujoco")
        from robotnode.assets.shapes import chute_stacks

        stack = [e["id"] for e in els if e.get("kind") == "chute" and chute_stacks(fl.params(e))]
        if stack:
            raise ValueError(f"line.simulator steel: stacking chutes ({', '.join(stack)}) not in Steel yet: simulator: mujoco")
        self.dt = float(opts.get("timestep", 0.002))
        dev = str(opts.get("device") or ("cuda:0" if wp.is_cuda_available() else "cpu"))
        pmu = float(opts.get("parcel_friction", 0.5))
        self.seam_filter = bool(opts.get("seam_filter", True))
        self.elements = {e["id"]: e for e in els if "id" in e}
        b = newton.ModelBuilder(gravity=(0.0, 0.0, -9.81))
        b.rigid_gap = float(opts.get("gap", 0.01))
        self.units, self.order, self.parcels = {}, [], []
        self.conv: list = []                         # the conveying units (Unit), in the kernel's order
        self.surface_unit: dict[int, int] = {}       # shape -> conveying unit
        self.surface_top: dict[int, tuple] = {}      # conveying shape -> its top (_top_face), in its body's frame (the world: static)
        self.machine_shapes: set[int] = set()        # shapes of moving machines that push (a diverter's plate)
        self.kin: list[dict] = []                    # moving parts: {"body", "unit", "local_pos", "local_quat", "group"}
        self.moving: list[dict] = []                 # the scene's moving parts (drawn): {"name", "element", "type", "size", "rgba", "body"}
        static = lambda: newton.ModelBuilder.ShapeConfig(mu=0.8)  # noqa: E731
        surface = lambda: newton.ModelBuilder.ShapeConfig(mu=-pmu, mu_torsional=0.0, mu_rolling=0.0)  # noqa: E731
        for el in els:
            if el["type"] == "ground":
                b.add_ground_plane()
                continue
            if el["type"] == "prop":
                self._prop(b, el)
                continue
            if el["type"] == "shape":
                if el["part"]["collide"]:   # (a shape only drawn would close a hollow one with its hull)
                    self._shape(b, -1, el["part"], static(), prism_mesh)
                continue
            u = fl.Unit(el)
            self.units[u.id] = u
            self.order.append(u)
            if u.kind in ("ir_sensor", "laser_banner"):
                u.beams = fl.sensor_rays(el, u)
                u.beam_state = [False] * len(u.beams)
            k_conv = None
            if u.kind in fl.CONVEYORS:
                k_conv = len(self.conv)
                self.conv.append(u)
            k_sub = len(self.conv)   # a machine's surfaces (assets/model.py): conveying units of their own
            self.conv += fl.carriers(u)
            parts = list(expand(el))
            if k_conv is not None:
                parts += _noses(parts)
            for sh in parts:
                group = sh.get("group")
                if group:   # a moving part: a kinematic body of its own, placed by the unit's motors
                    body = b.add_body(xform=wp.transform([float(v) for v in sh["pos"]], wp.quat(*_xyzw(sh["quat"]))),
                                      label=sh["name"], is_kinematic=True)
                    if sh.get("collide", True):
                        cfg = surface() if sh.get("role") == "surface" else static()
                        s = self._shape(b, body, {**sh, "pos": [0.0, 0.0, 0.0], "quat": [1.0, 0.0, 0.0, 0.0]}, cfg, prism_mesh)
                        if sh.get("role") == "surface" and (k_conv is not None or u.subs):
                            self.surface_unit[s] = k_sub + sh["surface"] if u.subs else k_conv
                            self.surface_top[s] = _top_face({**sh, "pos": [0.0, 0.0, 0.0], "quat": [1.0, 0.0, 0.0, 0.0]},
                                                            _qmat(sh["quat"]).T @ u.R[:, 2])
                        elif group == "plate" or group.startswith("link:"):
                            self.machine_shapes.add(s)
                    self.kin.append({"body": body, "unit": u, "local_pos": np.asarray(sh["local"]["pos"], float),
                                     "local_quat": list(sh["local"]["quat"]), "group": group})
                    if sh.get("draw", True):
                        self.moving.append({"name": sh["name"], "element": el["id"], "type": sh["type"], "size": sh["size"],
                                            "rgba": sh["rgba"], "body": body, **({"index": sh["index"]} if sh["type"] == "mesh" else {})})
                    continue
                if not sh.get("collide", True):
                    continue
                # a belt's drums and noses (_noses) turn with it: they carry a parcel crossing onto the next conveyor as the belt does (a
                # static drum's friction held one there: Steel's dry friction sticks where MuJoCo's soft contact creeps over)
                drum = k_conv is not None and str(sh.get("name", "")).rsplit("/", 1)[-1].startswith(("drum", "nose"))
                if (sh.get("role") == "surface" or drum) and (k_conv is not None or u.subs):
                    s = self._shape(b, -1, sh, surface(), prism_mesh)
                    self.surface_unit[s] = k_sub + sh["surface"] if u.subs else k_conv
                    self.surface_top[s] = _top_face(sh, u.R[:, 2])
                else:
                    self._shape(b, -1, sh, static(), prism_mesh)
            if u.kind == "source":
                for k, ps in enumerate(fl.pool_specs(el)):
                    hx, hy, hz = (v / 2 for v in ps["size"])
                    i = len(self.parcels)
                    body = b.add_body(xform=wp.transform(self._park_pos(i), wp.quat_identity()), label=f"{u.id}/parcel{k}")
                    b.add_shape_box(body, hx=hx, hy=hy, hz=hz, cfg=newton.ModelBuilder.ShapeConfig(mu=pmu, density=ps["mass"] / (8 * hx * hy * hz)))
                    s = {"name": f"{u.id}/parcel{k}", "source": u.id, "body": body, "active": False, "half": np.array([hx, hy, hz]),
                         "size": list(ps["size"]), "rgba": list(ps["rgba"]), "mass": ps["mass"], "index": i}
                    self.parcels.append(s)
                    u.slots.append(s)
        self.model = m = b.finalize(device=dev)
        nb = m.body_count
        self.d = _Data(nb)
        self.p_body = np.array([s["body"] for s in self.parcels], int)
        self.p_active = np.zeros(len(self.parcels), bool)
        self.body_parcel = np.full(nb, -1, np.int32)
        for s in self.parcels:
            self.body_parcel[s["body"]] = s["index"]
        # Steel's state is the joint coordinates: a free joint's position + quaternion (x y z w) at joint_q, its COM's linear then angular
        # velocity (world) at joint_qd; body_q follows from them
        jc, qs, ds = m.joint_child.numpy(), m.joint_q_start.numpy(), m.joint_qd_start.numpy()
        self.body_qs = np.full(nb, -1, np.int32)
        self.body_ds = np.full(nb, -1, np.int32)
        for j, child in enumerate(jc):
            if child >= 0:
                self.body_qs[child], self.body_ds[child] = qs[j], ds[j]
        n_par = len(self.parcels)
        sopts = {"solve_mode": "colored", "articulated_contact_response": "propagation", "iterations": int(opts.get("iterations") or 2),
                 "baumgarte": 0.5, "propagation_constraint_max": int(opts.get("constraint_max", max(4096, 12 * n_par + 1024))),
                 **dict(opts.get("steel_options") or {})}
        self.solver = SolverSteel(m, **sopts)
        # moving parts against the frame and each other: contacts that cannot move anything (most of them, with a sorter's wheels)
        self.pipe = newton.CollisionPipeline(m, broad_phase="explicit", include_static_kinematic_pairs=False)
        self.contacts = self.pipe.contacts()
        self.s0, self.s1, self.ctl = m.state(), m.state(), m.control()
        newton.eval_fk(m, m.joint_q, m.joint_qd, self.s0)
        self._device_arrays(dev)
        self._kernels()
        # the controllers: the project's programs, then the fieldbus's inner one (as line.py make_flow), run with flow.py's io
        ctrls = [str((base / c) if base is not None and not Path(c).is_absolute() else Path(c)) for c in opts.get("controllers") or []]
        cparams = {}
        fb = opts.get("fieldbus")
        if fb:
            from robotnode.fieldbus import inner

            ctrls.append(inner.__file__)
            fb = fb if isinstance(fb, dict) else {}
            cparams[inner.__file__] = {"line": str(opts.get("name", "line")), "big_endian": 1 if fb.get("endian") == "BE" else 0}
        self.arms, self._ck = {}, None
        self._pairs = _Contacts(self)
        for k, u in enumerate(self.conv):
            u._pairs, u._i = self._pairs, k
        self._kernel_tables()
        self.io = fl.ControllerIO(self)
        self.ctrls = []
        for f in ctrls:
            c = {"file": f, "mod": None, "error": None, "memory": {}, "log": [], "steps": 0, "params": dict(cparams.get(f, {})), "config": None}
            try:
                c["mod"] = fl.load_controller(f)
            except Exception as e:  # noqa: BLE001  (a broken controller must not stop the line: said)
                c["error"] = f"{type(e).__name__}: {e}"
                c["log"].append({"t": 0.0, "level": "error", "text": f"not loaded: {c['error']}"})
            self.ctrls.append(c)
        self.time = 0.0
        self.graph = None
        self._X = self.s0.body_q.numpy()
        self._place(first=True)
        self._surfaces()
        self._hold_parked()
        for c in self.ctrls:
            self._call(c, "reset")

    def _kernel_tables(self) -> None:
        """What the scan's C functions read (flowkern.c contact_pairs, beams_hit), fixed for this build. None: numpy instead."""
        from robotnode.flow import ckernel

        self._lib = None if os.environ.get("STUDIO_NO_CKERNEL") or not self.parcels else ckernel.load()
        if self._lib is None:
            return
        i32 = lambda x: np.ascontiguousarray(x, np.int32)  # noqa: E731
        T = self._ctab = {"su": i32(self._su), "sb": i32(self._shape_body), "bp": i32(self.body_parcel), "body": i32(self.p_body),
                          "half": np.ascontiguousarray([s["half"] for s in self.parcels], np.float64),
                          "seen": np.zeros(max(1, len(self.conv)) * len(self.parcels), np.uint8)}
        T["shapes"] = tuple(T[k].ctypes.data for k in ("su", "sb", "bp"))
        T["parcels"] = (len(self.parcels), T["body"].ctypes.data, self.p_active.ctypes.data, T["half"].ctypes.data)

    # ---- building ----------------------------------------------------------------------------------------------------
    @staticmethod
    def _park_pos(i: int):
        return (float(i % 40), float(i // 40), PARK_Z)

    def _prop(self, b, el) -> None:
        from robotnode.world import rpy_quat

        wp, newton = self.wp, self.newton
        pose = el["pose"]
        x = wp.transform([float(v) for v in pose["pos"]], wp.quat(*_xyzw(rpy_quat(np.radians(pose["rpy_deg"])))))
        s = el["size"]
        cfg = newton.ModelBuilder.ShapeConfig(mu=0.8, has_shape_collision=bool(el.get("collide", True)))
        if el["shape"] == "box":
            b.add_shape_box(-1, xform=x, hx=s[0] / 2, hy=s[1] / 2, hz=s[2] / 2, cfg=cfg)
        elif el["shape"] == "cylinder":
            b.add_shape_cylinder(-1, xform=x, radius=s[0], half_height=s[1] / 2, cfg=cfg)
        else:
            b.add_shape_sphere(-1, xform=x, radius=s[0], cfg=cfg)

    def _shape(self, b, body: int, sh: dict, cfg, prism_mesh) -> int:
        wp, newton = self.wp, self.newton
        x = wp.transform([float(v) for v in sh["pos"]], wp.quat(*_xyzw(sh["quat"])))
        s = sh["size"]
        lab = {"label": sh["name"]} if sh.get("name") else {}
        if sh["type"] == "box":
            return b.add_shape_box(body, xform=x, hx=s[0] / 2, hy=s[1] / 2, hz=s[2] / 2, cfg=cfg, **lab)
        if sh["type"] == "cylinder":
            return b.add_shape_cylinder(body, xform=x, radius=s[0], half_height=s[1] / 2, cfg=cfg, **lab)
        if sh["type"] == "sphere":
            return b.add_shape_sphere(body, xform=x, radius=s[0], cfg=cfg, **lab)
        if sh["type"] in ("prism", "mesh"):
            pts, faces = prism_mesh(sh["verts"], s[0]) if sh["type"] == "prism" else sh["mesh"]
            mesh = newton.Mesh(pts.astype(np.float32), faces.astype(np.int32).ravel(), compute_inertia=False)
            add = getattr(b, "add_shape_convex_hull", None) or b.add_shape_mesh
            return add(body, xform=x, mesh=mesh, cfg=cfg)
        raise ValueError(f"a {sh['type']} shape: box, cylinder, sphere, prism or mesh")

    def _device_arrays(self, dev) -> None:
        wp, m = self.wp, self.model
        nb, nc = m.body_count, max(1, len(self.conv))
        su = np.full(m.shape_count, -1, np.int32)
        for s, k in self.surface_unit.items():
            su[s] = k
        sm = np.zeros(m.shape_count, np.int32)
        for s in self.machine_shapes:
            sm[s] = 1
        self._su, self._shape_body = su, m.shape_body.numpy()
        arr = lambda x, t: wp.array(x, dtype=t, device=dev)  # noqa: E731
        self.d_shape_unit, self.d_shape_machine = arr(su, wp.int32), arr(sm, wp.int32)
        self.d_body_parcel, self.d_qs, self.d_ds = arr(self.body_parcel, wp.int32), arr(self.body_qs, wp.int32), arr(self.body_ds, wp.int32)
        tn, tp = np.zeros((m.shape_count, 3), np.float32), np.zeros((m.shape_count, 3), np.float32)
        for s, (n, x) in self.surface_top.items():
            tn[s], tp[s] = n, x
        half = np.zeros((nb, 3), np.float32)
        for s in self.parcels:
            half[s["body"]] = s["half"]
        self.d_top_n, self.d_top_p, self.d_half = arr(tn, wp.vec3), arr(tp, wp.vec3), arr(half, wp.vec3)
        self.d_active = wp.zeros(nb, dtype=wp.int32, device=dev)
        self.d_park = arr(np.array([self._park_pos(int(self.body_parcel[k])) if self.body_parcel[k] >= 0 else (0.0, 0.0, 0.0) for k in range(nb)],
                                   np.float32), wp.vec3)
        kinds = self._ckinds = [KIND_CURVE if u.kind in ("curved_belt", "curved_roller") else KIND_WHEELS if u.kind == "wheel_sorter" else KIND_UNIFORM
                 for u in self.conv] or [0]
        self.d_ckind = arr(np.array(kinds, np.int32), wp.int32)
        self.d_cR = arr(np.array([u.R for u in self.conv] or [np.eye(3)], np.float32), wp.mat33)
        self.d_ct = arr(np.array([u.t for u in self.conv] or [np.zeros(3)], np.float32), wp.vec3)
        self.d_ccatch = arr(np.array([u.catch_up for u in self.conv] or [0.1], np.float32), float)
        # a wheel sorter's grid: its length, width, rows, columns, and where its wheels' velocities start in d_wheel_v
        grid, off = [], 0
        for u in self.conv:
            if u.kind == "wheel_sorter":
                grid.append((u.p["length"], u.p["width"], u.rows, u.cols, off))
                off += u.rows * u.cols
            else:
                grid.append((1.0, 1.0, 1, 1, 0))
        self.wheel_count = max(1, off)
        g = np.array(grid or [(1.0, 1.0, 1, 1, 0)], np.float64)
        self.d_off = g[:, 4]
        self.d_glen, self.d_gwid = arr(g[:, 0].astype(np.float32), float), arr(g[:, 1].astype(np.float32), float)
        self.d_grows, self.d_gcols, self.d_goff = (arr(g[:, k].astype(np.int32), wp.int32) for k in (2, 3, 4))
        self.d_cvel, self.d_cw = wp.zeros(nc, dtype=wp.vec3, device=dev), wp.zeros(nc, dtype=float, device=dev)
        self.d_wheel_v = wp.zeros(self.wheel_count, dtype=wp.vec3, device=dev)
        for name, t in (("n", float), ("v", wp.vec3), ("w", float), ("c", float), ("pushed", wp.int32)):
            setattr(self, f"d_acc_{name}", wp.zeros(nb, dtype=t, device=dev))
        nk = max(1, len(self.kin))
        self.kin_bodies = np.array([k["body"] for k in self.kin] or [0], np.int32)
        self.d_kin_body = arr(self.kin_bodies, wp.int32)
        self.d_kin_v = wp.zeros(nk, dtype=wp.vec3, device=dev)        # linear velocity this scan (to the next pose)
        self.d_kin_w = wp.zeros(nk, dtype=wp.vec3, device=dev)        # its turning
        self.d_kin_quat = wp.zeros(nk, dtype=wp.quat, device=dev)     # orientation this scan
        self.kin_n = len(self.kin)
        self._turned = False
        # what the processor sends each scan, kept: a unit at rest (Unit.rest) is worked out once, not every scan
        self._conv_v, self._conv_w = np.zeros((nc, 3), np.float32), np.zeros(nc, np.float32)
        self._wheel_v, self._turning = np.zeros((self.wheel_count, 3), np.float32), {}
        self._kin_pos, self._kin_quat = np.zeros((nk, 3), np.float32), np.zeros((nk, 4), np.float32)
        self._conv_of = [(u.parent or u, k, u, int(self.d_off[k])) for k, u in enumerate(self.conv)]
        kin_of: dict = {}
        for i, k in enumerate(self.kin):
            kin_of.setdefault(k["unit"], []).append(i)
        self._kin_of = list(kin_of.items())
        self._conv_done, self._kin_done = set(), set()

    def _kernels(self) -> None:
        wp = self.wp

        @wp.kernel
        def zero(n: wp.array(dtype=float), v: wp.array(dtype=wp.vec3), w: wp.array(dtype=float), c: wp.array(dtype=float),
                 pushed: wp.array(dtype=wp.int32)):
            i = wp.tid()
            n[i] = 0.0
            v[i] = wp.vec3(0.0)
            w[i] = 0.0
            c[i] = 0.0
            pushed[i] = 0

        @wp.kernel
        def seams(count: wp.array(dtype=wp.int32), sh0: wp.array(dtype=wp.int32), sh1: wp.array(dtype=wp.int32), normal: wp.array(dtype=wp.vec3),
                  shape_body: wp.array(dtype=wp.int32), shape_unit: wp.array(dtype=wp.int32), body_parcel: wp.array(dtype=wp.int32),
                  top_n: wp.array(dtype=wp.vec3), top_p: wp.array(dtype=wp.vec3), half: wp.array(dtype=wp.vec3), body_q: wp.array(dtype=wp.transform)):
            """A parcel resting at a conveying surface's top against that surface's side (its hidden end face at a seam): no contact. Both
            its shapes none: Steel then has no body to act on (one alone would be the world holding the other)."""
            k = wp.tid()
            if k >= count[0]:
                return
            surf = sh0[k]
            other = sh1[k]
            if surf < 0 or other < 0:
                return
            if shape_unit[surf] < 0:
                surf = sh1[k]
                other = sh0[k]
            if shape_unit[surf] < 0:
                return
            b = shape_body[other]
            if b < 0:
                return
            if body_parcel[b] < 0:
                return
            n = top_n[surf]
            p = top_p[surf]
            if shape_body[surf] >= 0:   # a moving deck or wheel: where it is now
                n = wp.transform_vector(body_q[shape_body[surf]], n)
                p = wp.transform_point(body_q[shape_body[surf]], p)
            if wp.abs(wp.dot(normal[k], n)) >= SEAM_COS:
                return
            l = wp.quat_rotate_inv(wp.transform_get_rotation(body_q[b]), n)
            h = half[b]
            low = wp.dot(n, wp.transform_get_translation(body_q[b]) - p) - (wp.abs(l[0]) * h[0] + wp.abs(l[1]) * h[1] + wp.abs(l[2]) * h[2])
            if low > -SEAM_DEPTH:
                sh0[k] = -1
                sh1[k] = -1

        @wp.kernel
        def gather(count: wp.array(dtype=wp.int32), sh0: wp.array(dtype=wp.int32), sh1: wp.array(dtype=wp.int32),
                   shape_body: wp.array(dtype=wp.int32), shape_unit: wp.array(dtype=wp.int32), shape_machine: wp.array(dtype=wp.int32),
                   body_parcel: wp.array(dtype=wp.int32), active: wp.array(dtype=wp.int32), body_q: wp.array(dtype=wp.transform),
                   body_com: wp.array(dtype=wp.vec3), ckind: wp.array(dtype=wp.int32), cvel: wp.array(dtype=wp.vec3), cw: wp.array(dtype=float),
                   cR: wp.array(dtype=wp.mat33), ct: wp.array(dtype=wp.vec3), catch: wp.array(dtype=float),
                   glen: wp.array(dtype=float), gwid: wp.array(dtype=float), grows: wp.array(dtype=wp.int32), gcols: wp.array(dtype=wp.int32),
                   goff: wp.array(dtype=wp.int32), wheel_v: wp.array(dtype=wp.vec3),
                   acc_n: wp.array(dtype=float), acc_v: wp.array(dtype=wp.vec3), acc_w: wp.array(dtype=float), acc_c: wp.array(dtype=float),
                   pushed: wp.array(dtype=wp.int32)):
            k = wp.tid()
            if k >= count[0]:
                return
            a = sh0[k]
            c = sh1[k]
            if a < 0 or c < 0:
                return
            # a machine's plate on a parcel: the parcel is left to the push (flow.py)
            if shape_machine[a] == 1 or shape_machine[c] == 1:
                other = c
                if shape_machine[c] == 1:
                    other = a
                pb = shape_body[other]
                if pb >= 0:
                    if body_parcel[pb] >= 0:
                        pushed[pb] = 1
                return
            unit = int(-1)
            other = int(-1)
            if shape_unit[a] >= 0:
                unit = shape_unit[a]
                other = c
            elif shape_unit[c] >= 0:
                unit = shape_unit[c]
                other = a
            if unit < 0:
                return
            body = shape_body[other]
            if body < 0:
                return
            if body_parcel[body] < 0 or active[body] == 0:
                return
            x = wp.transform_point(body_q[body], body_com[body])
            v = cvel[unit]
            w = float(0.0)
            kind = ckind[unit]
            if kind == 1:   # a turn about the unit's frame (flow.py Unit.surface_velocities): R (w x local)
                R = cR[unit]
                loc = wp.transpose(R) * (x - ct[unit])
                w = cw[unit]
                v = R * wp.vec3(-w * loc[1], w * loc[0], 0.0)
            elif kind == 2:   # a wheel sorter: the wheel under the parcel (flow.py Unit.surface_velocity)
                R = cR[unit]
                loc = wp.transpose(R) * (x - ct[unit])
                rows = grows[unit]
                cols = gcols[unit]
                i = wp.clamp(int(loc[0] / glen[unit] * float(rows)), 0, rows - 1)
                j = wp.clamp(int((loc[1] + gwid[unit] * 0.5) / gwid[unit] * float(cols)), 0, cols - 1)
                v = wheel_v[goff[unit] + i * cols + j]
            wp.atomic_add(acc_n, body, 1.0)
            wp.atomic_add(acc_v, body, v)
            wp.atomic_add(acc_w, body, w)
            wp.atomic_add(acc_c, body, catch[unit])

        @wp.kernel
        def carry(dt: float, acc_n: wp.array(dtype=float), acc_v: wp.array(dtype=wp.vec3), acc_w: wp.array(dtype=float),
                  acc_c: wp.array(dtype=float), pushed: wp.array(dtype=wp.int32), ds: wp.array(dtype=wp.int32),
                  body_parcel: wp.array(dtype=wp.int32), joint_qd: wp.array(dtype=float)):
            b = wp.tid()
            n = acc_n[b]
            d = ds[b]
            if n <= 0.0 or d < 0:
                return
            if body_parcel[b] < 0 or pushed[b] != 0:
                return
            vs = acc_v[b] / n
            ws = acc_w[b] / n
            k = wp.min(1.0, dt / wp.max(acc_c[b] / n, 0.005))
            v = wp.vec3(joint_qd[d], joint_qd[d + 1], joint_qd[d + 2])
            om = wp.vec3(joint_qd[d + 3], joint_qd[d + 4], joint_qd[d + 5])
            if ws != 0.0:   # on a curve: the velocity turned with the surface first (flow.py _kinematic)
                cs = wp.cos(ws * dt)
                sn = wp.sin(ws * dt)
                v = wp.vec3(cs * v[0] - sn * v[1], sn * v[0] + cs * v[1], v[2])
            v = wp.vec3(v[0] + (vs[0] - v[0]) * k, v[1] + (vs[1] - v[1]) * k, v[2])
            om = wp.vec3(0.0, 0.0, om[2] + (ws - om[2]) * k)   # upright: no roll or pitch on a conveyor
            for i in range(3):
                joint_qd[d + i] = v[i]
                joint_qd[d + 3 + i] = om[i]

        @wp.kernel
        def hold(active: wp.array(dtype=wp.int32), body_parcel: wp.array(dtype=wp.int32), park: wp.array(dtype=wp.vec3),
                 qs: wp.array(dtype=wp.int32), ds: wp.array(dtype=wp.int32), joint_q: wp.array(dtype=float),
                 joint_qd: wp.array(dtype=float), body_q: wp.array(dtype=wp.transform)):
            b = wp.tid()
            if body_parcel[b] < 0 or active[b] != 0 or qs[b] < 0:
                return
            q = qs[b]
            d = ds[b]
            p = park[b]
            for i in range(3):
                joint_q[q + i] = p[i]
            joint_q[q + 3] = 0.0
            joint_q[q + 4] = 0.0
            joint_q[q + 5] = 0.0
            joint_q[q + 6] = 1.0
            for i in range(6):
                joint_qd[d + i] = 0.0
            body_q[b] = wp.transform(p, wp.quat_identity())

        @wp.kernel
        def drive(dt: float, kin_body: wp.array(dtype=wp.int32), kin_v: wp.array(dtype=wp.vec3), kin_w: wp.array(dtype=wp.vec3),
                  kin_quat: wp.array(dtype=wp.quat), qs: wp.array(dtype=wp.int32), ds: wp.array(dtype=wp.int32), joint_q: wp.array(dtype=float), joint_qd: wp.array(dtype=float)):
            """The moving parts one step on, towards their next pose (their joint coordinates: Steel's state)."""
            k = wp.tid()
            b = kin_body[k]
            q = qs[b]
            d = ds[b]
            v = kin_v[k]
            w = kin_w[k]
            r = kin_quat[k]
            for i in range(3):
                joint_q[q + i] = joint_q[q + i] + v[i] * dt
                joint_qd[d + i] = v[i]
                joint_qd[d + 3 + i] = w[i]
            joint_q[q + 3] = r[0]
            joint_q[q + 4] = r[1]
            joint_q[q + 5] = r[2]
            joint_q[q + 6] = r[3]

        self.k_zero, self.k_gather, self.k_carry, self.k_hold, self.k_drive = zero, gather, carry, hold, drive
        self.k_seams = seams

    # ---- the units' surfaces and moving parts (each scan: their motors ramp) ---------------------------------------
    def _surfaces(self) -> None:
        v, w, wv, turning, done = self._conv_v, self._conv_w, self._wheel_v, self._turning, self._conv_done
        todo = [r for r in self._conv_of if not r[0].rest or r[1] not in done]
        if not todo:
            return
        for owner, k, u, off in todo:
            (done.add if owner.rest else done.discard)(k)
            turning.pop(k, None)
            v[k], w[k] = 0.0, 0.0
            if u.kind == "surface" and (t := u.turning()) is not None:
                turning[k], w[k] = t[1], t[0]
                continue
            if u.kind == "wheel_sorter":
                for i in range(u.rows):
                    a = np.radians(u.motors[f"steer{i}"].actual)
                    for j in range(u.cols):
                        s = u.motors[f"wheel{i}_{j}"].actual
                        wv[off + i * u.cols + j] = u.world_dir(np.array([s * np.cos(a), s * np.sin(a), 0.0]))
                continue
            if u.kind in ("curved_belt", "curved_roller"):
                w[k] = u.sign * u.motors["belt"].actual / u.rc
            else:
                uv = u.uniform_velocity()
                v[k] = uv if uv is not None else 0.0
        if turning or self._turned:   # a machine's surfaces that turn their parcels: a curve about where each turns now
            self._turned = bool(turning)
            kinds, R, c = np.array(self._ckinds, np.int32), np.array([u.R for u in self.conv], np.float32), np.array([u.t for u in self.conv], np.float32)
            for k, at in turning.items():
                kinds[k], R[k], c[k] = KIND_CURVE, np.eye(3), at
            self.d_ckind.assign(kinds)
            self.d_cR.assign(R)
            self.d_ct.assign(c)
        self.d_cvel.assign(v)
        self.d_cw.assign(w)
        self.d_wheel_v.assign(wv)

    def _part_pose_now(self, k: dict):
        """A moving part's world pose from its unit's motors (as flow.py Unit.place_mocap): (position, quaternion w x y z)."""
        from robotnode.assets.shapes import Y_AXIS, _quat_mul, _quat_rot, rpy_quat

        u, group = k["unit"], k["group"]
        p = u.p
        off = np.zeros(3)
        q = k["local_quat"]
        if group.startswith("link:"):
            turn, shift = u.linked()[0][group[5:]]
            return u.t + u.R @ (_quat_rot(turn, k["local_pos"]) + shift), _quat_mul(u.q, _quat_mul(turn, q))
        if group == "plate":
            g = u.pusher
            off[1] = g["plate_y"](u.motors["stroke"].actual) - g["plate_y"](p["stroke"])
        elif group == "carriage":
            off[2] = (u.motors["lift"].actual - float(np.clip(p["platform"], 0, max(2, int(p["levels"])) - 1))) * p["level_height"]
        elif group.startswith("wheel:"):
            i = int(group.split(":")[1])
            q = _quat_mul(rpy_quat([0, 0, u.motors[f"steer{i}"].actual]), Y_AXIS)
        return u.t + u.R @ (k["local_pos"] + off), _quat_mul(u.q, q)

    def _place(self, scan_dt: float = 0.0, first: bool = False) -> None:
        """The moving parts' next poses: a velocity that takes each there over the coming scan, its orientation now."""
        if not self.kin:
            return
        pos, quat, moving = self._kin_pos, self._kin_quat, []
        for u, rows in self._kin_of:
            if u.rest and u in self._kin_done:
                continue
            (self._kin_done.add if u.rest else self._kin_done.discard)(u)
            moving += rows
            for i in rows:
                p, q = self._part_pose_now(self.kin[i])
                pos[i], quat[i] = p, _xyzw(q)
        cur = self._X[self.kin_bodies[:len(self.kin)], :3]
        vel = np.zeros_like(pos) if first or scan_dt <= 0 else ((pos - cur) / scan_dt).astype(np.float32)
        if first:   # placed where they are at the start
            jq = self.s0.joint_q.numpy()
            for i, k in enumerate(self.kin):
                qi = int(self.body_qs[k["body"]])
                jq[qi:qi + 3], jq[qi + 3:qi + 7] = pos[i], quat[i]
            self.s0.joint_q.assign(jq)
            self.newton.eval_fk(self.model, self.s0.joint_q, self.s0.joint_qd, self.s0)
        turn = np.zeros_like(pos)   # rad/s: a link that swings pushes with its side's speed (a sorter's wheels only turn on the spot)
        if not first and scan_dt > 0:
            for i in moving:
                k = self.kin[i]
                if k["group"].startswith("link:"):
                    w, v = quat[i, 3], quat[i, :3]                      # the next orientation times the present one's conjugate
                    w0, v0 = self._X[k["body"], 6], self._X[k["body"], 3:6]
                    s, d = float(w * w0 + v @ v0), w0 * v - w * v0 - np.cross(v, v0)
                    turn[i] = 2 * np.arctan2(np.linalg.norm(d), abs(s)) / scan_dt * np.copysign(1, s) * d / max(np.linalg.norm(d), 1e-12)
        self.d_kin_w.assign(turn)
        self.d_kin_v.assign(vel)
        self.d_kin_quat.assign(quat)

    # ---- stepping ----------------------------------------------------------------------------------------------------
    def _physics(self) -> None:
        wp, m = self.wp, self.model
        nb = m.body_count
        if self.kin_n:
            wp.launch(self.k_drive, self.kin_n, [self.dt, self.d_kin_body, self.d_kin_v, self.d_kin_w, self.d_kin_quat, self.d_qs, self.d_ds,
                                                 self.s0.joint_q, self.s0.joint_qd])
        self.pipe.collide(self.s0, self.contacts)
        if self.seam_filter:
            c = self.contacts
            wp.launch(self.k_seams, c.rigid_contact_max, [c.rigid_contact_count, c.rigid_contact_shape0, c.rigid_contact_shape1, c.rigid_contact_normal,
                                                          m.shape_body, self.d_shape_unit, self.d_body_parcel, self.d_top_n, self.d_top_p, self.d_half,
                                                          self.s0.body_q])
        self.solver.step(self.s0, self.s1, self.ctl, self.contacts, self.dt)
        self.s0.assign(self.s1)
        c = self.contacts
        wp.launch(self.k_zero, nb, [self.d_acc_n, self.d_acc_v, self.d_acc_w, self.d_acc_c, self.d_acc_pushed])
        wp.launch(self.k_gather, c.rigid_contact_max, [c.rigid_contact_count, c.rigid_contact_shape0, c.rigid_contact_shape1, m.shape_body,
                                                        self.d_shape_unit, self.d_shape_machine, self.d_body_parcel, self.d_active,
                                                        self.s0.body_q, m.body_com, self.d_ckind, self.d_cvel, self.d_cw, self.d_cR, self.d_ct,
                                                        self.d_ccatch, self.d_glen, self.d_gwid, self.d_grows, self.d_gcols, self.d_goff,
                                                        self.d_wheel_v, self.d_acc_n, self.d_acc_v, self.d_acc_w, self.d_acc_c, self.d_acc_pushed])
        wp.launch(self.k_carry, nb, [self.dt, self.d_acc_n, self.d_acc_v, self.d_acc_w, self.d_acc_c, self.d_acc_pushed, self.d_ds,
                                     self.d_body_parcel, self.s0.joint_qd])
        wp.launch(self.k_hold, nb, [self.d_active, self.d_body_parcel, self.d_park, self.d_qs, self.d_ds, self.s0.joint_q, self.s0.joint_qd,
                                    self.s0.body_q])

    def step(self) -> None:
        """One physics step (the moving parts, the collision, Steel, the traction, the parked parcels held): a CUDA graph after the
        first steps."""
        wp = self.wp
        if self.graph not in (None, False):
            wp.capture_launch(self.graph)
        elif self.model.device.is_cuda and self.time > 3 * self.dt and self.graph is None:
            try:
                with wp.ScopedCapture(device=self.model.device) as cap:
                    self._physics()
                self.graph = cap.graph
                wp.capture_launch(self.graph)
            except Exception as e:  # noqa: BLE001
                self.graph = False
                self.log(f"[line] no CUDA graph ({type(e).__name__}: {e}): kernel by kernel")
                self._physics()
        else:
            self._physics()
        self.time += self.dt
        self.d.time = self.time

    def _hold_parked(self) -> None:
        self.wp.launch(self.k_hold, self.model.body_count, [self.d_active, self.d_body_parcel, self.d_park, self.d_qs, self.d_ds,
                                                            self.s0.joint_q, self.s0.joint_qd, self.s0.body_q])

    # ---- once a scan (on the processor) ------------------------------------------------------------------------------
    def after_steps(self, scan_dt: float) -> None:
        """The poses read back; which parcels touch which conveyor; sources, chutes, sensors; the controllers; the motors on and the
        moving parts' next poses."""
        X = self.s0.body_q.numpy()
        self._X = X
        self.d.xipos = X[:, :3].astype(float)
        self._touches()
        t = self.time
        for u in self.order:
            if u.kind == "source":
                self._spawn(u, t, X)
            elif u.kind == "chute":
                self._chute(u, t, X)
            elif u.kind in ("ir_sensor", "laser_banner"):
                self._sense(u, t, X)
        self.io._due()
        for c in self.ctrls:
            self._call(c, "step")
        for s in [s for s in self.parcels if s["active"] and X[s["body"], 2] < -2.0]:
            self._park(s)
        for u in self.order:
            if u.rest or not u.motors:
                continue
            u.rest, u.clock = True, self.time
            for mo in u.motors.values():
                a = mo.actual
                mo.step(scan_dt)
                if a != mo.actual or a != mo._set:
                    u.rest = False
        self._surfaces()
        self._place(scan_dt)

    def _touches(self) -> None:
        """A scan's new contacts: each conveyor's parcels (Unit.touch: an elevator's on_deck, io.parcels_on) are worked out when one
        is asked for (_pairs_now): reading the contacts back from the card costs more than all else here."""
        self._pairs.fresh(self.p_active.copy())   # (which parcels were on: a chute takes some away in this scan)

    def _pairs_now(self, on: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
        """The (parcel, conveyor) pairs that touch, by parcel, from the last step's contacts."""
        c = self.contacts
        n = int(c.rigid_contact_count.numpy()[0])
        if not n:
            return np.zeros(0, np.int64), np.zeros(0, np.int32)
        a, b = c.rigid_contact_shape0.numpy()[:n], c.rigid_contact_shape1.numpy()[:n]
        np_ = len(self.parcels)
        if self._lib is not None:
            T = self._ctab
            pp, uu = np.empty(2 * n, np.int32), np.empty(2 * n, np.int32)
            m = self._lib.contact_pairs(n, a.ctypes.data, b.ctypes.data, *T["shapes"], on.ctypes.data, np_, T["seen"].ctypes.data,
                                        pp.ctypes.data, uu.ctypes.data)
            by = np.argsort(pp[:m], kind="stable")
            return pp[:m][by].astype(np.int64), uu[:m][by]
        x, y = np.concatenate([a, b]), np.concatenate([b, a])
        ok = (x >= 0) & (y >= 0)
        u, body = self._su[x[ok]], self._shape_body[y[ok]]
        ok = (u >= 0) & (body >= 0)
        u, p = u[ok], self.body_parcel[body[ok]]
        ok = p >= 0
        ok[ok] = on[p[ok]]
        code = np.unique(p[ok].astype(np.int64) * len(self.conv) + u[ok])
        return code // len(self.conv), (code % len(self.conv)).astype(np.int32)

    def _free(self, X):
        idx = np.flatnonzero(self.p_active)
        return idx, (X[self.p_body[idx], :3] if len(idx) else np.zeros((0, 3)))

    def _set_active(self, s: dict, on: bool, pos=None, quat_wxyz=None) -> None:
        s["active"] = on
        self.p_active[s["index"]] = on
        a = self.d_active.numpy()
        a[s["body"]] = 1 if on else 0
        self.d_active.assign(a)
        if on:   # the free joint's coordinates (Steel's state), and body_q to match until the next step
            b, qi, di = s["body"], int(self.body_qs[s["body"]]), int(self.body_ds[s["body"]])
            pose = [*map(float, pos), *_xyzw(quat_wxyz)]
            jq = self.s0.joint_q.numpy()
            jq[qi:qi + 7] = pose
            self.s0.joint_q.assign(jq)
            jqd = self.s0.joint_qd.numpy()
            jqd[di:di + 6] = 0.0
            self.s0.joint_qd.assign(jqd)
            bq = self.s0.body_q.numpy()
            bq[b] = pose
            self.s0.body_q.assign(bq)
        else:
            self._hold_parked()

    def _park(self, s: dict) -> None:   # (flow.py's name: Flow.command and the controllers' io call it)
        if s["active"]:
            self._set_active(s, False)

    def _spawn(self, u, t: float, X) -> None:
        from robotnode.assets.shapes import _quat_mul, rpy_quat

        p = u.p
        if not u.on or t < u.next:
            return
        L, W, h = p["length"], p["width"], p["height"]
        lx = (self._free(X)[1] - u.t) @ u.R
        u.blocked = bool(np.any((lx[:, 0] >= -0.05) & (lx[:, 0] <= L + 0.05) & (np.abs(lx[:, 1]) <= W / 2 + 0.05)
                                & (lx[:, 2] >= h - 0.15) & (lx[:, 2] <= h + p["max_height"] + 0.6)))
        if u.blocked:
            return
        free = [s for s in u.slots if not s["active"]]
        if not free:
            return
        s = free[0]
        yaw = u.rng.uniform(-p["yaw_jitter_deg"], p["yaw_jitter_deg"])
        self._set_active(s, True, u.t + u.R @ np.array([L / 2, 0.0, h + s["half"][2] + 0.01]), _quat_mul(u.q, rpy_quat([0, 0, yaw])))
        u.spawned += 1
        u.next = t + max(0.05, p["interval"] + u.rng.uniform(-p["jitter"], p["jitter"]))

    def _chute(self, u, t: float, X) -> None:
        from robotnode.assets.shapes import chute_catch_height

        p = u.p
        u.now = t
        L, W, h = p["length"], p["width"], p["height"]
        top = h + chute_catch_height(p) + 0.02
        idx, Xf = self._free(X)
        lx = (Xf - u.t) @ u.R
        ins = idx[(lx[:, 0] >= 0) & (lx[:, 0] <= L) & (np.abs(lx[:, 1]) <= W / 2) & (lx[:, 2] >= h - 0.02) & (lx[:, 2] <= top)].tolist()
        u.inside &= set(ins)
        for k in ins:
            if k in u.inside and p["mode"] != "delete":
                continue
            u.count += 1
            u.times.append(t)
            if p["mode"] == "delete":
                u.inside.discard(k)
                self._park(self.parcels[k])
            else:
                u.inside.add(k)
        u.full = p["mode"] == "keep" and len(u.inside) >= int(p["capacity"])

    def _sense(self, u, t: float, X) -> None:
        """Each beam against every active parcel's box near the sensor (a slab test in the box's frame): blocked, edges; a top-down
        banner measures. In C (flowkern.c beams_hit), else in numpy (_beams)."""
        was = any(u.beam_state)
        if not hasattr(u, "beam_p0"):   # the beams as arrays, and a sphere round them (parcels outside it are skipped)
            u.beam_p0 = np.array([a for a, _ in u.beams], float).reshape(-1, 3)
            u.beam_v = np.array([v for _, v in u.beams], float).reshape(-1, 3)
            ends = np.vstack([u.beam_p0, u.beam_p0 + u.beam_v])
            u.beam_c = ends.mean(0)
            u.beam_r = float(np.linalg.norm(ends - u.beam_c, axis=1).max())
            u.beam_first, u.beam_dist = np.full(len(u.beams), -1, np.int32), np.zeros(len(u.beams))
            u.beam_args = (len(u.beams), u.beam_p0.ctypes.data, u.beam_v.ctypes.data, u.beam_c.ctypes.data, u.beam_r)
        if self._lib is not None:
            self._lib.beams_hit(*u.beam_args, *self._ctab["parcels"], X.ctypes.data, u.beam_first.ctypes.data, u.beam_dist.ctypes.data)
            first = u.beam_first.tolist()
        else:
            first = self._beams(u, X).tolist()
        state = [f >= 0 for f in first]
        hit = [f for f in first if f >= 0]
        u.beam_state = state
        if any(state) and not was:
            u.edges += 1
        if u.kind == "laser_banner" and u.p["mount"] == "top":
            self._measure(u, state, hit, t)

    def _beams(self, u, X) -> np.ndarray:
        """The parcel each beam meets first (-1: none), all beams and parcels at once."""
        idx, _ = self._free(X)
        first = np.full(len(u.beams), -1)
        if len(idx):
            bodies = self.p_body[idx]
            H = np.array([self.parcels[k]["half"] for k in idx])
            near = np.linalg.norm(X[bodies, :3] - u.beam_c, axis=1) <= u.beam_r + np.linalg.norm(H, axis=1)
            idx, bodies, H = idx[near], bodies[near], H[near]
        if len(idx):
            P, Q = X[bodies, :3], X[bodies, 3:7]
            x, y, z, w = Q[:, 0], Q[:, 1], Q[:, 2], Q[:, 3]
            R = np.stack([np.stack([1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)], -1),
                          np.stack([2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)], -1),
                          np.stack([2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)], -1)], 1)
            o = np.einsum("nji,bnj->bni", R, u.beam_p0[:, None, :] - P[None])      # (beam, parcel, 3): in each box's frame
            dv = np.einsum("nji,bj->bni", R, u.beam_v)
            par = np.abs(dv) < 1e-12
            with np.errstate(divide="ignore", invalid="ignore"):
                t1, t2 = (-H - o) / np.where(par, 1.0, dv), (H - o) / np.where(par, 1.0, dv)
            inside = np.abs(o) <= H
            lo = np.max(np.where(par, np.where(inside, -np.inf, np.inf), np.minimum(t1, t2)), axis=2)
            hi = np.min(np.where(par, np.where(inside, np.inf, -np.inf), np.maximum(t1, t2)), axis=2)
            ok = (hi >= np.maximum(lo, 0.0)) & (lo <= 1.0)
            hitb = ok.any(axis=1)
            near_first = np.argmin(np.where(ok, np.maximum(lo, 0.0), np.inf), axis=1)
            first = np.where(hitb, idx[near_first], -1)
        return first

    def _measure(self, u, state, hit, t: float) -> None:
        """flow.py _measure: the width the blocked beams spread over, the length the parcel travels under them."""
        dt = t - getattr(u, "last_t", t)
        u.last_t = t
        n = len(state)
        pitch = u.p["span"] / max(n - 1, 1)
        if any(state):
            ys = [-u.p["span"] / 2 + k * pitch for k, b in enumerate(state) if b]
            if u.passing is None:
                u.passing = {"ymin": min(ys), "ymax": max(ys), "length": 0.0}
            g = u.passing
            g["ymin"], g["ymax"] = min(g["ymin"], min(ys)), max(g["ymax"], max(ys))
            if hit:
                qd = self.s0.joint_qd.numpy()
                speeds = []
                for k in set(hit):
                    d = int(self.body_ds[self.parcels[k]["body"]])
                    speeds.append(abs(float(u.R[:, 0] @ qd[d:d + 3])))
                g["length"] += float(np.mean(speeds)) * dt
        elif u.passing is not None:
            g = u.passing
            u.measure = {"width": round(g["ymax"] - g["ymin"] + pitch, 4), "length": round(g["length"], 4), "pitch": round(pitch, 4),
                         "time": round(t, 2), "count": u.edges}
            u.passing = None

    # ---- controllers, commands, state ----------------------------------------------------------------------------------
    def _call(self, c: dict, name: str) -> None:
        self.fl.Flow._call(self, c, name)

    def command(self, msg: dict) -> None:
        """flow.py's commands (Flow.command), on these units and parcels."""
        self.fl.Flow.command(self, msg)

    _panel_name = staticmethod(lambda u, name, names, what: name)

    def _load_pallet(self, u) -> None:
        raise ValueError("pallets: simulator mujoco")

    def reset(self) -> None:
        for s in self.parcels:
            self._park(s)
        for u in self.order:
            u.reset()
        self._conv_done, self._kin_done = set(), set()
        self.io.reset()
        self.time = self.d.time = 0.0
        self._X = self.s0.body_q.numpy()
        self._place(first=True)
        self._surfaces()
        for c in self.ctrls:
            self._call(c, "reset")

    def scene_info(self) -> dict:
        return {"sensors": {u.id: [[p0.tolist(), (p0 + v).tolist()] for p0, v in u.beams] for u in self.order if u.kind in ("ir_sensor", "laser_banner")},
                "panels": {}, "units": {u.id: u.kind for u in self.order}}

    def state(self) -> dict:
        return {"time": self.time, "parcels": int(self.p_active.sum()), "units": {u.id: u.state() for u in self.order}, "robots": {},
                "controllers": [{"file": c["file"], "running": c["mod"] is not None, "error": c["error"], "steps": c.get("steps", 0),
                                 "log": c.get("log", [])[-150:]} for c in self.ctrls],
                "log": self.io.lines[-12:], "controller": ({"file": self.ctrls[0]["file"], "running": self.ctrls[0]["mod"] is not None,
                                                           "error": self.ctrls[0]["error"], "log": self.io.lines[-12:]} if self.ctrls else None),
                "simulator": "steel"}

    def contact_count(self) -> int:
        return int(self.contacts.rigid_contact_count.numpy()[0])

    def close(self) -> None:
        pass


class SteelLineNode:
    """robotnode line's node (line.py LineNode: the same topics, scene and state) on a SteelFlow."""

    def __init__(self, project, bus=None, log=print):
        from linkmsg import NodeState, Signals, TaskRequest

        from robotnode.assets import world_sensors
        from robotnode.flow.line import BODIES_HZ, STATE_HZ, STATE_MAX, _plain, bodies_meta, compact_scene
        from robotnode.link import _reader, _writer
        from robotnode.perf import Perf

        self.log, self.project = log, project
        self.opts = dict(project.line or {})
        self.name = str(self.opts.get("name", "line"))
        base = Path(project.path).parent if project.path else None
        t0 = time.perf_counter()
        self.flow = f = SteelFlow(project.world, self.opts, base, log)
        self.dt = f.dt
        self.scan_steps = max(1, round(float(self.opts.get("scan", 0.004)) / self.dt))
        self.speed = float(self.opts.get("speed", 1.0))
        self.scene = {"parcels": [{"name": s["name"], "source": s["source"], "size": s["size"], "rgba": s["rgba"]} for s in f.parcels],
                      "moving": [{k: v for k, v in p.items() if k != "body"} for p in f.moving], "warnings": [], **f.scene_info()}
        self._scene_msg = _plain(compact_scene(self.scene))
        npar, nmov = len(f.parcels), len(f.moving)
        names = [f"{k}.{c}" for k in range(npar) for c in ("on", "x", "y", "z", "qw", "qx", "qy", "qz")]
        names += [f"{npar + k}.{c}" for k in range(nmov) for c in ("x", "y", "z", "qw", "qx", "qy", "qz")]
        self.bodies_w = _writer(f"{self.name}_bodies", Signals, names, bodies_meta(self._scene_msg), bus, max_size=1 << 16)
        self.sensors = [w for w in world_sensors(project.world) if w["name"] in f.units]
        self.sensor_w = _writer(f"{self.name}_sensors", Signals, [c for w in self.sensors for c in w["channels"]],
                                {"units": "0/1, m; beams"}, bus) if self.sensors else None
        self.state_w = _writer(f"{self.name}_state", NodeState, [], {"node": self.name}, bus, max_size=STATE_MAX)
        self.req_r = _reader(f"{self.name}_request", TaskRequest, bus)
        self.k = 0
        self.t_bodies = self.t_state = -1.0
        self.commands = 0
        self.perf = Perf(self.dt, self.speed)
        self.on_speed = None
        self.parts = {"traction": 0.0, "physics": 0.0, "scan": 0.0, "publish": 0.0}
        self._bodies_hz, self._state_hz = BODIES_HZ, STATE_HZ
        log(f"[line] {project.name} in Steel ({f.model.device}): {len(f.units)} units, {npar} parcels in the pools, {nmov} moving parts, "
            f"{len(f.ctrls)} controllers; {self.dt * 1e3:g} ms a step, a scan every {self.scan_steps}; built in {time.perf_counter() - t0:.1f} s; "
            f"topics {self.bodies_w.topic}, {self.state_w.topic}, {self.req_r.topic}")

    @property
    def time(self) -> float:
        return self.flow.time

    def reset(self) -> None:
        self.flow.reset()

    def set_speed(self, speed: float) -> None:
        if not (speed >= 0 and speed < 1e6):
            raise ValueError("speed: 0 (as fast as it goes) or more")
        self.speed = self.perf.speed = speed
        if self.on_speed is not None:
            self.on_speed(speed)
        self.log(f"[line] speed x{speed:g}" if speed else "[line] speed: as fast as it goes")

    def _requests(self) -> None:
        for fr in self.req_r.read():
            meta = fr.layout.meta or {}
            kind, params = meta.get("kind"), meta.get("params") or {}
            try:
                if kind == "command":
                    self.flow.command(params)
                    self.commands += 1
                elif kind == "reset":
                    self.reset()
                    self.log("[line] reset")
                elif kind == "speed":
                    self.set_speed(float(params["speed"]))
            except Exception as e:  # noqa: BLE001
                self.log(f"[line] command {params}: {e}")

    def step(self) -> None:
        clock = time.perf_counter
        t0 = clock()
        self.flow.step()
        self.k += 1
        if self.k % self.scan_steps:
            self.parts["physics"] += clock() - t0
            return
        t1 = clock()
        self.flow.after_steps(self.dt * self.scan_steps)
        t2 = clock()
        self.after_scan()
        self.parts["physics"] += t1 - t0
        self.parts["scan"] += t2 - t1
        self.parts["publish"] += clock() - t2

    def after_scan(self) -> None:
        from robotnode.flow.line import _plain

        f = self.flow
        self._requests()
        t = f.time
        if self.sensor_w is not None:
            vals = []
            for w in self.sensors:
                u = f.units[w["name"]]
                state = [bool(x) for x in u.beam_state]
                if w["kind"] == "ir_sensor":
                    L = float(np.linalg.norm(np.subtract(w["beams"][0][1], w["beams"][0][0])))
                    vals += [1.0 if state[0] else 0.0, float("nan") if state[0] else L]
                else:
                    vals += [float(sum(state)), *[1.0 if x else 0.0 for x in state]]
            self.sensor_w.write(t=t, values=vals)
        if t - self.t_bodies >= 1.0 / self._bodies_hz:
            self.t_bodies = t
            X = f._X
            out = []
            for s in f.parcels:
                q = X[s["body"]]
                out += [1.0 if s["active"] else 0.0, float(q[0]), float(q[1]), float(q[2]), float(q[6]), float(q[3]), float(q[4]), float(q[5])]
            for p in f.moving:
                q = X[p["body"]]
                out += [float(q[0]), float(q[1]), float(q[2]), float(q[6]), float(q[3]), float(q[4]), float(q[5])]
            self.bodies_w.write(t=t, values=out)
        if t - self.t_state >= 1.0 / self._state_hz:
            self.t_state = t
            st = f.state()
            st["log"] = st.get("log", [])[-20:]
            for c in st.get("controllers", []):
                c["log"] = c.get("log", [])[-20:]
            st.pop("controller", None)
            self.state_w.set_layout(meta={"node": self.name, "state": {**_plain({**st, "commands": self.commands, "perf": self.perf.snapshot}),
                                                                        "scene": self._scene_msg}})
            self.state_w.write(t=t)

    def take_parts(self) -> dict:
        out = dict(self.parts)
        for k in self.parts:
            self.parts[k] = 0.0
        return out

    def run(self, duration: float | None = None, report=None) -> None:
        speed, wall0, k0, kend = None, 0.0, self.k, None if duration is None else self.k + round(duration / self.dt)
        clock, busy, n = time.perf_counter, 0.0, 0
        try:
            while kend is None or self.k < kend:
                if self.speed != speed:
                    speed, wall0, k0 = self.speed, time.monotonic(), self.k
                    self.perf.speed = speed
                t0 = clock()
                self.step()
                busy += clock() - t0
                n += 1
                if n >= 25 and self.k % self.scan_steps == 0:
                    snap = self.perf.add(self.flow.time, n, busy, self.take_parts(), parcels=int(self.flow.p_active.sum()),
                                         contacts=self.flow.contact_count())
                    busy, n = 0.0, 0
                    if snap is not None and report is not None:
                        report(snap)
                if speed > 0 and self.k % self.scan_steps == 0:
                    wait = wall0 + (self.k - k0) * self.dt / speed - time.monotonic()
                    if wait > 0:
                        time.sleep(wait)
        except KeyboardInterrupt:
            self.log("[line] stopped")

    def close(self) -> None:
        self.flow.close()
        for w in (self.bodies_w, self.sensor_w, self.state_w):
            if w is not None:
                w.close()
