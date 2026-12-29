"""robotnode line: the conveyors of a project's world moving parcels (MuJoCo), as the main studio's material flow does
(flow.py, copied): sources put parcels on, belts, rollers, curves, diverters, wheel sorters and elevators carry and
steer them, chutes take them, IR sensors and laser banners see them; a PLC program (a controller: step(io) every scan,
controls.py) runs the line.

    python -m robotnode line PROJECT.yaml [--speed 1] [--duration S]

The project's world (robotnode/project.py): its assets (robotnode/assets: the library's kinds), its objects (static
props) and the ground. No robots: each robot's runner simulates its own robot in the same world. The project's line:

    line:
      name: line                 # the topics' stem (below)
      timestep: 0.002            # s a physics step
      scan: 0.004                # s between scans (sources, sensors, controllers)
      traction: kinematic        # kinematic | friction: how conveyors carry (flow.py)
      speed: 1.0                 # 1: real time; 0: as fast as it goes
      simulator: mujoco          # mujoco | steel (robotnode/flow/steel_line.py: Steel on the GPU; belts, curves, sources,
                                 #   chutes and sensors, no moving machines or PLC programs yet)
      solver: newton             # MuJoCo's: newton | cg | pgs (pgs with a few iterations: a loop packed full stays cheap)
      iterations: null           # MuJoCo's solver iterations at most (null: 100)
      parcel_contacts: friction  # friction | frictionless (parcel to parcel and to frames: one constraint row a contact)
      controllers: [plc.py]      # the line's programs (relative to the project file)
      fieldbus:                  # a PLC of your own over TCP (robotnode/fieldbus): every scan the line's feedback as a
        config: fieldbus.yaml    #   raw input image to the gateway, its output image applied as commands; the
        endian: LE               #   gateway's channels (python -m robotnode.fieldbus.gateway PROJECT)

On the link (linkmsg on fastmq), with STUDIO_LINK_NS's prefix like every topic:
    {name}_bodies    Signals: every parcel's and moving part's pose, about 30 times a second: channels <k>.x .y .z
                     .qw .qx .qy .qz (a parcel's <k>.on too), k the body's index: the parcels first (the meta's
                     parcel_sources: each source and how many, <source>/parcel<j>), then the meta's moving parts (body_names
                     turns it back into names): short names keep the layout under fastmq's 64 KB (about 900 parcels)
    {name}_sensors   Signals: the sensors, as the robots' runners name them (<id>.blocked, <id>.distance; <id>.count,
                     <id>.b00 ...): what blocks them here is the parcels; every scan
    {name}_state     NodeState: the units' state (motors, counts, sensors), the controllers' logs, the time; and the
                     scene: the parcels' and moving parts' shapes; about 4 times a second
    {name}_request   TaskRequest: commands (kind "command": flow.py's Flow.command, e.g. {"element": "belt_1",
                     "speed": 0.3}, {"element": "sorter", "steer": 30}, {"clear": true}); kind "reset": back to the start;
                     kind "speed": {"speed": 1.0} the real-time scale (0: as fast as it goes)

The state carries the loop's pace (robotnode/perf.py: perf): the real-time scale asked and reached, steps a second, a
step's time and its parts (traction, physics, scan, publish), the real-time budget used; --bench prints it.
"""

from __future__ import annotations

import json
import sys
import time
from pathlib import Path

import numpy as np

HIDDEN_GROUP = 4  # geoms that collide but are not drawn (a roller conveyor's flat surface)
DRUM_R = 0.05  # m: a conveyor's drive drum (the placeholder joint: Drives)


class Drives:
    """Each conveyor's drive as a joint (a placeholder): a hinge on a small drum under the conveyor's start, no
    contacts, not drawn; every step its speed is the belt's (its motor's actual speed / DRUM_R), so the joint's angle
    is the belt's travel (x DRUM_R). Nothing reads them yet but the line's state ("drives"); they are where a belt
    becomes a robot's joint later (a drive's JointState, its command). Measured (long_line, 183 parcels): 8 drives +1%
    a step, 200 drives +9%: MuJoCo's contacts are the cost, not the joints."""

    def __init__(self, m, units: dict, names: list[str]):
        import mujoco

        self.rows = []  # (unit id, its belt motor, qpos adr, dof adr)
        for uid in names:
            u = units.get(uid)
            j = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_JOINT, f"{uid}/drive")
            if u is None or j < 0 or "belt" not in u.motors:
                continue
            self.rows.append((uid, u.motors["belt"], int(m.jnt_qposadr[j]), int(m.jnt_dofadr[j])))

    def apply(self, d) -> None:
        """Before a physics step: each drum turning at its belt's speed."""
        for _uid, motor, _q, v in self.rows:
            d.qvel[v] = motor.actual / DRUM_R

    def state(self, d) -> dict:
        """{conveyor: {"q": rad, "dq": rad/s, "travel": m, "speed": m/s}}."""
        return {uid: {"q": float(d.qpos[q]), "dq": float(d.qvel[v]), "travel": float(d.qpos[q]) * DRUM_R,
                      "speed": float(d.qvel[v]) * DRUM_R} for uid, _m, q, v in self.rows}


BODIES_HZ, STATE_HZ = 30.0, 4.0
MOVED = 2  # the contact bit of a jointed machine's parts: parcels and robots meet them, the frames round them do not
STATE_MAX = 1 << 16  # bytes: the state topic's messages (both ends; fastmq's largest): a long line's units and logs


def _mj_size(shape: dict) -> list[float]:
    s = shape["size"]
    if shape["type"] == "box":
        return [s[0] / 2, s[1] / 2, s[2] / 2]
    if shape["type"] == "sphere":
        return [s[0], 0, 0]
    return [s[0], s[1] / 2, 0]


def elements(world) -> list[dict]:
    """The world as the flow's elements: the ground, the library's assets (generators), the assets from files (one that
    moves or carries: a generator of kind machine with its own parts; one that does not: its parts, fixed; a sensor of
    either: a generator with its own beams), the objects (static props)."""
    from robotnode.assets import placed, world_sensors
    from robotnode.assets.library import CATALOG, params_of

    out = [{"id": "ground", "type": "ground"}] if world.ground else []
    stand = placed(world)
    sensors = world_sensors(world, stand)
    for a, pa in zip(world.assets, stand):
        if a.asset in CATALOG:
            kind, p = params_of(a.asset, a.params)
            out.append({"id": a.name, "type": "generator", "kind": kind, "params": p,
                        "pose": {"pos": [float(v) for v in a.pos], "rpy_deg": [float(v) for v in np.degrees(a.rpy)]}})
            continue
        pose = {"pos": [float(v) for v in a.pos], "rpy_deg": [float(v) for v in np.degrees(a.rpy)]}
        own = pa["own"]
        if "model" in own:
            model = own["model"]
            out.append({"id": a.name, "type": "generator", "kind": "machine", "model": model, "pose": pose,
                        "params": {"speed": model["surfaces"][0]["speed"]} if model["surfaces"] else {},
                        "parts": [{**{k: v for k, v in q.items() if k != "pos"}, "centre": q["pos"], "index": k}
                                  for k, q in enumerate(own["parts"])]})
        else:  # a URDF's parts: fixed shapes
            for k, part in enumerate(pa["parts"]):
                out.append({"id": f"{a.name}#{k}", "type": "shape", "part": part})
        for w, s in zip([w for w in sensors if w["asset"] == a.name], own["sensors"]):
            p = {}
            if s.get("mount") == "top":  # (it measures: the beams a row across, even, the travel along the asset's x)
                p = {"mount": "top", "span": float(np.linalg.norm(np.subtract(s["beams"][-1][0], s["beams"][0][0])))}
            out.append({"id": w["name"], "type": "generator", "kind": s["kind"], "params": p, "beams": s["beams"], "parts": [],
                        "pose": pose})
    ids = [e["id"] for e in out]
    if twice := sorted({i for i in ids if ids.count(i) > 1}) if len(set(ids)) < len(ids) else []:
        raise ValueError(f"world.assets: two things named {', '.join(twice)} (an asset's sensor is <asset>_<its name or number>)")
    for o in world.objects:
        out.append({"id": o.name, "type": "prop", "shape": o.shape, "size": [float(v) for v in o.size],
                    "pose": {"pos": [float(v) for v in o.pos], "rpy_deg": [float(v) for v in np.degrees(o.rpy)]},
                    "color": list(o.color)[:3], "collide": o.collision})
    frame_cuts(out)
    return out


def frame_cuts(elements: list[dict]) -> None:
    """Where conveyors meet, a side frame must not stand over the other conveyor's surface (as the main studio joins them,
    studio/project.py): each conveyor gets the nearby surfaces of the others as `cuts`; shapes.expand trims its frames.
    Without it a merge's frames stand across the belt they join and stop the parcels."""
    from robotnode.assets.shapes import footprint

    prints = {e["id"]: footprint(e) for e in elements}
    boxes = {k: (np.min(np.vstack(v), 0), np.max(np.vstack(v), 0)) for k, v in prints.items() if v}
    for e in elements:
        if e["id"] not in boxes:
            continue
        lo, hi = boxes[e["id"]]
        cuts = []
        for k, v in prints.items():
            if k == e["id"] or k not in boxes:
                continue
            olo, ohi = boxes[k]
            if np.all(olo <= hi + 0.2) and np.all(ohi >= lo - 0.2):
                cuts += [poly.tolist() for poly in v]
        if cuts:
            e["cuts"] = cuts


def build(world, opts: dict | None = None, base: Path | None = None):
    """(model, data, flow, scene): the line's MuJoCo model and its material flow. scene: the parcels' and moving parts'
    shapes (for the studio's drawing)."""
    import mujoco

    opts = dict(opts or {})
    spec = mujoco.MjSpec()
    spec.modelname = "line"
    spec.compiler.fusestatic = False
    spec.option.timestep = float(opts.get("timestep", 0.002))
    spec.option.integrator = mujoco.mjtIntegrator.mjINT_IMPLICITFAST
    solver_options(spec.option, opts)
    made = add_line(spec, world, opts)
    m = spec.compile()
    d = mujoco.MjData(m)
    flow, scene = make_flow(m, d, made, opts, base)
    return m, d, flow, scene


SOLVERS = {"newton": "mjSOL_NEWTON", "cg": "mjSOL_CG", "pgs": "mjSOL_PGS"}


def solver_options(option, opts: dict) -> None:
    """The line's solver (line: solver, iterations, tolerance) into MuJoCo's options. Newton (MuJoCo's default) converges in a step or
    two while parcels only rest on belts, but a loop packed so full that the parcels push on each other couples them in long chains:
    its cost a step grew 15-fold at 300 parcels (long_line without its chute, 2026-12-25). PGS with a few iterations costs in
    proportion to the contacts and stays near a few ms there."""
    import mujoco

    name = str(opts.get("solver", "newton")).lower()
    if name not in SOLVERS:
        raise ValueError(f"line.solver: {', '.join(SOLVERS)}")
    option.solver = getattr(mujoco.mjtSolver, SOLVERS[name])
    if opts.get("iterations") is not None:
        option.iterations = max(1, int(opts["iterations"]))
    if opts.get("tolerance") is not None:
        option.tolerance = float(opts["tolerance"])


def add_line(spec, world, opts: dict | None = None) -> dict:
    """The world as the line has it, added to a MuJoCo spec (robotnode line's own, or robotnode cell's beside the
    robots): the ground, the objects, the equipment (a moving group on a joint with its motor: flow.py jointed; the
    others as mocap bodies), the parcels' pools.
    {"elements", "parts", "pools", "moving"} for make_flow."""
    import mujoco

    from robotnode.assets.shapes import expand, part_mesh
    from robotnode.flow import flow as fl

    opts = dict(opts or {})
    kinds = {"box": mujoco.mjtGeom.mjGEOM_BOX, "sphere": mujoco.mjtGeom.mjGEOM_SPHERE,
             "cylinder": mujoco.mjtGeom.mjGEOM_CYLINDER, "capsule": mujoco.mjtGeom.mjGEOM_CAPSULE}
    els = elements(world)
    parts: dict[str, list] = {}
    pools: dict[str, list] = {}
    moving = []
    drives: list[str] = []
    jointed = False
    for el in els:
        if el["type"] == "ground":
            spec.worldbody.add_geom(name="ground", type=mujoco.mjtGeom.mjGEOM_PLANE, size=[0, 0, 0.05])
            continue
        if el["type"] == "shape":
            p = el["part"]
            extra = {} if p["collide"] else {"contype": 0, "conaffinity": 0}
            if p["type"] == "mesh":  # a mesh from a file: its hull collides; one only drawn is the studio's to draw
                if p["collide"]:
                    pts, faces = part_mesh(p)
                    mesh = spec.add_mesh(name=f"{el['id']}_mesh")
                    mesh.uservert, mesh.userface = pts.ravel().tolist(), faces.ravel().tolist()
                    mesh.inertia = mujoco.mjtMeshInertia.mjMESH_INERTIA_SHELL
                    spec.worldbody.add_geom(name=el["id"], type=mujoco.mjtGeom.mjGEOM_MESH, meshname=mesh.name, pos=p["pos"], quat=p["quat"])
                continue
            spec.worldbody.add_geom(name=el["id"], type=kinds[p["type"]], size=_mj_size(p), pos=p["pos"], quat=p["quat"],
                                    **extra)
            continue
        if el["type"] == "prop":
            shapes = expand({**el, "id": el["id"], "type": "prop"})
            for sh in shapes:
                spec.worldbody.add_geom(name=sh["name"], type=kinds[sh["type"]], size=_mj_size(sh), pos=sh["pos"],
                                        quat=sh["quat"], rgba=sh["rgba"],
                                        **({} if el.get("collide", True) else {"contype": 0, "conaffinity": 0}))
            continue
        linked = _links(spec, el, fl.jointed(el))
        jointed = jointed or bool(linked)
        for sh in expand(el):  # the equipment: a moving group's parts in the body of their joint, or as mocap bodies (flow.py places them)
            mov = bool(sh.get("group"))
            link = linked.get(sh.get("group"))
            seen = sh["type"] == "mesh" and not sh.get("collide", True)  # a mesh only drawn is the studio's to draw
            if seen and not mov:
                continue
            if link is None:
                body = spec.worldbody.add_body(name=sh["name"], pos=sh["pos"], quat=sh["quat"], mocap=mov)
            else:
                body = link[0].add_body(name=sh["name"], pos=np.asarray(sh["local"]["pos"], float) - link[1], quat=sh["local"]["quat"])
            extra = {}
            if not sh.get("collide", True):
                extra = {"contype": 0, "conaffinity": 0}
            elif sh.get("role") == "surface":  # a conveying surface: slippery, the flow's traction drives
                mu = float(opts.get("surface_friction", fl.SURFACE_FRICTION[0]))
                extra = {"priority": 1, "friction": [mu, *fl.SURFACE_FRICTION[1:]]}
                if mu <= 0.01:
                    extra["condim"] = 1
            if link is not None and sh.get("collide", True):
                extra.update(contype=MOVED, conaffinity=0)
            if not sh.get("draw", True):
                extra["group"] = HIDDEN_GROUP
            if seen:
                pass
            elif sh["type"] in ("prism", "mesh"):  # a polygon slab (a polygon belt), a mesh from a file; MuJoCo collides its hull
                pts, faces = part_mesh(sh)
                mesh = spec.add_mesh(name=f"{sh['name']}_mesh")
                mesh.uservert = pts.ravel().tolist()
                mesh.userface = faces.ravel().tolist()
                if sh["type"] == "mesh":
                    mesh.inertia = mujoco.mjtMeshInertia.mjMESH_INERTIA_SHELL
                body.add_geom(type=mujoco.mjtGeom.mjGEOM_MESH, meshname=mesh.name, rgba=sh["rgba"], density=0.0,
                              **{"friction": [sh.get("friction", 0.8), 0.005, 0.0001], **extra})
            else:
                body.add_geom(type=kinds[sh["type"]], size=_mj_size(sh), rgba=sh["rgba"], density=0.0,
                              **{"friction": [sh.get("friction", 0.8), 0.005, 0.0001], **extra})
            parts.setdefault(el["id"], []).append((sh["name"], sh))
            if mov and sh.get("draw", True):
                moving.append({"name": sh["name"], "element": el["id"], "type": sh["type"], "size": sh["size"],
                               "rgba": sh["rgba"], **({"index": sh["index"]} if sh["type"] == "mesh" else {})})
        if el["kind"] in fl.CONVEYORS:  # its drive: a placeholder joint (Drives), under the conveyor's start
            from robotnode.world import rpy_quat

            pose = el.get("pose") or {}
            drum = spec.worldbody.add_body(name=f"{el['id']}/drive", pos=[*np.asarray(pose.get("pos", [0, 0, 0]), float)[:2], 0.15],
                                           quat=list(rpy_quat(np.radians(pose.get("rpy_deg", [0, 0, 0])))))
            drum.add_joint(name=f"{el['id']}/drive", type=mujoco.mjtJoint.mjJNT_HINGE, axis=[0, 1, 0])
            drum.add_geom(type=mujoco.mjtGeom.mjGEOM_CYLINDER, size=[DRUM_R, 0.05, 0], mass=0.5, contype=0,
                          conaffinity=0, group=HIDDEN_GROUP, quat=[0.7071068, 0.7071068, 0, 0])
            drives.append(el["id"])
        if el["kind"] in fl.POOLED:  # its parcels, parked until spawned
            slots = []
            for k, ps in enumerate(fl.pool_specs(el)):
                name = f"{el['id']}/parcel{k}"
                body = spec.worldbody.add_body(name=name, pos=[0.4 * k, 0, fl.PARK_Z], gravcomp=1.0)
                body.add_freejoint()
                body.add_geom(type=mujoco.mjtGeom.mjGEOM_BOX, size=[v / 2 for v in ps["size"]], mass=ps["mass"],
                              rgba=ps["rgba"], friction=[float(opts.get("parcel_friction", 0.5)), 0.005, 0.0001],
                              group=fl.PARCEL_GROUP, contype=0, conaffinity=0,
                              # frictionless: a contact a row (not three to six): parcels that push on each other cost little
                              **({"condim": 1} if str(opts.get("parcel_contacts", "friction")) == "frictionless" else {}))
                slots.append({"name": name, **ps})
            pools[el["id"]] = slots
    return {"elements": els, "parts": parts, "pools": pools, "moving": moving, "drives": drives, "jointed": jointed}


def _links(spec, el: dict, joints: list[dict]) -> dict:
    """The element's jointed groups as bodies, each on its joint with its motor: {group: (body, its place in the element's
    frame)}. The motor carries the machine's own weight (gravcomp), not a parcel's."""
    import mujoco

    from robotnode.world import rpy_quat

    out: dict = {}
    pose = el.get("pose") or {}
    for j in joints:
        name = f"{el['id']}/{j['name']}"
        if j["parent"] is None:
            q = rpy_quat(np.radians(pose.get("rpy_deg", [0, 0, 0])))
            R = np.zeros(9)
            mujoco.mju_quat2Mat(R, np.asarray(q, float))
            body = spec.worldbody.add_body(name=f"{el['id']}/{j['group']}", quat=list(q),
                                           pos=np.asarray(pose.get("pos", [0, 0, 0]), float) + R.reshape(3, 3) @ j["pos"])
        else:
            up, at = out[j["parent"]]
            body = up.add_body(name=f"{el['id']}/{j['group']}", pos=j["pos"] - at)
        I = j["inertia"]
        body.gravcomp, body.explicitinertial, body.mass, body.ipos = 1.0, True, j["mass"], j["com"] - j["pos"]
        body.fullinertia = [I[0, 0], I[1, 1], I[2, 2], I[0, 1], I[0, 2], I[1, 2]]
        body.add_joint(name=name, axis=j["axis"], armature=j["armature"],
                       type=mujoco.mjtJoint.mjJNT_SLIDE if j["type"] == "slide" else mujoco.mjtJoint.mjJNT_HINGE)
        act = spec.add_actuator(name=name, target=name, trntype=mujoco.mjtTrn.mjTRN_JOINT)
        act.gaintype, act.biastype = mujoco.mjtGain.mjGAIN_FIXED, mujoco.mjtBias.mjBIAS_AFFINE
        act.gainprm[0], act.biasprm[1], act.biasprm[2] = j["kp"], -j["kp"], -j["kd"]
        act.forcelimited, act.forcerange = 1, [-j["force"], j["force"]]
        out[j["group"]] = body, j["pos"]
    return out


def make_flow(m, d, made: dict, opts: dict | None = None, base: Path | None = None):
    """The material flow on a compiled model (add_line's bodies in it): (flow, scene)."""
    import mujoco

    from robotnode.flow import flow as fl

    opts = dict(opts or {})
    els, parts, pools, moving = made["elements"], made["parts"], made["pools"], made["moving"]
    bid = lambda n: mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_BODY, n)  # noqa: E731
    ctrls = [str((base / c) if base is not None and not Path(c).is_absolute() else Path(c))
             for c in opts.get("controllers") or []]
    cparams = {}
    fb = opts.get("fieldbus")
    if fb:  # the fieldbus: the inner controller (robotnode/fieldbus/inner.py) after the line's own programs
        from robotnode.fieldbus import inner

        ctrls.append(inner.__file__)
        fb = fb if isinstance(fb, dict) else {}
        cparams[inner.__file__] = {"line": str(opts.get("name", "line")), "big_endian": 1 if fb.get("endian") == "BE" else 0}
    if made.get("jointed"):
        for g in np.flatnonzero((m.geom_conaffinity & 1) & (m.body_weldid[m.geom_bodyid] != 0)):  # a cell's robots meet MOVED parts too
            m.geom_conaffinity[g] |= MOVED
            if hasattr(m, "body_conaffinity"):
                m.body_conaffinity[m.geom_bodyid[g]] |= MOVED
    flow = fl.Flow(m, d, els, {e: [(bid(n), sh) for n, sh in ps] for e, ps in parts.items()},
                   {e: [{"body": bid(x["name"]), **x} for x in slots] for e, slots in pools.items()},
                   traction=str(opts.get("traction", "kinematic")), controllers=ctrls, controller_params=cparams)
    flow.drives = Drives(m, flow.units, made.get("drives", []))  # (the conveyors' placeholder joints)
    mujoco.mj_forward(m, d)
    scene = {"parcels": [{"name": x["name"], "source": e, "size": [round(float(v), 3) for v in x["size"]],
                          "rgba": [round(float(v), 3) for v in x["rgba"]]}
                         for e, slots in pools.items() for x in slots],
             "moving": moving, "elements": [e["id"] for e in els if e["type"] == "generator"],
             "warnings": list(flow.warnings) + [f"controller {Path(c['file']).name}: {c['error']}" for c in flow.ctrls
                                                 if c["error"]]}
    return flow, scene


def compact_scene(scene: dict) -> dict:
    """The scene as the state carries it: the parcels as arrays (each source and how many, then every parcel's size
    and colour in that order; a parcel's name is <source>/parcel<k>): ~40 bytes a parcel, not ~110 (fastmq's 64 KB a
    message: about 1500 parcels, not 500); the moving parts by element, equal lists once (moving_sets). expand_scene
    undoes it."""
    sources: list[list] = []
    for p in scene["parcels"]:
        if sources and sources[-1][0] == p["source"]:
            sources[-1][1] += 1
        else:
            sources.append([p["source"], 1])
    return {**{k: v for k, v in scene.items() if k not in ("parcels", "moving")}, **moving_sets(scene.get("moving", [])),
            "parcel_sources": sources, "parcel_size": [p["size"] for p in scene["parcels"]],
            "parcel_rgba": [[round(float(c), 3) for c in p["rgba"][:3]] for p in scene["parcels"]]}


def moving_sets(parts: list[dict]) -> dict:
    """The moving parts as a message carries them: {"moving": [[element, its set]], "moving_sets": [[[name after the element's,
    the rest], ...]]}: a line has many machines of one kind, whose parts are the same (10 sorters of 48 wheel parts: 48 rows, not
    480). Parts of one element stand together."""
    out, sets, at = [], [], {}
    k = 0
    while k < len(parts):
        el, j = parts[k]["element"], k
        while j < len(parts) and parts[j]["element"] == el:
            j += 1
        rows = [[p["name"].removeprefix(el), {n: v for n, v in p.items() if n not in ("name", "element")}] for p in parts[k:j]]
        if any(not p["name"].startswith(el) for p in parts[k:j]):
            raise ValueError(f"{el}: a moving part without its name")
        key = repr(rows)
        if key not in at:
            at[key] = len(sets)
            sets.append(rows)
        out.append([el, at[key]])
        k = j
    return {"moving": out, "moving_sets": sets}


def moving_parts(msg: dict) -> list[dict]:
    """moving_sets' parts, whole again."""
    return [{"name": el + n, "element": el, **rest} for el, k in msg.get("moving", []) for n, rest in msg["moving_sets"][k]]


def body_names(meta: dict) -> list[str] | None:
    """The bodies topic's body names, in its channels' order (None: a layout of full names)."""
    if "parcel_sources" not in meta:
        return meta.get("bodies")
    return [f"{src}/parcel{j}" for src, n in meta["parcel_sources"] for j in range(int(n))] + (
        [el + n for el, k in meta["moving"] for n in meta["moving_sets"][k]] if "moving_sets" in meta else list(meta.get("moving", [])))


def bodies_meta(scene_msg: dict) -> dict:
    """The bodies topic's layout: what its channels are (body_names), from the compact scene."""
    return {"units": "m, quaternion", "parcel_sources": scene_msg["parcel_sources"], "moving": scene_msg["moving"],
            "moving_sets": [[n for n, _ in rows] for rows in scene_msg["moving_sets"]]}


def expand_scene(scene: dict | None) -> dict | None:
    """compact_scene's scene back to {"parcels": [{name, source, size, rgba}], ...} (a full one as it is)."""
    if not scene or "parcel_sources" not in scene:
        return scene
    parcels, k = [], 0
    for src, n in scene["parcel_sources"]:
        for j in range(int(n)):
            parcels.append({"name": f"{src}/parcel{j}", "source": src, "size": scene["parcel_size"][k],
                            "rgba": [*scene["parcel_rgba"][k], 1.0]})
            k += 1
    more = {"moving": moving_parts(scene)} if "moving_sets" in scene else {}
    return {**{key: v for key, v in scene.items() if not key.startswith("parcel_") and key != "moving_sets"}, **more, "parcels": parcels}


def _plain(x):
    if isinstance(x, dict):
        return {str(k): _plain(v) for k, v in x.items()}
    if isinstance(x, (list, tuple)):
        return [_plain(v) for v in x]
    if isinstance(x, np.ndarray):
        return _plain(x.tolist())
    if isinstance(x, (np.floating, float)):
        return None if not np.isfinite(x) else round(float(x), 5)
    if isinstance(x, np.integer):
        return int(x)
    return x


class LineNode:
    def __init__(self, project, bus=None, log=print, built: tuple | None = None):
        """built: (model, data, flow, scene) made elsewhere (robotnode cell: the line in the cell's model; the cell
        steps it and calls after_scan); None: the line's own model (build)."""
        import mujoco

        from linkmsg import NodeState, Signals, TaskRequest

        from robotnode.assets import sensor_channels, world_sensors
        from robotnode.link import _reader, _writer

        self.mj, self.log = mujoco, log
        self.project = project
        self.opts = dict(project.line or {})
        self.name = str(self.opts.get("name", "line"))
        base = Path(project.path).parent if project.path else None
        self.own = built is None
        self.m, self.d, self.flow, self.scene = built if built is not None else build(project.world, self.opts, base)
        for w in self.scene["warnings"]:
            log(f"[line] {w}")
        self.dt = float(self.m.opt.timestep)
        self.scan_steps = max(1, round(float(self.opts.get("scan", 0.004)) / self.dt))
        self.speed = float(self.opts.get("speed", 1.0))
        self._scene_msg = _plain(compact_scene(self.scene))  # (the same every state: made once)
        bid = lambda n: mujoco.mj_name2id(self.m, mujoco.mjtObj.mjOBJ_BODY, n)  # noqa: E731
        self.parcel_ids = np.array([bid(p["name"]) for p in self.scene["parcels"]], int)
        self.moving_ids = np.array([bid(p["name"]) for p in self.scene["moving"]], int)
        npar = len(self.scene["parcels"])
        names = [f"{k}.{c}" for k in range(npar) for c in ("on", "x", "y", "z", "qw", "qx", "qy", "qz")]
        names += [f"{npar + k}.{c}" for k in range(len(self.scene["moving"])) for c in ("x", "y", "z", "qw", "qx", "qy", "qz")]
        self.bodies_w = _writer(f"{self.name}_bodies", Signals, names, bodies_meta(self._scene_msg), bus, max_size=1 << 16)
        # the sensors, named as the robots' runners name them (robotnode/assets): the flow's units by element id
        self.sensors = [w for w in world_sensors(project.world) if w["name"] in self.flow.units]
        self.sensor_w = _writer(f"{self.name}_sensors", Signals, [c for w in self.sensors for c in w["channels"]],
                                {"units": "0/1, m; beams"}, bus) if self.sensors else None
        self.state_w = _writer(f"{self.name}_state", NodeState, [], {"node": self.name}, bus, max_size=STATE_MAX)
        self.req_r = _reader(f"{self.name}_request", TaskRequest, bus)
        self._sensor_channels = sensor_channels
        self.k = 0
        self.t_bodies = self.t_state = -1.0
        self.commands = 0
        from robotnode.perf import Perf

        self.perf = Perf(self.dt, self.speed)  # the loop's pace (whoever runs it adds to it: run(), robotnode cell)
        self._beam_m: dict[str, float] = {}  # a photo-eye's beam length, m
        self.on_speed = None  # a speed request: what else to tell (robotnode cell: its own loop's pace)
        self.parts = {"traction": 0.0, "physics": 0.0, "scan": 0.0, "publish": 0.0}  # s, since the loop took them
        log(f"[line] {project.name}: {len(self.flow.units)} units, {len(self.scene['parcels'])} parcels in the pools, "
            f"{len(self.flow.ctrls)} controllers; {self.dt * 1e3:g} ms a step, a scan every {self.scan_steps}; topics "
            f"{self.bodies_w.topic}, {self.state_w.topic}, {self.req_r.topic}")

    def reset(self) -> None:
        """The line back to its start: its own model reset; in a cell (a model given) only the flow (the parcels off,
        the counts 0), the robots left as they are."""
        if self.own:
            self.mj.mj_resetData(self.m, self.d)
        self.flow.reset()
        self.mj.mj_forward(self.m, self.d)

    def _requests(self) -> None:
        for f in self.req_r.read():
            meta = f.layout.meta or {}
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
            except Exception as e:  # noqa: BLE001  (a bad command: said, the line goes on)
                self.log(f"[line] command {params}: {e}")

    def set_speed(self, speed: float) -> None:
        """The real-time scale: 1 real time, 0 as fast as it goes."""
        if not (speed >= 0 and speed < 1e6):
            raise ValueError("speed: 0 (as fast as it goes) or more")
        self.speed = self.perf.speed = speed
        if self.on_speed is not None:
            self.on_speed(speed)
        self.log(f"[line] speed x{speed:g}" if speed else "[line] speed: as fast as it goes")

    def step(self) -> None:
        """One physics step; a scan every scan_steps (the flow's sources, sensors, controllers), and what goes out."""
        flow, d, parts, clock = self.flow, self.d, self.parts, time.perf_counter
        t0 = clock()
        flow.before_step(self.dt)
        flow.drives.apply(d)
        t1 = clock()
        self.mj.mj_step(self.m, d)
        t2 = clock()
        parts["traction"] += t1 - t0
        parts["physics"] += t2 - t1
        self.k += 1
        if self.k % self.scan_steps:
            return
        flow.after_steps()
        self.mj.mj_kinematics(self.m, d)
        t3 = clock()
        self.after_scan()
        parts["scan"] += t3 - t2
        parts["publish"] += clock() - t3

    def take_parts(self) -> dict:
        """The parts' times since the last take (s), and zeroed."""
        out = dict(self.parts)
        for k in self.parts:
            self.parts[k] = 0.0
        return out

    def after_scan(self) -> None:
        """A scan's end (the flow's after_steps done): the requests taken, the sensors, bodies and state sent."""
        flow, d = self.flow, self.d
        self._requests()
        t = float(d.time)
        if self.sensor_w is not None:
            vals = []
            for w in self.sensors:
                u = flow.units[w["name"]]
                state = [bool(b) for b in u.beam_state]
                if w["kind"] == "ir_sensor":
                    L = self._beam_m.get(w["name"])
                    if L is None:
                        L = self._beam_m[w["name"]] = float(np.linalg.norm(np.subtract(w["beams"][0][1], w["beams"][0][0])))
                    vals += [1.0 if state[0] else 0.0, float("nan") if state[0] else L]
                else:
                    vals += [float(sum(state)), *[1.0 if b else 0.0 for b in state]]
            self.sensor_w.write(t=t, values=vals)
        if t - self.t_bodies >= 1.0 / BODIES_HZ:
            self.t_bodies = t
            p, mv = np.asarray(self.parcel_ids, int), np.asarray(self.moving_ids, int)
            on = np.array([bool(flow.parcels[k]["active"]) for k in range(len(p))], float)[:, None]
            self.bodies_w.write(t=t, values=np.concatenate([np.hstack([on, d.xpos[p], d.xquat[p]]).ravel(),
                                                            np.hstack([d.xpos[mv], d.xquat[mv]]).ravel()]))
        if t - self.t_state >= 1.0 / STATE_HZ:
            self.t_state = t
            st = flow.state()
            st["log"] = st.get("log", [])[-20:]
            for c in st.get("controllers", []):
                c["log"] = c.get("log", [])[-20:]
            st.pop("controller", None)
            st["drives"] = flow.drives.state(d)
            self.state_w.set_layout(meta={"node": self.name, "state": {**_plain({**st, "commands": self.commands,
                                                                                  "perf": self.perf.snapshot}),
                                                                        "scene": self._scene_msg}})
            self.state_w.write(t=t)

    def run(self, duration: float | None = None, report=None) -> None:
        """Steps until duration s of the line's time (None: until Ctrl-C), paced at self.speed (changed by a speed
        request: the pace starts again from there). report(perf snapshot): called every perf window (--bench)."""
        speed, wall0, k0, kend = None, 0.0, self.k, None if duration is None else self.k + round(duration / self.dt)
        clock, busy, n = time.perf_counter, 0.0, 0
        try:
            while kend is None or self.k < kend:
                if self.speed != speed:  # (a speed request, or set): the pace from here
                    speed, wall0, k0 = self.speed, time.monotonic(), self.k
                    self.perf.speed = speed
                t0 = clock()
                self.step()
                busy += clock() - t0
                n += 1
                if n >= 25:  # the pace measured in batches (a clock read a step is cheap; a dict a step is not)
                    snap = self.perf.add(float(self.d.time), n, busy, self.take_parts(),
                                         parcels=sum(1 for x in self.flow.parcels if x["active"]), contacts=int(self.d.ncon))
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


def main(argv=None) -> int:
    import argparse

    from robotnode.project import load_project

    ap = argparse.ArgumentParser(prog="robotnode line", description="A project's conveyors moving parcels (MuJoCo).")
    ap.add_argument("project")
    ap.add_argument("--speed", type=float, help="1: real time; 0: as fast as it goes (default: the project's line:)")
    ap.add_argument("--duration", type=float, help="s of the line's time (default: until Ctrl-C)")
    ap.add_argument("--bench", action="store_true", help="print the loop's pace every second (robotnode/perf.py)")
    ap.add_argument("--simulator", choices=("mujoco", "steel"), help="the line's simulator (default: the project's line: simulator, else mujoco)")
    a = ap.parse_args(argv)
    project = load_project(a.project)
    if a.simulator:
        project.line = {**(project.line or {}), "simulator": a.simulator}
    if str((project.line or {}).get("simulator", "mujoco")) == "steel":
        if sys.argv[1:2] == ["line"]:   # (the command itself, not a call from another program)
            from robotnode.gpu import use_wsl_driver

            use_wsl_driver()
        from robotnode.flow.steel_line import SteelLineNode

        node = SteelLineNode(project, log=lambda *x: print(*x, flush=True))
    else:
        node = LineNode(project, log=lambda *x: print(*x, flush=True))
    if a.speed is not None:
        node.speed = a.speed
    from robotnode.perf import line as perf_line

    now = (lambda: node.time) if hasattr(node, "time") else (lambda: float(node.d.time))
    report = (lambda p: print(f"[bench] t {now():6.1f} s: {perf_line(p)}", flush=True)) if a.bench else None
    try:
        node.run(a.duration, report)
    finally:
        st = node.flow.state()
        print(f"[line] {st['time']:.1f} s: {st['parcels']} parcels on the line", flush=True)
        node.close()
    return 0
