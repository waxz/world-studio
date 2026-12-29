"""Robots added to the open project and taken out of it, from the page (studio.py's actions workspace_robots, workspace_robot_add,
workspace_robot_remove).

    library(workspaces)            the robots there are: the workspaces' robotnode configs the page can drive (a folder's *.yaml; not a "reach" one, which runs its own points)
    add(studio, config, pos)       one of them at x, y: on what stands there (a bench, the floor). The project file is written (the world
                                   and its unsaved changes too) and opened again, so its nodes start with the new robot
    remove(studio, name)           taken out of the project; its config file stays

A robot that is in the project already: the new one needs a name and data link topics of its own, so it gets a small config beside the
project file that takes the rest from the first one (`extends:`, robotnode/config.py). Nothing is left half done: a project that does not
open with the new robot gets its file back as it was.
"""

from __future__ import annotations

import os
from pathlib import Path

import numpy as np

GAP = 0.005  # m between a robot's base and what it stands on: touching would count as a collision
NEAR = 0.15  # m: two bases closer than this stand in each other
TABLES = ("work_table",)  # the library's equipment a robot can stand on
_KNOWN: dict = {}  # file -> ((mtime, size), what library() says of it, or None: not a robot to add)


def _describe(f: Path) -> dict | None:
    """What the page shows of a config; None: not a robot that can be added (a real arm neither: its motors would start with the project)."""
    import yaml

    if f.name == "project.yaml" or f.name.endswith((".design.yaml", "_actuator.yaml")):
        return None
    st = f.stat()
    key = (st.st_mtime_ns, st.st_size)
    if _KNOWN.get(str(f), (None,))[0] != key:
        out = None
        text = f.read_text(encoding="utf-8", errors="replace")
        head = text.splitlines()
        if "robot:" in head and "controller:" in head:  # (the top-level keys: a big file of another kind is not parsed)
            try:
                d = yaml.safe_load(text) or {}
                r, kind = d["robot"], str((d.get("runner") or {}).get("kind") or "mujoco")
                if str((d["controller"] or {}).get("kind") or "reach") != "reach" and kind != "hardware" and r.get("urdf"):
                    out = {"config": str(f), "name": str(r.get("name") or f.stem), "joints": len(r.get("joints") or []), "simulator": kind}
            except (yaml.YAMLError, KeyError, TypeError, AttributeError):
                out = None
        _KNOWN[str(f)] = (key, out)
    return _KNOWN[str(f)][1]


def library(workspaces: list[Path]) -> list[dict]:
    from worldstudio.workspace import simulator_status

    out, seen = [], set()
    for w in workspaces:
        for f in sorted(Path(w).glob("*/*.yaml")):
            f = f.resolve()
            if f in seen:
                continue
            seen.add(f)
            try:
                d = _describe(f)
            except OSError:
                continue
            if d is not None:
                s = simulator_status(d["simulator"])
                out.append({**d, "ok": s["ok"], "help": s["help"], "file": f"{f.parent.name}/{f.name}"})
    return sorted(out, key=lambda d: d["name"])


def _inside(poly: np.ndarray, p) -> bool:
    """Whether p is in a convex outline."""
    a, b = poly, np.roll(poly, -1, axis=0)
    c = (b[:, 0] - a[:, 0]) * (p[1] - a[:, 1]) - (b[:, 1] - a[:, 1]) * (p[0] - a[:, 0])
    return bool(np.all(c >= -1e-9) or np.all(c <= 1e-9))


def surface(world, xy, floor: float = 0.0) -> float:
    """The height a robot stands at: the highest box or cylinder object, or work table, under the point (up to 1.5 m), else the floor."""
    from types import SimpleNamespace

    from robotnode.assets import placed
    from robotnode.assets.library import CATALOG
    from robotnode.control.kinematics import rpy_matrix

    from worldstudio.layout import _footprint

    top = floor
    for o in world.objects:
        if not o.collision or o.shape not in ("box", "cylinder"):
            continue
        q = rpy_matrix(np.asarray(o.rpy, float)).T @ (np.array([xy[0], xy[1], o.pos[2]], float) - np.asarray(o.pos, float))
        s = np.asarray(o.size, float)
        on = abs(q[0]) <= s[0] / 2 and abs(q[1]) <= s[1] / 2 if o.shape == "box" else float(np.hypot(q[0], q[1])) <= s[0]
        flat = abs(float(o.rpy[0])) < 0.02 and abs(float(o.rpy[1])) < 0.02
        z = float(o.pos[2] + (s[2] if o.shape == "box" else s[1]) / 2)
        if on and flat and z <= 1.5:
            top = max(top, z)
    for a in world.assets:
        if a.asset in CATALOG and a.asset not in TABLES:
            continue
        pa = placed(SimpleNamespace(assets=[a]))[0]   # (its parts where it stands)
        if pa["kind"] not in TABLES:   # (one from files says so by its kind)
            continue
        for part in pa["parts"]:
            hull = _footprint(part)
            if part["type"] == "box" and part["pos"][2] + part["size"][2] / 2 <= 1.5 and hull is not None and len(hull) > 2 and _inside(np.asarray(hull, float), xy):
                top = max(top, float(part["pos"][2] + part["size"][2] / 2))
    return top


def base_bottom(cfg) -> float:
    """The lowest point of the robot's fixed base in its own frame (some URDFs have their origin well below the base: the CRX, 0.75 m)."""
    from robotnode.model import RobotModel

    low = []
    for g in RobotModel.load(cfg.robot.urdf, "all").geom.geometryObjects:
        if g.parentJoint == 0:
            g.geometry.computeLocalAABB()
            b = g.geometry.aabb_local
            P = np.array([[x, y, z] for x in (b.min_[0], b.max_[0]) for y in (b.min_[1], b.max_[1]) for z in (b.min_[2], b.max_[2])])
            low.append(float((P @ g.placement.rotation.T + g.placement.translation)[:, 2].min()))
    return min(low) if low else 0.0


def _copy(source: Path, name: str, folder: Path) -> Path:
    """The config of another robot like source's: its own name (so its own data link topics), the rest source's. The file, if it is there from
    before, as it is (what was set in it stays)."""
    import yaml

    f = folder / f"{name}.yaml"
    rel = os.path.relpath(source, folder).replace(os.sep, "/")
    if f.exists():
        d = yaml.safe_load(f.read_text(encoding="utf-8")) or {}
        if d.get("extends") == rel and (d.get("robot") or {}).get("name") == name:
            return f
        raise FileExistsError(f"{f.name} is in the project's folder already and is something else")
    f.write_text(f"# another {source.stem}: everything not said here comes from that file (written by worldstudio)\n"
                 f"extends: {rel}\nrobot:\n  name: {name}\n", encoding="utf-8")
    return f


def _reopen(studio, change) -> dict:
    """The project changed by change(project), its file written, opened again. Whatever fails: the file and the project as they were."""
    from robotnode.project import load_project, save_project
    from worldstudio.app import world_yaml
    from worldstudio.nodes import plan

    app = studio.app
    p = app.project
    path = Path(p.path)
    text, robots = path.read_text(encoding="utf-8"), list(p.robots)
    try:
        change(p)
        save_project(p, world_yaml(app.world))
        plan(load_project(path))  # what it would run: a cell that names a robot no longer there says so here
        return studio.open(path)
    except Exception:
        p.robots = robots
        path.write_text(text, encoding="utf-8")
        raise


def add(studio, config: str, pos) -> dict:
    from robotnode.config import load
    from robotnode.project import ProjectRobot
    from worldstudio.workspace import simulator_status

    with studio.lock:
        app, f = studio.app, Path(str(config)).resolve()
        known = next((x for x in library(studio.workspaces) if x["config"] == str(f)), None)
        if known is None:
            raise ValueError(f"{config}: not a robot of the workspace")
        s = simulator_status(known["simulator"])
        if not s["ok"]:
            raise ValueError(f"{known['name']} needs {s['name']}, which is not available here. {s['help']}")
        xy = [float(v) for v in pos][:2]
        if len(xy) != 2 or not np.all(np.isfinite(xy)):
            raise ValueError("pos: x, y in m")
        for n, rv in app.robots.items():
            if float(np.hypot(*(np.asarray(rv.cfg.robot.base_pos[:2], float) - xy))) < NEAR:
                raise ValueError(f"{n} stands there: choose a place at least {NEAR:g} m from its base")
        made, name, folder = None, known["name"], Path(app.project.path).parent
        if name in app.robots or any(r.config == f for r in app.project.robots):
            k = 2
            while f"{name}_{k}" in app.robots:
                k += 1
            base, name = name, f"{name}_{k}"
            had = (folder / f"{name}.yaml").exists()
            f = _copy(f, name, folder)
            made = None if had else f
        try:
            z = surface(app.world, xy, app.layout.z()) - base_bottom(load(f)) + GAP
            at = [round(xy[0], 4), round(xy[1], 4), round(z, 4)]
            _reopen(studio, lambda p: p.robots.append(ProjectRobot(f, at)))
        except Exception:
            if made is not None:
                made.unlink(missing_ok=True)
            raise
        new = studio.app
        with new.lock:
            new._select_robot(name)
            new.message = f"{name} added" + (f" (another {base})" if name != known["name"] else "") + ": the project is saved"
        new.changed()
        return {"name": name, "base_pos": at}


def remove(studio, name: str) -> dict:
    with studio.lock:
        app = studio.app
        if name not in app.robots:
            raise ValueError(f"no robot {name} in the project")
        e = app.project.entry(app.robots[name].cfg)
        if e is None:
            raise ValueError(f"{name}: not in the project file")

        def change(p):
            p.robots = [r for r in p.robots if r is not e]

        _reopen(studio, change)
        studio.app.message = f"{name} taken out: the project is saved, its config file stays"
        studio.app.changed()
        return {"name": name}
