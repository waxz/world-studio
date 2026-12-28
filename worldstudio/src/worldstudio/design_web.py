"""The studio's Design check tab: the analysis settings (robot model, materials, load test, motors), a run of
design_check.py in a process of its own (it takes minutes; the studio goes on), and its report.

Actions (app.py routes every `design_*` here):
    design_list                  -> {dir, urdfs, specs, materials, job}
    design_inspect {urdf}        -> the URDF's joints and mass, to fill the form
    design_get {name}            -> {spec, report}   (report: the last run's numbers, or None)
    design_save {name, spec}     the settings as NAME.design.yaml of the workspace's design/ folder
    design_delete {name}
    design_run {name, fem, samples}   one run at a time
    design_status                -> {state, name, log, elapsed}
    design_cancel
    design_cad_list / design_cad_scan {path} / design_cad_status / design_cad_parts {path} / design_cad_show {path, ids,
    isolate} / design_cad_select {ids, mode} / design_cad_hide     the CAD parts (step_parts.py): STEP or STL files of the
        workspace's cad/ folder, of the repository's examples/, the CAD folders added in the page (cad_folders) or of WORLDSTUDIO_CAD, scanned in a
        process of its own, listed, shown in the 3D view and chosen there

A spec names its URDF; the page may only name one under the workspace (or the repository's examples/): the file is read
by the server.
"""
from __future__ import annotations

import json
import numpy as np
import os
import re
import subprocess
import sys
import threading
import time
import xml.etree.ElementTree as ET
from collections import deque
from pathlib import Path

MAX_LOG = 80
_job: dict = {"state": "idle", "name": "", "log": deque(maxlen=MAX_LOG), "t0": 0.0, "t1": 0.0, "proc": None, "rc": None}
_lock = threading.Lock()


def _roots(workspace: Path) -> list[Path]:
    roots = [workspace.resolve()]
    ex = Path(__file__).resolve().parents[3] / "examples"  # a repository checkout's examples (robots, designs)
    if ex.is_dir():
        roots.append(ex)
    return roots


def _within(p: Path, roots: list[Path]) -> bool:
    p = p.resolve()
    return any(r == p or r in p.parents for r in roots)


def _safe(name) -> str:
    n = re.sub(r"[^\w\-.]", "_", str(name or "")).strip(".")[:60]
    if not n:
        raise ValueError("a name for the design check is needed")
    return n


def _numw(x, what, lo=None, hi=None, default=None):
    if x is None or x == "":
        if default is None:
            raise ValueError(f"{what}: a number is needed")
        return default
    try:
        v = float(x)
    except (TypeError, ValueError):
        raise ValueError(f"{what}: not a number ({x!r})") from None
    if v != v or v in (float("inf"), float("-inf")) or (lo is not None and v < lo) or (hi is not None and v > hi):
        raise ValueError(f"{what}: {v:g} is outside {lo}..{hi}")
    return v


def inspect_urdf(path: Path) -> dict:
    """The joints that move (name, type, limits, child link) and the links' total mass: what the form needs."""
    root = ET.parse(path).getroot()
    joints = []
    for j in root.iterfind("joint"):
        t = j.get("type")
        if t in (None, "fixed", "floating", "planar"):
            continue
        lim = j.find("limit")
        g = (lambda k: float(lim.get(k)) if lim is not None and lim.get(k) not in (None, "") else None)
        joints.append(dict(name=j.get("name"), type=t, lower=g("lower"), upper=g("upper"), effort=g("effort"),
                           velocity=g("velocity"), child=j.find("child").get("link")))
    mass = 0.0
    links = []
    for l in root.iterfind("link"):
        m = l.find("inertial/mass")
        mm = float(m.get("value")) if m is not None else 0.0
        mass += mm
        links.append(dict(name=l.get("name"), mass=mm))
    return dict(robot=root.get("name"), joints=joints, links=links, mass=mass)


def clean_spec(spec: dict, folder: Path, roots: list[Path], materials: dict) -> dict:
    """The page's settings as a spec design_check reads: only known keys, numbers checked, the URDF inside the roots."""
    if not isinstance(spec, dict):
        raise ValueError("the settings must be an object")
    urdf = Path(str(spec.get("urdf") or ""))
    urdf = urdf if urdf.is_absolute() else (folder / urdf)
    if not urdf.is_file() or urdf.suffix.lower() != ".urdf":
        raise ValueError("the model: choose a URDF file")
    if not _within(urdf, roots):
        raise PermissionError("the model must be inside the workspace")
    try:
        rel = os.path.relpath(urdf.resolve(), folder.resolve()).replace("\\", "/")
    except ValueError:  # another drive
        rel = urdf.resolve().as_posix()
    out: dict = {"urdf": rel}
    pl = spec.get("payload") or {}
    com = pl.get("com") or [0, 0, 0]
    if len(com) != 3:
        raise ValueError("payload centre of mass: three numbers")
    out["payload"] = {"mass": _numw(pl.get("mass"), "payload mass", 0, 1000, 0.0),
                      "com": [_numw(c, "payload centre of mass", -10, 10, 0.0) for c in com]}
    out["safety_factor"] = _numw(spec.get("safety_factor"), "safety factor", 1.0, 20, 2.0)
    mo = spec.get("motion") or {}
    acc = mo.get("accel", 8.0)
    if isinstance(acc, list):
        acc = [_numw(a, "acceleration", 0.01, 1000) for a in acc]
    else:
        acc = _numw(acc, "acceleration", 0.01, 1000, 8.0)
    out["motion"] = {"speed_fraction": _numw(mo.get("speed_fraction"), "speed fraction", 0.01, 1.0, 1.0), "accel": acc}
    ms = spec.get("materials") or {}
    cat = {}
    for k, v in (ms.get("catalog") or {}).items():
        k = str(k).strip()[:60]
        if not k:
            continue
        cat[k] = {"E": _num(v.get("E"), f"{k}: E", 1e6, 1e13), "nu": _num(v.get("nu"), f"{k}: Poisson", 0.0, 0.499),
                  "rho": _num(v.get("rho"), f"{k}: density", 10, 30000), "yield": _num(v.get("yield"), f"{k}: yield", 1e5, 1e10)}
    known = {**{k: 1 for k in materials}, **{k: 1 for k in cat}}
    default = ms.get("default") or "aluminium 6061-T6"
    if default not in known:
        raise ValueError(f"unknown material {default!r}")
    mats: dict = {"default": default}
    links = {str(k): v for k, v in (ms.get("links") or {}).items() if v and v != default}
    for k, v in links.items():
        if v not in known:
            raise ValueError(f"{k}: unknown material {v!r}")
    if links:
        mats["links"] = links
    if cat:
        mats["catalog"] = cat
    out["materials"] = mats
    if spec.get("geometry") in ("collision", "visual"):
        out["geometry"] = spec["geometry"]
    sh = spec.get("shell", "auto")
    out["shell"] = "auto" if sh == "auto" else None if sh in (None, "solid") else _numw(sh, "wall thickness (mm)", 0.2, 500)
    mt = spec.get("motors") or {}
    motors: dict = {"included_in_links": bool(mt.get("included_in_links", False))}
    cat_m = {}
    for k, v in (mt.get("catalog") or {}).items():
        k = str(k).strip()[:60]
        if k:
            cat_m[k] = {f: _num(v.get(f), f"{k}: {f}", 0, 1e6, d) for f, d in
                        (("peak_torque", 0.0), ("rated_torque", 0.0), ("max_speed", 0.0), ("mass", 0.0), ("efficiency", 1.0))}
            if v.get("gear") not in (None, ""):
                cat_m[k]["gear"] = _num(v.get("gear"), f"{k}: gear", 1e-3, 1e5)
    if cat_m:
        motors["catalog"] = cat_m
        motors["joints"] = {str(j): {"motor": m["motor"]} for j, m in (mt.get("joints") or {}).items()
                            if isinstance(m, dict) and m.get("motor") in cat_m}
    out["motors"] = motors
    fe = spec.get("fem") or {}
    out["fem"] = {"max_elems": int(_numw(fe.get("max_elems"), "FEM elements", 2000, 400000, 60000)),
                  "cases": int(_numw(fe.get("cases"), "FEM load cases", 1, 10, 2))}
    sw = {}
    for k, walls in (spec.get("sweep") or {}).items():
        ws = [None if w in (None, "solid") else _numw(w, "sweep wall", 0.2, 500) for w in walls]
        if ws:
            sw[str(k)] = ["solid" if w is None else w for w in ws]
    if sw:
        out["sweep"] = sw
    return out


def _spec_dir(app) -> Path:
    """The folder of the design files: the project's own folder when it holds some (*.design.yaml or a studies/ folder: the
    examples keep a design beside their project.yaml), else the workspace's design/ folder."""
    proj = getattr(getattr(app, "project", None), "path", None)
    if proj:
        d = Path(proj).resolve().parent
        if d.is_dir() and (any(d.glob("*.design.yaml")) or (d / "studies").is_dir()):
            return d
    return app._sketch_lib_dir().parent / "design"


def _urdfs(roots: list[Path]) -> list[dict]:
    found = []
    for r in roots:
        for p in sorted(r.rglob("*.urdf")):
            if any(s.startswith(".") or s in ("node_modules", "build") for s in p.relative_to(r).parts[:-1]):
                continue
            found.append({"path": str(p.resolve()), "label": p.relative_to(r).as_posix(), "root": r.name})
            if len(found) >= 300:
                return found
    return found


def _finite(o):
    """JSON the browser can parse: the report holds inf (a housing's safety factor) and nan: they become null."""
    if isinstance(o, float):
        return o if o == o and o not in (float("inf"), float("-inf")) else None
    if isinstance(o, dict):
        return {k: _finite(v) for k, v in o.items()}
    if isinstance(o, list):
        return [_finite(v) for v in o]
    return o


def _job_env() -> dict:
    """The environment of a run: few malloc arenas (each thread of the solver otherwise reserves 64 MB of address space, which the
    cap below counts: a solve that needs 3 GB of RAM was refused at 11 GB of address space)."""
    # (and four solver threads: 32 of them, each with its own buffers, doubled the address space of a 46k-element solve past the cap)
    return {**os.environ, "MALLOC_ARENA_MAX": "2", "MKL_NUM_THREADS": "4", "OMP_NUM_THREADS": "4", "OPENBLAS_NUM_THREADS": "4"}


def _memory_cap() -> None:
    """In the run's process: at most 70% of the RAM of address space, so a model too fine for it ends in a MemoryError
    of its own and not in the machine's (a WSL virtual machine's) death."""
    try:
        import resource

        with open("/proc/meminfo") as f:
            kb = int(next(l for l in f if l.startswith("MemTotal")).split()[1])
        resource.setrlimit(resource.RLIMIT_AS, (int(kb * 1024 * 0.7),) * 2)
    except Exception:  # noqa: BLE001  (no limit is better than no run)
        pass


# ---------- CAD parts (step_parts.py)
_scan: dict = {"state": "idle", "path": "", "log": deque(maxlen=20), "t0": 0.0, "t1": 0.0, "proc": None}
_view = {"v": None}
CAD_EXT = (".step", ".stp", ".stl", ".obj", ".ply", ".urdf")
MESH_EXT = (".stl", ".obj", ".ply")


CAD_FOLDERS_FILE = "cad_folders.json"   # the workspace's design/ folder: the CAD folders added in the page
SYSTEM_DIRS = ("/etc", "/proc", "/sys", "/dev", "/boot", "/root", "/run", "/var", "/usr", "/bin", "/sbin", "/lib", "/lib32", "/lib64",
               "/snap", "/srv", "/opt/containerd")


def cad_folders(workspace: Path) -> list[str]:
    """The CAD folders added in the page (Design tab, CAD model card): kept in the workspace's design/cad_folders.json."""
    f = workspace.resolve() / "design" / CAD_FOLDERS_FILE
    try:
        return [str(x) for x in json.loads(f.read_text()).get("folders", []) if isinstance(x, str)]
    except (OSError, ValueError, AttributeError):
        return []


def check_cad_folder(path: str) -> Path:
    """A folder the page may add: an existing directory, not the file system's root nor a system folder (the studio may be reached from
    another machine, behind its access key: its CAD folders are what the page can list and read)."""
    p = Path(str(path or "").strip()).expanduser()
    if not str(path or "").strip() or not p.is_absolute():
        raise ValueError("a CAD folder: its full path on the studio's machine (starting with /)")
    p = p.resolve()
    if not p.is_dir():
        raise ValueError(f"no folder {p} on the studio's machine")
    if p == Path(p.anchor) or any(str(p) == d or str(p).startswith(d + "/") for d in SYSTEM_DIRS):
        raise PermissionError(f"{p}: not a folder for CAD (the file system's root or a system folder)")
    return p


def save_cad_folders(workspace: Path, folders: list[str]) -> list[str]:
    f = workspace.resolve() / "design" / CAD_FOLDERS_FILE
    f.parent.mkdir(parents=True, exist_ok=True)
    clean = list(dict.fromkeys(str(check_cad_folder(x)) for x in folders))[:40]
    f.write_text(json.dumps({"folders": clean}, indent=1))
    return clean


def _cad_roots(workspace: Path, app=None) -> list[Path]:
    """Where CAD files may come from: the workspace (and its cad/ folder), the repository's examples, the folders added in the page
    (cad_folders), and WORLDSTUDIO_CAD (folders, ':' separated) for a studio started from a script."""
    roots = _roots(workspace) + [workspace.resolve() / "cad"]
    for d in cad_folders(workspace):
        if Path(d).is_dir():
            roots.append(Path(d).resolve())
    f = ((getattr(getattr(app, "project", None), "cad", None) or {}).get("file"))   # the project's CAD model (cad.file)
    if f and Path(f).exists():
        roots.append(Path(f).resolve().parent)
    for d in os.environ.get("WORLDSTUDIO_CAD", "").split(os.pathsep):
        if d.strip():
            roots.append(Path(d.strip()).expanduser().resolve())
    return list(dict.fromkeys(roots))


def _urdf_above(d: Path, root: Path) -> bool:
    """A URDF up to three folders above (inside root) whose meshes are in the folder (its text names the folder's path, e.g.
    meshes/arm/visual/): the URDF is the model, its mesh folder not one of its own."""
    for up in (d.parent, d.parent.parent, d.parent.parent.parent):
        try:
            up.relative_to(root)
        except ValueError:
            return False
        rel = d.relative_to(up).as_posix() + "/"
        try:
            for q in up.iterdir():
                if q.suffix.lower() == ".urdf" and q.is_file() and q.stat().st_size < 8_000_000 and rel in q.read_text(errors="replace"):
                    return True
        except OSError:
            return False
    return False


def cad_rank(f: dict) -> tuple:
    """The CAD list's order: STEP assemblies (largest first), URDFs, single mesh files, folders of mesh files."""
    ext = Path(f["path"]).suffix.lower()
    k = 0 if ext in (".step", ".stp") else 1 if f["kind"] == "urdf" else 3 if f["kind"] == "folder" else 2
    return (k, -float(f.get("mb") or 0))


def _cad_files(roots: list[Path]) -> list[dict]:
    found, seen = [], set()
    for r in roots:
        if not r.is_dir():
            continue
        start = len(found)
        for dp, dn, fn in os.walk(r):
            n_root = len(found) - start
            dn[:] = [d for d in dn if not d.startswith(".") and d not in ("node_modules", "cache", "build", "__pycache__", "export")
                     and Path(dp, d).relative_to(r).parts.__len__() < 6]
            meshes = [f for f in fn if Path(f).suffix.lower() in MESH_EXT]
            urdfs_here = any(Path(f).suffix.lower() == ".urdf" for f in fn)
            if meshes and not urdfs_here and _urdf_above(Path(dp), r):   # a URDF's meshes (model/meshes/shared): the URDF is the model
                continue
            if len(meshes) >= 2 and not urdfs_here and Path(dp).resolve() != r.resolve() and Path(dp).resolve() not in seen:  # a folder of mesh files is a model of its own
                seen.add(Path(dp).resolve())
                found.append({"path": str(Path(dp).resolve()), "label": Path(dp).relative_to(r).as_posix() + "/", "root": r.name, "kind": "folder",
                              "mb": round(sum(Path(dp, f).stat().st_size for f in meshes) / 1e6, 1), "count": len(meshes)})
            for f in fn:
                p = Path(dp, f)
                if p.suffix.lower() in CAD_EXT and p.resolve() not in seen:
                    if p.suffix.lower() in MESH_EXT and len(meshes) >= 2 and not urdfs_here:
                        continue  # (listed with its folder)
                    seen.add(p.resolve())
                    found.append({"path": str(p.resolve()), "label": p.relative_to(r).as_posix(), "root": r.name,
                                  "mb": round(p.stat().st_size / 1e6, 1), "kind": "urdf" if p.suffix.lower() == ".urdf" else "file"})
            if n_root >= 300:   # (a cap a root: a big examples folder does not hide a CAD folder added after it)
                break
    return sorted(found, key=cad_rank)


def cad_stl(out: Path, path: Path, dest: Path, ids=None, split: bool = False) -> dict:
    """The CAD file's meshed parts (all, or ids) as STL in mm: one file of the whole, or a zip of one file a part. Written to dest
    (the design folder's export/), served at /cad-export/NAME."""
    import io
    import zipfile

    import trimesh

    pj, mz = out / "parts.json", out / "meshes.npz"
    if not pj.is_file() or not mz.is_file():
        raise ValueError("load the parts first (Load all parts): the STL is made from their meshes")
    info = json.loads(pj.read_text(encoding="utf-8"))
    z = np.load(mz)
    meshed = {int(k[1:]) for k in z.files if k[0] == "v"}
    want = [int(i) for i in ids] if ids else [p["id"] for p in info["parts"]]
    rows = [p for p in info["parts"] if p["id"] in want and p["id"] in meshed]
    if not rows:
        raise ValueError("none of those parts has a mesh yet: mesh them first")
    dest.mkdir(parents=True, exist_ok=True)
    stem = re.sub(r"[^\w\-.]", "_", path.stem)[:60] + ("" if not ids else f"-{len(rows)}parts")
    mesh = lambda p: trimesh.Trimesh(z[f"v{p['id']}"].astype(float) * 1e3, z[f"f{p['id']}"].astype(int), process=False)  # noqa: E731  (m -> mm)
    if split:
        name = stem + "-parts.zip"
        used: dict = {}
        with zipfile.ZipFile(dest / name, "w", zipfile.ZIP_DEFLATED) as zf:
            for p in rows:
                base = re.sub(r"[^\w\-.]", "_", p["name"] or f"part{p['id']}")[:60]
                used[base] = used.get(base, 0) + 1
                buf = io.BytesIO()
                mesh(p).export(buf, file_type="stl")
                zf.writestr(f"{base}{'' if used[base] == 1 else '_' + str(used[base])}.stl", buf.getvalue())
    else:
        name = stem + ".stl"
        trimesh.util.concatenate([mesh(p) for p in rows]).export(dest / name, file_type="stl")
    return {"name": name, "url": "/cad-export/" + name, "parts": len(rows), "left_out": len(want) - len(rows),
            "mb": round((dest / name).stat().st_size / 1e6, 2), "units": "mm"}


def export_file(app, name: str) -> Path | None:
    """A file cad_stl wrote, for /cad-export/NAME, or None."""
    d = (_spec_dir(app) / "export").resolve()
    p = (d / re.sub(r"[^\w\-.]", "_", name)).resolve()
    return p if p.parent == d and p.is_file() else None


_xlock = threading.Lock()
_xjob: dict = {"state": "idle", "t0": 0.0, "t1": 0.0, "result": None, "error": None}   # the robot export (one at a time)


def _xjob_state() -> dict:
    with _xlock:
        x = dict(_xjob)
    x["elapsed"] = round((x["t1"] or time.time()) - x["t0"], 1) if x["t0"] else 0.0
    return x


def _explode_args(v, data: dict, out: Path) -> tuple:
    """(groups, amount, parts, parents, axes, own, by) for PartsView.explode from the page's request: by subs or links (the Robot
    tab's links: {name, parts, parent, axis, origin_mm}), the parts' own directions as saved (explode.json)."""
    by = str(data.get("by") or "subs")
    parents = axes = None
    if by == "links":
        links = [L for L in (data.get("links") or []) if isinstance(L, dict)]
        if not links:
            raise ValueError("no links yet: make them in the Robot tab")
        groups = {int(pid): str(L.get("name")) for L in links for pid in (L.get("parts") or [])}
        parents = {str(L.get("name")): (str(L["parent"]) if L.get("parent") else None) for L in links}
        axes = {str(L["name"]): (np.asarray(L["origin_mm"], float) * 1e-3, np.asarray(L["axis"], float)) for L in links
                if L.get("parent") and L.get("axis") and L.get("origin_mm") and len(L["axis"]) == 3 and len(L["origin_mm"]) == 3}
        for p in v.info["parts"]:   # the parts in no link: as built
            groups.setdefault(p["id"], "(none)")
    elif by == "subs":
        from worldstudio.bom_motion import _sub

        groups = {p["id"]: _sub(p.get("group", "")) for p in v.info["parts"]}
    else:
        raise ValueError("explode by: subs or links")
    f = out / "explode.json"
    own = {int(k): (x["dir"], x["mm"] * 1e-3) for k, x in (json.loads(f.read_text(encoding="utf-8")) if f.is_file() else {}).items()}
    return (groups, _num(data.get("amount", 0), 0, 3, "explode amount"), _num(data.get("parts", 0), 0, 3, "parts amount"),
            parents, axes, own, by)


_glock = threading.Lock()
_gjob: dict = {"state": "idle", "t0": 0.0, "t1": 0.0, "result": None, "error": None, "frame": 0, "frames": 0}


def _gjob_state() -> dict:
    with _glock:
        x = dict(_gjob)
    x["elapsed"] = round((x["t1"] or time.time()) - x["t0"], 1) if x["t0"] else 0.0
    return x


def _start_gif(v, clients: list, data: dict, out: Path, path: Path, dest: Path) -> dict:
    """The explosion from as built to the page's amounts and back, a frame a step rendered by the browser (viser's get_render, its
    camera as it is), written as an animated GIF to the design folder's export/ (served at /cad-export/NAME)."""
    from PIL import Image

    groups, amount, parts, parents, axes, own, by = _explode_args(v, data, out)
    if amount <= 0 and parts <= 0:
        raise ValueError("set the explosion first (the sliders): the GIF goes from as built to it")
    n = int(_num(data.get("frames", 24), 4, 80, "frames"))
    W = int(_num(data.get("width", 640), 160, 1600, "width"))
    H = int(_num(data.get("height", 480), 120, 1200, "height"))
    with _glock:
        if _gjob["state"] == "running":
            raise RuntimeError("a GIF is being made")
        _gjob.update(state="running", t0=time.time(), t1=0.0, result=None, error=None, frame=0, frames=2 * n - 1)

    def work():
        try:
            client = None
            for c in clients:   # the one that answers (a tab closed or in the background does not)
                try:
                    c.get_render(H, W, transport_format="png", timeout=30.0)
                    client = c
                    break
                except Exception:  # noqa: BLE001
                    continue
            if client is None:
                raise RuntimeError(f"none of the {len(clients)} browsers showing the 3D view returned a frame: keep the studio's tab in front")
            ts = [k / (n - 1) for k in range(n)]
            ts = [t * t * (3 - 2 * t) for t in ts]   # (eased)
            imgs = []
            seq = ts + ts[::-1][1:]   # out and back, the peak once
            with _glock:
                _gjob["frames"] = len(seq)
            for k, t in enumerate(seq):
                v.explode(groups, amount * t, parts * t, parents, axes, own, by)
                time.sleep(0.12)   # (the browser has the new positions before it renders)
                fr = np.asarray(client.get_render(H, W, transport_format="png", timeout=60.0))
                rgb = fr[..., :3].copy()
                if fr.shape[-1] == 4:   # where nothing is drawn (see-through and black): white (the alpha over the parts is not reliable)
                    rgb[(fr[..., 3] == 0) & (rgb.max(axis=-1) == 0)] = 255
                imgs.append(Image.fromarray(rgb))
                with _glock:
                    _gjob["frame"] = k + 1
            dest.mkdir(parents=True, exist_ok=True)
            name = re.sub(r"[^\w\-.]", "_", path.stem)[:60] + "-explode.gif"
            pal = [im.convert("P", palette=Image.ADAPTIVE, colors=128) for im in imgs]
            dur = [70] * len(pal)
            dur[0], dur[n - 1] = 600, 900   # a pause as built and at the peak
            pal[0].save(dest / name, save_all=True, append_images=pal[1:], duration=dur, loop=0, optimize=True)
            with _glock:
                _gjob.update(state="done", t1=time.time(), result={"name": name, "url": "/cad-export/" + name,
                                                                   "mb": round((dest / name).stat().st_size / 1e6, 2), "frames": len(imgs)})
        except Exception as e:  # noqa: BLE001  (said in the page)
            with _glock:
                _gjob.update(state="failed", t1=time.time(), error=f"{type(e).__name__}: {e}")
        finally:
            v.explode(groups, amount, parts, parents, axes, own, by)   # left as the page had it

    threading.Thread(target=work, daemon=True).start()
    return _gjob_state()


def _robot_spec_file(app, path: Path, out: Path) -> Path:
    """Where a CAD file's links and joints (the robot builder's spec) are kept: the project's cad.spec (default cad_robot.json beside
    project.yaml) when the file is the project's CAD model, else with the file's cache. (cad.spec)"""
    proj = getattr(app, "project", None)
    cad = getattr(proj, "cad", None) or {}
    if cad.get("file") and Path(cad["file"]).resolve() == path.resolve() and getattr(proj, "path", None):
        return Path(cad.get("spec") or Path(proj.path).resolve().parent / "cad_robot.json")
    return out / "robot_builder.json"


def _robot_validate(app, data: dict, path: Path, out: Path, specf: Path) -> dict:
    """The links and joints built into the project's robot/.staging/<name>/ (URDF, meshes) and validated (cad_export.py)."""
    from worldstudio import cad_export as cx
    from worldstudio import design_check as dc

    spec = data.get("spec")
    if not isinstance(spec, dict) or len(json.dumps(spec)) > 2_000_000:
        raise ValueError("the robot's definition is missing or too large")
    if not (out / "meshes.npz").is_file():
        raise ValueError("load all parts first")
    proj = getattr(app, "project", None)
    if not getattr(proj, "path", None):
        raise ValueError("no project file: start the studio on a project")
    specf.parent.mkdir(parents=True, exist_ok=True)
    specf.write_text(json.dumps(spec), encoding="utf-8")
    name = cx._name(spec.get("name"))
    staging = Path(proj.path).resolve().parent / "robot" / ".staging" / name
    info = json.loads((out / "parts.json").read_text(encoding="utf-8"))
    res = cx.build(spec, np.load(out / "meshes.npz"), info["parts"], staging, {k: {"rho": v["rho"]} for k, v in dc.MATERIALS.items()},
                   collision=str(data.get("collision") or "parts"))
    res["validation"] = cx.validate(Path(res["urdf"]))
    res["urdf_text"] = Path(res["urdf"]).read_text(encoding="utf-8")
    return res


def _cad_cache(folder: Path, path: Path, size=None) -> Path:
    stem = re.sub(r"[^\w\-.]", "_", path.stem)[:60]
    return folder / "cache" / f"{stem}-{int(path.stat().st_mtime)}" / (f"s{size:g}" if size else "auto")


def _cad_file(data: dict, roots: list[Path]) -> Path:
    p = Path(str(data.get("path") or ""))
    if p.is_dir():
        if not any(q.suffix.lower() in MESH_EXT for q in p.rglob("*")):
            raise ValueError("no mesh files (STL, OBJ, PLY) in that folder")
    elif not p.is_file() or p.suffix.lower() not in CAD_EXT:
        raise ValueError("choose a STEP file, a URDF, a folder of STL files or an STL file")
    if not _within(p, roots):
        raise PermissionError("the CAD file must be in the workspace's cad/ folder, the examples, or a CAD folder added in the Design tab (CAD model card, CAD folders)")
    return p.resolve()


def _watch_scan(proc) -> None:
    for line in proc.stdout:
        if "Warning" in line:
            continue
        with _lock:
            _scan["log"].append(line.rstrip()[:200])
    rc = proc.wait()
    with _lock:
        _scan["t1"] = time.time()
        _scan["state"] = "cancelled" if _scan["state"] == "cancelling" else "done" if rc == 0 else "failed"


def _scan_status() -> dict:
    with _lock:
        end = _scan["t1"] or time.time()
        return {"state": _scan["state"], "kind": _scan.get("kind", ""), "path": _scan["path"], "log": list(_scan["log"]),
                "elapsed": (end - _scan["t0"]) if _scan["t0"] else 0.0}


def _cad(app, name: str, data: dict, folder: Path) -> dict:
    from worldstudio import design_check as dc
    from worldstudio import step_parts as sp

    roots = _cad_roots(folder.parent, app)
    if name == "design_cad_list":
        files = _cad_files(roots)
        for f in files:
            f["scanned"] = (_cad_cache(folder, Path(f["path"])) / "parts.json").is_file()
        mats = {k: {"E": v["E"], "nu": v["nu"], "rho": v["rho"], "yield": v["yield_"], "note": v.get("note", "")} for k, v in dc.MATERIALS.items()}
        return {"files": files, "scan": _scan_status(), "view": _view["v"].state() if _view["v"] else None, "materials": mats,
                "urdfs": _urdfs(_roots(folder.parent))}
    if name == "design_robot_export_status":
        return {"xjob": _xjob_state()}
    if name == "design_cad_gif_status":
        return {"gjob": _gjob_state()}
    if name == "design_cad_axes_show":   # the axis viewer's lines
        v = _view["v"]
        if v is not None and v.info is not None:
            v.show_candidates([x for x in (data.get("axes") or []) if isinstance(x, dict)][:200])
        return {"view": v.state() if v else None}
    if name in ("design_cad_frame", "design_cad_tint", "design_cad_see_through", "design_robot_axes"):   # the 3D view only
        v = _view["v"]
        if v is None or v.info is None:
            return {"view": None}
        if name == "design_cad_frame":   # zoom to these parts (or the chosen ones, or the shown ones)
            ids = [int(i) for i in data.get("ids") or v.selected or v.shown]
            ids = [i for i in ids if any(p["id"] == i for p in v.info["parts"])]
            if ids:
                v.frame(ids)
        elif name == "design_cad_tint":
            v.set_tint(data.get("tint") or {})
        elif name == "design_cad_see_through":
            v.set_see_through(bool(data.get("on")))
        else:
            v.show_axes([x for x in (data.get("axes") or []) if isinstance(x, dict)][:64])
        return {"view": v.state()}
    if name == "design_robot_jclear":
        v = _view["v"]
        if v is not None:
            v.clear_joint(data.get("key"))
        return {"view": v.state() if v else None}
    if name in ("design_robot_build", "design_robot_spec_save", "design_robot_spec_load", "design_robot_export", "design_robot_inertia"):
        path = _cad_file(data, roots)
        out = _cad_cache(folder, path, None)
        specf = _robot_spec_file(app, path, out)
        if name == "design_robot_inertia":   # each link's mass, centre of mass and inertia from its parts (nothing written)
            from worldstudio import design_check as dc
            from worldstudio import urdf_builder as ub

            if not (out / "meshes.npz").is_file():
                raise ValueError("load all parts first")
            z = np.load(out / "meshes.npz")
            rows = []
            for L in (data.get("spec") or {}).get("links") or []:
                ids = [int(i) for i in L.get("parts") or [] if f"v{int(i)}" in z.files]
                if not ids:
                    rows.append({"link": L.get("name"), "parts": 0})
                    continue
                rho = float((dc.MATERIALS.get(L.get("material") or "") or {}).get("rho") or 2700.0)
                m, com, I, warn, _, _ = ub.inertial([(z[f"v{i}"].astype(float), z[f"f{i}"]) for i in ids], rho, L.get("mass_kg") or None)
                rows.append({"link": L.get("name"), "parts": len(ids), "mass_kg": round(float(m), 4), "com_mm": [round(float(x) * 1e3, 1) for x in com],
                             "inertia": [[float(f"{I[a, b]:.4g}") for b in range(3)] for a in range(3)], "warnings": warn})
            return {"links": rows, "total_kg": round(sum(r.get("mass_kg") or 0 for r in rows), 4)}
        if name == "design_robot_export":   # create and validate (a minute for a big arm: in a thread; the page polls design_robot_export_status)
            with _xlock:
                if _xjob["state"] == "running":
                    raise RuntimeError("an export is running")
                _xjob.update(state="running", t0=time.time(), result=None, error=None)

            def work():
                try:
                    res = _robot_validate(app, data, path, out, specf)
                    with _xlock:
                        _xjob.update(state="done", result=res, t1=time.time())
                except Exception as e:  # noqa: BLE001  (said in the page)
                    with _xlock:
                        _xjob.update(state="failed", error=f"{type(e).__name__}: {e}", t1=time.time())

            threading.Thread(target=work, daemon=True).start()
            return {"xjob": _xjob_state()}
        if name == "design_robot_spec_load":
            return {"spec": json.loads(specf.read_text(encoding="utf-8")) if specf.is_file() else None}
        spec = data.get("spec")
        if not isinstance(spec, dict) or len(json.dumps(spec)) > 2_000_000:
            raise ValueError("the robot's definition is missing or too large")
        if name == "design_robot_spec_save":
            specf.write_text(json.dumps(spec), encoding="utf-8")
            return {"saved": True}
        from worldstudio import urdf_builder as ub

        if not (out / "meshes.npz").is_file():
            raise ValueError("load all parts first")
        rname = re.sub(r"[^\w\-]", "_", str(spec.get("name") or "robot")).strip("_")[:50] or "robot"
        spec["name"] = rname
        meshes = np.load(out / "meshes.npz")
        mats = {k: {"rho": v["rho"]} for k, v in dc.MATERIALS.items()}
        specf.write_text(json.dumps(spec), encoding="utf-8")
        res = ub.build(spec, meshes, [], folder.parent / "robots" / rname, mats)
        try:  # the file must load as a robot: the number of joints it has
            from worldstudio import robot_loads as rl

            res["joints"] = [j["name"] for j in rl.describe(Path(res["urdf"]))["joints"]]
        except Exception as e:  # noqa: BLE001
            res["warnings"].append(f"the URDF was written but does not load as a robot: {e}")
        res["urdf_text"] = Path(res["urdf"]).read_text(encoding="utf-8")
        return res
    if name in ("design_robot_info", "design_robot_loads"):
        from worldstudio import robot_loads as rl

        urdf = Path(str(data.get("urdf") or ""))
        if not urdf.is_file() or urdf.suffix.lower() != ".urdf" or not _within(urdf, _roots(folder.parent)):
            raise PermissionError("the robot must be a URDF inside the workspace or the examples")
        if name == "design_robot_info":
            return rl.describe(urdf)
        pl = data.get("payload") or {}
        payload = {"mass": _num(pl.get("mass", 0), 0, 1e4, "payload mass"), "link": str(pl.get("link") or ""),
                   "com": [_num(x, -10, 10, "payload centre") for x in (pl.get("com") or [0, 0, 0])][:3]}
        q = {str(k)[:80]: _num(x, -1e3, 1e3, "pose") for k, x in (data.get("q") or {}).items()}
        res = rl.analyse(urdf, str(data.get("link") or ""), q, _num(data.get("v", 0), -100, 100, "joint speed"),
                         _num(data.get("a", 0), -1e4, 1e4, "joint acceleration"), payload if payload["mass"] > 0 else None,
                         align={"xyz_mm": [_num(x, -1e5, 1e5, "shift") for x in ((data.get("align") or {}).get("xyz_mm") or [0, 0, 0])][:3],
                                "rpy_deg": [_num(x, -360, 360, "turn") for x in ((data.get("align") or {}).get("rpy_deg") or [0, 0, 0])][:3]})
        pid = data.get("id")
        info = None
        try:
            info = json.loads((_cad_cache(folder, _cad_file(data, roots), None) / "parts.json").read_text(encoding="utf-8"))
        except Exception:  # noqa: BLE001 (no part given: no frame check)
            info = None
        if info is not None and pid is not None:
            part = next((x for x in info["parts"] if x["id"] == int(pid)), None)
            if part is not None:
                res["frame_check"] = rl.frame_check(res, part["bbox_mm"])
        return {"loads": res}
    if name == "design_cad_status":
        return {"scan": _scan_status(), "view": _view["v"].state() if _view["v"] else None}
    if name == "design_cad_cancel":
        with _lock:
            proc = _scan.get("proc")
            if _scan["state"] != "running" or proc is None:
                return {"scan": _scan_status()}
            _scan["state"] = "cancelling"
        try:
            if os.name == "posix":
                import signal
                os.killpg(proc.pid, signal.SIGTERM)  # my own job and its batch processes (a group of their own)
            else:
                proc.terminate()
        except ProcessLookupError:
            pass
        return {"scan": _scan_status()}
    if name == "design_cad_hide":
        if _view["v"]:
            _view["v"].clear()
        return {"view": _view["v"].state() if _view["v"] else None}
    if name == "design_cad_select":
        v = _view["v"]
        if v is None or v.info is None:
            raise ValueError("show the parts first")
        v.select([int(i) for i in data.get("ids") or []], str(data.get("mode") or "set"))
        return {"view": v.state()}
    if name == "design_cad_loadviz":
        v = _view["v"]
        if v is None or v.info is None:
            return {"view": None}
        loads = [{"type": str(L.get("type") or "force")[:12], "at": ([_num(x, -1e5, 1e5, "at") * 1e-3 for x in L["at_mm"]][:3] if L.get("at_mm") else None), "force": [_num(x, -1e6, 1e6, "force") for x in (L.get("force") or [0, 0, 0])][:3],
                  "moment": [_num(x, -1e5, 1e5, "moment") for x in (L.get("moment") or [0, 0, 0])][:3],
                  "axis_point": ([_num(x, -1e5, 1e5, "axis point") * 1e-3 for x in L["axis_point_mm"]][:3] if L.get("axis_point_mm") else None),
                  "pressure": _num(L.get("pressure") or 0, -1e4, 1e4, "pressure")} for L in (data.get("loads") or [])[:20]]
        v.draw_loads(loads)
        return {"view": v.state()}
    if name == "design_cad_unpick":
        v = _view["v"]
        if v is None or v.info is None:
            raise ValueError("show the part in 3D first")
        key = str(data.get("key") or "")
        if not re.fullmatch(r"support\d{0,2}|load\d{1,2}", key):
            raise ValueError("unpick: support or load0, ...")
        v.unpick(key)
        return {"view": v.state()}
    if name in ("design_cad_pick", "design_cad_picks_clear", "design_cad_result_hide"):
        v = _view["v"]
        if v is None or v.info is None:
            raise ValueError("show the part in 3D first")
        if name == "design_cad_pick":
            mode = data.get("mode")
            if mode is not None and not re.fullmatch(r"support\d{0,2}|load\d{1,2}|pt\d{1,2}|aim\d{1,2}|jax\d{1,2}|probe", str(mode)):
                raise ValueError("pick: support or load0, load1, ...")
            v.members = {int(i) for i in (data.get("members") or [])}  # (the parts bonded to the study's part: their faces can be picked too)
            v.set_pick(mode, data.get("part"), bool(data.get("point_face")), None if data.get("bore") is None else bool(data.get("bore")))
        elif name == "design_cad_picks_clear":
            v.clear_picks(data.get("key"))
        else:
            v.hide_result()
        return {"view": v.state()}
    if name == "design_cad_upload":
        return _cad_upload(data, folder.parent)
    path = _cad_file(data, roots)
    size = data.get("size")
    size = float(size) if size not in (None, "") else None
    out = _cad_cache(folder, path, size)
    if name == "design_cad_stl":
        return cad_stl(out, path, folder / "export", ids=data.get("ids"), split=bool(data.get("split")))
    if name in ("design_cad_scan", "design_cad_mesh"):
        ids = [int(i) for i in data.get("ids") or []]
        if name == "design_cad_mesh" and data.get("all") and (out / "parts.json").is_file():
            ids = [p["id"] for p in json.loads((out / "parts.json").read_text(encoding="utf-8"))["parts"]]
        if name == "design_cad_mesh" and (not ids or not (out / "parts.json").is_file()):
            raise ValueError("scan the file first and choose parts")
        if name == "design_cad_mesh" and json.loads((out / "parts.json").read_text(encoding="utf-8")).get("kind") in ("stl_dir", "urdf"):
            return {"scan": _scan_status()}  # (a mesh model's parts are meshes already)
        if name == "design_cad_mesh" and len(ids) > 1500:
            raise ValueError("too many parts to mesh at once")
        with _lock:
            if _scan["state"] in ("running", "cancelling"):
                raise RuntimeError(f"a scan is running already ({Path(_scan['path']).name})")
            cmd = [sys.executable, "-u", "-m", "worldstudio.step_parts", "scan" if name == "design_cad_scan" else "mesh",
                   str(path), str(out)] + (["--ids", ",".join(map(str, ids)), "--workers", str(min(6, max(1, (os.cpu_count() or 2) // 4)))]
                                                                 if name == "design_cad_mesh" else [])
            proc = subprocess.Popen(cmd, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True, encoding="utf-8",
                                    errors="replace", env=_job_env(), cwd=str(folder.parent), preexec_fn=_memory_cap if os.name == "posix" else None,
                                    start_new_session=os.name == "posix")
            _scan.update(state="running", path=str(path), log=deque(maxlen=20), t0=time.time(), t1=0.0, proc=proc,
                         kind="scan" if name == "design_cad_scan" else "mesh")
        threading.Thread(target=_watch_scan, args=(proc,), daemon=True).start()
        return {"scan": _scan_status()}
    if name == "design_cad_fea":
        return _cad_fea(app, data, folder, path, out)
    if name == "design_cad_modal_result":
        pid = int(data.get("id"))
        rj = out / f"modal_{pid}.json"
        if not rj.is_file():
            return {"result": None}
        res = json.loads(rj.read_text(encoding="utf-8"))
        if data.get("mode") is not None:
            v = _view["v"]
            if v is None or v.info is None:
                raise ValueError("show the part in 3D first")
            mode = int(_num(data.get("mode"), 0, 100, "mode"))
            fq = res["freq_hz"][mode] if mode < len(res["freq_hz"]) else 0.0
            legend = v.show_mode(out / f"modal_{pid}.npz", pid, mode, _num(data.get("amp", 10), 0, 50, "amplitude %"), fq, bool(data.get("ghost")))
            return {"view": v.state(), "result": res, "legend": legend}
        return {"result": res}
    if name in ("design_cad_fea_result", "design_cad_result_show"):
        pid = int(data.get("id"))
        rj = out / f"fea_{pid}.json"
        if not rj.is_file():
            return {"result": None}
        res = json.loads(rj.read_text(encoding="utf-8"))
        if name == "design_cad_result_show":
            v = _view["v"]
            if v is None or v.info is None:
                raise ValueError("show the part in 3D first")
            field = str(data.get("field") or "vm")
            top = data.get("top")
            legend = v.show_result(out / f"fea_{pid}.npz", pid, field, _num(data.get("scale", 0), 0, 1000, "deformation scale"),
                                   float(res["yield_mpa"]), float(top) if top not in (None, "", 0) else None, str(res.get("criterion_label") or "von Mises stress"), bool(data.get("ghost")),
                                   int(data["combo"]) if data.get("combo") is not None else None,
                                   ({"axis": str(sec.get("axis", "x")), "frac": _num(sec.get("frac", 0.5), 0, 1, "section position"), "flip": bool(sec.get("flip"))}
                                    if (sec := data.get("section")) and str(sec.get("axis")) in ("x", "y", "z") else None),
                                   [m_["id"] for m_ in res.get("members") or [] if m_.get("id") is not None])
            return {"view": v.state(), "result": res, "legend": legend}
        return {"result": res}
    if name == "design_cad_study_save":
        pid = int(data.get("id"))
        v = _view["v"]
        study = dict(data.get("study") or {})
        live = v is not None and v.info is not None and v.pick_part == pid
        old = {}
        if not live and (out / f"study_{pid}.json").is_file():  # nothing picked in the view yet: the faces already kept stay
            old = json.loads((out / f"study_{pid}.json").read_text(encoding="utf-8"))
        study["picks"] = v.picks_as_centres() if live else old.get("picks", {})
        study["points"] = dict(v.points) if live else old.get("points", {})
        study["pick_parts"] = dict(v.key_part) if live else old.get("pick_parts", {})
        (out / f"study_{pid}.json").write_text(json.dumps(study), encoding="utf-8")
        return {"saved": True, "faces": sum(len(x) for x in study["picks"].values())}
    if name == "design_cad_study_load":
        pid = int(data.get("id"))
        f = out / f"study_{pid}.json"
        if not f.is_file():
            return {"study": None}
        study = json.loads(f.read_text(encoding="utf-8"))
        v = _view["v"]
        found = 0
        if v is not None and v.info is not None and data.get("restore", True):
            found = v.restore_picks(pid, study.get("picks") or {}, study.get("pick_parts") or {})
            v.restore_points(study.get("points") or {})
        return {"study": study, "found": found, "view": v.state() if v else None}
    if name in ("design_cad_model", "design_cad_pose", "design_cad_robot"):
        return _cad_robot(name, data, app, path, out)
    if name == "design_cad_touching":
        return _cad_touching(int(data.get("id")), out)
    if name in ("design_cad_study_export", "design_cad_study_files", "design_cad_study_import"):
        return _cad_study_file(name, data, app, folder, roots, path, out)
    if name == "design_cad_report":
        pid = int(data.get("id"))
        rj = out / f"fea_{pid}.json"
        if not rj.is_file():
            raise ValueError("run the study first")
        res = json.loads(rj.read_text(encoding="utf-8"))
        return {"markdown": _cad_report(res, dict(data.get("study") or {}), path), "name": f"{res.get('name', 'part')}-strength-study.md"}
    if name == "design_cad_parts":
        f = out / "parts.json"
        if not f.is_file():
            return {"scanned": False, "scan": _scan_status()}
        info = json.loads(f.read_text(encoding="utf-8"))
        m = out / "meshes.npz"
        meshed = sorted(int(k[1:]) for k in np.load(m).files if k[0] == "v") if m.is_file() else []
        return {"scanned": True, "parts": info["parts"], "meshed": meshed, "view": _view["v"].state() if _view["v"] else None}
    if name == "design_cad_view":  # the 3D view: the FEA model (the CAD parts) or the robot as the simulator runner has it
        v = _view["v"]
        if v is None or not v.shown:
            raise ValueError("no CAD parts are shown: load a CAD file and show its parts first")
        v.set_source(str(data.get("mode") or "fea"))
        return {"view": v.state()}
    if name == "design_cad_axes":   # the assembly's axes: its cylinder faces (kept with the meshes), grouped into lines
        m = out / "meshes.npz"
        if not m.is_file():
            raise ValueError("mesh the parts first (Load all parts)")
        cf = out / "cylinders.json"
        if not cf.is_file() or cf.stat().st_mtime < m.stat().st_mtime:
            info = json.loads((out / "parts.json").read_text(encoding="utf-8"))
            cf.write_text(json.dumps(sp.cylinder_faces(info, np.load(m))), encoding="utf-8")
        faces = json.loads(cf.read_text(encoding="utf-8"))
        axes = sp.group_axes(faces, _num(data.get("min_d_mm", 4), 0, 1000, "min diameter"), bool(data.get("small")),
                             _num(data.get("angle_deg", 2), 0.1, 20, "angle"), _num(data.get("tol_mm", 1), 0.05, 50, "tolerance"))
        return {"axes": axes, "faces": len(faces)}
    if name == "design_cad_explode_dirs":   # the parts' own explode directions, kept with the file's parts: {id: {dir, mm}}
        f = out / "explode.json"
        if "own" in data:
            own = {}
            for k, x in (data.get("own") or {}).items():
                d = np.asarray([_num(v, -1e3, 1e3, "direction") for v in (x.get("dir") or [])][:3], float)
                if len(d) == 3 and np.linalg.norm(d) > 1e-9:
                    own[str(int(k))] = {"dir": [round(float(v), 6) for v in d / np.linalg.norm(d)], "mm": _num(x.get("mm", 50), 0, 5000, "distance mm")}
            f.write_text(json.dumps(own), encoding="utf-8")
        return {"own": json.loads(f.read_text(encoding="utf-8")) if f.is_file() else {}}
    if name == "design_cad_explode":   # the shown parts pulled apart in the 3D view (step_parts.PartsView.explode)
        v = _view["v"]
        if v is None or v.info is None or v.info.get("source") != str(path):
            raise ValueError("show the parts first (Load all parts)")
        return {"explode": v.explode(*_explode_args(v, data, out)), "view": v.state()}
    if name == "design_cad_gif":   # the explosion as an animated GIF: frames rendered by the browser that shows the 3D view
        v = _view["v"]
        if v is None or v.info is None or v.info.get("source") != str(path):
            raise ValueError("show the parts first (Load all parts)")
        clients = sorted(app.scene.server.get_clients().items(), key=lambda kv: -kv[0])   # the newest browser first
        if not clients:
            raise RuntimeError("no browser shows the 3D view: the frames are rendered by it")
        return {"gjob": _start_gif(v, [c for _, c in clients], data, out, path, folder / "export")}
    if name == "design_cad_show":
        if not (out / "parts.json").is_file():
            raise ValueError("scan the file first")
        v = _view["v"]
        if v is None:
            v = _view["v"] = sp.PartsView(app.scene)
        if v.info is None or v.info.get("source") != str(path) or data.get("reload"):
            v.load(out)
        v.npz = np.load(out / "meshes.npz")  # (the meshes made since)
        ids = [int(i) for i in data.get("ids") or []]
        ids = [i for i in ids if f"v{i}" in v.npz.files]
        if not ids and not data.get("allow_empty"):
            raise ValueError("the chosen parts have no meshes yet: Mesh them first")
        v.show(ids, isolate=bool(data.get("isolate", True)), frame=bool(data.get("frame", True)))
        if "selected" in data:
            v.select([int(i) for i in data["selected"]], "set")
        return {"view": v.state()}
    raise ValueError(f"unknown design action {name}")


def _cad_upload(data: dict, workspace: Path) -> dict:
    """A CAD file from the page, in chunks (a STEP is tens of MB: over a request's limit): kept in the workspace's cad/ folder."""
    import base64

    name = Path(str(data.get("name") or "")).name
    if not re.fullmatch(r"[\w][\w .()+-]{0,120}", name) or Path(name).suffix.lower() not in CAD_EXT:
        raise ValueError("a STEP (.step, .stp) or STL file, with a plain name")
    k, n = int(data.get("index", 0)), int(data.get("count", 1))
    if not 0 <= k < n <= 200:
        raise ValueError("upload: chunk numbers")
    d = workspace / "cad"
    d.mkdir(exist_ok=True)
    part = d / (name + ".part")
    if k == 0:
        part.unlink(missing_ok=True)
    elif not part.is_file():
        raise ValueError("upload: the first chunk is missing")
    raw = base64.b64decode(str(data.get("data") or ""), validate=True)
    if part.exists() and part.stat().st_size + len(raw) > 400 << 20:
        part.unlink()
        raise ValueError("a file over 400 MB")
    with part.open("ab") as f:
        f.write(raw)
    if k == n - 1:
        final = d / name
        os.replace(part, final)
        return {"path": str(final.resolve()), "mb": round(final.stat().st_size / 1e6, 1)}
    return {"received": k + 1}


def _model_view(out: Path, model: dict | None) -> dict:
    from worldstudio import model_source as msrc

    if model is None:
        return {"kind": "step"}
    info = json.loads((out / "parts.json").read_text(encoding="utf-8"))
    robot = model["robot"]
    return {"kind": model["kind"], "name": robot["name"], "pose": model["pose"], "joints": [
        {"name": j["name"], "type": j["type"], "lower": j["lower"], "upper": j["upper"], "effort": j["effort"], "axis": j["axis"]}
        for j in robot["joints"] if j["type"] in ("revolute", "continuous", "prismatic")],
        "links": {n: {"mass": L["mass"]} for n, L in model["links"].items()}, "tips": msrc.tip_links(robot),
        "part_link": {p["id"]: p.get("link") for p in info["parts"]}}


def _cad_robot(name: str, data: dict, app, path: Path, out: Path) -> dict:
    """A URDF model: its joints and pose, a new pose (the parts redrawn there), and the statics of the arm at the pose: the loads on a link
    from what hangs beyond it and a payload, the static torque each joint holds against what its motor and gearing give."""
    from worldstudio import model_source as msrc
    from worldstudio import step_parts as sp

    model = msrc.load_model(out)
    if name == "design_cad_model":
        return _model_view(out, model)
    if model is None:
        raise ValueError("this model has no joints: open a URDF")
    pose = dict(model["pose"])
    if name == "design_cad_pose":
        lim = {j["name"]: j for j in model["robot"]["joints"]}
        for k, x in (data.get("pose") or {}).items():
            if k not in lim or lim[k]["type"] not in ("revolute", "continuous", "prismatic"):
                raise ValueError(f"no such joint: {k}")
            x = _num(x, -1e3, 1e3, f"joint {k}")
            lo, hi = lim[k]["lower"], lim[k]["upper"]
            pose[k] = float(min(max(x, lo), hi) if (lo is not None and hi is not None and lim[k]["type"] != "continuous") else x)
        if (out / "parts.json").is_file():
            msrc.repose(out, pose)
        v = _view["v"]
        if v is not None and v.info is not None and v.info.get("source") == str(path):
            v.refresh(out)
        model = msrc.load_model(out)
        return {"model": _model_view(out, model), "view": v.state() if v else None}
    pid = int(data.get("id"))
    info = json.loads((out / "parts.json").read_text(encoding="utf-8"))
    part = next((p for p in info["parts"] if p["id"] == pid), None)
    if part is None or not part.get("link"):
        raise ValueError("choose a part of the arm")
    plink = data.get("payload_link") or None
    com = [_num(x, -1000, 1000, "payload centre mm") * 1e-3 for x in (data.get("payload_com_mm") or [0, 0, 0])][:3]
    r = msrc.statics(model, pose, part["link"], payload_kg=_num(data.get("payload_kg", 0.5), 0, 1000, "payload kg"), payload_link=plink, payload_com_m=tuple(com))
    act = data.get("actuators") or {}
    for t in r["torques"]:  # what the motor gives at the joint: its torque x the ratio x the efficiency
        a = act.get(t["joint"]) or {}
        t["available_nm"] = float(a.get("motor_ncm", 0)) * 0.01 * float(a.get("ratio", 1)) * float(a.get("eff", 1)) if a.get("motor_ncm") else None
        if t["available_nm"] is not None:
            room = t["available_nm"] - t["arm_nm"]
            t["max_payload_kg"] = None if t["per_kg_nm"] < 1e-9 else max(0.0, room / t["per_kg_nm"])
    caps = [t["max_payload_kg"] for t in r["torques"] if t.get("max_payload_kg") is not None]
    r["motor_limit_kg"] = min(caps) if caps else None
    r["pose"] = pose
    r["part"] = part["name"]
    return r


def _cad_touching(pid: int, out: Path, tol_mm: float = 0.5) -> dict:
    """The meshed parts that touch a part (surfaces within `tol_mm`): the ones an assembly study would bond to it."""
    from scipy.spatial import cKDTree

    info = json.loads((out / "parts.json").read_text(encoding="utf-8"))["parts"]
    me = np.load(out / "meshes.npz")
    if f"v{pid}" not in me.files:
        raise ValueError("mesh the part first")
    byid = {p["id"]: p for p in info}
    a = me[f"v{pid}"].astype(float) * 1e3
    tree = cKDTree(a)
    lo, hi = np.array(byid[pid]["bbox_mm"][:3]) - tol_mm, np.array(byid[pid]["bbox_mm"][3:]) + tol_mm
    found = []
    for k in me.files:
        if k[0] != "v" or not k[1:].isdigit() or int(k[1:]) == pid or int(k[1:]) not in byid:
            continue
        i = int(k[1:])
        bb = byid[i]["bbox_mm"]
        if np.any(np.array(bb[3:]) < lo) or np.any(np.array(bb[:3]) > hi):
            continue
        d, _ = tree.query(me[k].astype(float) * 1e3)
        n = int((d <= tol_mm).sum())
        if n >= 3:
            found.append({"id": i, "name": byid[i]["name"], "points": n, "vol_cm3": byid[i]["vol_cm3"]})
    found.sort(key=lambda x: -x["points"])
    return {"touching": found[:15]}


STUDY_FORMAT = "worldstudio-study"


def _part_ref(p: dict) -> dict:
    return {"name": p["name"], "bbox_mm": [round(float(x), 2) for x in p["bbox_mm"]], "vol_cm3": round(float(p["vol_cm3"]), 3)}


def _find_part(parts: list[dict], ref: dict) -> dict:
    """The part of this file that a saved study means: the same name, and among several the one of the same size and place."""
    if not isinstance(ref, dict) or "name" not in ref:
        raise ValueError("the study file names a part wrongly")
    cand = [p for p in parts if p["name"] == ref["name"]]
    if not cand:
        raise ValueError(f"this CAD file has no part named {ref['name']!r}: open the model the study was made on")
    try:
        bb, vol = [float(x) for x in ref["bbox_mm"]], float(ref["vol_cm3"])
        return min(cand, key=lambda p: sum(abs(a - b) for a, b in zip(bb, p["bbox_mm"])) + abs(vol - p["vol_cm3"]))
    except (KeyError, TypeError, ValueError):
        return cand[0]


def _study_dirs(folder: Path, roots: list[Path]) -> list[Path]:
    return [folder / "studies"] + [r for r in roots if r.is_dir()]


def _cad_study_file(name: str, data: dict, app, folder: Path, roots: list[Path], path: Path, out: Path) -> dict:
    """A strength study as a file of its own (YAML: the setting, the parts by name, the faces by where they are) and back: a study
    is reused on another copy of the model, shared, or kept as a worked example."""
    import yaml

    from worldstudio import design_check as dc

    if name == "design_cad_study_files":
        found = []
        for r in _study_dirs(folder, roots):
            for dp, dn, fn in os.walk(r):
                dn[:] = [d for d in dn if not d.startswith(".") and d not in ("node_modules", "cache", "build", "__pycache__") and Path(dp, d).relative_to(r).parts.__len__() < 5]
                for f in fn:
                    if f.endswith(".study.yaml"):
                        fp = Path(dp, f)
                        try:
                            d = yaml.safe_load(fp.read_text(encoding="utf-8")) or {}
                        except Exception:
                            continue
                        if isinstance(d, dict) and d.get("format") == STUDY_FORMAT:
                            found.append({"file": str(fp.resolve()), "label": f[: -len(".study.yaml")], "title": str(d.get("title") or f), "model": d.get("model", ""),
                                          "part": (d.get("part") or {}).get("name", ""), "note": str(d.get("note") or "")[:700],
                                          "own": r == folder / "studies", "mtime": fp.stat().st_mtime})
        found.sort(key=lambda x: (not x["own"], -x["mtime"]))
        return {"files": found[:100], "model": path.name}
    parts_f = out / "parts.json"
    if not parts_f.is_file():
        raise ValueError("scan the CAD file first (open it in the list)")
    parts = json.loads(parts_f.read_text(encoding="utf-8"))["parts"]
    byid = {p["id"]: p for p in parts}
    if name == "design_cad_study_export":
        pid = int(data.get("id"))
        if pid not in byid:
            raise ValueError("the part is not in the file")
        handle(app, "design_cad_study_save", {"path": data.get("path"), "id": pid, "study": data.get("study")})
        st = json.loads((out / f"study_{pid}.json").read_text(encoding="utf-8"))
        st["members"] = [{"part": _part_ref(byid[int(m["id"])]), "material": m.get("material")} for m in st.get("members") or [] if int(m.get("id", -1)) in byid]
        st["pick_parts"] = {k: _part_ref(byid[int(i)]) for k, i in (st.get("pick_parts") or {}).items() if int(i) in byid}
        st.pop("field", None)
        if not (st.get("robot") or {}).get("applied"):
            st.pop("robot", None)  # (the hidden robot-loads setting names a file on this machine: not for a shared study)
        title = str(data.get("title") or f"{byid[pid]['name']} study").strip()[:80]
        doc = {"format": STUDY_FORMAT, "version": 1, "title": title, "note": str(data.get("note") or "")[:600], "model": path.name, "part": _part_ref(byid[pid]), "study": st}
        v = _view["v"]
        vw = {}
        if v is not None and v.info is not None and v.info.get("source") == str(path):  # the parts in the 3D view, and which are chosen
            vw["shown"] = [_part_ref(byid[i]) for i in v.shown if i in byid]
            vw["selected"] = [_part_ref(byid[i]) for i in v.selected if i in byid]
        from worldstudio import model_source as msrc

        mdl = msrc.load_model(out)
        if mdl is not None:  # the arm's pose the faces were picked at (radians; metres for a sliding joint)
            vw["pose"] = {k: round(float(x), 5) for k, x in mdl["pose"].items()}
        if vw:
            doc["view"] = vw
        slug = re.sub(r"[^\w\-.]+", "_", title).strip("_")[:60] or "study"
        d = folder / "studies"
        d.mkdir(parents=True, exist_ok=True)
        f = d / f"{slug}.study.yaml"
        text = "# A World Studio strength study: import it on the same model (Design tab, Import a study).\n" + yaml.safe_dump(doc, sort_keys=False, default_flow_style=None, allow_unicode=True, width=140)
        f.write_text(text, encoding="utf-8")
        return {"file": str(f.resolve()), "name": f.name, "text": text}
    # import
    if data.get("text"):
        text = str(data["text"])
    else:
        fp = Path(str(data.get("file") or "")).resolve()
        if not fp.name.endswith(".study.yaml") or not _within(fp, _study_dirs(folder, roots)) or not fp.is_file():
            raise PermissionError("a study file must be a .study.yaml of the workspace's design/studies folder or of the examples")
        text = fp.read_text(encoding="utf-8")
    if len(text) > 2_000_000:
        raise ValueError("the study file is too large")
    try:
        doc = yaml.safe_load(text)
    except yaml.YAMLError as e:
        raise ValueError(f"not a readable study file: {e}")
    if not isinstance(doc, dict) or doc.get("format") != STUDY_FORMAT or not isinstance(doc.get("study"), dict):
        raise ValueError("this is not a World Studio study file")
    if int(doc.get("version", 1)) > 1:
        raise ValueError("the study file is from a newer version of the studio")
    main = _find_part(parts, doc.get("part"))
    st = dict(doc["study"])
    warn = []
    if doc.get("model") and doc["model"] != path.name:
        warn.append(f"made on {doc['model']}, applied to {path.name}")
    members = []
    for m in st.get("members") or []:
        pm = _find_part(parts, m.get("part"))
        if m.get("material") not in dc.MATERIALS:
            raise ValueError(f"the study names a material this studio does not have: {m.get('material')}")
        members.append({"id": pm["id"], "material": m["material"]})
    st["members"] = members
    st["pick_parts"] = {str(k): _find_part(parts, r)["id"] for k, r in (st.get("pick_parts") or {}).items()}
    if st.get("material") not in dc.MATERIALS:
        raise ValueError(f"the study names a material this studio does not have: {st.get('material')}")
    st.setdefault("picks", {})
    if not data.get("replace") and (out / f"study_{main['id']}.json").is_file():
        return {"exists": True, "part": main["name"], "title": doc.get("title", "")}  # (nothing written: the page asks first)
    vw = doc.get("view") if isinstance(doc.get("view"), dict) else {}
    pose = vw.get("pose") if isinstance(vw.get("pose"), dict) else None
    if pose:  # the arm back at the pose of the study: the parts' places, and so the faces' places, are the ones in the file
        from worldstudio import model_source as msrc

        mdl = msrc.load_model(out)
        if mdl is not None:
            known = {j["name"] for j in mdl["robot"]["joints"]}
            msrc.repose(out, {k: float(x) for k, x in pose.items() if k in known})
            v = _view["v"]
            if v is not None and v.info is not None and v.info.get("source") == str(path):
                v.refresh(out)
            parts = json.loads(parts_f.read_text(encoding="utf-8"))["parts"]  # (their boxes moved with it)
    show = [_find_part(parts, r)["id"] for r in vw.get("shown") or []]
    chosen = [_find_part(parts, r)["id"] for r in vw.get("selected") or []]
    (out / f"study_{main['id']}.json").write_text(json.dumps(st), encoding="utf-8")
    for old in ("fea", "modal"):  # (the numbers of another setting must not stay beside this one)
        for ext in (".json", ".npz"):
            (out / f"{old}_{main['id']}{ext}").unlink(missing_ok=True)
    return {"id": main["id"], "part": main["name"], "title": doc.get("title", ""), "note": doc.get("note", ""), "members": [m["id"] for m in members], "warn": warn,
            "shown": show, "selected": chosen, "pose": pose}


def _cad_report(r: dict, study: dict, path: Path) -> str:
    """A study's setup and results as Markdown: what a reviewer needs to repeat or doubt it."""
    ok = r["sf_far"] >= float(study.get("target_sf", 1.5))
    L = [f"# Strength study: {r['name']}", "",
         f"- Model: `{path.name}`, part **{r['name']}** ({r['volume_cm3']:.1f} cm³, {r['mass_g']:.0f} g in {r['material']})",
         f"- Material: {r['material']}, yield {r['yield_mpa']:.0f} MPa (linear elastic)",
         f"- Failure criterion: {r.get('criterion_label', 'von Mises stress')} against {r['yield_mpa']:.0f} MPa (peak von Mises {r.get('peak_vm_mpa', r['peak_mpa']):.0f} MPa, peak max principal {r.get('peak_s1_mpa', 0):.0f} MPa)",
         f"- Mesh: {r['tets']} quadratic tetrahedra at {r['h_mm']} mm, {r['dofs']} unknowns, solver {r['solver']}, residual {r['residual']:.0e}",
         ]
    ms = r.get("mesh")
    if ms:
        L.append(f"- Mesh quality: worst element {ms['q_min']:.2f}, mean {ms['q_mean']:.2f} (1 = regular), {ms['q_bad']} below 0.1; edges {ms['edge_min_mm']:.2f} to {ms['edge_max_mm']:.2f} mm" + (f"; refined to {ms['refine_mm']:g} mm at the supports and loads" if ms.get("refine_mm") else ""))
    if r.get("ties") and len(r.get("members") or []) > 1:
        L += ["", "## Assembly (bonded contact)", "", "| part | material | yield MPa | mass g |", "|---|---|---|---|"]
        L += [f"| {x['name']} | {x['material']} | {x['yield_mpa']:.0f} | {x['mass_g']:.0f} |" for x in r["members"]]
        L += [""] + [f"- {t['slave']} tied to {t['master']}: {t['points']} points (gaps up to {t['max_gap_um']:.0f} µm)" for t in r["ties"]]
        L += ["- Bonded means no slip and no separation: the parts act as one where they touch. The safety factor uses each part's own yield."]
    cv = r.get("converge")
    if cv and cv.get("done"):
        L += ["", "## Mesh convergence", "", "| size mm | tetrahedra | stress away from loads MPa | peak MPa | largest displacement µm |", "|---|---|---|---|---|"]
        L += [f"| {x['h_mm']:g} | {x['tets']} | {x['far_max_mpa']:.1f} | {x['peak_mpa']:.1f} | {x['umax_um']:.2f} |" for x in cv["runs"] if "tets" in x]
        vd = cv.get("verdict", {})
        if vd.get("settled") is not None:
            L += ["", f"Last refinement changed the stress away from the loads by {vd['far_change_pct']:.1f} % and the displacement by {vd['u_change_pct']:.1f} %: " + ("**converged**." if vd["settled"] else "**not yet converged**: refine further.")
                  + (" The peak keeps growing with refinement: a singularity at a patch or an edge, not a result." if vd.get("peak_singular") else "")]
    L += ["", "## Constraints", ""]
    for k, s_ in enumerate(r.get("supports", [])):
        rx = r["reactions_n"][k] if k < len(r["reactions_n"]) else [0, 0, 0]
        L.append(f"- {s_.get('label') or 'Fixed support'}: fixed; reaction ({rx[0]:.2f}, {rx[1]:.2f}, {rx[2]:.2f}) N")
    L += ["", "## Loads", ""]
    for l_ in r.get("loads", []):
        F, M = l_.get("force") or [0, 0, 0], l_.get("moment") or [0, 0, 0]
        what = {"pressure": f"pressure {l_.get('pressure_mpa')} MPa (positive: into the part)", "torque": f"torque ({M[0]:.2f}, {M[1]:.2f}, {M[2]:.2f}) N·m"}.get(
            l_.get("type"), f"force ({F[0]:.2f}, {F[1]:.2f}, {F[2]:.2f}) N" + (f", moment ({M[0]:.2f}, {M[1]:.2f}, {M[2]:.2f}) N·m" if any(M) else ""))
        L.append(f"- {l_.get('label') or 'Load'} ({l_.get('type', 'force')}): {what}")
    L += ["", "## Results", "",
          f"| | |", "|---|---|",
          f"| Peak von Mises stress | {r['peak_mpa']:.1f} MPa |",
          f"| Stress away from the loads and supports | {r['far_max_mpa']:.1f} MPa |",
          f"| Safety factor, away from loads (yield/stress) | **{r['sf_far']:.2f}** {'✓' if ok else '✗ below the target ' + str(study.get('target_sf', 1.5))} |",
          f"| Safety factor at the peak | {r['sf_peak']:.2f} |",
          f"| Largest displacement | {r['umax_um']:.1f} µm |",
          f"| Load balance (reactions against loads) | error {r['balance_error']:.1e} |", "",
          "## Notes", "", r["note"], "",
          "A patch load or a support concentrates stress at its edge and the peak keeps rising as the mesh is refined: judge the part by the stress away from them, "
          "or load it the way the real joint does (bolt faces, a bearing's pressure). The study is linear: no contact, no bolt preload, no fatigue, no buckling."]
    return "\n".join(L) + "\n"


def _num(x, lo, hi, what) -> float:
    try:
        v = float(x)
    except (TypeError, ValueError):
        raise ValueError(f"{what}: a number") from None
    if not np.isfinite(v) or not lo <= v <= hi:
        raise ValueError(f"{what}: between {lo:g} and {hi:g}")
    return v


def _patch_points(v_m, f, s, faces, spacing_mm: float, cap: int = 150000) -> list:
    """Points (mm) spread over the triangles of the faces `faces` of a mesh part, no further apart than `spacing_mm`: the picked patch,
    which the solver finds again on the solid it makes from the same surface."""
    sel = np.isin(s, np.asarray(faces, np.int64))
    P = v_m[f[sel]].astype(float) * 1e3
    if not len(P):
        return []
    e = np.maximum.reduce([np.linalg.norm(P[:, 1] - P[:, 0], axis=1), np.linalg.norm(P[:, 2] - P[:, 1], axis=1), np.linalg.norm(P[:, 0] - P[:, 2], axis=1)])
    out = []
    n_total = 0
    div = np.maximum(1, np.ceil(e / spacing_mm).astype(int))
    while div.sum() ** 2 / 2 > cap and spacing_mm < 50:  # (a huge patch: coarser, within the cap)
        spacing_mm *= 1.5
        div = np.maximum(1, np.ceil(e / spacing_mm).astype(int))
    for d in np.unique(div):
        T = P[div == d]
        for i in range(d + 1):
            for j in range(d + 1 - i):
                a, b = i / d, j / d
                out.append(T[:, 0] * (1 - a - b) + T[:, 1] * a + T[:, 2] * b)
    return np.round(np.concatenate(out), 3).tolist()


def _cad_fea(app, data: dict, folder: Path, path: Path, out: Path) -> dict:
    """Start the strength check of one part: the faces picked in the 3D view, the material, the loads."""
    from worldstudio import design_check as dc

    v = _view["v"]
    pid = int(data.get("id"))
    if not (out / "parts.json").is_file():
        raise ValueError("scan the file first")
    info = json.loads((out / "parts.json").read_text(encoding="utf-8"))
    model_kind = info.get("kind")
    part = next((p for p in info["parts"] if p["id"] == pid), None)
    if part is None:
        raise ValueError("no such part")
    if v is None or v.info is None or v.pick_part != pid:
        raise ValueError("pick the faces of this part in the 3D view first (Show it, then Pick supports)")
    mname = str(data.get("material") or "")
    mat = dc.MATERIALS.get(mname)
    if mat is None:
        raise ValueError(f"material: one of {', '.join(dc.MATERIALS)}")
    # an assembly: the study's part first, then the parts bonded to it, each with its own material
    all_parts = info["parts"]  # (`info` is used again below for a picked face's geometry)
    asm_ids, asm_mats = [pid], [mname]
    for k, mb in enumerate(data.get("members") or []):
        mid = int(mb.get("id"))
        if mid == pid or mid in asm_ids:
            continue
        if mb.get("material") not in dc.MATERIALS:
            raise ValueError(f"assembly part {k + 1}: choose its material")
        if not any(p_["id"] == mid for p_ in all_parts):
            raise ValueError("an assembly part is not in the file")
        asm_ids.append(mid)
        asm_mats.append(str(mb["material"]))
    asm = len(asm_ids) > 1
    h = _num(data.get("h_mm", 2.0), 0.3, 20, "mesh size mm")
    sups = []
    for k, S in enumerate(data.get("supports") or []):
        faces = list(v.picks.get(str(S.get("key")), []))
        if not faces:
            raise ValueError(f"support {k + 1}: pick its faces in the 3D view")
        kpart = v.key_part.get(str(S.get("key")), pid)
        if kpart not in asm_ids:
            raise ValueError(f"support {k + 1}: its faces are on a part that is not in the assembly")
        typ = str(S.get("type") or "fixed")
        if typ not in ("fixed", "cylindrical", "frictionless", "displacement", "elastic"):
            raise ValueError(f"support {k + 1}: unknown type {typ}")
        sp = {"faces": faces, "label": str(S.get("label") or f"Support {k + 1}")[:60], "type": typ, "member": asm_ids.index(kpart), "part": kpart}
        if typ == "cylindrical":
            info = v.pickinfo.get(str(S.get("key"))) or {}
            if info.get("kind") != "cylinder" or not info.get("axis"):
                raise ValueError(f"support {k + 1}: a cylindrical support needs the faces of a bore or shaft (one cylinder): pick them again")
            sp.update(axis=[float(x) for x in info["axis"]], centre_m=[float(x) for x in info["axis_centre"]],
                      axial="fixed" if S.get("axial") == "fixed" else "free", tangential="fixed" if S.get("tangential") == "fixed" else "free")
        if typ == "displacement":
            dm = S.get("disp") or {}
            sp["disp_mm"] = {ax: (None if dm.get(ax) in (None, "", "free") else _num(dm[ax], -1e4, 1e4, "displacement")) for ax in "xyz"}
        if typ == "elastic":
            sp.update(k_normal=_num(S.get("k_normal", 0), 0, 1e9, "normal stiffness"), k_tangent=_num(S.get("k_tangent", 0), 0, 1e9, "tangential stiffness"))
        sups.append(sp)
    modal = int(_num(data.get("modal", 0) or 0, 0, 30, "number of modes"))
    if not sups and not modal:
        raise ValueError("add a fixed support and pick the faces that hold the part")
    loads = []
    for k, L in enumerate([] if modal else data.get("loads") or []):
        kind = str(L.get("type") or "force")
        if kind not in ("force", "point", "remote", "torque", "pressure"):
            raise ValueError(f"load {k + 1}: unknown type {kind}")
        faces = list(v.picks.get(str(L.get("key")), []))
        pt = v.points.get(f"pt{str(L.get('key'))[4:]}")
        if not faces:
            raise ValueError(f"load {k + 1}: pick " + ("the point on the part" if kind == "point" else "the faces that carry it"))
        F = [_num(x, -1e6, 1e6, "force N") for x in (L.get("force") or [0, 0, 0])]
        M = [_num(x, -1e5, 1e5, "moment N m") for x in (L.get("moment") or [0, 0, 0])]
        lpart = v.key_part.get(str(L.get("key")), pid)
        if lpart not in asm_ids:
            raise ValueError(f"load {k + 1}: its faces are on a part that is not in the assembly")
        g = {"faces": faces, "member": asm_ids.index(lpart), "part": lpart, "force": F, "moment": M, "type": kind, "label": str(L.get("label") or f"Load {k + 1}")[:60],
             "case": int(_num(L.get("case", 0) or 0, 0, 19, "load case"))}
        if kind == "pressure":
            g["pressure_mpa"] = _num(L.get("pressure") or 0, -1e4, 1e4, "pressure MPa")
            if not g["pressure_mpa"]:
                raise ValueError(f"load {k + 1}: give a pressure")
            g["force"], g["moment"] = [0, 0, 0], [0, 0, 0]
        elif kind == "torque":
            g["force"] = [0, 0, 0]
            if not any(M):
                raise ValueError(f"load {k + 1}: give a torque")
            if L.get("axis_point_mm"):
                g["axis_point_mm"] = [_num(x, -1e5, 1e5, "axis point mm") for x in L["axis_point_mm"]][:3]
        else:
            if not any(F):
                raise ValueError(f"load {k + 1}: give a force")
            if kind == "point":
                if pt is None:
                    raise ValueError(f"load {k + 1}: click the point on the part")
                g["point_mm"] = [x * 1e3 for x in pt["p"]]
                g["radius_mm"] = _num(L.get("radius_mm", 3 * h), 0.2, 200, "patch radius mm")
                g["moment"] = [0, 0, 0]
            elif kind == "remote":
                at = [x * 1e3 for x in pt["p"]] if (pt is not None and not L.get("at_fixed")) else L.get("at_mm")
                if not at or len(at) != 3:
                    raise ValueError(f"load {k + 1}: give the point where the force acts (click it, or type x y z)")
                g["at_mm"] = [_num(x, -1e5, 1e5, "position mm") for x in at]
        loads.append(g)
    grav = data.get("gravity") or {}
    if modal:
        grav = {}
    if not loads and not grav.get("on") and not modal:
        raise ValueError("add a load, or switch on the part's own weight")
    refine = _num(data.get("refine_mm", 0) or 0, 0, 20, "refined size mm")
    criterion = str(data.get("criterion") or "vm")
    if criterion not in ("vm", "principal", "tresca"):
        raise ValueError("failure criterion: von Mises, max principal or Tresca")
    if refine and refine >= h:
        raise ValueError("the size at the supports and loads must be smaller than the mesh size")
    spec = {"file": str(path), "tag": part["tag"], "name": part["name"], "h_mm": h, "max_tets": 400000, "refine_mm": refine, "criterion": criterion,
            "material": {"name": mname, "E": mat["E"], "nu": mat["nu"], "rho": mat["rho"], "yield": mat["yield_"]},
            "supports": sups, "loads": loads}
    if modal:
        spec["modal"] = modal
    cases = [str(c)[:40] for c in (data.get("cases") or [])][:20]
    if cases and not modal:  # load cases, and the combinations (factors per case) to check
        spec["cases"] = cases
        if any(g["case"] >= len(cases) for g in loads):
            raise ValueError("a load belongs to a case that does not exist")
        spec["combos"] = [{"name": str(c.get("name") or f"Combination {k + 1}")[:60],
                           "factors": [_num(x, -1000, 1000, "factor") for x in (c.get("factors") or [])][: len(cases)]}
                          for k, c in enumerate(data.get("combos") or [])][:30]
    lim = data.get("limit")
    if lim and not modal and cases:  # how much of a case the part takes: the load factor at which the safety factor falls to the target
        ci = int(_num(lim.get("case", 0), 0, len(cases) - 1, "limit: the case"))
        spec["limit"] = {"case": ci, "target_sf": _num(lim.get("target_sf", data.get("target_sf", 1.5)), 1.0, 100, "target safety factor"),
                         "base": [_num(x, -1000, 1000, "factor") for x in (lim.get("base") or [])][: len(cases)]}
    if grav.get("on"):  # own weight, or an acceleration of it: the vector the part is pulled along, in m/s2
        gdir = {"+x": (1, 0, 0), "-x": (-1, 0, 0), "+y": (0, 1, 0), "-y": (0, -1, 0), "+z": (0, 0, 1), "-z": (0, 0, -1)}.get(str(grav.get("dir") or "-z"))
        if gdir is None and not grav.get("vec"):
            raise ValueError("gravity direction: ±x, ±y or ±z")
        gcase = int(_num(grav.get("case", 0) or 0, 0, 19, "load case"))
        spec["gravity"] = {"case": gcase, "accel": [c * 9.81 * _num(grav.get("factor", 1), 0.01, 100, "acceleration in g") for c in (gdir or (0, 0, 0))]}
        if grav.get("vec"):  # a link's body acceleration from the robot (g - a of its centre of mass), m/s2
            spec["gravity"] = {"case": gcase, "accel": [_num(x, -1e4, 1e4, "acceleration m/s2") for x in grav["vec"]][:3]}
    if "faces" in part:  # an OpenCASCADE scan: the part and its faces are found again in gmsh by box, volume and face centres
        arr = np.load(out / "meshes.npz")
        spec["match"] = {"bbox_mm": part["bbox_mm"], "vol_cm3": part["vol_cm3"]}
        for g in sups + loads:
            gp = int(g.get("part", pid))
            cs, ar = arr[f"c{gp}"], arr[f"a{gp}"]
            g["centres"] = [[*map(float, cs[f]), float(ar[f])] for f in g["faces"]]
        spec.pop("tag")
        if asm:
            spec["tie_tol_mm"] = _num(data.get("tie_tol_mm", 0) or 0, 0, 20, "contact tolerance mm")
            spec["members"] = []
            for mid, mn in zip(asm_ids, asm_mats):
                pr = next(p_ for p_ in all_parts if p_["id"] == mid)
                mt = dc.MATERIALS[mn]
                spec["members"].append({"id": mid, "name": pr["name"], "match": {"bbox_mm": pr["bbox_mm"], "vol_cm3": pr["vol_cm3"]},
                                        "material": {"name": mn, "E": mt["E"], "nu": mt["nu"], "rho": mt["rho"], "yield": mt["yield_"]}})
    elif model_kind in ("stl_dir", "urdf"):  # a mesh model: each member a surface mesh, the picked patches found again by where they are
        arr = np.load(out / "meshes.npz")
        spacing = max(0.4, h / 4.0)
        for g in sups + loads:
            gp = int(g.get("part", pid))
            g["patch"] = _patch_points(arr[f"v{gp}"], arr[f"f{gp}"], arr[f"s{gp}"], g["faces"], spacing)
            g["patch_tol_mm"] = round(0.75 * spacing, 3)
        for k_ in ("file", "tag"):
            spec.pop(k_, None)
        spec["tie_tol_mm"] = _num(data.get("tie_tol_mm", 0) or 0, 0, 20, "contact tolerance mm")
        spec["members"] = []
        for mid, mn in zip(asm_ids, asm_mats):
            pr = next(p_ for p_ in all_parts if p_["id"] == mid)
            mt = dc.MATERIALS[mn]
            spec["members"].append({"id": mid, "name": pr["name"], "surface": {"npz": str(out / "meshes.npz"), "pid": mid},
                                    "material": {"name": mn, "E": mt["E"], "nu": mt["nu"], "rho": mt["rho"], "yield": mt["yield_"]}})
    if data.get("converge"):  # the same study at several sizes, coarse to fine (each within the element limit of a study)
        spec["converge"] = [round(h * x, 3) for x in (2.0, 1.4, 1.0, 0.7)]
        spec["converge_max_tets"] = 80000
        spec["max_tets"] = 80000
    pre = "modal" if modal else "fea"  # (the natural frequencies keep their own files: the stress result stays)
    sf, rf = out / f"{pre}_{pid}.spec.json", out / f"{pre}_{pid}.json"
    sf.write_text(json.dumps(spec), encoding="utf-8")
    for old in (rf, rf.with_suffix(".npz")):
        if old.is_file():
            old.unlink()
    with _lock:
        if _scan["state"] in ("running", "cancelling"):
            raise RuntimeError(f"a job is running already ({Path(_scan['path']).name})")
        cmd = [sys.executable, "-u", "-m", "worldstudio.fea_part", str(sf), str(rf)]
        proc = subprocess.Popen(cmd, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True, encoding="utf-8",
                                errors="replace", env=_job_env(), cwd=str(folder.parent), preexec_fn=_memory_cap if os.name == "posix" else None,
                                    start_new_session=os.name == "posix")
        _scan.update(state="running", path=str(path), log=deque(maxlen=20), t0=time.time(), t1=0.0, proc=proc, kind="fea")
    threading.Thread(target=_watch_scan, args=(proc,), daemon=True).start()
    return {"scan": _scan_status()}


def _status() -> dict:
    with _lock:
        end = _job["t1"] or time.time()
        return {"state": _job["state"], "name": _job["name"], "log": list(_job["log"]),
                "elapsed": (end - _job["t0"]) if _job["t0"] else 0.0, "rc": _job["rc"]}


def _watch(proc, name: str, json_path: Path) -> None:
    for line in proc.stdout:
        if "Warning" in line or line.startswith("  "):  # library warnings and the source line they quote
            continue
        with _lock:
            _job["log"].append(line.rstrip()[:300])
    rc = proc.wait()
    with _lock:
        cancelled = _job["state"] == "cancelling"
        _job["rc"] = rc
        _job["t1"] = time.time()
        # exit 1: the report holds a FAIL verdict, which is an answer; more is a crash
        ok = rc in (0, 1) and json_path.is_file() and json_path.stat().st_mtime >= _job["t0"]
        _job["state"] = "cancelled" if cancelled else "done" if ok else "failed"


def handle(app, name: str, data: dict) -> dict:
    from worldstudio import design_check as dc

    folder = _spec_dir(app)
    roots = _roots(folder.parent)
    if name == "design_list":
        specs = []
        for f in sorted(folder.glob("*.design.yaml")) if folder.is_dir() else []:
            n = f.name[: -len(".design.yaml")]
            rep = folder / "reports" / f"{n}.json"
            specs.append({"name": n, "mtime": f.stat().st_mtime, "report": rep.is_file(),
                          "report_mtime": rep.stat().st_mtime if rep.is_file() else None})
        mats = {k: {"E": v["E"], "nu": v["nu"], "rho": v["rho"], "yield": v["yield_"], "note": v.get("note", "")} for k, v in dc.MATERIALS.items()}
        return {"dir": str(folder), "urdfs": _urdfs(roots), "specs": specs, "materials": mats, "job": _status(),
                "solvers": _solvers()}
    if name == "design_status":
        return {"job": _status()}
    if name == "design_inspect":
        p = Path(str(data.get("urdf") or ""))
        if not p.is_file() or not _within(p, roots):
            raise PermissionError("the model must be a URDF inside the workspace")
        return inspect_urdf(p)
    if name == "design_cancel":
        with _lock:
            proc = _job["proc"]
            if _job["state"] == "running" and proc is not None:
                _job["state"] = "cancelling"
                proc.terminate()  # a process this module started
        return {"job": _status()}
    if name.startswith(("design_cad_", "design_robot_")):
        return _cad(app, name, data, folder)
    n = _safe(data.get("name"))
    f = folder / f"{n}.design.yaml"
    rep_json, rep_md = folder / "reports" / f"{n}.json", folder / "reports" / f"{n}.md"
    if name == "design_get":
        import yaml

        if not f.is_file():
            raise ValueError(f"no design check {n}")
        rep = None
        if rep_json.is_file():
            try:
                rep = {"data": _finite(json.loads(rep_json.read_text(encoding="utf-8"))), "mtime": rep_json.stat().st_mtime,
                       "stale": rep_json.stat().st_mtime < f.stat().st_mtime}
            except ValueError:
                rep = None
        spec = yaml.safe_load(f.read_text(encoding="utf-8"))
        u = Path(str(spec.get("urdf") or ""))
        return {"name": n, "spec": spec, "urdf_abs": str((u if u.is_absolute() else folder / u).resolve()), "report": rep,
                "markdown": rep_md.read_text(encoding="utf-8") if rep_md.is_file() else None}
    if name == "design_save":
        import yaml

        mats = {k: {"E": v["E"], "nu": v["nu"], "rho": v["rho"], "yield": v["yield_"], "note": v.get("note", "")} for k, v in dc.MATERIALS.items()}
        spec = clean_spec(data.get("spec"), folder, roots, mats)
        folder.mkdir(parents=True, exist_ok=True)
        f.write_text("# a design check of the studio's Design tab; run: python -m worldstudio design-check " + f.name + "\n" +
                     yaml.safe_dump(spec, sort_keys=False, default_flow_style=None), encoding="utf-8")
        return {"name": n, "spec": spec}
    if name == "design_delete":
        for p in (f, rep_json, rep_md):
            if p.is_file():
                p.unlink()
        return {}
    if name == "design_run":
        if not f.is_file():
            raise ValueError(f"save the settings first: no design check {n}")
        with _lock:
            if _job["state"] in ("running", "cancelling"):
                raise RuntimeError(f"a design check is running already ({_job['name']}): wait or cancel it")
            rep_json.parent.mkdir(parents=True, exist_ok=True)
            cmd = [sys.executable, "-u", "-m", "worldstudio", "design-check", str(f), "--json", str(rep_json),
                   "--out", str(rep_md), "--samples", str(int(_numw(data.get("samples"), "samples", 100, 20000, 1500)))]
            if not data.get("fem", True):
                cmd.append("--no-fem")
            proc = subprocess.Popen(cmd, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True, encoding="utf-8",
                                    errors="replace", env=_job_env(), cwd=str(folder), preexec_fn=_memory_cap if os.name == "posix" else None)
            _job.update(state="running", name=n, log=deque(maxlen=MAX_LOG), t0=time.time(), t1=0.0, proc=proc, rc=None)
        threading.Thread(target=_watch, args=(proc, n, rep_json), daemon=True).start()
        return {"job": _status()}
    raise ValueError(f"unknown design action {name}")


def _solvers() -> dict:
    """Which linear solvers this machine can use (the FEM takes the first that works): installed, not tried."""
    import importlib.util as u

    return {"cudss": bool(u.find_spec("nvmath")) and bool(u.find_spec("torch")), "pardiso": bool(u.find_spec("pypardiso")),
            "pyamg": bool(u.find_spec("pyamg"))}
