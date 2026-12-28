"""The studio's BOM check (Design tab): an assembly STEP against its bill of materials (bom_check.py) run in a process of its own,
its exploded page (bom_report.py) shown in the tab and served at /bom/RUN/explode.html.

Actions (app.py routes every `bom_*` here):
    bom_list                         -> {steps, rules, runs, job, dir}     the STEP files of the CAD folders, the rules files, the runs kept
    bom_candidates {step}            -> {boms, rules, parts_dir}            the BOMs (Markdown or CSV with a quantity column) and rules
                                                                              files near a STEP, its folder for the part files
    bom_run {step, bom, rules?, parts_dir?}  one run at a time: the report, its JSON and the page into the workspace's design/bom/RUN/
    bom_status / bom_cancel
    bom_delete {run}

The files a page may name: the STEP and BOM under the CAD folders (design_web: the workspace, its cad/ folder, the examples,
WORLDSTUDIO_CAD); a rules file there or in the repository's docs/.
"""

from __future__ import annotations

import json
import os
import re
import subprocess
import sys
import threading
import time
from collections import deque
from pathlib import Path

DOCS = Path(__file__).resolve().parents[3] / "docs"
_job: dict = {"state": "idle", "run": "", "log": deque(maxlen=30), "t0": 0.0, "t1": 0.0, "proc": None, "rc": None}
_lock = threading.Lock()
QTY_HEADER = re.compile(r"\|\s*(qty|quantity|count)\s*\|", re.I)


def _dirs(app):
    from worldstudio import design_web as dw

    folder = dw._spec_dir(app)                     # the workspace's design/ folder
    return folder / "bom", dw._cad_roots(folder.parent, app), dw


def runs_dir(app) -> Path:
    return _dirs(app)[0]


def _run_name(step: Path) -> str:
    return re.sub(r"[^\w\-.]", "_", step.stem)[:60] or "assembly"


def _looks_like_bom(p: Path) -> bool:
    try:
        head = p.read_text(errors="replace")[:400_000]
    except OSError:
        return False
    if p.suffix.lower() == ".csv":
        first = head.splitlines()[0].lower() if head else ""
        return any(w in first for w in ("qty", "quantity", "count"))
    return bool(QTY_HEADER.search(head))


def _near(step: Path, roots: list[Path], pattern: str, depth: int = 2) -> list[Path]:
    """Files matching the pattern in the STEP's folder and up to `depth` folders above it (inside the roots), and one level below."""
    from worldstudio.design_web import _within

    out, d = [], step.parent
    for _ in range(depth + 1):
        if not _within(d, roots):
            break
        out += sorted(d.glob(pattern)) + sorted(d.glob(f"*/{pattern}"))
        d = d.parent
    seen, uniq = set(), []
    for p in out:
        if p.resolve() not in seen and p.is_file():
            seen.add(p.resolve()); uniq.append(p.resolve())
    return uniq[:60]


def _rules_files(roots: list[Path], extra: list[Path]) -> list[Path]:
    found = list(extra)
    for r in [DOCS, *roots]:
        if r.is_dir():
            found += sorted(r.glob("*.rules.yaml")) + sorted(r.glob("*/*.rules.yaml"))
    seen, out = set(), []
    for p in found:
        if p.resolve() not in seen:
            seen.add(p.resolve()); out.append(p.resolve())
    return out[:80]


def _env(dw) -> dict:
    """The run's environment: the studio's own, its PYTHONPATH made absolute and led by the folder this package is in (the run starts in
    the workspace, where a relative path would not find worldstudio)."""
    env = dw._job_env()
    here = str(Path(__file__).resolve().parents[1])
    paths = [here] + [str(Path(x).resolve()) for x in env.get("PYTHONPATH", "").split(os.pathsep) if x]
    env["PYTHONPATH"] = os.pathsep.join(dict.fromkeys(paths))
    return env


def _step_files(roots: list[Path], per_root: int = 400) -> list[dict]:
    """The STEP files of each CAD root (its own count each: a big examples folder does not hide an added CAD folder), 6 folders deep."""
    out, seen = [], set()
    for r in roots:
        if not r.is_dir():
            continue
        n = 0
        for dp, dn, fn in os.walk(r):
            dn[:] = [d for d in dn if not d.startswith(".") and d not in ("node_modules", "cache", "build", "__pycache__", "bom")
                     and len(Path(dp, d).relative_to(r).parts) < 6]
            for f in fn:
                q = Path(dp, f)
                if q.suffix.lower() in (".step", ".stp") and q.resolve() not in seen:
                    seen.add(q.resolve()); n += 1
                    out.append({"path": str(q.resolve()), "label": q.relative_to(r).as_posix(), "root": r.name,
                                "mb": round(q.stat().st_size / 1e6, 1), "kind": "file"})
            if n >= per_root:
                break
    return out


def _status() -> dict:
    with _lock:
        end = _job["t1"] or time.time()
        return {"state": _job["state"], "run": _job["run"], "log": list(_job["log"]), "rc": _job["rc"],
                "elapsed": (end - _job["t0"]) if _job["t0"] else 0.0}


def _runs(folder: Path) -> list[dict]:
    out = []
    for d in sorted(folder.glob("*/meta.json")) if folder.is_dir() else []:
        try:
            m = json.loads(d.read_text())
        except ValueError:
            continue
        rep = d.parent / "report.json"
        if rep.is_file():
            try:
                m["summary"] = json.loads(rep.read_text()).get("summary")
            except ValueError:
                pass
        m["run"] = d.parent.name
        m["page"] = (d.parent / "explode.html").is_file()
        m["mtime"] = d.stat().st_mtime
        out.append(m)
    return sorted(out, key=lambda m: -m["mtime"])


def _watch(proc, out: Path) -> None:
    for line in proc.stdout:
        with _lock:
            _job["log"].append(line.rstrip()[:240])
    rc = proc.wait()
    with _lock:
        cancelled = _job["state"] == "cancelling"
        _job["rc"], _job["t1"] = rc, time.time()
        ok = rc in (0, 1) and (out / "explode.html").is_file() and (out / "explode.html").stat().st_mtime >= _job["t0"]
        _job["state"] = "cancelled" if cancelled else "done" if ok else "failed"   # exit 1: differences found, an answer


def handle(app, name: str, data: dict) -> dict:
    folder, roots, dw = _dirs(app)
    if name == "bom_status":
        return {"job": _status()}
    if name in ("bom_folders", "bom_folder_add", "bom_folder_remove", "bom_dirs"):
        return _folders(folder.parent.parent, name, data, dw)   # (folder: the workspace's design/bom/)
    if name == "bom_list":
        steps = _step_files(roots)
        steps.sort(key=lambda f: -float(f.get("mb") or 0))   # the assemblies (the big files) first, single parts after
        return {"steps": steps, "runs": _runs(folder), "job": _status(), "dir": str(folder),
                "rules": [str(p) for p in _rules_files(roots, [])]}
    if name == "bom_candidates":
        step = dw._cad_file({"path": data.get("step")}, roots)
        boms = [p for p in _near(step, roots, "*.md") + _near(step, roots, "*.csv") if _looks_like_bom(p)]
        rules = _near(step, roots, "*.rules.yaml") + _rules_files(roots, [])
        last = folder / _run_name(step) / "meta.json"
        prev = json.loads(last.read_text()) if last.is_file() else {}
        return {"boms": [str(p) for p in boms], "rules": [str(p) for p in dict.fromkeys(rules)], "parts_dir": str(step.parent),
                "previous": prev}
    if name == "bom_cancel":
        with _lock:
            proc = _job["proc"]
            if _job["state"] == "running" and proc is not None:
                _job["state"] = "cancelling"
                try:
                    if os.name == "posix":
                        import signal
                        os.killpg(proc.pid, signal.SIGTERM)   # its own process group: the run and nothing else
                    else:
                        proc.terminate()
                except ProcessLookupError:
                    pass
        return {"job": _status()}
    if name == "bom_delete":
        run = re.sub(r"[^\w\-.]", "_", str(data.get("run") or ""))
        d = folder / run
        if not run or not (d / "meta.json").is_file():
            raise ValueError(f"no BOM check {run}")
        for f in d.iterdir():
            if f.is_file() and f.name in ("meta.json", "report.md", "report.json", "explode.html", "joints.json", "model.json", "model.zip"):
                f.unlink()
        if (d / "model").is_dir() and (d / "model" / "meshes").exists() or (d / "model").is_dir():
            import shutil

            shutil.rmtree(d / "model")
        if not any(d.iterdir()):
            d.rmdir()
        return {"runs": _runs(folder)}
    if name == "bom_run":
        step = dw._cad_file({"path": data.get("step")}, roots)
        if step.suffix.lower() not in (".step", ".stp"):
            raise ValueError("choose an assembly STEP file")
        bom = Path(str(data.get("bom") or ""))
        if not bom.is_file() or bom.suffix.lower() not in (".md", ".csv", ".markdown", ".txt") or not dw._within(bom, roots):
            raise PermissionError("the BOM must be a Markdown or CSV file under the CAD folders (the workspace, its cad/, the examples, WORLDSTUDIO_CAD)")
        rules = Path(str(data.get("rules") or "")) if data.get("rules") else None
        if rules is not None and (not rules.is_file() or not rules.name.endswith((".yaml", ".yml")) or not dw._within(rules, roots + [DOCS])):
            raise PermissionError("the rules file must be a YAML file under the CAD folders or the repository's docs/")
        parts_dir = Path(str(data.get("parts_dir") or step.parent))
        if not parts_dir.is_dir() or not dw._within(parts_dir, roots):
            parts_dir = step.parent
        run = _run_name(step)
        out = folder / run
        with _lock:
            if _job["state"] in ("running", "cancelling"):
                raise RuntimeError(f"a BOM check is running already ({_job['run']}): wait or cancel it")
            out.mkdir(parents=True, exist_ok=True)
            meta = {"step": str(step), "bom": str(bom.resolve()), "rules": str(rules.resolve()) if rules else None,
                    "parts_dir": str(parts_dir.resolve()), "started": time.time()}
            (out / "meta.json").write_text(json.dumps(meta, indent=1))
            cmd = [sys.executable, "-u", "-m", "worldstudio", "bom-check", str(step), str(bom), "--parts-dir", str(parts_dir),
                   "--title", step.stem, "--out", str(out / "report.md"), "--json", str(out / "report.json"), "--html", str(out / "explode.html")]
            if rules:
                cmd += ["--rules", str(rules)]
            proc = subprocess.Popen(cmd, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True, encoding="utf-8", errors="replace",
                                    env=_env(dw), cwd=str(folder.parent), preexec_fn=dw._memory_cap if os.name == "posix" else None,
                                    start_new_session=os.name == "posix")
            _job.update(state="running", run=run, log=deque(maxlen=30), t0=time.time(), t1=0.0, proc=proc, rc=None)
        threading.Thread(target=_watch, args=(proc, out), daemon=True).start()
        return {"job": _status()}
    if name == "bom_mjob":   # the axis finder's or the model build's progress and answer
        with _lock:
            return {"mjob": dict(_mjob)}
    if name in ("bom_joints_get", "bom_joints_save", "bom_axes", "bom_collide", "bom_sweep", "bom_bodies", "bom_find_axis", "bom_urdf", "bom_simulate", "bom_model"):
        return _motion(folder, name, data)
    raise ValueError(f"no action {name}")


def _num3(v, what: str) -> list[float]:
    try:
        x = [float(t) for t in v]
    except (TypeError, ValueError):
        x = []
    if len(x) != 3 or not all(abs(t) < 1e7 for t in x):
        raise ValueError(f"{what}: three numbers")
    return x


def _folders(workspace: Path, name: str, data: dict, dw) -> dict:
    """The CAD folders added in the page (design_web.cad_folders), and a folder's sub-folders to pick from."""
    env = [d for d in os.environ.get("WORLDSTUDIO_CAD", "").split(os.pathsep) if d.strip()]
    added = dw.cad_folders(workspace)
    if name == "bom_folder_add":
        p = str(dw.check_cad_folder(data.get("path")))
        added = dw.save_cad_folders(workspace, added + [p])
    elif name == "bom_folder_remove":
        added = dw.save_cad_folders(workspace, [x for x in added if x != str(data.get("path"))])
    elif name == "bom_dirs":   # a folder's sub-folders (the page's suggestions and its folder browser), its STEP files
        raw = str(data.get("path") or "").strip() or str(Path.home())
        p = Path(raw).expanduser()
        base, stem = (p, "") if raw.endswith("/") or p.is_dir() else (p.parent, p.name)   # a folder: its sub-folders; else its parent's
        system = lambda q: any(str(q) == d or str(q).startswith(d + "/") for d in dw.SYSTEM_DIRS)  # noqa: E731
        try:
            base = base.resolve()
            subs = [] if system(base) else sorted(
                (x for x in base.iterdir() if x.is_dir() and not x.name.startswith(".") and not system(x)
                 and x.name.lower().startswith(stem.lower())), key=lambda x: x.name.lower())[:200]
        except OSError:
            subs = []
        steps, names = 0, []
        try:   # the STEP files in the folder (two levels down): is it the right one?
            if p.is_dir() and not system(p.resolve()):
                for f in (f for pat in ("*.step", "*.stp", "*/*.step", "*/*.stp", "*/*/*.step", "*/*/*.stp") for f in p.glob(pat)):
                    steps += 1
                    if len(names) < 8:
                        names.append(f.relative_to(p).as_posix())
                    if steps >= 500:
                        break
        except OSError:
            pass
        return {"dirs": [str(x) for x in subs], "steps_here": steps, "step_names": names, "is_dir": p.is_dir(),
                "path": str(base), "parent": str(base.parent) if base != base.parent else None, "home": str(Path.home()),
                "system": system(base)}
    return {"folders": [{"path": x, "exists": Path(x).is_dir()} for x in added], "env": env}


def _clean_joints(raw) -> list[dict]:
    """The page's joints, checked: names, types, numbers (a page may send anything)."""
    out, names = [], set()
    for j in (raw or [])[:64]:
        n = re.sub(r"[^\w\-. ]", "_", str(j.get("name") or "")).strip()[:40]
        if not n or n in names:
            raise ValueError(f"a joint needs a name of its own ({n or 'none'})")
        names.add(n)
        num3 = lambda v, what: _num3(v, f"{n}: {what}")  # noqa: E731
        d = num3(j.get("dir"), "its axis direction")
        if sum(x * x for x in d) < 1e-12:
            raise ValueError(f"{n}: its axis direction is zero")
        lim = lambda v: None if v in (None, "") else float(v)  # noqa: E731
        m = j.get("mimic") or None
        lim2 = lambda v, lo, hi: None if v in (None, "") else min(max(float(v), lo), hi)  # noqa: E731
        out.append({"name": n, "type": "prismatic" if j.get("type") == "prismatic" else "revolute", "parent": str(j.get("parent") or "")[:40],
                    "subs": [str(x)[:80] for x in (j.get("subs") or [])][:40], "parts": [int(x) for x in (j.get("parts") or [])][:2000],
                    "point": num3(j.get("point"), "its axis point"), "dir": d, "lo": lim(j.get("lo")), "hi": lim(j.get("hi")),
                    "effort": lim2(j.get("effort"), 0.0, 1e5), "velocity": lim2(j.get("velocity"), 0.0, 1e3),
                    "mimic": {"joint": str(m.get("joint"))[:40], "ratio": float(m.get("ratio", 1.0)), "offset": float(m.get("offset", 0.0))}
                    if isinstance(m, dict) and m.get("joint") else None})
    for j in out:
        if j["parent"] and j["parent"] not in names:
            raise ValueError(f"{j['name']}: its parent {j['parent']} is not a joint")
    return out


def _run_dir(folder: Path, data: dict) -> tuple[str, Path, dict]:
    run = re.sub(r"[^\w\-.]", "_", str(data.get("run") or ""))
    d = folder / run
    if not run or not (d / "meta.json").is_file():
        raise ValueError(f"no BOM check {run or '(none)'}")
    return run, d, json.loads((d / "meta.json").read_text())


def _motion(folder: Path, name: str, data: dict) -> dict:
    from worldstudio import bom_motion as bm
    from worldstudio.bom_check import load_parts

    run, d, meta = _run_dir(folder, data)
    jf = d / "joints.json"
    sf = d / "model.json"
    if name == "bom_joints_get":
        return {"joints": json.loads(jf.read_text()) if jf.is_file() else [],
                "model": json.loads(sf.read_text()) if sf.is_file() else None, "model_zip": (d / "model.zip").is_file()}
    if name == "bom_model":   # the model built for this run: its URDF (for the Parts tab, the simulation), its joints
        urdfs = sorted((d / "model").glob("*.urdf")) if (d / "model").is_dir() else []
        return {"urdf": str(urdfs[0]) if urdfs else None, "built": urdfs[0].stat().st_mtime if urdfs else None,
                "joints_saved": jf.stat().st_mtime if jf.is_file() else None}
    if name == "bom_simulate":
        urdfs = sorted((d / "model").glob("*.urdf")) if (d / "model").is_dir() else []
        if not urdfs:
            raise ValueError("simulate: build the URDF first (Joints tab: Build URDF)")
        return _start_sim(run, urdfs[0], data)
    joints = _clean_joints(data.get("joints"))
    if name == "bom_joints_save":
        jf.write_text(json.dumps(joints, indent=1))
        return {"joints": joints}
    parts, meshes = load_parts(Path(meta["step"]))   # (the scan, kept since the check made it)
    if name == "bom_axes":
        import numpy as np

        pid = int(data.get("part"))
        z = np.load(meshes)
        if f"v{pid}" not in z:
            raise ValueError("no mesh for that part")
        return {"part": pid, "axes": bm.cylinder_axes(z[f"v{pid}"].astype(float) * 1e3, z[f"f{pid}"], z[f"s{pid}"])}
    if name in ("bom_find_axis", "bom_urdf"):
        return _start_mjob(name, run, d, meta, parts, meshes, joints, data)
    model = bm.model_for(f"{run}:{meta['step']}", parts, meshes, log=lambda s: print(f"[bom] {s}", flush=True))
    if name == "bom_bodies":   # which body each part moves with (the page draws with it): {part id: joint}, the base left out
        return {"bodies": {pid: b for pid, b in bm.part_bodies(parts, joints, model.touching).items() if b}}
    values = {str(k): float(v) for k, v in (data.get("values") or {}).items()}
    if name == "bom_collide":
        return model.check(joints, values, clearance=max(0.0, min(float(data.get("clearance", 0.5)), 20.0)))
    j = next((x for x in joints if x["name"] == data.get("joint")), None)
    if j is None:
        raise ValueError("sweep: choose a joint")
    lo = float(data.get("lo", j["lo"] if j["lo"] is not None else (-180 if j["type"] == "revolute" else -50)))
    hi = float(data.get("hi", j["hi"] if j["hi"] is not None else (180 if j["type"] == "revolute" else 50)))
    return model.sweep(joints, values, j["name"], lo, hi, int(data.get("steps", 72)))


_mjob: dict = {"state": "idle", "kind": "", "run": "", "result": None, "error": None, "t0": 0.0, "t1": 0.0}


def _start_mjob(name: str, run: str, d: Path, meta: dict, parts, meshes, joints: list[dict], data: dict) -> dict:
    """The axis finder (seconds) or the model build (up to a minute) in a thread: the page polls bom_mjob."""
    from worldstudio import bom_motion as bm

    if name == "bom_find_axis":
        raw = dict(data.get("edit") or {})
        raw.setdefault("point", [0, 0, 0]); raw.setdefault("dir", [0, 0, 1])
        known = {j["name"] for j in joints}
        if raw.get("parent") and raw["parent"] not in known:
            raw["parent"] = ""
        old = str(raw.get("_old") or raw.get("name") or "new")
        others = [j for j in joints if j["name"] not in (old, raw.get("name"))]
        edit = _clean_joints(others + [{**raw, "name": raw.get("name") or "new"}])[-1]   # (checked with the others: its parent is one)
        edit["_old"] = old
        if not edit["subs"] and not edit["parts"]:
            raise ValueError("find axis: first say what the joint moves (sub-assemblies, parts)")
    else:
        st = data.get("settings") or {}
        settings = {"collision": st.get("collision") if st.get("collision") in ("parts", "hull", "decompose") else "decompose",
                    "densities": {k: float(v) for k, v in (st.get("densities") or {}).items() if k in ("printed", "metal", "bought") and v},
                    "part_masses": {str(k)[:120]: float(v) for k, v in (st.get("part_masses") or {}).items() if v not in (None, "")}}
        if not joints:
            raise ValueError("build a model: set the joints first")

    def work():
        import numpy as np

        try:
            model = bm.model_for(f"{run}:{meta['step']}", parts, meshes, log=lambda s: print(f"[bom] {s}", flush=True))
            if name == "bom_find_axis":
                res = {"axes": bm.find_axes(model, np.load(meshes), joints, edit), "joint": edit["name"]}
            else:
                from worldstudio.bom_urdf import build_model

                rp = d / "report.json"
                lines = json.loads(rp.read_text()).get("lines", []) if rp.is_file() else []
                (d / "model.json").write_text(json.dumps(settings, indent=1))
                r = build_model(parts, meshes, joints, model.touching, d / "model", lines, settings, name=run)
                res = {k: v for k, v in r.items() if k not in ("urdf", "zip")} | {"urdf_name": Path(r["urdf"]).name}
            with _lock:
                _mjob.update(state="done", result=res, t1=time.time())
        except Exception as e:  # noqa: BLE001  (said in the page)
            with _lock:
                _mjob.update(state="failed", error=f"{type(e).__name__}: {e}", t1=time.time())

    with _lock:
        if _mjob["state"] == "running":
            raise RuntimeError(f"busy: {_mjob['kind']} of {_mjob['run']} is running")
        _mjob.update(state="running", kind=name, run=run, result=None, error=None, t0=time.time(), t1=0.0)
    threading.Thread(target=work, daemon=True).start()
    return {"mjob": dict(_mjob)}


def _start_sim(run: str, urdf: Path, data: dict) -> dict:
    """The built model moved to the joint targets, in a thread (the page polls bom_mjob): MuJoCo in the studio (bom_sim.py), or
    robotnode's MuJoCo, Steel or Isaac runner (bom_runner.py)."""
    from worldstudio.urdf_builder import _name

    targets = {_name(str(k)[:40]): max(-1e4, min(1e4, float(v))) for k, v in (data.get("targets") or {}).items()}
    seconds = max(0.2, min(float(data.get("seconds") or 2.0), 20.0))
    sim = str(data.get("simulator") or "studio")
    if sim not in ("studio", "mujoco", "steel", "isaac"):
        raise ValueError("simulator: studio, mujoco, steel or isaac")

    def work():
        try:
            if sim == "studio":   # MuJoCo in the studio's process: quick, self-collisions checked
                from worldstudio.bom_sim import simulate

                res = simulate(urdf, targets, seconds)
            else:                 # robotnode's runner, in a process (and Python) of its own
                from worldstudio.bom_runner import simulate_runner

                res = simulate_runner(urdf, targets, seconds, sim)
            with _lock:
                _mjob.update(state="done", result=res, t1=time.time())
        except Exception as e:  # noqa: BLE001  (said in the page)
            with _lock:
                _mjob.update(state="failed", error=f"{type(e).__name__}: {e}", t1=time.time())

    with _lock:
        if _mjob["state"] == "running":
            raise RuntimeError(f"busy: {_mjob['kind']} of {_mjob['run']} is running")
        _mjob.update(state="running", kind="bom_simulate", run=run, result=None, error=None, t0=time.time(), t1=0.0)
    threading.Thread(target=work, daemon=True).start()
    return {"mjob": dict(_mjob)}


def page_file(app, rel: str) -> Path | None:
    """A run's file for /bom/RUN/FILE (its page or its report), or None."""
    folder = runs_dir(app).resolve()
    parts = [x for x in rel.split("/") if x]
    if len(parts) != 2 or parts[1] not in ("explode.html", "report.md", "report.json", "joints.json", "model.zip"):
        return None
    p = (folder / re.sub(r"[^\w\-.]", "_", parts[0]) / parts[1]).resolve()
    return p if folder in p.parents and p.is_file() else None
