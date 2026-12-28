"""A simulation model (URDF) from an assembly STEP and the joints set on it in the BOM check's exploded page (bom_motion.py's joints).

    build_model(parts, meshes, joints, touching, out, lines=report lines, settings={...})  -> {urdf, zip, links, parts, total_kg, warnings}

The links: the base, and one a joint (the parts moving with it: bom_motion.part_bodies, loose fasteners with the body they touch). Each
link's frame sits at its joint's point, axes the CAD's (urdf_builder). The parts' masses, in this order:

  1. settings["part_masses"][kind]: typed in the page, kg a part (a motor's datasheet mass, a weighed part)
  2. a motor of robotnode's actuator library, matched by its code in the part's name (DM-J4310 -> damiao_dm_j4310_2ec, 0.300 kg)
  3. its volume (the CAD's closed mesh) x the density of its BOM category: settings["densities"] in kg/m3, by the BOM section the
     part was matched to: printed (a printed part: about half full), metal (machined aluminium), bought (steel: screws, bearings)

Each link's mass, centre of mass and inertia are summed from its parts (parallel axes). A joint that follows another (mimic) gets
URDF's <mimic> (its ratio turned into SI: m or rad of it per m or rad of the leader).
"""

from __future__ import annotations

import math
import re
import shutil
import xml.etree.ElementTree as ET
from pathlib import Path

import numpy as np

DENSITIES = {"printed": 525.0, "metal": 2680.0, "bought": 7850.0}   # kg/m3: ABS about half full; aluminium 5052; steel
SI = {"revolute": math.pi / 180, "prismatic": 1e-3}                  # the page's units (degrees, mm) in SI


def category(section: str) -> str:
    s = (section or "").lower()
    if "print" in s:
        return "printed"
    if any(w in s for w in ("cnc", "metal", "machin", "sheet")):
        return "metal"
    return "bought"


def _codes(name: str) -> list[str]:
    toks = [t for t in re.split(r"[^A-Za-z0-9]+", name) if t]
    out = [t for t in toks if re.search(r"\d", t) and re.search(r"[A-Za-z]", t) and len(t) >= 4]
    out += [a + b for a, b in zip(toks, toks[1:]) if re.search(r"\d", a + b) and len(a + b) >= 5]
    return sorted({c.lower() for c in out}, key=len, reverse=True)


def motor_mass(name: str, motors: dict) -> tuple[float, str] | None:
    """A motor's datasheet mass from the actuator library, by a code of the part's name found in a library entry's key or name."""
    for c in _codes(name):
        hits = [(k, m) for k, m in motors.items() if m.get("mass") and (c in re.sub(r"[^a-z0-9]", "", k.lower())
                                                                         or c in re.sub(r"[^a-z0-9]", "", str(m.get("name", "")).lower()))]
        if hits:
            k, m = min(hits, key=lambda x: len(x[0]))
            return float(m["mass"]), f"{m.get('name', k)} (actuator library)"
    return None


def part_masses(parts: list[dict], meshes, lines: list[dict], settings: dict) -> dict:
    """{part id: (kg, source, category)} for every part with a closed mesh."""
    import trimesh

    try:
        from robotnode.actuator_library import motors as lib
        motors = lib()
    except Exception:  # noqa: BLE001  (no robotnode: densities and typed masses only)
        motors = {}
    sec = {}
    for ln in lines or []:
        for n in ln.get("parts") or []:
            sec.setdefault(n, ln.get("section", ""))
    dens = {**DENSITIES, **{k: float(v) for k, v in (settings.get("densities") or {}).items() if v}}
    typed = {k: float(v) for k, v in (settings.get("part_masses") or {}).items() if v not in (None, "")}
    out = {}
    for p in parts:
        pid = p["id"]
        if f"v{pid}" not in meshes:
            continue
        cat = category(sec.get(p["name"], "")) if p["name"] in sec else "bought"
        if p["name"] in typed:
            out[pid] = (typed[p["name"]], "typed in", cat)
            continue
        mm = motor_mass(p["name"], motors)
        if mm:
            out[pid] = (mm[0], mm[1], cat)
            continue
        V, F = meshes[f"v{pid}"].astype(float), meshes[f"f{pid}"].astype(int)
        vol = abs(float(trimesh.Trimesh(V, F, process=True).volume))
        out[pid] = (vol * dens[cat], f"{cat} {dens[cat]:g} kg/m3" + ("" if p["name"] in sec else " (not in the BOM)"), cat)
    return out


def build_model(parts: list[dict], meshes_path: Path, joints: list[dict], touching: set, out: Path, lines: list[dict] | None = None,
                settings: dict | None = None, name: str = "assembly", log=lambda s: None) -> dict:
    import trimesh

    from worldstudio import bom_motion as bm
    from worldstudio.design_check import MATERIALS
    from worldstudio.urdf_builder import _name as urdf_name
    from worldstudio.urdf_builder import build

    settings = settings or {}
    z = np.load(meshes_path)
    body = bm.part_bodies(parts, joints, touching)
    by = {j["name"]: j for j in joints}
    link = lambda jn: "base" if not jn else re.sub(r"[^\w]", "_", jn) + "_link"  # noqa: E731
    links, warnings = [], []
    for jn in [""] + [j["name"] for j in joints]:
        ids = [p["id"] for p in parts if body[p["id"]] == jn and f"v{p['id']}" in z]
        if not ids:
            warnings.append(f"joint {jn or '(base)'} moves no part: left out")
            continue
        L = {"name": link(jn), "parts": ids, "material": "aluminium 6061-T6"}
        if jn:
            j = by[jn]
            typ = j.get("type", "revolute")
            lo, hi = bm.limits(j)
            free = typ == "revolute" and lo is None
            if lo is None:
                lo, hi = (-50.0, 50.0) if typ == "prismatic" else (-180.0, 180.0)
            elif j.get("lo") is None or j.get("hi") is None:   # (a URDF joint has both limits or none)
                side, v = ("low", lo) if j.get("lo") is None else ("high", hi)
                warnings.append(f"joint {jn}: no {side} limit given: {v:g} {'mm' if typ == 'prismatic' else 'degrees'} in the URDF")
            L["parent"] = link(j.get("parent") or "")
            L["joint"] = {"name": jn, "type": "continuous" if free else typ, "axis": list(map(float, j["dir"])),
                          "origin_mm": list(map(float, j["point"])), "lower": float(lo), "upper": float(hi),
                          "effort": float(j.get("effort") or (10.0 if typ == "revolute" else 50.0)),
                          "velocity": float(j.get("velocity") or (3.0 if typ == "revolute" else 0.2))}
        links.append(L)
    names = {L["name"] for L in links}
    for L in links:   # a link whose parent moved nothing: on the base
        if L.get("parent") and L["parent"] not in names:
            warnings.append(f"{L['name']}: its parent moves no part: put on the base")
            L["parent"] = "base"
    if out.exists():
        shutil.rmtree(out)
    out.mkdir(parents=True)
    spec = {"name": re.sub(r"[^\w]", "_", name)[:60] or "assembly", "links": links}
    res = build(spec, z, parts, out, {k: {"rho": v["rho"]} for k, v in MATERIALS.items()},
                collision=str(settings.get("collision") or "decompose"))
    warnings += res.get("warnings", [])
    # the inertias again, from the parts' own masses
    pm = part_masses(parts, z, lines or [], settings)
    tree = ET.parse(res["urdf"])
    root = tree.getroot()
    rows, total = [], 0.0
    origin = {L["name"]: np.array(L["joint"]["origin_mm"]) / 1e3 if "joint" in L else np.zeros(3) for L in links}
    for L in links:
        items = []
        for pid in L["parts"]:
            if pid not in pm:
                continue
            m = pm[pid][0]
            V, F = z[f"v{pid}"].astype(float), z[f"f{pid}"].astype(int)
            tm = trimesh.Trimesh(V, F, process=True)
            vol = abs(float(tm.volume))
            if vol <= 1e-12 or not tm.is_volume:   # an open mesh: its mass at its box's centre, a box's inertia
                lo, hi = V.min(0), V.max(0); e = hi - lo
                items.append((m, (lo + hi) / 2, m / 12 * np.diag([e[1] ** 2 + e[2] ** 2, e[0] ** 2 + e[2] ** 2, e[0] ** 2 + e[1] ** 2])))
                continue
            tm.density = m / vol
            mp = tm.mass_properties
            items.append((m, np.asarray(mp["center_mass"]), np.asarray(mp["inertia"])))
        msum = sum(x[0] for x in items) or 1e-6
        c = sum(x[0] * x[1] for x in items) / msum if items else np.zeros(3)
        I = np.zeros((3, 3))
        for m, ci, Ii in items:
            d = ci - c
            I += Ii + m * (np.dot(d, d) * np.eye(3) - np.outer(d, d))
        inn = root.find(f"link[@name='{L['name']}']/inertial")
        inn.find("mass").set("value", f"{msum:.6f}")
        inn.find("origin").set("xyz", " ".join(f"{v:.6f}" for v in c - origin[L["name"]]))
        inn.find("origin").set("rpy", "0 0 0")
        ie = inn.find("inertia")
        for k, (a, b) in {"ixx": (0, 0), "iyy": (1, 1), "izz": (2, 2), "ixy": (0, 1), "ixz": (0, 2), "iyz": (1, 2)}.items():
            ie.set(k, f"{max(I[a, b], 1e-9) if a == b else I[a, b]:.9g}")
        total += msum
        rows.append({"link": L["name"], "joint": L.get("joint", {}).get("name"), "parts": len(L["parts"]), "kg": round(msum, 4)})
    for j in joints:   # followers: URDF's mimic, in SI
        mi = j.get("mimic")
        if not mi or mi.get("joint") not in by:
            continue
        name_of = {x.get("name"): x for x in root.findall("joint")}   # (the names as urdf_builder writes them: a space an underscore)
        je, leader = name_of.get(urdf_name(j["name"])), urdf_name(mi["joint"])
        if je is None:
            continue
        if leader not in name_of:
            warnings.append(f"joint {j['name']}: it follows {mi['joint']}, which moves no part: left free")
            continue
        lead = by[mi["joint"]]
        k = SI[j.get("type", "revolute")] / SI[lead.get("type", "revolute")]
        ET.SubElement(je, "mimic", joint=leader, multiplier=f"{float(mi.get('ratio', 1)) * k:.9g}",
                      offset=f"{float(mi.get('offset', 0)) * SI[j.get('type', 'revolute')]:.9g}")
    tree.write(res["urdf"])
    kinds: dict = {}
    for p in parts:
        if p["id"] in pm:
            m, src, cat = pm[p["id"]]
            k = kinds.setdefault(p["name"], {"name": p["name"], "count": 0, "kg_each": round(m, 5), "source": src, "category": cat})
            k["count"] += 1
    zp = shutil.make_archive(str(out), "zip", root_dir=out.parent, base_dir=out.name)
    log(f"model: {len(rows)} links, {total:.3f} kg")
    return {"urdf": res["urdf"], "zip": zp, "links": rows, "total_kg": round(total, 4), "warnings": warnings,
            "kinds": sorted(kinds.values(), key=lambda k: -k["kg_each"] * k["count"])}
