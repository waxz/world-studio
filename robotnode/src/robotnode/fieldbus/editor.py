"""The fieldbus config as data for worldstudio's Fieldbus tab (copied from robot_studio's studio/fieldbus/editor.py): the
line's equipment and signals to choose from, the config as an editable model, the model back to a config file, and the
project's line: fieldbus: block (the config's name, a program per channel) written back.

The model (JSON):

    {"host": "127.0.0.1", "endian": "LE",
     "channels": [{"name": "plc", "port": 5101, "node": 1, "watchdog": 0.5, "program": "plc.py",
                   "inputs":  [{"dev": "eye_2", "from": "eye_2", "type": "PhotoEye",
                                "fields": [{"type": "BIT", "name": "blocked", "count": null, "src": "blocked"}]}],
                   "outputs": [...]}]}

program: robotnode's PLC stand-in (plc_mock) runs it on the channel (line: fieldbus: plc: in the project); "": a PLC or
device of your own connects. A device's "from" is the simulation's device it reads or writes, "dev" its name on the
channel; a field's "src" is the simulation's field ("field" in "from", or "device/field"), "name" its name on the channel.
"""

from __future__ import annotations

import re
from pathlib import Path

from robotnode.fieldbus import tcp

EMPTY = {"host": "127.0.0.1", "endian": "LE", "channels": []}


def catalog(project) -> dict:
    """The line's devices and every signal they have: {"devices": [{id, kind, equipment, doc, inputs, outputs}]} with
    fields as [type, name, count, what it is]; inputs are what a client reads (feedback), outputs what it writes
    (commands). kind: the fieldbus kind (devices.KINDS: PhotoEye, Conveyor ...), equipment: the project's kind."""
    from robotnode.fieldbus.devices import CLOCK_FIELDS, DEBUG, DEBUG_FIELDS, DEBUG_IN, DEBUG_IN_FIELDS, DEBUG_OUT, KINDS, channel_of_project

    line = channel_of_project(project)
    outs = {d: specs for d, _k, specs in line.outputs.devices}
    equipment = {e.id: getattr(e, "kind", "") for e in project.elements}
    devs = []
    for d, kind, specs in line.inputs.devices:
        k = KINDS.get(kind)
        docs = k.fields if k else CLOCK_FIELDS if d == "clock" else {}
        row = lambda s: [s.type, s.name, s.count, docs.get(s.name, "")]  # noqa: E731
        devs.append({"id": d, "kind": kind, "equipment": equipment.get(d, ""),
                     "doc": k.doc if k else "the simulation's clock: its time in, the round trip out" if d == "clock" else "",
                     "inputs": [row(s) for s in specs], "outputs": [row(s) for s in outs.get(d, [])]})
    devs.append({"id": DEBUG, "kind": "Debug", "equipment": "",
                 "inputs": [[s.type, s.name, s.count, DEBUG_IN_FIELDS.get(s.name, "")] for s in DEBUG_IN],
                 "outputs": [[s.type, s.name, s.count, DEBUG_FIELDS.get(s.name, "")] for s in DEBUG_OUT],
                 "doc": "debug values the PLC writes (its cycle time, counters, free fields): not the simulation's; the Fieldbus "
                        "card shows them live and charts the cycle time"})
    return {"devices": devs, "types": list(tcp.TYPES)}


# ---- config file <-> model ---------------------------------------------------------------------------------------------
def _side_model(doc: dict | None) -> list[dict]:
    out = []
    for dev, d in (doc or {}).items():
        dev = str(dev)
        sim_dev, items = (str(d.get("from", dev)), d.get("fields") or []) if isinstance(d, dict) else (dev, d or [])
        kind = str(d.get("type") or "") if isinstance(d, dict) else ""
        fields = []
        for item in items:
            s, src = tcp.parse_field(item)
            fields.append({"type": s.type, "name": s.name, "count": s.count, "src": src or s.name})
        out.append({"dev": dev, "from": sim_dev, "type": kind, "fields": fields})
    return out


def with_types(model: dict, project) -> dict:
    """The model with each device's type: the one it has, else the simulation's kind of its device (PhotoEye,
    Conveyor, Source, Robot, Clock ...), so the file the tab writes names every device's type."""
    kinds = {d["id"]: d["kind"] for d in catalog(project)["devices"]}
    kinds.setdefault("clock", "Clock")
    kinds.setdefault("debug", "Debug")
    for c in model.get("channels") or []:
        for side in ("inputs", "outputs"):
            for d in c.get(side) or []:
                if not d.get("type") and kinds.get(d.get("from") or d.get("dev")):
                    d["type"] = kinds[d.get("from") or d.get("dev")]
    return model


def model_of_doc(doc: dict) -> dict:
    tcp.channels(doc)  # it reads (raises ValueError when it does not)
    chans = []
    for name, c in (doc.get("channels") or {}).items():
        c = c or {}
        chans.append({"name": str(name), "port": int(c["port"]), "node": int(c.get("node", 1)), "program": "",
                      "watchdog": float(c.get("watchdog", doc.get("watchdog", tcp.WATCHDOG))),
                      "inputs": _side_model(c.get("inputs")), "outputs": _side_model(c.get("outputs"))})
    return {"host": str(doc.get("host", "127.0.0.1")), "endian": str(doc.get("endian", "LE")), "channels": chans}


def _field_text(f: dict) -> str:
    t = f"{f['type']} {f['name']}" + ("" if f.get("count") in (None, 0) else f"[{int(f['count'])}]")
    src = f.get("src") or f["name"]
    return t if src == f["name"] else f"{t} = {src}"


def _quote(s: str) -> str:
    """A YAML flow-list item: quoted when it has [ ] , = : or # in it."""
    return f'"{s}"' if any(c in s for c in "[],=:#{}") else s


def _side_doc(side: list[dict]) -> dict:
    out = {}
    for d in side:
        if not d.get("fields"):
            continue
        items = [_field_text(f) for f in d["fields"]]
        if d.get("from", d["dev"]) == d["dev"] and not d.get("type"):
            out[d["dev"]] = items
        else:
            out[d["dev"]] = {**({"from": d["from"]} if d.get("from", d["dev"]) != d["dev"] else {}),
                             **({"type": d["type"]} if d.get("type") else {}), "fields": items}
    return out


def doc_of_model(model: dict) -> dict:
    return {"host": model.get("host", "127.0.0.1"), "endian": model.get("endian", "LE"),
            "channels": {c["name"]: {"port": int(c["port"]), "node": int(c.get("node", 1)),
                                     "watchdog": float(c.get("watchdog", tcp.WATCHDOG)),
                                     "inputs": _side_doc(c.get("inputs") or []),
                                     "outputs": _side_doc(c.get("outputs") or [])} for c in model.get("channels") or []}}


def text_of_model(model: dict) -> str:
    """The config file, one device a line (what a person reads; tcp.py: the format)."""
    doc = doc_of_model(model)
    lines = ["# The fieldbus gateway's channels (robotnode/fieldbus/tcp.py: the format), written by worldstudio's Fieldbus tab.",
             "# One TCP port per channel; the fields its client reads (inputs) and writes (outputs). A field is",
             '# "TYPE name" (the simulation\'s field of that name) or "TYPE name = field"; {from: device} names a device,',
             "# type: its data type in the PLC's code (PhotoEye, Conveyor ...).",
             f"host: {doc['host']}", f"endian: {doc['endian']}", "channels:"]
    progs = {c["name"]: c.get("program") or "" for c in model.get("channels") or []}
    for name, c in doc["channels"].items():
        lines += [f"  {name}:" + (f"   # plc_mock runs {progs[name]}" if progs.get(name) else ""), f"    port: {c['port']}",
                  f"    node: {c['node']}"]
        if c["watchdog"] != tcp.WATCHDOG:
            lines.append(f"    watchdog: {c['watchdog']:g}   # s: no outputs this long: the safe state (0: off)")
        for side in ("inputs", "outputs"):
            if not c[side]:
                lines.append(f"    {side}: {{}}")
                continue
            lines.append(f"    {side}:")
            for dev, d in c[side].items():
                if isinstance(d, dict):
                    head = "".join(f"{k}: {d[k]}, " for k in ("from", "type") if k in d)
                    lines.append(f"      {dev}: {{{head}fields: [{', '.join(_quote(x) for x in d['fields'])}]}}")
                else:
                    lines.append(f"      {dev}: [{', '.join(_quote(x) for x in d)}]")
    return "\n".join(lines) + "\n"


def specs_of_model(model: dict) -> list[tcp.ChannelSpec]:
    """The channels of a model (ValueError when one does not read: a name, a port, a field)."""
    try:
        doc = doc_of_model(model)
    except (KeyError, TypeError, ValueError) as e:
        raise ValueError(f"a channel is missing {e} or has a wrong value") from e
    names = [c.get("name") for c in model.get("channels") or []]
    if len(set(names)) != len(names):
        raise ValueError("two channels have the same name")
    ports = [int(c["port"]) for c in model.get("channels") or []]
    if len(set(ports)) != len(ports):
        raise ValueError("two channels have the same TCP port")
    return tcp.channels(doc)


# ---- the project: its line: fieldbus: block ---------------------------------------------------------------------------
def load(project) -> dict:
    """What the tab opens with (project: a LineProject): the catalog, the config's model (or an empty one) with each
    channel's program, the config's name. {"file", "exists", "model", "error", "devices", "types"}."""
    import yaml

    fb = project.fieldbus()
    name = str(fb.get("config") or "fieldbus.yaml")
    path = Path(name).expanduser()
    path = path if path.is_absolute() else project.path.parent / path
    model, error = {**EMPTY, "channels": []}, None
    if path.exists():
        try:
            model = with_types(model_of_doc(yaml.safe_load(path.read_text()) or {}), project)
        except (ValueError, OSError, yaml.YAMLError, KeyError, TypeError) as e:
            error = f"{name}: {e}"
    progs = {str(k): str(v) for k, v in (fb.get("plc") or {}).items()}
    for ch in model["channels"]:
        ch["program"] = progs.get(ch["name"], "")
    return {"file": name, "exists": path.exists(), "model": model, "error": error, "wired": bool(fb.get("config")),
            **catalog(project)}


def fieldbus_yaml(model: dict, file: str, indent: str = "  ") -> str:
    """The project's line: fieldbus: block for a model saved as file."""
    progs = {c["name"]: c["program"] for c in model.get("channels") or [] if c.get("program")}
    lines = [f"{indent}fieldbus:                 # a PLC outside the simulator, over TCP (robotnode/fieldbus; worldstudio's Fieldbus tab)",
             f"{indent}  config: {file}"]
    if progs:
        lines.append(f"{indent}  plc: {{{', '.join(f'{k}: {_quote(v)}' for k, v in progs.items())}}}   # robotnode's PLC stand-in runs "
                     "these; a channel left out: your own PLC connects")
    return "\n".join(lines) + "\n"


def replace_sub_block(text: str, key: str, sub: str, block: str) -> str:
    """The YAML text with `sub:` under the top-level `key:` block replaced by block (indented), or added at the end of
    key's block. ValueError when the file has no `key:` block."""
    lines = text.splitlines(keepends=True)
    start = next((k for k, ln in enumerate(lines) if re.match(rf"^{key}\s*:", ln)), None)
    if start is None:
        raise ValueError(f"the project has no {key}: block")
    end = next((k for k in range(start + 1, len(lines)) if re.match(r"^[A-Za-z_]", lines[k])), len(lines))
    while end > start + 1 and not lines[end - 1].strip():
        end -= 1
    at = next((k for k in range(start + 1, end) if re.match(rf"^(\s+){sub}\s*:", lines[k])), None)
    if at is None:
        return "".join(lines[:end]) + block + "".join(lines[end:])
    ind = len(lines[at]) - len(lines[at].lstrip())
    stop = at + 1
    while stop < end and (not lines[stop].strip() or len(lines[stop]) - len(lines[stop].lstrip()) > ind):
        stop += 1
    while stop > at + 1 and not lines[stop - 1].strip():
        stop -= 1
    return "".join(lines[:at]) + block + "".join(lines[stop:])


def save(project, model: dict, file: str = "fieldbus.yaml") -> dict:
    """The config written beside the project (file: a name in its folder, a .yaml) and its line: fieldbus: block made
    to match (written only when it changes). {"path", "wired", "missing": programs not found}."""
    import yaml

    from robotnode.project import load_project

    base = project.path.parent
    name = str(file or "fieldbus.yaml").strip()
    path = (base / name).resolve()
    if base.resolve() not in path.parents or path.suffix.lower() not in (".yaml", ".yml") or path == project.path.resolve():
        raise PermissionError(f"{name}: the fieldbus config is a .yaml in the project's folder")
    for c in model.get("channels") or []:  # a program is a .py in the project's folder: the page does not name another file to run
        prog = str(c.get("program") or "")
        if prog:
            f = (base / prog).resolve()
            if Path(prog).is_absolute() or base.resolve() not in f.parents or f.suffix.lower() != ".py":
                raise PermissionError(f"{prog}: a channel's program is a .py in the project's folder")
    model = with_types(model, project)
    specs_of_model(model)  # it reads
    path.write_text(text_of_model(model))
    rel = str(path.relative_to(base.resolve()))
    want = {"config": rel, **({"plc": {c["name"]: c["program"] for c in model["channels"] if c.get("program")}}
                              if any(c.get("program") for c in model.get("channels") or []) else {})}
    have = project.fieldbus()
    wired = {k: have.get(k) for k in ("config", "plc") if have.get(k)} != want
    if wired:
        text = project.path.read_text()
        out = replace_sub_block(text, "line", "fieldbus", fieldbus_yaml(model, rel))
        doc = yaml.safe_load(out)
        if (doc.get("line") or {}).get("fieldbus") != want:
            raise ValueError("the project's line: fieldbus: block did not read back as written")
        project.path.write_text(out)
        load_project(project.path)  # the project still loads
    missing = [c["program"] for c in model.get("channels") or [] if c.get("program") and not (base / c["program"]).exists()]
    return {"path": str(path), "file": rel, "wired": wired, "missing": missing}
