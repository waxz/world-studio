"""BOM check: the parts of an assembly STEP against its bill of materials (the workflow: docs/bom-check-workflow.md).

    python -m worldstudio bom-check ASSEMBLY.step BOM.md [--rules RULES.yaml] [--parts-dir DIR] [--out report.md] [--json out.json]
                                     [--html exploded.html]
    python -m worldstudio bom-check PARTS.json BOM.csv ...      (a step_parts scan already made: parts.json)

What it answers:

  counts     each BOM row against the parts of the assembly: the same number (a plain quantity), no more than listed ("8+": the
             rest are spares), anything ("Several")
  names      made parts (3D printed, machined: a row naming its file) by file name, `-`, `_`, spaces and case ignored; a close name
             is offered, never taken
  purchased  bought parts (a row with a specification: "HM3-12mm screw", "6803ZZ", "DM4310(V4)", "30x9x2mm") by a score over the
             assembly's part names: the specification's codes (HM3-12, 6803ZZ, 4310), its numbers in order (30, 9, 2), the
             description's words (rail, slider, gear); a code found with other letters round it (F6803ZZ for 6803ZZ: flanged) is
             said as a variant
  leftovers  rows with nothing in the assembly, and parts of the assembly no row accounts for
  files      each made part's own STEP file next to the BOM (--parts-dir), so the parts can be ordered

The BOM: Markdown tables (a README; columns found by their headers: name or description, file, specification or model, quantity;
sections by the headings) or CSV (the same headers). A rules file says what cannot be guessed (YAML):

    skip_sections: [power supply, fixing, camera mount]    # headings whose tables are not part of the assembly
    optional: [XT30_blank_plug]                            # made parts that may be left out
    not_modelled: [cable, board, screwdriver, clamp]       # bought items never drawn (electronics, tools): words of name or spec
    match: {"Module 1, boss type, 16 teeth": [5-GEAR-1M16C]}   # a row (its specification, or name) -> assembly part names
    notes: {"2-RSM-ROTOR-R": "BOM typo: its left twin is 1"}   # said in the report beside the row or part

Exit status: 0 when nothing differs, 1 when something does (a check in a script or CI), 2 on an error.
"""

from __future__ import annotations

import csv
import difflib
import io
import json
import re
from collections import Counter
from dataclasses import dataclass, field
from pathlib import Path

STEP_SUFFIXES = (".step", ".stp")
NAME_COLS = ("part description", "description", "name", "part", "item")
FILE_COLS = ("file name", "file", "filename")
SPEC_COLS = ("specification / model", "specification", "spec", "model")
QTY_COLS = ("qty", "quantity", "count")
WORDS_IGNORED = {"mm", "screw", "screws", "set", "the", "and", "with", "for", "type", "unit", "head", "socket", "of", "to", "a"}


# ---------------------------------------------------------------- the BOM
@dataclass
class Row:
    section: str
    name: str
    file: str = ""     # a made part's STEP file stem ("" for a bought part)
    spec: str = ""
    qty: int | None = None
    at_least: bool = False   # "8+": no more than 8 in the assembly is fine
    any_qty: bool = False    # "Several"
    line: int = 0


def _cells(line: str) -> list[str]:
    return [c.strip() for c in line.strip().strip("|").split("|")]


def _clean_text(s: str) -> str:
    s = re.sub(r"<[^>]+>", "", s)                     # images, tags
    s = re.sub(r"\[([^\]]*)\]\([^)]*\)", r"\1", s)     # [text](link) -> text
    return s.replace("`", "").replace("**", "").strip()


def _col(header: list[str], names: tuple[str, ...]) -> int | None:
    h = [x.lower().strip() for x in header]
    for n in names:   # exact header first, then one that starts with it
        if n in h:
            return h.index(n)
    for n in names:
        for i, x in enumerate(h):
            if x.startswith(n):
                return i
    return None


def _qty(text: str) -> tuple[int | None, bool, bool]:
    t = text.strip().lower()
    if t in ("several", "some", "as needed", "-", ""):
        return None, False, t != "-" and t != ""
    m = re.search(r"\d+", t)
    return (int(m.group()), "+" in t, False) if m else (None, False, True)


def _file_stem(cell: str) -> str:
    m = re.findall(r"([^\s`\[\]()|/]+(?: [^\s`\[\]()|/.]+)*)\.(?:step|stp)\b", cell, re.I)
    return m[0].strip() if m else ""


def _rows_from_table(header, body, section, start_line) -> list[Row]:
    ci, fi, si, qi = _col(header, NAME_COLS), _col(header, FILE_COLS), _col(header, SPEC_COLS), _col(header, QTY_COLS)
    if qi is None or (fi is None and si is None and ci is None):
        return []   # not a parts table (a changelog, a step list)
    out = []
    for k, cells in enumerate(body):
        get = lambda i: _clean_text(cells[i]) if i is not None and i < len(cells) else ""  # noqa: E731
        raw_file = cells[fi] if fi is not None and fi < len(cells) else ""
        name, spec, q = get(ci), get(si), get(qi)
        if not (name or spec or raw_file) or name in ("-",) or "price" in (name + spec).lower() and not q.strip()[:1].isdigit():
            continue   # a total or price line
        qty, plus, any_q = _qty(q)
        out.append(Row(section, name, _file_stem(raw_file) or _file_stem(get(ci)), spec, qty, plus, any_q, start_line + k))
    return out


def read_bom(path: Path) -> list[Row]:
    """The BOM's parts rows: Markdown tables under their headings, or a CSV."""
    text = Path(path).read_text(errors="replace")
    if Path(path).suffix.lower() == ".csv":
        rd = list(csv.reader(io.StringIO(text)))
        return _rows_from_table(rd[0], rd[1:], Path(path).stem, 2) if rd else []
    rows, section, table, start = [], "", [], 0
    lines = text.splitlines() + [""]
    for n, line in enumerate(lines, 1):
        if line.strip().startswith("|"):
            if not table:
                start = n
            table.append(line)
            continue
        if table:
            parsed = [_cells(x) for x in table]
            body = [c for c in parsed[1:] if not all(set(x) <= set("-: ") for x in c)]
            rows += _rows_from_table(parsed[0], body, section, start + 2)
            table = []
        if line.startswith("#"):
            section = _clean_text(line.lstrip("#")).strip(" :")
    return rows


# ---------------------------------------------------------------- names and matching
def norm(name: str) -> str:
    """A name for comparing: lower case, `-`, `_` and spaces alike, no extension."""
    s = re.sub(r"\.(step|stp)$", "", name.strip(), flags=re.I).lower()
    return re.sub(r"[\s_\-]+", "_", s).strip("_")


def _tokens(s: str) -> list[str]:
    s = s.upper().replace("×", "X")
    s = re.sub(r"(?<=\d)\s*[*X]\s*(?=\d)", "-", s)        # 3*12, 30x9 -> 3-12, 30-9
    s = re.sub(r"(?<=\d)MM\b", "", s)
    return [t for t in re.split(r"[^A-Z0-9.\-]+", s) if t]


def _codes(spec: str) -> list[str]:
    """The specification's part codes: words with letters and digits (HM3-12, 6803ZZ, DM4310, RS00), screws kept with their length."""
    out = []
    for t in _tokens(spec):
        t = t.strip("-.")
        if re.search(r"\d", t) and re.search(r"[A-Z]", t) and len(t) >= 3:
            out.append(re.sub(r"\(.*", "", t))
    return out


def _numbers(s: str) -> list[float]:
    return [float(x) for x in re.findall(r"\d+(?:\.\d+)?", s)]


def _words(s: str) -> set[str]:
    return {w for w in re.findall(r"[a-z]{3,}", s.lower()) if w not in WORDS_IGNORED}


def _score(row: Row, part: str) -> tuple[float, str]:
    """How well an assembly part name fits a bought row: (score, note). Taken at 3 or more; 1.5 or more: offered as the closest."""
    P = part.upper()
    pflat = re.sub(r"[^A-Z0-9]", "", P)
    ptoks = set(re.split(r"[^A-Z0-9]+", P))
    score, note = 0.0, ""
    for c in _codes(row.spec or row.name):
        flat = re.sub(r"[^A-Z0-9]", "", c)
        if c in ptoks or re.search(rf"(^|[^A-Z0-9]){re.escape(c)}($|[^A-Z0-9])", P):
            score += 4   # the code as a word: HM3-12 in HM3-12, RS00 in 9-M-RS00
            continue
        if flat and flat in pflat:
            extra = next((t for t in ptoks if flat in t), flat)   # the part's own code that holds it (F6803ZZ)
            score += 3
            if extra != flat and re.match(r"^\d", flat):   # 6803ZZ seen as F6803ZZ: another variant of the part
                note = f"found as {extra}: check the variant"
            continue
        core = re.search(r"\d{3,}[A-Z]?", flat)              # DM4310 in DM-J4310: its number
        if core and re.search(rf"(^|[^0-9]){core.group()}($|[^0-9A-Z])", pflat + "-") and core.group() in pflat:
            score += 3
            continue
        fam = re.match(r"^([A-Z]+\d+)-\d", c)                # HM3-25 against HM3-26: the same family, another size
        if fam and re.search(rf"(^|[^A-Z0-9]){re.escape(fam.group(1))}-\d", P):
            score += 1.5
    nr, npart = _numbers(row.spec), _numbers(part)
    if len(nr) >= 2 and npart:
        for i in range(len(npart) - len(nr) + 1):            # its dimensions in order inside the name's (30x9x2 in L30W9H2)
            if npart[i:i + len(nr)] == nr:
                score += 2.5
                break
    score += min(2.0, 1.0 * len({x for x in nr if x >= 10} & set(npart)))   # a size: 170 in RAIL-170, 16 teeth in GEAR-1M16C
    rw, pw = _words(row.name + " " + row.spec), _words(part)
    score += 1.5 * len(rw & pw)
    if pw and pw <= rw:   # the part is named by the row's words alone (SLIDER, RAIL-170)
        score += 1.5
    return score, note


@dataclass
class Rules:
    skip_sections: list[str] = field(default_factory=list)
    optional: list[str] = field(default_factory=list)
    not_modelled: list[str] = field(default_factory=lambda: ["cable", "board", "screwdriver", "clamp", "power cord", "harness"])
    match: dict[str, list[str]] = field(default_factory=dict)
    notes: dict[str, str] = field(default_factory=dict)

    @classmethod
    def load(cls, path: Path | None) -> "Rules":
        if not path:
            return cls()
        import yaml

        d = yaml.safe_load(Path(path).read_text()) or {}
        r = cls()
        for k in ("skip_sections", "optional", "not_modelled"):
            if k in d:
                setattr(r, k, [str(x) for x in d[k] or []])
        r.match = {str(k): [str(x) for x in (v if isinstance(v, list) else [v])] for k, v in (d.get("match") or {}).items()}
        r.notes = {str(k): str(v) for k, v in (d.get("notes") or {}).items()}
        return r

    def note(self, *keys: str) -> str:
        return next((self.notes[k] for k in keys if k and k in self.notes), "")


# ---------------------------------------------------------------- the check
@dataclass
class Line:
    row: Row
    parts: list[str]        # assembly part names it took
    found: int              # how many of them in the assembly
    status: str             # ok, spares, differs, more, missing, optional, not_modelled, any
    note: str = ""
    own_file: bool | None = None
    size_mm: list | None = None
    candidates: list[str] = field(default_factory=list)


def check(parts: list[dict], rows: list[Row], rules: Rules | None = None, parts_dir: Path | None = None) -> dict:
    """The comparison: {"lines": [Line], "unaccounted": [(name, count, size)], "skipped": [Row], "summary": {...}}."""
    rules = rules or Rules()
    count = Counter(p["name"] for p in parts)
    size = {}
    for p in parts:
        size.setdefault(p["name"], sorted(round(float(x), 1) for x in p.get("ext_mm", []))[::-1])
    by_norm: dict[str, list[str]] = {}
    for n in count:
        by_norm.setdefault(norm(n), []).append(n)
    files = {}
    if parts_dir:
        for f in Path(parts_dir).rglob("*"):
            if f.suffix.lower() in STEP_SUFFIXES:
                files.setdefault(norm(f.stem), f)
    skip = [s.lower() for s in rules.skip_sections]
    used: set[str] = set()
    lines, skipped = [], []

    def status_of(row: Row, n: int) -> str:
        if row.any_qty or row.qty is None:
            return "any" if n else "missing"
        if n == row.qty:
            return "ok"
        if n == 0:
            return "missing"
        if row.at_least and n < row.qty:
            return "spares"
        return "more" if row.at_least else "differs"

    rows = [r for r in rows if not (skip and any(s in r.section.lower() for s in skip)) or skipped.append(r)]
    # 1. made parts, by file name (they take their parts first)
    for r in [r for r in rows if r.file]:
        manual = rules.match.get(r.file) or rules.match.get(r.name)
        names = manual or by_norm.get(norm(r.file), [])
        n = sum(count.get(x, 0) for x in names)
        st = status_of(r, n)
        cand = []
        if not names:
            cand = difflib.get_close_matches(norm(r.file), list(by_norm), n=2, cutoff=0.85)
            cand = [by_norm[c][0] for c in cand if by_norm[c][0] not in used]
        if st == "missing" and any(norm(o) in (norm(r.file), norm(r.name)) for o in rules.optional):
            st = "optional"
        used.update(names)
        lines.append(Line(r, names, n, st, rules.note(r.file, r.name), (norm(r.file) in files) if parts_dir else None,
                          size.get(names[0]) if names else None, cand))
    # 2. bought parts, by score among the parts still free
    free = [n for n in count if n not in used]
    for r in [r for r in rows if not r.file]:
        key = r.spec or r.name
        manual = rules.match.get(r.spec) or rules.match.get(r.name) or rules.match.get(f"{r.name} {r.spec}".strip())
        note = rules.note(r.spec, r.name)
        if manual:
            names = manual
        else:
            scored = sorted(((*_score(r, p), p) for p in free), key=lambda x: -x[0])
            best = [x for x in scored if x[0] >= 3.0]
            names = [best[0][2]] if best and (len(best) == 1 or best[0][0] > best[1][0]) else []
            if best and best[0][1] and names:
                note = note or best[0][1]
            cand = [x[2] for x in scored[:3] if x[0] >= 1.5 and x[2] not in names]
            if not names and best:   # a tie: offered, not taken
                cand = [x[2] for x in best[:3]]
        n = sum(count.get(x, 0) for x in names)
        if not names and any(w in f"{r.name} {r.spec}".lower() for w in rules.not_modelled):
            lines.append(Line(r, [], 0, "not_modelled", note))
            continue
        st = status_of(r, n)
        used.update(names)
        free = [x for x in free if x not in names]
        lines.append(Line(r, names, n, st, note, None, size.get(names[0]) if names else None,
                          [] if names else (cand if not manual else [])))
    unaccounted = [(n, count[n], size.get(n), rules.note(n)) for n in sorted(count) if n not in used]
    bad = [x for x in lines if x.status in ("differs", "more", "missing")]
    summary = {"assembly_parts": sum(count.values()), "kinds": len(count), "rows": len(lines), "skipped_rows": len(skipped),
               "agree": sum(x.status in ("ok", "spares", "any") for x in lines), "differ": len(bad),
               "not_modelled": sum(x.status == "not_modelled" for x in lines), "optional": sum(x.status == "optional" for x in lines),
               "unaccounted_kinds": len(unaccounted), "variants": sum(bool(x.note.startswith("found as")) for x in lines),
               "missing_files": sum(x.own_file is False for x in lines)}
    return {"lines": lines, "unaccounted": unaccounted, "skipped": skipped, "summary": summary}


# ---------------------------------------------------------------- the report
WORD = {"ok": "✓", "spares": "✓ (BOM includes spares)", "any": "✓ (BOM: no count)", "differs": "**differs**",
        "more": "**more than listed**", "missing": "**not in the assembly**", "optional": "not in the assembly (optional)",
        "not_modelled": "not drawn (electronics, cables, tools)"}


def report(res: dict, title: str, step: str, bom: str) -> str:
    s = res["summary"]
    out = [f"# BOM check: {title}", "",
           f"Assembly: `{step}` ({s['assembly_parts']} parts, {s['kinds']} kinds). BOM: `{bom}` ({s['rows']} rows compared, "
           f"{s['skipped_rows']} in skipped sections).", "",
           f"**{s['agree']} rows agree, {s['differ']} differ**; {s['variants']} part variants to check; {s['unaccounted_kinds']} kinds of "
           f"part in the assembly that no row accounts for; {s['not_modelled']} rows not drawn, {s['optional']} optional"
           + (f"; {s['missing_files']} made parts without their own file" if s["missing_files"] else "") + ".", ""]
    attn = [x for x in res["lines"] if x.status in ("differs", "more", "missing") or x.note or x.own_file is False]
    if attn or res["unaccounted"]:
        out += ["## To look at", "", "| BOM row | BOM qty | Assembly | Found | Result | Note |", "|---|---|---|---|---|---|"]
        for x in attn:
            q = "several" if x.row.any_qty else f"{x.row.qty}{'+' if x.row.at_least else ''}"
            what = x.row.file or f"{x.row.name} {x.row.spec}".strip()
            hint = x.note + (f"; closest: {', '.join(x.candidates)}" if x.candidates else "") + ("; **no own file**" if x.own_file is False else "")
            out.append(f"| {what} | {q} | {', '.join(x.parts) or '–'} | {x.found} | {WORD[x.status]} | {hint.strip('; ')} |")
        for n, k, sz, note in res["unaccounted"]:
            out.append(f"| (no row) | – | {n} | {k} | **not in the BOM** | {sz} mm{'; ' + note if note else ''} |")
        out.append("")
    sections = []
    for x in res["lines"]:
        if x.row.section not in sections:
            sections.append(x.row.section)
    for sec in sections:
        out += [f"## {sec or 'BOM'}", "", "| BOM row | File / spec | BOM qty | Assembly part | Found | Size (mm) | Result |", "|---|---|---|---|---|---|---|"]
        for x in [x for x in res["lines"] if x.row.section == sec]:
            q = "several" if x.row.any_qty else ("–" if x.row.qty is None else f"{x.row.qty}{'+' if x.row.at_least else ''}")
            out.append(f"| {x.row.name or '–'} | {x.row.file or x.row.spec or '–'} | {q} | {', '.join(x.parts) or '–'} | {x.found} | "
                       f"{x.size_mm or '–'} | {WORD[x.status]} |")
        out.append("")
    if res["skipped"]:
        out += ["## Not compared (sections skipped by the rules)", "", ", ".join(sorted({r.section for r in res["skipped"]})), ""]
    return "\n".join(out)


def to_json(res: dict) -> dict:
    return {"summary": res["summary"],
            "lines": [{"section": x.row.section, "name": x.row.name, "file": x.row.file, "spec": x.row.spec, "qty": x.row.qty,
                       "at_least": x.row.at_least, "any": x.row.any_qty, "parts": x.parts, "found": x.found, "status": x.status,
                       "note": x.note, "own_file": x.own_file, "size_mm": x.size_mm, "candidates": x.candidates} for x in res["lines"]],
            "unaccounted": [{"name": n, "count": k, "size_mm": sz, "note": note} for n, k, sz, note in res["unaccounted"]]}


def load_parts(src: Path, work: Path | None = None, log=print) -> tuple[list[dict], Path]:
    """The assembly's parts and where their meshes are: a step_parts scan's parts.json (meshes.npz beside it), or the STEP scanned
    (kept in `work`, read again only when the STEP changed)."""
    src = Path(src)
    if src.suffix.lower() == ".json":
        return json.loads(src.read_text())["parts"], src.parent / "meshes.npz"
    from worldstudio.step_parts import have_ocp, scan_ocp, scan_step

    import hashlib
    import os

    st = src.stat()
    key = hashlib.sha1(f"{src.resolve()}|{st.st_size}|{st.st_mtime_ns}".encode()).hexdigest()[:16]
    work = Path(work) if work else Path(os.environ.get("XDG_CACHE_HOME", "~/.cache")).expanduser() / "worldstudio" / "bom" / key
    if (work / "parts.json").is_file():
        return json.loads((work / "parts.json").read_text())["parts"], work / "meshes.npz"
    info = scan_ocp(src, work, log=log) if have_ocp() else scan_step(src, work, log=log)
    return info["parts"], work / "meshes.npz"


def main(argv=None) -> int:
    import argparse

    ap = argparse.ArgumentParser(prog="worldstudio bom-check", description=__doc__.split("\n\n")[0])
    ap.add_argument("assembly", help="the assembly STEP, or a step_parts scan's parts.json")
    ap.add_argument("bom", help="the bill of materials: Markdown (tables under headings) or CSV")
    ap.add_argument("--rules", help="YAML: skip_sections, optional, not_modelled, match, notes")
    ap.add_argument("--parts-dir", help="where the made parts' own STEP files are (each row's file looked for)")
    ap.add_argument("--title", default="")
    ap.add_argument("--out", help="the report (Markdown); default: printed")
    ap.add_argument("--json", help="the result as JSON")
    ap.add_argument("--html", help="the exploded assembly as one page: each part coloured by its BOM result, clicked for its row")
    ap.add_argument("--work", help="where the STEP's scan is kept (default: ~/.cache/worldstudio/bom/...)")
    a = ap.parse_args(argv)
    try:
        parts, meshes = load_parts(Path(a.assembly), Path(a.work) if a.work else None, log=lambda s: print(s, flush=True))
        rows = read_bom(Path(a.bom))
        if not rows:
            raise ValueError(f"no parts table in {a.bom} (a table needs a quantity column and a name, file or specification column)")
        res = check(parts, rows, Rules.load(Path(a.rules) if a.rules else None), Path(a.parts_dir) if a.parts_dir else None)
    except (OSError, ValueError, RuntimeError) as e:
        print(f"bom-check: {e}")
        return 2
    text = report(res, a.title or Path(a.assembly).stem, Path(a.assembly).name, Path(a.bom).name)
    if a.out:
        Path(a.out).write_text(text + "\n")
        print(f"report: {a.out}")
    else:
        print(text)
    if a.json:
        Path(a.json).write_text(json.dumps(to_json(res), indent=1))
    if a.html:   # the exploded assembly, each part with its BOM row (bom_report.py)
        from worldstudio.bom_report import build

        Path(a.html).write_text(build(parts, meshes, res, a.title or Path(a.assembly).stem, Path(a.assembly).name, Path(a.bom).name))
        print(f"page: {a.html} ({Path(a.html).stat().st_size / 2**20:.1f} MB)")
    s = res["summary"]
    print(f"{s['agree']} rows agree, {s['differ']} differ, {s['unaccounted_kinds']} kinds of part not in the BOM", flush=True)
    return 1 if s["differ"] or s["unaccounted_kinds"] else 0


if __name__ == "__main__":
    raise SystemExit(main())
