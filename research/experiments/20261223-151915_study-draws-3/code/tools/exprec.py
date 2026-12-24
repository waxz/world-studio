"""Experiment records: one folder a run, with everything needed to check it and to do it again (research/experiments/GUIDE.md).

    import exprec
    with exprec.run("stop-noise", question="How far does the stop value move with the sample?", settings=dict(poses=3000, seeds=[1, 2])) as x:
        x.table("stops", dict(arm=[...], way_mm=[...]), units=dict(way_mm="mm"), about=dict(way_mm="longest way of the tool"))
        x.metric("stop_p90", "stops", "way_mm", "p90", by="arm", unit="mm", label="Stop, 90 % of the poses")
        x.chart("curve", "stops", y="way_mm", by="arm", title="Stop distance")

writes research/experiments/<time>_<name>/
    settings.json  environment.json  manifest.json (SHA-256 of every file)  README.md  log.txt
    raw/*.npz (exact numbers)  raw/*.csv (the same, readable anywhere)  metrics.csv
    code/ (the project's source files as they were)  inputs/ (the input files, up to 2 MB each; larger ones by hash)
    report.html (Plotly, one file, works without internet)  report.xlsx (raw data, metrics as Excel formulas, Excel charts)
Metrics and charts are written down as data (metrics.csv, settings.json: "metrics", "charts"), so both reports are made from the saved raw tables only.

    python tools/exprec.py list | verify RUN | report RUN | compare RUN RUN | rerun RUN
"""
from __future__ import annotations

import contextlib
import csv
import datetime
import hashlib
import json
import os
import platform
import re
import shutil
import subprocess
import sys
import time
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
HOME = ROOT / "research/experiments"
COPY_LIMIT, EXCEL_ROWS = 2_000_000, 200_000
STATS = {"mean": np.mean, "median": np.median, "min": np.min, "max": np.max, "sd": lambda v: np.std(v, ddof=1), "count": len, "rms": lambda v: np.sqrt(np.mean(np.square(v)))}
COLOURS = ["#0072B2", "#E69F00", "#009E73", "#D55E00", "#56B4E9", "#CC79A7", "#8C564B", "#555555", "#F0E442"]


# ---- small helpers ----
def sha(p) -> str:
    h = hashlib.sha256()
    with open(p, "rb") as f:
        while b := f.read(1 << 20):
            h.update(b)
    return h.hexdigest()


def _rel(p) -> str:
    p = Path(p).resolve()
    return p.relative_to(ROOT).as_posix() if p.is_relative_to(ROOT) else p.name     # (never a home folder's path)


def _git(*a) -> str:
    try:
        return subprocess.run(["git", "-C", str(ROOT), *a], capture_output=True, text=True, timeout=60).stdout.strip()
    except (OSError, subprocess.SubprocessError):
        return ""


def plain(v):
    """JSON's types; numbers that are not finite become None."""
    if isinstance(v, dict):
        return {str(k): plain(x) for k, x in v.items()}
    if isinstance(v, (list, tuple, set)):
        return [plain(x) for x in v]
    if isinstance(v, np.ndarray):
        return plain(v.tolist())
    if isinstance(v, np.generic):
        v = v.item()
    if isinstance(v, float) and not np.isfinite(v):
        return None
    return v if isinstance(v, (str, int, float, bool, type(None))) else str(v)


def _dump(p, d):
    Path(p).write_text(json.dumps(plain(d), indent=1, ensure_ascii=False) + "\n", encoding="utf-8", newline="\n")


def _csv(p, t: dict):
    with open(p, "w", newline="", encoding="utf-8") as f:
        w = csv.writer(f, lineterminator="\n")
        w.writerow(t)
        w.writerows(zip(*(v.tolist() for v in t.values())))                     # (repr: a float is written with all its digits)


def stat(v, s: str) -> float | None:
    """mean, median, min, max, sd, rms, count; pNN: a percentile (linear, as numpy's and Excel's PERCENTILE.INC); share>=X / share<=X: % of the values."""
    v = np.asarray(v, float)
    v = v[~np.isnan(v)]
    if not len(v):
        return None
    if re.fullmatch(r"p\d+(\.\d+)?", s):
        return float(np.percentile(v, float(s[1:])))
    if m := re.fullmatch(r"share(>=|<=)(-?[\d.]+)", s):
        return float(100 * np.mean(v >= float(m[2]) if m[1] == ">=" else v <= float(m[2])))
    return float(STATS[s](v))


def groups(t: dict, by) -> list[tuple[str, slice]]:
    """The rows of each value of column `by`, in order of appearance (tables are saved sorted by their first metric's group)."""
    n = len(next(iter(t.values())))
    if not by:
        return [("all", slice(0, n))]
    g = np.asarray(t[by]).astype(str)
    cut = [0, *(np.flatnonzero(g[1:] != g[:-1]) + 1).tolist(), n]
    if len(set(g[c] for c in cut[:-1])) != len(cut) - 1:
        raise ValueError(f"column {by}: its rows are not together; give the table sorted by it")
    return [(str(g[a]), slice(a, b)) for a, b in zip(cut, cut[1:])]


# ---- a run ----
class Run:
    def __init__(self, name, question, settings, inputs, folder, note):
        self.name, self.dir, self.t0 = name, folder, time.time()
        self.spec = dict(name=name, question=question, note=note, settings=plain(settings), started=datetime.datetime.now().astimezone().isoformat(timespec="seconds"), tables={}, metrics=[], charts=[], findings=[])
        self.data, self.inputs = {}, [Path(p) for p in inputs]
        for d in ("raw", "code", "inputs"):
            (folder / d).mkdir(parents=True)

    def table(self, name: str, columns: dict, units: dict | None = None, about: dict | None = None, note: str = ""):
        """Raw data, one row a measurement. Saved at once, so a later error does not lose it."""
        t = {k: np.asarray(v) for k, v in columns.items()}
        n = {len(v) for v in t.values()}
        if len(n) != 1 or any(v.ndim != 1 for v in t.values()):
            raise ValueError(f"table {name}: columns of one length, one dimension each ({ {k: v.shape for k, v in t.items()} })")
        for k, v in t.items():
            if v.dtype == object:
                t[k] = v.astype(str)
        self.data[name] = t
        np.savez_compressed(self.dir / f"raw/{name}.npz", **t)
        _csv(self.dir / f"raw/{name}.csv", t)
        self.spec["tables"][name] = dict(rows=n.pop(), note=note, columns={k: dict(type=str(v.dtype), unit=(units or {}).get(k, ""), about=(about or {}).get(k, "")) for k, v in t.items()})
        return self

    def arrays(self, name: str, note: str = "", **a):
        """Raw data that is no table (grids, matrices): npz only."""
        np.savez_compressed(self.dir / f"raw/{name}.npz", **a)
        self.spec["tables"][name] = dict(rows=None, note=note, columns={k: dict(type=str(np.asarray(v).dtype), shape=list(np.shape(v)), unit="", about="") for k, v in a.items()})
        return self

    def metric(self, key: str, table: str, column: str, how: str, by: str | None = None, unit: str = "", label: str = "", better: str = "", reference: str = ""):
        """A number from a raw column: how = a stat(), for each value of `by`. reference: the group the others are compared with."""
        stat([1.0, 2.0], how), self.data[table][column]
        self.spec["metrics"].append(dict(key=key, table=table, column=column, how=how, by=by, unit=unit, label=label or key, better=better, reference=reference))
        return self

    def chart(self, kind: str, table: str = "", x: str = "", y: str = "", by: str | None = None, title: str = "", xlabel: str = "", ylabel: str = "", metric: str = "", only=()):
        """bars: a metric over its groups; curve: the share of rows below a value (y); scatter: x against y; line: x against y, joined. only: these groups (at most 8 in one chart, one colour each)."""
        if kind not in ("bars", "curve", "scatter", "line"):
            raise ValueError(f"chart {kind}: bars, curve, scatter or line")
        if kind != "bars":
            have = [g for g, _ in groups(self.data[table], by)]
            if miss := [g for g in only if g not in have]:
                raise ValueError(f"chart {title}: no group {', '.join(miss)}")
            if len(only or have) > 8:
                raise ValueError(f"chart {title}: {len(have)} lines are too many to tell apart, name up to 8 with only=")
        self.spec["charts"].append(dict(kind=kind, table=table, x=x, y=y, by=by, title=title, xlabel=xlabel, ylabel=ylabel, metric=metric, only=list(only)))
        return self

    def finding(self, text: str):
        """What the run says, in words, and what it does not say."""
        self.spec["findings"].append(text)
        return self

    # ---- the end of the run ----
    def _code(self):
        out = {}
        for m in list(sys.modules.values()):
            f = getattr(m, "__file__", None)
            if f and Path(f).suffix == ".py" and Path(f).resolve().is_relative_to(ROOT) and Path(f).is_file():      # (some packages name files that are not there)
                p = Path(f).resolve()
                q = self.dir / "code" / _rel(p)
                q.parent.mkdir(parents=True, exist_ok=True)
                shutil.copyfile(p, q)
                out[_rel(p)] = sha(p)
        return dict(sorted(out.items()))

    def finish(self, error: str = ""):
        import importlib.metadata as md
        inp = {}
        for p in self.inputs:
            small = p.stat().st_size <= COPY_LIMIT
            if small:
                q = self.dir / "inputs" / _rel(p)
                q.parent.mkdir(parents=True, exist_ok=True)
                shutil.copyfile(p, q)
            inp[_rel(p)] = dict(sha256=sha(p), bytes=p.stat().st_size, copied=small)
        self.spec.update(ended=datetime.datetime.now().astimezone().isoformat(timespec="seconds"), seconds=round(time.time() - self.t0, 1), error=error, inputs=inp,
                         command=[_rel(sys.argv[0]) if Path(sys.argv[0]).exists() else sys.argv[0], *sys.argv[1:]])
        _dump(self.dir / "settings.json", self.spec)                             # (first: whatever fails below, the raw data keeps its settings)
        code = self._code()
        env = dict(python=platform.python_version(), system=platform.system(), release=platform.release(), machine=platform.machine(), cpu=_cpu(), cores=os.cpu_count(),
                   packages={d.metadata["Name"]: d.version for d in sorted(md.distributions(), key=lambda d: (d.metadata["Name"] or "").lower()) if d.metadata["Name"] and d.metadata["Name"].lower() in WATCH},
                   variables={k: os.environ[k] for k in ("OMP_NUM_THREADS", "OPENBLAS_NUM_THREADS", "PYTHONHASHSEED") if k in os.environ},
                   git=dict(commit=_git("rev-parse", "HEAD"), branch=_git("rev-parse", "--abbrev-ref", "HEAD"), code_not_committed=_dirty(code)), code_sha256=code)
        _dump(self.dir / "settings.json", self.spec), _dump(self.dir / "environment.json", env)
        if not error:
            try:
                build(self.dir)
            except ImportError as e:                                         # (a simulator's Python without the report packages)
                print(f"no reports here ({e}); make them elsewhere: python tools/exprec.py report {self.dir.name}")
        else:
            failed(self.dir, self.spec)
        seal(self.dir)
        index()


WATCH = {"numpy", "scipy", "mujoco", "pin", "libpinocchio", "coal", "trimesh", "plotly", "xlsxwriter", "pandas", "isaacsim", "robotnode", "pydantic", "pyyaml", "matplotlib", "torch"}


def _cpu() -> str:
    try:
        return next(x.split(":", 1)[1].strip() for x in open("/proc/cpuinfo", encoding="utf-8") if x.startswith("model name"))
    except (OSError, StopIteration):
        return platform.processor()


def _dirty(code: dict) -> list[str]:
    """The run's source files that differ from the last commit, or are not in git."""
    s = {x[3:].strip('"') for x in _git("status", "--porcelain", "--untracked-files=all").splitlines()}
    return sorted(f for f in code if f in s)


class _Tee:
    def __init__(self, a, b):
        self.a, self.b = a, b

    def write(self, s):
        self.a.write(s), self.b.write(s.replace(str(Path.home()), "~"))           # (no user name in the record)
        return len(s)

    def flush(self):
        self.a.flush(), self.b.flush()

    def __getattr__(self, k):
        return getattr(self.a, k)


@contextlib.contextmanager
def run(name: str, question: str = "", settings: dict | None = None, inputs=(), note: str = "", home: Path | None = None):
    """A recorded run: `with run(...) as x`. An error ends the run; what was saved until then stays, marked as failed."""
    if not re.fullmatch(r"[a-z0-9][a-z0-9-]*", name):
        raise ValueError("a run's name: small letters, digits, hyphens")
    base = Path(home or os.environ.get("EXPREC_HOME") or HOME)
    d = base / f"{datetime.datetime.now():%Y%m%d-%H%M%S}_{name}"
    d.mkdir(parents=True)
    x, old = Run(name, question, settings or {}, inputs, d, note), sys.stdout
    with open(d / "log.txt", "w", encoding="utf-8", newline="\n") as log:
        sys.stdout = _Tee(old, log)
        try:
            yield x
        except BaseException as e:
            sys.stdout = old
            log.flush()
            x.finish(f"{type(e).__name__}: {e}")
            raise
        finally:
            sys.stdout = old
    x.finish()
    print("recorded:", _rel(d))


# ---- reading a run ----
def load(d) -> tuple[dict, dict]:
    """(settings.json, {table: {column: array}}) from the npz files."""
    d = Path(d)
    spec = json.loads((d / "settings.json").read_text(encoding="utf-8"))
    out = {}
    for n in spec["tables"]:
        with np.load(d / f"raw/{n}.npz", allow_pickle=False) as z:
            out[n] = {k: z[k] for k in z.files}
    return spec, out


def evaluate(spec: dict, data: dict) -> list[dict]:
    """The metrics from the raw tables: one row a metric and group."""
    rows = []
    for m in spec["metrics"]:
        t = data[m["table"]]
        G = [(g, s, stat(t[m["column"]][s], m["how"])) for g, s in groups(t, m["by"])]
        ref = next((v for g, _, v in G if g == m["reference"]), None)
        for g, s, v in G:
            rows.append(dict(metric=m["key"], label=m["label"], group=g, value=v, unit=m["unit"], change_pct=100 * (v / ref - 1) if ref and v is not None else None, how=m["how"], table=m["table"], column=m["column"],
                             first_row=s.start, last_row=s.stop - 1, better=m["better"]))
    return rows


def build(d) -> None:
    """metrics.csv, report.html, report.xlsx, README.md from the saved raw data."""
    d = Path(d)
    spec, data = load(d)
    env, M = json.loads((d / "environment.json").read_text(encoding="utf-8")), evaluate(spec, data)
    with open(d / "metrics.csv", "w", newline="", encoding="utf-8") as f:
        w = csv.DictWriter(f, ["metric", "label", "group", "value", "unit", "change_pct", "how", "table", "column", "first_row", "last_row", "better"], lineterminator="\n")
        w.writeheader(), w.writerows(M)
    for n, t in data.items():                                                   # (a copy from git has no csv: git keeps the npz)
        if spec["tables"][n]["rows"] is not None and not (d / f"raw/{n}.csv").is_file():
            _csv(d / f"raw/{n}.csv", t)
    html(d, spec, data, M, env), excel(d, spec, data, M, env), readme(d, spec, M, env)


def failed(d, spec) -> None:
    """The page of a run that ended with an error: why, and what was saved."""
    T = "\n".join(f"- `raw/{n}`" for n in spec["tables"]) or "- nothing"
    (Path(d) / "README.md").write_text(f"# {spec['name']} (failed)\n\n**Question:** {spec['question'] or '–'}\n\n**Error:** `{spec['error'][:300]}`\n\nNo results are taken from this run. Saved raw data:\n\n{T}\n", encoding="utf-8", newline="\n")


def seal(d) -> None:
    d = Path(d)
    _dump(d / "manifest.json", dict(run=d.name, files={p.relative_to(d).as_posix(): dict(sha256=sha(p), bytes=p.stat().st_size) for p in sorted(d.rglob("*")) if p.is_file() and p.name != "manifest.json"}))


MADE = re.compile(r"report\.(html|xlsx)|README\.md|metrics\.csv|raw/[^/]+\.csv")          # what `report` makes from the rest


def reseal(d) -> None:
    """After `report`: new sums for the files it makes, the others as they were."""
    d = Path(d)
    M = json.loads((d / "manifest.json").read_text(encoding="utf-8"))
    for p in sorted(d.rglob("*")):
        f = p.relative_to(d).as_posix()
        if p.is_file() and MADE.fullmatch(f):
            M["files"][f] = dict(sha256=sha(p), bytes=p.stat().st_size)
    M["reports_made"] = datetime.datetime.now().astimezone().isoformat(timespec="seconds")
    _dump(d / "manifest.json", M)


def _fmt(v) -> str:
    return "–" if v is None else f"{v:,.0f}" if abs(v) >= 1000 else f"{v:.4g}"


def _facts(d, spec, env) -> list[tuple[str, str]]:
    g = env["git"]
    return [("Run", Path(d).name), ("Question", spec["question"]), ("Started", spec["started"]), ("Duration", f"{spec['seconds']} s"), ("Command", " ".join(spec["command"])),
            ("Code", f"commit {g['commit'][:10] or '?'}" + (f", {len(g['code_not_committed'])} of {len(env['code_sha256'])} source files not committed (copies in code/)" if g["code_not_committed"] else ", all committed")),
            ("Python", env["python"] + ", " + ", ".join(f"{k} {v}" for k, v in env["packages"].items())), ("Computer", f"{env['cpu']}, {env['system']}"), ("Note", spec.get("note") or "–")]


def readme(d, spec, M, env) -> None:
    L = [f"# {spec['name']}", "", f"**Question:** {spec['question'] or '–'}", ""]
    if spec["findings"]:
        L += ["## What it says", "", *[f"- {x}" for x in spec["findings"]], ""]
    L += ["## Results", "", "| Metric | Group | Value | Unit | Change | How |", "|---|---|---|---|---|---|"]
    L += [f"| {m['label']} | {m['group']} | {_fmt(m['value'])} | {m['unit']} | {'' if m['change_pct'] is None else format(m['change_pct'], '+.1f') + ' %'} | {m['how']} of `{m['table']}.{m['column']}` |" for m in M]
    L += ["", "## Record", "", *[f"- **{k}:** {v}" for k, v in _facts(d, spec, env)], "", "## Settings", "", "```json", json.dumps(spec["settings"], indent=1, ensure_ascii=False), "```", "",
          "## Do it again", "", "```", f"python tools/exprec.py verify {Path(d).name}", f"python tools/exprec.py rerun {Path(d).name}", "```", ""]
    (Path(d) / "README.md").write_text("\n".join(L), encoding="utf-8", newline="\n")


# ---- the charts' points, the same for both reports ----
def points(spec, data, M, c) -> list[tuple[str, list, list]]:
    """[(group, x, y)] of a chart."""
    if c["kind"] == "bars":
        R = [m for m in M if m["metric"] == c["metric"]]
        return [("", [m["group"] for m in R], [m["value"] for m in R])]
    t, out = data[c["table"]], []
    for g, s in _shown(t, c):
        y = np.asarray(t[c["y"]][s], float)
        if c["kind"] == "curve":
            q = np.linspace(0, 100, 41)
            y = y[~np.isnan(y)]
            out.append((g, np.percentile(y, q).tolist() if len(y) else [], q.tolist()))
        else:
            out.append((g, np.asarray(t[c["x"]][s]).tolist(), y.tolist()))
    return out


def _shown(t, c):
    G = groups(t, c["by"])
    return [x for x in G if x[0] in c["only"]] if c.get("only") else G


def _axes(spec, c):
    if c["kind"] == "bars":
        m = next(m for m in spec["metrics"] if m["key"] == c["metric"])
        return c["xlabel"], c["ylabel"] or f"{m['label']} ({m['unit']})"
    col = spec["tables"][c["table"]]["columns"]
    name = lambda k: f"{col[k]['about'] or k}" + (f" ({col[k]['unit']})" if col[k]["unit"] else "")  # noqa: E731
    return (c["xlabel"] or name(c["y"]), c["ylabel"] or "share of the rows below (%)") if c["kind"] == "curve" else (c["xlabel"] or name(c["x"]), c["ylabel"] or name(c["y"]))


def html(d, spec, data, M, env) -> None:
    import html as H

    import plotly.graph_objects as go
    E, P = H.escape, []
    for i, c in enumerate(spec["charts"]):
        f = go.Figure()
        for k, (g, x, y) in enumerate(points(spec, data, M, c)):
            col = COLOURS[k % len(COLOURS)]
            if c["kind"] == "bars":
                f.add_bar(x=x, y=y, marker_color=COLOURS[0], text=[_fmt(v) for v in y], textposition="outside", cliponaxis=False)
            else:
                mode = "markers" if c["kind"] == "scatter" else "lines" if c["kind"] == "curve" else "lines+markers"
                f.add_trace((go.Scattergl if len(x) > 3000 else go.Scatter)(x=x, y=y, mode=mode, name=g, marker=dict(color=col, size=5, opacity=.55 if c["kind"] == "scatter" else 1), line=dict(color=col, width=2)))
        ax, ay = _axes(spec, c)
        f.update_layout(title=c["title"], template="plotly_white", height=430, font_family="Arial", margin=dict(l=60, r=20, t=60, b=50), showlegend=c["kind"] != "bars" and len(f.data) > 1, xaxis_title=ax, yaxis_title=ay)
        P.append(f.to_html(full_html=False, include_plotlyjs=(i == 0), div_id=f"chart{i}"))
    tr = lambda c, tag="td": "<tr>" + "".join(f"<{tag}>{x}</{tag}>" for x in c) + "</tr>"  # noqa: E731
    head = tr(["Metric", "Group", "Value", "Unit", "Change", "How it is calculated"], "th")
    res = "".join(tr([E(m["label"]), E(m["group"]), f"<b>{_fmt(m['value'])}</b>", E(m["unit"]), "" if m["change_pct"] is None else f"{m['change_pct']:+.1f} %", f"{E(m['how'])} of {E(m['table'])}.{E(m['column'])}, rows {m['first_row'] + 1} to {m['last_row'] + 1}"]) for m in M)
    tab = "".join(f"<h3>{E(n)}</h3><p>{t['rows'] if t['rows'] is not None else 'arrays'}{' rows' if t['rows'] is not None else ''}. {E(t['note'])} Files: <code>raw/{E(n)}.npz</code>{f', <code>raw/{E(n)}.csv</code>' if t['rows'] is not None else ''}</p><table>"
                  + tr(["Column", "Unit", "Meaning", "Type"], "th") + "".join(tr([f"<code>{E(k)}</code>", E(v["unit"]), E(v["about"]), E(v["type"])]) for k, v in t["columns"].items()) + "</table>" for n, t in spec["tables"].items())
    find = "<ul>" + "".join(f"<li>{E(x)}</li>" for x in spec["findings"]) + "</ul>" if spec["findings"] else ""
    page = f"""<!DOCTYPE html><html lang="en"><head><meta charset="utf-8"><meta name="viewport" content="width=device-width, initial-scale=1"><title>{E(spec['name'])}</title><style>
body{{font:15px/1.5 Arial,sans-serif;color:#1a1a1a;max-width:1050px;margin:24px auto;padding:0 16px}}h1{{margin-bottom:4px}}h2{{margin-top:34px;border-bottom:1px solid #ddd;padding-bottom:4px}}
.t{{overflow-x:auto}}table{{border-collapse:collapse;font-size:14px;margin:8px 0}}th,td{{border-bottom:1px solid #e3e3e3;padding:5px 10px;text-align:left;vertical-align:top}}th{{background:#f3f4f6}}code{{background:#f3f4f6;padding:1px 4px}}pre{{background:#f3f4f6;padding:10px;overflow-x:auto}}</style></head><body>
<h1>{E(spec['name'])}</h1><p>{E(spec['question'])}</p>{f'<h2>What it says</h2>{find}' if find else ''}<h2>Results</h2><div class="t"><table>{head}{res}</table></div><h2>Charts</h2>{''.join(P) or '<p>none</p>'}
<h2>Raw data</h2><div class="t">{tab}</div><h2>Settings</h2><pre>{E(json.dumps(spec['settings'], indent=1, ensure_ascii=False))}</pre><h2>Record</h2><div class="t"><table>{''.join(tr([E(k), E(v)]) for k, v in _facts(d, spec, env))}</table></div>
<h3>Input files</h3><div class="t"><table>{tr(['File', 'SHA-256', 'Copied'], 'th')}{''.join(tr([E(k), f"<code>{v['sha256'][:16]}…</code>", 'yes' if v['copied'] else 'no']) for k, v in spec['inputs'].items())}</table></div></body></html>"""
    (Path(d) / "report.html").write_text(page, encoding="utf-8", newline="\n")


# ---- Excel ----
def _formula(m: dict, sheet: str, col: str) -> str:
    """The metric as an Excel formula over its rows of the raw sheet (row 1: the names)."""
    r, h = f"'{sheet}'!${col}${m['first_row'] + 2}:${col}${m['last_row'] + 2}", m["how"]
    if re.fullmatch(r"p[\d.]+", h):
        return f"=PERCENTILE({r},{float(h[1:]) / 100:g})"
    if s := re.fullmatch(r"share(>=|<=)(-?[\d.]+)", h):
        return f'=100*COUNTIF({r},"{s[1]}{s[2]}")/COUNT({r})'
    return {"mean": f"=AVERAGE({r})", "median": f"=MEDIAN({r})", "min": f"=MIN({r})", "max": f"=MAX({r})", "sd": f"=STDEV({r})", "count": f"=COUNT({r})", "rms": f"=SQRT(SUMSQ({r})/COUNT({r}))"}[h]


def excel(d, spec, data, M, env) -> None:
    import xlsxwriter
    from xlsxwriter.utility import xl_col_to_name as cn
    W = xlsxwriter.Workbook(str(Path(d) / "report.xlsx"), dict(nan_inf_to_errors=False))
    W.set_calc_mode("auto")
    F = lambda **k: W.add_format({"font_name": "Arial", "font_size": 10, **k})  # noqa: E731
    W.formats[0].set_font_name("Arial"), W.formats[0].set_font_size(10)
    base, bold, title, head, num, pct, wrap, link = F(), F(bold=True), F(bold=True, font_size=16), F(bold=True, bg_color="#E8ECF1", border=1, border_color="#C9CFD6", text_wrap=True, valign="top"), F(num_format="0.000"), F(num_format='+0.0" %";-0.0" %"'), F(text_wrap=True, valign="top"), F(font_color="#1F5FA8")
    S, G, T = W.add_worksheet("Summary"), W.add_worksheet("Charts"), W.add_worksheet("Settings")
    big = {n for n, t in spec["tables"].items() if t["rows"] is None or t["rows"] > EXCEL_ROWS}
    names, cols = {}, {}
    for n in spec["tables"]:                                              # Excel: 31 letters, no two alike
        s = re.sub(r"[\[\]:*?/\\']", "_", n)[:27]
        names[n] = "raw " + s if ("raw " + s) not in names.values() else f"raw {s[:24]}{len(names)}"
    for n, t in data.items():
        if n in big:
            continue
        w, meta = W.add_worksheet(names[n]), spec["tables"][n]["columns"]
        cols[n] = {k: cn(i) for i, k in enumerate(t)}
        for i, (k, v) in enumerate(t.items()):
            w.write(0, i, k, head)
            w.write_comment(0, i, f"{meta[k]['about'] or k}" + (f", {meta[k]['unit']}" if meta[k]["unit"] else ""))
            w.set_column(i, i, max(10, min(28, max(len(k), max((len(str(x)) for x in v[:50]), default=0) if v.dtype.kind in "US" else 0) + 2)))
            if v.dtype.kind in "US":
                w.write_column(1, i, v.tolist(), base)
            else:
                ok = np.isfinite(v.astype(float))
                if ok.all():
                    w.write_column(1, i, v.tolist(), base)
                else:
                    for r, (x, o) in enumerate(zip(v.tolist(), ok), 1):         # not a number: an empty cell, as in the formulas
                        if o:
                            w.write_number(r, i, x, base)
        w.freeze_panes(1, 0)
        w.autofilter(0, 0, spec["tables"][n]["rows"], len(t) - 1)
    # the summary: every metric as a formula beside Python's number
    S.set_column(0, 0, 44), S.set_column(1, 1, 34), S.set_column(2, 6, 14), S.set_column(7, 7, 60)
    S.write(0, 0, spec["name"], title), S.write(1, 0, spec["question"], base)
    r = 3
    for x in spec["findings"]:
        S.write(r, 0, "• " + x, base)
        r += 1
    r += 1
    S.write_row(r, 0, ["Metric", "Group", "Excel formula", "Unit", "Change", "Python", "Difference", "How"], head)
    cell, r0 = {}, r + 1
    for i, m in enumerate(M):
        q = r0 + i
        S.write(q, 0, m["label"], base), S.write(q, 1, m["group"], base), S.write(q, 3, m["unit"], base)
        live = m["table"] in cols and m["value"] is not None
        if live:
            S.write_formula(q, 2, _formula(m, names[m["table"]], cols[m["table"]][m["column"]]), num, m["value"])
            S.write_formula(q, 6, f"=C{q + 1}-F{q + 1}", F(num_format="0.0E+00"), 0)
        elif m["value"] is not None:
            S.write_number(q, 2, m["value"], num), S.write(q, 6, "raw table too long for Excel", base)
        if m["value"] is not None:
            S.write_number(q, 5, m["value"], num)
        cell[m["metric"], m["group"]] = q
        S.write(q, 7, f"{m['how']} of {m['table']}.{m['column']}, rows {m['first_row'] + 2} to {m['last_row'] + 2}", base)
    for k in spec["metrics"]:
        if k["reference"]:
            b = cell[k["key"], k["reference"]]
            for m in M:
                if m["metric"] == k["key"] and m["value"] is not None:
                    q = cell[m["metric"], m["group"]]
                    S.write_formula(q, 4, f"=100*(C{q + 1}/C{b + 1}-1)", pct, m["change_pct"] or 0)
    S.freeze_panes(r0, 0)
    q = r0 + len(M) + 1
    S.write(q, 0, "The third column is calculated by Excel from the raw sheets; \"Python\" is the number of the Python report. Both must agree.", F(italic=True, font_color="#555555"))
    for i, (k, v) in enumerate(_facts(d, spec, env)):
        S.write(q + 2 + i, 0, k, bold), S.write(q + 2 + i, 1, v, base)
    # settings, columns, inputs, versions
    T.set_column(0, 0, 40), T.set_column(1, 1, 26), T.set_column(2, 2, 60), T.set_column(3, 3, 16)

    def flat(v, k=""):
        return [p for a, b in v.items() for p in flat(b, f"{k}.{a}" if k else a)] if isinstance(v, dict) and v else [(k, v if isinstance(v, (int, float, str)) and not isinstance(v, bool) else json.dumps(v, ensure_ascii=False))]
    r = 0
    for h, H, R in (("Settings", ["Name", "Value"], flat(spec["settings"])), ("Columns of the raw data", ["Table.column", "Unit", "Meaning", "Type"], [(f"{n}.{k}", v["unit"], v["about"], v["type"]) for n, t in spec["tables"].items() for k, v in t["columns"].items()]),
                    ("Input files", ["File", "Bytes", "SHA-256"], [(k, v["bytes"], v["sha256"]) for k, v in spec["inputs"].items()]), ("Source files", ["File", "Committed", "SHA-256"], [(k, "no" if k in env["git"]["code_not_committed"] else "yes", v) for k, v in env["code_sha256"].items()]),
                    ("Software", ["Package", "Version"], [("python", env["python"]), *env["packages"].items()])):
        T.write(r, 0, h, title), T.write_row(r + 1, 0, H, head)
        for i, x in enumerate(R):
            T.write_row(r + 2 + i, 0, x, base)
        r += len(R) + 4
    # charts, on the raw sheets and the summary's formulas; curves on a sheet of percentiles made by formulas
    C, at = None, 0
    for i, c in enumerate(spec["charts"]):
        P, ax_ = points(spec, data, M, c), _axes(spec, c)
        ch = W.add_chart(dict(type="column") if c["kind"] == "bars" else dict(type="scatter", **({} if c["kind"] == "scatter" else dict(subtype="straight" if c["kind"] == "curve" else "straight_with_markers"))))
        if c["kind"] == "bars":
            R = [cell[m["metric"], m["group"]] for m in M if m["metric"] == c["metric"]]
            ch.add_series(dict(name=c["title"], categories=["Summary", R[0], 1, R[-1], 1], values=["Summary", R[0], 2, R[-1], 2], fill=dict(color=COLOURS[0]), gap=60, data_labels=dict(value=True, num_format="0.00" if max((abs(v) for v in P[0][2] if v is not None), default=0) < 10 else "0.0", font=dict(name="Arial"))))
        elif c["table"] in cols:
            t = data[c["table"]]
            for k, (g, s) in enumerate(_shown(t, c)):
                col = COLOURS[k % len(COLOURS)]
                sh, X = names[c["table"]], cols[c["table"]]
                if c["kind"] == "curve":
                    if C is None:
                        C = W.add_worksheet("Curve data")
                    C.write_row(0, at, [f"{c['title']}: {g}", "%"], head), C.set_column(at, at, 24)
                    rg = f"'{sh}'!${X[c['y']]}${s.start + 2}:${X[c['y']]}${s.stop + 1}"
                    for j, (x, y) in enumerate(zip(P[k][1], P[k][2])):
                        C.write_number(j + 1, at + 1, y, base), C.write_formula(j + 1, at, f"=PERCENTILE({rg},{cn(at + 1)}{j + 2}/100)", num, x)
                    ref = dict(categories=["Curve data", 1, at, 41, at], values=["Curve data", 1, at + 1, 41, at + 1])
                    at += 2
                else:
                    ref = dict(categories=f"='{sh}'!${X[c['x']]}${s.start + 2}:${X[c['x']]}${s.stop + 1}", values=f"='{sh}'!${X[c['y']]}${s.start + 2}:${X[c['y']]}${s.stop + 1}")
                mk = dict(type="circle", size=3, fill=dict(color=col, transparency=40), border=dict(none=True)) if c["kind"] != "curve" else dict(type="none")
                ch.add_series(dict(name=g, **ref, marker=mk, **({} if c["kind"] == "scatter" else dict(line=dict(color=col, width=2)))))
        else:
            G.write(i * 24, 0, f"{c['title']}: the table is too long for Excel, see report.html", base)
            continue
        ch.set_title(dict(name=c["title"], name_font=dict(name="Arial", size=13), overlay=False)), ch.set_size(dict(width=860, height=430)), ch.set_chartarea(dict(border=dict(none=True)))
        ch.set_x_axis(dict(name=ax_[0], name_font=dict(name="Arial", size=10, bold=False), num_font=dict(name="Arial"), num_format="General", major_gridlines=dict(visible=False)))
        ch.set_y_axis(dict(name=ax_[1], name_font=dict(name="Arial", size=10, bold=False), num_font=dict(name="Arial"), num_format="General", major_gridlines=dict(visible=True, line=dict(color="#E3E6EA")), **(dict(max=100, min=0) if c["kind"] == "curve" else {})))
        ch.set_legend(dict(none=True) if c["kind"] == "bars" or len(P) < 2 else dict(position="bottom", font=dict(name="Arial")))
        G.insert_chart(i * 23, 0, ch)
    W.set_properties(dict(title=spec["name"], comments=f"run {Path(d).name}"))
    W.close()


# ---- the command line ----
def find(r) -> Path:
    base = Path(os.environ.get("EXPREC_HOME") or HOME)
    p = Path(r) if Path(r).is_dir() else base / r
    if not p.is_dir():
        c = sorted(q for q in base.glob("*") if q.is_dir() and q.name.split("_", 1)[-1] == r)
        if not c:
            raise SystemExit(f"no run {r}")
        p = c[-1]
    return p


def verify(d) -> list[str]:
    """What is wrong with a run: changed or missing files, csv or metrics that do not follow from the npz."""
    d, bad = Path(d), []
    M = json.loads((d / "manifest.json").read_text(encoding="utf-8"))["files"]
    for f, x in M.items():
        if not (d / f).is_file():
            if not MADE.fullmatch(f):                                          # (those can be made again: `report`)
                bad.append(f"missing: {f}")
        elif sha(d / f) != x["sha256"]:
            bad.append(f"changed since the run: {f}")
    bad += [f"not in the manifest: {p.relative_to(d).as_posix()}" for p in d.rglob("*") if p.is_file() and p.name != "manifest.json" and p.relative_to(d).as_posix() not in M]
    if any(b.startswith("missing: raw/") for b in bad):
        return bad
    spec, data = load(d)
    for n, t in data.items():
        if spec["tables"][n]["rows"] is None or not (d / f"raw/{n}.csv").is_file():
            continue
        with open(d / f"raw/{n}.csv", newline="", encoding="utf-8") as f:
            R = list(csv.reader(f))
        for i, (k, v) in enumerate(t.items()):
            c = [r[i] for r in R[1:]]
            same = c == [str(x) for x in v.tolist()] if v.dtype.kind in "USb" else np.array_equal(np.array(c, float), v.astype(float), equal_nan=True)
            if not same:
                bad.append(f"{n}.{k}: csv and npz differ")
    if (d / "metrics.csv").is_file():
        with open(d / "metrics.csv", newline="", encoding="utf-8") as f:
            for a, b in zip(csv.DictReader(f), evaluate(spec, data)):
                if (a["value"] == "") != (b["value"] is None) or (b["value"] is not None and not np.isclose(float(a["value"]), b["value"], rtol=1e-12, atol=0)):
                    bad.append(f"metric {a['metric']}, {a['group']}: {a['value']} in the file, {b['value']} from the raw data")
    return bad


def compare(a, b, show=12) -> bool:
    """Two runs of one experiment: settings, code, inputs, raw data, metrics. True: the same raw data."""
    (sa, da), (sb, db) = load(a), load(b)
    ea, eb = (json.loads((Path(x) / "environment.json").read_text(encoding="utf-8")) for x in (a, b))
    diff = lambda x, y: sorted(k for k in {*x, *y} if x.get(k) != y.get(k))  # noqa: E731
    print("settings differ:", diff(sa["settings"], sb["settings"]) or "no")
    print("input files differ:", diff({k: v["sha256"] for k, v in sa["inputs"].items()}, {k: v["sha256"] for k, v in sb["inputs"].items()}) or "no")
    print("source files differ:", diff(ea["code_sha256"], eb["code_sha256"]) or "no")
    print("versions differ:", diff(ea["packages"] | {"python": ea["python"]}, eb["packages"] | {"python": eb["python"]}) or "no")
    same = True
    for n in sorted({*da, *db}):
        for k in sorted({*da.get(n, {}), *db.get(n, {})}):
            x, y = da.get(n, {}).get(k), db.get(n, {}).get(k)
            if x is None or y is None or x.shape != y.shape:
                print(f"  {n}.{k}: not in both, or another length"); same = False
            elif x.dtype.kind in "USb":
                if (x != y).any():
                    print(f"  {n}.{k}: {int((x != y).sum())} of {x.size} differ"); same = False
            elif not np.array_equal(x, y, equal_nan=True):
                print(f"  {n}.{k}: largest difference {np.nanmax(np.abs(x.astype(float) - y.astype(float))):.3g}"); same = False
    print("raw data:", "the same, bit for bit" if same else "differ")
    ma, mb = ({(m["metric"], m["group"]): m["value"] for m in evaluate(*x)} for x in ((sa, da), (sb, db)))
    D = sorted(((abs(mb[k] / ma[k] - 1) if ma[k] else abs(mb[k] - ma[k]), k) for k in ma if k in mb and None not in (ma[k], mb[k]) and ma[k] != mb[k]), reverse=True)
    for r, k in D[:show]:
        print(f"  {k[0]}, {k[1]}: {_fmt(ma[k])} -> {_fmt(mb[k])} ({100 * r:.2g} %)")
    print("metrics:", f"{len(D)} of {len(ma)} differ" if D else "the same")
    return same


def index() -> None:
    """research/experiments/INDEX.md and index.csv: every run."""
    base = Path(os.environ.get("EXPREC_HOME") or HOME)
    R = []
    for d in sorted((p for p in base.glob("*_*") if (p / "settings.json").is_file()), reverse=True):
        s, e = (json.loads((d / f).read_text(encoding="utf-8")) for f in ("settings.json", "environment.json"))
        R.append(dict(run=d.name, name=s["name"], question=s["question"], started=s["started"], seconds=s["seconds"], commit=e["git"]["commit"][:10], not_committed=len(e["git"]["code_not_committed"]), state="failed: " + s["error"] if s["error"] else "ok", rows=sum(t["rows"] or 0 for t in s["tables"].values())))
    if not R:
        return
    with open(base / "index.csv", "w", newline="", encoding="utf-8") as f:
        w = csv.DictWriter(f, list(R[0]), lineterminator="\n")
        w.writeheader(), w.writerows(R)
    L = ["# Experiments", "", "Made by `tools/exprec.py`; how to work with it: [GUIDE.md](GUIDE.md).", "", "| Run | Question | Rows | Time | Commit | State |", "|---|---|---|---|---|---|"]
    L += [f"| [{r['run']}]({r['run']}/README.md) | {r['question']} | {r['rows']:,} | {r['seconds']} s | {r['commit']}{' + ' + str(r['not_committed']) + ' files' if r['not_committed'] else ''} | {r['state']} |" for r in R]
    (base / "INDEX.md").write_text("\n".join(L) + "\n", encoding="utf-8", newline="\n")


def main(a) -> int:
    if not a or a[0] not in ("list", "verify", "report", "compare", "rerun"):
        print(__doc__)
        return 1
    if a[0] == "list":
        index()
        base = Path(os.environ.get("EXPREC_HOME") or HOME)
        print((base / "INDEX.md").read_text(encoding="utf-8") if (base / "INDEX.md").is_file() else "no runs")
    elif a[0] == "verify":
        rc = 0
        for r in a[1:] or [p.name for p in sorted((Path(os.environ.get("EXPREC_HOME") or HOME)).glob("*_*")) if (p / "manifest.json").is_file()]:
            bad = verify(find(r))
            print(f"{find(r).name}: " + ("ok" if not bad else "\n  ".join(["NOT OK", *bad])))
            rc |= bool(bad)
        return rc
    elif a[0] == "report":
        d = find(a[1])
        if bad := [b for b in verify(d) if not MADE.search(b) and not b.startswith("metric ")]:
            print("no reports: the run is not as it was recorded\n  " + "\n  ".join(bad))
            return 1
        build(d), reseal(d)
        print("made again:", _rel(d / "report.html"), _rel(d / "report.xlsx"))
    elif a[0] == "compare":
        return 0 if compare(find(a[1]), find(a[2])) else 1
    elif a[0] == "rerun":
        d = find(a[1])
        spec, before = json.loads((d / "settings.json").read_text(encoding="utf-8")), {p.name for p in d.parent.glob("*_*")}
        print("running:", " ".join(spec["command"]), flush=True)
        r = subprocess.run([sys.executable, *spec["command"]], cwd=ROOT)
        new = [p for p in sorted(d.parent.glob(f"*_{spec['name']}")) if p.name not in before]
        if r.returncode or not new:
            print("the run failed")
            return 2
        return 0 if compare(d, new[-1]) else 1
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
