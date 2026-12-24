"""tools/exprec.py: a run's folder holds everything, both reports follow from the raw data, a changed file is found, a rerun compares."""
import csv
import json
import sys
import types
from pathlib import Path

import numpy as np
import pytest

pytest.importorskip("plotly"), pytest.importorskip("xlsxwriter")
sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "tools"))
import exprec  # noqa: E402


@pytest.fixture
def home(tmp_path, monkeypatch):
    monkeypatch.setenv("EXPREC_HOME", str(tmp_path / "runs"))
    return tmp_path / "runs"


def make(home, name="demo", seed=0, tmp=None):
    rng = np.random.default_rng(seed)
    with exprec.run(name, question="which arm stops first?", settings=dict(seed=seed, nan=float("nan")), inputs=[Path(__file__)]) as x:
        print("hello log", Path.home() / "x")
        v = np.r_[rng.normal(50, 5, 40), rng.normal(40, 5, 60)]
        v[3] = np.nan
        x.table("stops", dict(arm=["A, old"] * 40 + ["B"] * 60, way_mm=v, k=np.arange(100)), units=dict(way_mm="mm"), about=dict(way_mm="way"))
        x.arrays("grid", g=np.eye(3))
        for h in ("p90", "median", "mean", "sd", "rms", "min", "max", "count", "share>=45"):
            x.metric(f"m_{h}", "stops", "way_mm", h, by="arm", unit="mm", reference="A, old")
        x.chart("bars", metric="m_p90", title="b"), x.chart("curve", "stops", y="way_mm", by="arm", title="c"), x.chart("scatter", "stops", x="k", y="way_mm", by="arm", title="s")
        x.finding("B is better")
    return sorted(home.glob(f"*_{name}"))[-1]


def test_a_run_is_complete_and_both_reports_follow_from_the_raw_data(home):
    openpyxl = pytest.importorskip("openpyxl")
    d = make(home)
    for f in ("settings.json", "environment.json", "manifest.json", "README.md", "metrics.csv", "report.html", "report.xlsx", "raw/stops.npz", "raw/stops.csv", "raw/grid.npz", "code/tools/exprec.py", "inputs/robotnode/tests/test_exprec.py"):
        assert (d / f).is_file(), f
    assert "hello log ~" in (d / "log.txt").read_text() and exprec.verify(d) == []
    spec, data = exprec.load(d)
    assert spec["settings"]["nan"] is None and str(Path.home()) not in (d / "settings.json").read_text() + (d / "environment.json").read_text()
    a = data["stops"]["way_mm"][:40]
    with open(d / "metrics.csv", newline="") as f:
        M = {(r["metric"], r["group"]): r for r in csv.DictReader(f)}
    assert float(M["m_p90", "A, old"]["value"]) == np.percentile(a[~np.isnan(a)], 90) and float(M["m_count", "A, old"]["value"]) == 39
    page = (d / "report.html").read_text(encoding="utf-8")
    assert "which arm stops first?" in page and page.count("Plotly.newPlot") >= 3 and "cdn.plot.ly/plotly" not in page.split("<body>")[1][:2000]
    w = openpyxl.load_workbook(d / "report.xlsx")
    S = w["Summary"]
    F = [r[2].value for r in S.iter_rows(min_row=1) if str(r[2].value).startswith("=")]
    assert len(F) == 18 and "=PERCENTILE('raw stops'!$B$2:$B$41,0.9)" in F and w["raw stops"]["B5"].value is None and w["raw stops"].max_row == 101
    v = openpyxl.load_workbook(d / "report.xlsx", data_only=True)["Summary"]           # readable without a calculation: Python's value is stored with the formula
    assert any(isinstance(r[2].value, float) for r in v.iter_rows(min_row=5))


def test_a_changed_number_is_found_and_the_reports_can_be_made_again(home):
    d = make(home)
    before = (d / "metrics.csv").read_bytes()
    (d / "report.html").unlink(), (d / "report.xlsx").unlink()
    exprec.main(["report", d.name])
    assert (d / "metrics.csv").read_bytes() == before and exprec.verify(d) == []
    p = d / "raw/stops.csv"
    s = p.read_text().splitlines()
    s[1] = s[1].rsplit(",", 2)[0] + ",49.0," + s[1].rsplit(",", 1)[1]
    p.write_text("\n".join(s) + "\n")
    bad = exprec.verify(d)
    assert any("changed since the run: raw/stops.csv" in b for b in bad) and any("csv and npz differ" in b for b in bad)
    assert exprec.main(["verify", d.name]) == 1
    # a copy from git: no csv, no reports; they are made again, the same metrics
    e = make(home, "copy")
    for f in ("raw/stops.csv", "report.html", "report.xlsx"):
        (e / f).unlink()
    assert exprec.verify(e) == [] and exprec.main(["report", e.name]) == 0 and (e / "raw/stops.csv").is_file() and exprec.verify(e) == []
    # changed raw numbers: no new report hides them
    with np.load(e / "raw/stops.npz") as z:
        t = {k: z[k] for k in z.files}
    t["way_mm"][0] += 1
    np.savez_compressed(e / "raw/stops.npz", **t)
    assert exprec.main(["report", e.name]) == 1 and any("changed since the run: raw/stops.npz" in b for b in exprec.verify(e))


def test_two_runs_compare_and_a_failed_run_keeps_its_data(home, capsys, monkeypatch):
    a, b, c = make(home, "one", 0), make(home, "two", 0), make(home, "three", 1)
    assert exprec.compare(a, b) and not exprec.compare(a, c)
    assert "largest difference" in capsys.readouterr().out
    with pytest.raises(RuntimeError):
        with exprec.run("broken") as x:
            x.table("t", dict(v=[1.0, 2.0]))
            raise RuntimeError("the simulator crashed")
    d = sorted(home.glob("*_broken"))[-1]
    assert "crashed" in json.loads((d / "settings.json").read_text())["error"] and np.load(d / "raw/t.npz")["v"].tolist() == [1, 2]
    assert "failed" in (home / "INDEX.md").read_text() and "crashed" in (d / "README.md").read_text(encoding="utf-8")
    # a package that names a source file that is not there (Isaac Sim does): the run is still recorded
    ghost = types.ModuleType("ghost")
    ghost.__file__ = str(exprec.ROOT / "_ops_not_there.py")
    monkeypatch.setitem(sys.modules, "ghost", ghost)
    assert exprec.verify(make(home, "ghost")) == []
    with pytest.raises(ValueError, match="sorted"):
        with exprec.run("mixed") as x:
            x.table("t", dict(g=["a", "b", "a"], v=[1.0, 2, 3]))
            x.metric("m", "t", "v", "mean", by="g")
