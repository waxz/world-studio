"""The study runner: a spec in, results.json + report.md + figures out; the verdict arithmetic."""

import json
import shutil
import sys
from pathlib import Path

import pytest
import yaml

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "src"))

EX = Path(__file__).resolve().parents[2] / "examples" / "robots"


def test_retention_is_where_the_hybrid_sits_between_the_ends():
    from worldstudio.study import retention

    assert retention(10, 15, 20) == pytest.approx(0.5)
    assert retention(10, 10, 20) == 0.0 and retention(10, 20, 20) == 1.0
    assert retention(5, 5, 5) is None


def test_place_says_where_the_hybrid_sits_in_words():
    from worldstudio.study import place

    assert place(10, 15, 20, True) == "50 %"
    assert place(10, 25, 20, True) == "best of the three" and place(10, 5, 20, True) == "worst of the three"
    assert place(2, 1, 5, False) == "best of the three" and place(3, 3, 3, True) == "same for all"


def test_a_spec_is_checked_and_its_architectures_are_the_splits(tmp_path):
    from worldstudio.study import architectures, load_spec, main_names

    p = tmp_path / "s.yaml"
    p.write_text("name: t\nrobot: r.yaml\nmotors: {qdd: cubemars_ak80_8_kv60, high: {motor: pololu_nema17_42x38_2267, ratio: 50}}\narchitectures: {split_sweep: true, hybrid: 2}\n")
    spec = load_spec(p)
    assert spec["poses"]["samples"] == 300 and spec["motors"]["high"]["ratio"] == 50 and spec["robot"].endswith("r.yaml")
    a = architectures(spec, 6)
    assert [x["name"] for x in a] == ["all_qdd", "hybrid_5", "hybrid_4", "hybrid_3", "hybrid_2", "hybrid_1", "all_high"]
    assert [j["motor"] for j in a[4]["joints"]].count("cubemars_ak80_8_kv60") == 2 and main_names(spec, 6) == ("all_qdd", "hybrid_2", "all_high")
    p.write_text("name: t\nrobot: r.yaml\n")
    with pytest.raises(ValueError, match="motors"):
        load_spec(p)
    p.write_text("name: t\nrobot: r.yaml\nmotors: {qdd: x}\narchitectures: [{name: a, joints: [{motor: x}]}]\n")
    with pytest.raises(ValueError):
        architectures(load_spec(p), 6)


def test_a_study_runs_headless_and_writes_results_report_and_figures(tmp_path):
    pytest.importorskip("pinocchio")
    pytest.importorskip("matplotlib")
    from worldstudio.study import render, run

    for f in ("ur5e_reach.yaml", "ur5e_actuator.yaml"):
        shutil.copy(EX / f, tmp_path / f)
    shutil.copytree(EX / "ur5e", tmp_path / "ur5e")
    spec = {"name": "mini", "robot": "ur5e_reach.yaml", "motors": {"qdd": "cubemars_ak80_8_kv60", "high": {"motor": "pololu_nema17_42x38_2267", "ratio": 50}},
            "architectures": {"split_sweep": False, "hybrid": 3}, "conditions": [{"name": "same", "rated": 40}], "poses": {"samples": 100, "seed": 1},
            "ratio_sweep": {"motor": "pololu_nema17_42x38_2267", "ratios": [8, 50], "joints": "all"}, "sensitivity": {"motor_drag": [0.01, 0.04]},
            "verify": {"poses": 0}}
    (tmp_path / "mini.yaml").write_text(yaml.safe_dump(spec))
    out = run(tmp_path / "mini.yaml", tmp_path / "out", quiet=True)
    res = json.loads((out / "results.json").read_text())
    assert res["manifest"]["spec_sha"] and res["baseline_kg"] > 0 and {r["arch"] for r in res["runs"]} == {"all_qdd", "hybrid_3", "all_high"}
    by = {r["arch"]: r["metrics"] for r in res["runs"]}
    assert by["all_high"]["push_easiest"] > by["all_qdd"]["push_easiest"] and by["all_high"]["monitor_push"] > by["all_qdd"]["monitor_push"]
    assert by["all_high"]["drive_mass"] < by["hybrid_3"]["drive_mass"] < by["all_qdd"]["drive_mass"]
    for a in ("all_qdd", "all_high"):        # the safe-stop metrics: the monitor's least sensitive direction, the trapped hand
        assert by[a]["monitor_push"] >= by[a]["monitor_push_easiest"] and by[a]["clamp_peak"] > 0 and 0 < by[a]["clamp_left"] <= by[a]["clamp_peak"]
    assert by["all_qdd"]["clamp_left"] < by["all_high"]["clamp_left"]
    assert all(r["spread"]["payload_rated"] and len(r["spread"]["clamp_peak"]) == 2 and r["metrics"]["payload_rating"] <= r["metrics"]["payload_peak"] for r in res["runs"])
    assert len(res["ratio_sweep"]["rows"]) == 2 and len(res["sensitivity"]) == 6
    md = (out / "report.md").read_text(encoding="utf-8")
    assert "## Summary of findings" in md and "## 3. Safe stop" in md and "## 5. How many joints" in md and "**Table 3.**" in md and "Reproduce" in md and (out / "spec.yaml").is_file()
    assert " 0 %" not in md and "100 %)" not in md and "Appendix A" in md and "Appendix B" in md and "Appendix C" in md
    assert sorted(p.name for p in (out / "figures").glob("*.png")) == ["bars_same.png", "reach.png"]     # one bar figure per condition, the payload over reach; the trace only with the simulation
    (out / "report.md").unlink()
    render(out, quiet=True)                       # the report from results.json alone
    assert (out / "report.md").is_file()


def test_designs_take_joint_ranges_and_their_own_values(tmp_path):
    from robotnode.actuator_library import preset

    from worldstudio.study import architectures, joint_values, load_spec, roles

    p = tmp_path / "s.yaml"
    p.write_text(yaml.safe_dump({"robot": "r.yaml", "designs": [
        {"name": "a", "joints": {"all": {"motor": "cubemars_ak80_8_kv60"}}},
        {"name": "b", "label": "B", "joints": {"all": {"motor": "cubemars_ak80_8_kv60"}, "2-3": {"rated": 40, "mass": 1.2, "rotor_inertia": 1e-4}, "6": {"motor_rated": 2, "efficiency": 0.8}}},
        {"name": "c", "joints": {"1-6": {"ratio": 30, "rated": 30, "rotor_inertia": 2e-5, "friction": 1.5}}}], "reference": "b"}))
    spec = load_spec(p)
    a = {x["name"]: x for x in architectures(spec, 6)}
    assert a["b"]["label"] == "B" and a["b"]["joints"][1] == {"motor": "cubemars_ak80_8_kv60", "rated": 40, "mass": 1.2, "rotor_inertia": 1e-4}
    P = preset("cubemars_ak80_8_kv60")
    j = joint_values(a["b"]["joints"][1])
    assert j["rated_torque"] == 40 and j["peak_torque"] == P["peak_torque"] and j["mass"] == 1.2 and j["armature"] == pytest.approx(1e-4 * P["ratio"] ** 2)
    j6 = joint_values(a["b"]["joints"][5])
    assert j6["rated_torque"] == pytest.approx(2 * P["ratio"] * 0.8) and j6["efficiency"] == 0.8 and j6["overrides"] == ["efficiency", "motor_rated"]
    c = joint_values(a["c"]["joints"][0])           # no library motor: the values alone, peak = rated
    assert c["armature"] == pytest.approx(2e-5 * 900) and c["peak_torque"] == 30 and c["friction"] == 1.5 and c["efficiency"] == 0.9
    R = roles(spec, list(a), 6)
    assert R == {"shown": ["a", "b", "c"], "reference": "b", "between": None}
    for bad in ({"name": "x", "joints": {"1-3": {"motor": "cubemars_ak80_8_kv60"}}},            # joints 4-6 without a drive
                {"name": "x", "joints": {"all": {"motor": "cubemars_ak80_8_kv60", "torque": 3}}},   # an unknown key
                {"name": "x", "joints": {"all": {"ratio": 10}}}):                               # no motor and too little
        p.write_text(yaml.safe_dump({"robot": "r.yaml", "designs": [bad]}))
        with pytest.raises(ValueError):
            architectures(load_spec(p), 6)


def test_the_comparison_names_the_best_and_the_designs_no_other_beats():
    from worldstudio.study import METRICS, compare

    base = {k: 1.0 for k in METRICS}
    runs = [{"arch": "ref", "condition": "c", "metrics": {**base}},
            {"arch": "strong", "condition": "c", "metrics": {**base, "payload_rating": 2.0, "moment_hardest": 3.0}},     # more payload, harder to twist
            {"arch": "worse", "condition": "c", "metrics": {**base, "payload_rating": 1.0, "moment_hardest": 3.0, "monitor_push": 2.0}}]   # beaten by ref
    cmp = compare({"runs": runs, "roles": {"shown": ["ref", "strong", "worse"], "reference": "ref", "between": None}}, "c")
    assert cmp["rows"]["payload_rating"]["best"] == ["strong"] and cmp["rows"]["moment_hardest"]["best"] == ["ref"]
    assert cmp["rows"]["drive_mass"]["best"] == []                  # all the same: no best
    assert cmp["pareto"] == ["ref", "strong"] and cmp["beaten"] == {"worse": ["ref", "strong"]}
    assert cmp["vs_ref"]["strong"]["better"] == [{"key": "payload_rating", "rel": 1.0}] and cmp["vs_ref"]["strong"]["worse"] == [{"key": "moment_hardest", "rel": 2.0}]


def test_a_study_of_any_designs_runs_with_its_physics_checks(tmp_path):
    pytest.importorskip("pinocchio")
    pytest.importorskip("matplotlib")
    pytest.importorskip("mujoco")
    from worldstudio.study import run

    for f in ("ur5e_reach.yaml", "ur5e_actuator.yaml"):
        shutil.copy(EX / f, tmp_path / f)
    shutil.copytree(EX / "ur5e", tmp_path / "ur5e")
    spec = {"name": "gen", "robot": "ur5e_reach.yaml", "designs": [
        {"name": "qdd", "label": "QDD", "joints": {"all": {"motor": "cubemars_ak80_8_kv60", "rated": 150, "peak": 150}}},
        {"name": "geared", "joints": {"all": {"ratio": 100, "rated": 150, "rotor_inertia": 1e-5, "friction": 3.0, "efficiency": 0.7, "mass": 0.8}}}],
        "conditions": [{"name": "own"}], "poses": {"samples": 60, "seed": 1}, "verify": {"poses": 1}}
    (tmp_path / "gen.yaml").write_text(yaml.safe_dump(spec))
    out = run(tmp_path / "gen.yaml", tmp_path / "out", quiet=True)
    res = json.loads((out / "results.json").read_text())
    cmp = res["compare"]["own"]
    assert cmp["reference"] == "qdd" and res["verdicts"]["own"] == {} and "geared" in cmp["vs_ref"]
    assert cmp["rows"]["push_easiest"]["best"] == ["qdd"] and res["roles"]["between"] is None
    ver = res["verification"]
    assert len(ver["runs"]) == 2 and all(c["ok"] for r in ver["runs"] for c in r["checks"].values())
    md = (out / "report.md").read_text(encoding="utf-8")
    assert "## 4. Method and its check against simulation" in md and "**no**" not in md and "QDD (ref.)" in md and (out / "figures" / "bars_own.png").is_file()
    assert {"clamp peak", "clamp left"} <= set(ver["runs"][0]["checks"]) and (out / "figures" / "clamp.png").is_file() and "figures/clamp.png" in md


def test_the_studio_compares_any_designs_the_card_sends(tmp_path):
    pytest.importorskip("pinocchio")
    from worldstudio.study import _app

    for f in ("ur5e_reach.yaml", "ur5e_actuator.yaml"):
        shutil.copy(EX / f, tmp_path / f)
    shutil.copytree(EX / "ur5e", tmp_path / "ur5e")
    app = _app({"robot": str(tmp_path / "ur5e_reach.yaml")})
    designs = [{"name": "a", "label": "QDD", "joints": {"all": {"motor": "cubemars_ak80_8_kv60"}}},
               {"name": "b", "joints": {"all": {"motor": "cubemars_ak80_8_kv60"}, "4-6": {"motor": "pololu_nema17_42x38_2267", "ratio": 50}}}]
    r = app.action("drive_compare", {"designs": designs, "condition": {"rated": 150}, "poses": {"samples": 40, "seed": 1}, "verify": {"poses": 0}})
    assert r["compare"]["reference"] == "a" and r["condition"]["name"] == "same_rated" and r["labels"]["a"] == "QDD"
    assert r["compare"]["rows"]["moment_hardest"]["best"] == ["a"] and r["designs"][1]["joints"][5]["ratio"] == 50
    assert "## Summary of findings" in r["markdown"] and "QDD (ref.)" in r["markdown"] and r["verification"] is None and r["methods"]
    with pytest.raises(ValueError, match="designs"):
        app.action("drive_compare", {"designs": []})
    with pytest.raises(ValueError, match="unknown keys"):
        app.action("drive_compare", {"designs": [{"name": "x", "joints": {"all": {"motor": "cubemars_ak80_8_kv60", "torque": 3}}}]})

