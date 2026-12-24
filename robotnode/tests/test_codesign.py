"""robotnode/codesign.py: the stop against a hand calculation and an integration, the metrics on real designs, the job's checks."""
from pathlib import Path

import numpy as np
import pytest

from robotnode.codesign import JOB, _share, job, stop_way
from robotnode.config import load

EX = Path(__file__).resolve().parents[2] / "examples"


def one(M, g, v, kp, kd, peak, J=1.0):
    a = lambda x: np.array([[x]], float)  # noqa: E731
    return float(stop_way(a(M)[None], a(g), np.array([[[J], [0.0], [0.0]]]), a(v), np.array([kp]), np.array([kd]), np.array([peak]))[0])


def test_the_stop_of_one_joint():
    # damping only, far from the limit: v M / kd
    assert one(1.0, 0.0, 0.2, 0.0, 10.0, 1e6) == pytest.approx(0.02, rel=0.01)
    # at the torque limit all the way: v^2 / 2a, a = (peak - |g|) / M moving down with the weight, (peak + |g|) / M moving up; times the lever
    assert one(1.0, 5.0, -1.0, 1e5, 1e5, 15.0, J=0.5) == pytest.approx(0.5 * 1 / (2 * 10), rel=0.02)
    assert one(1.0, 5.0, 1.0, 1e5, 1e5, 15.0) == pytest.approx(1 / (2 * 20), rel=0.02)
    # a weight above the limit: it cannot stop
    assert one(1.0, 20.0, -1.0, 100, 10, 15.0) == np.inf
    assert one(1.0, 15.05, 0.1, 100, 10, 15.0) == np.inf                       # also one it loses against slowly
    # a joint far too light for these gains in an explicit step: still finite
    assert one(1e-5, 0.0, 1.0, 60, 3, 14.0) < 1e-3
    # against a fine explicit integration, spring and damper with the limit reached at the start
    x, v, far, h = 0.0, 1.0, 0.0, 1e-6
    for _ in range(400000):
        v += h * (np.clip(-300 * x - 22 * v, -8, 8)) / 0.5
        x += h * v
        far = max(far, x)
    assert one(0.5, 0.0, 1.0, 300, 22, 8.0) == pytest.approx(far, rel=0.01)


def test_the_job_is_checked():
    assert job() == JOB and job({"load": 3})["load"] == 3.0
    for bad in ({"load": -1}, {"load": "x"}, {"zone_min": 0.5, "zone_max": 0.5}, {"nope": 1}, {"speed": float("nan")}):
        with pytest.raises(ValueError, match="job"):
            job(bad)
    v, pm = _share(np.r_[np.arange(100.0), np.nan], 90)
    assert v == pytest.approx(89.1) and 1 < pm < 6
    assert _share(np.r_[np.ones(50), np.full(50, np.inf)], 90) == (None, None)


def test_the_metrics_of_a_design():
    from robotnode.benchmark import run

    cfg = load(EX / "rebot_reference" / "rebot_reference.yaml")
    full, own, heavy = (run(cfg, "codesign", job=j) for j in ({"full_peak": True}, {}, {"full_peak": True, "load": 3.0}))
    f, o, w = ({k: m["value"] for k, m in r["metrics"].items()} for r in (full, own, heavy))
    # the talk's numbers of the reBot RS (docs/design-metrics.md, 96,000 poses): 2.45 kg, 98.6 mm, 42.6 mm, 0.68 m/s, 41 N
    assert f["load_kg"] == pytest.approx(2.45, rel=0.06) and f["stop_load_mm"] == pytest.approx(98.6, rel=0.06) and f["stop_empty_mm"] == pytest.approx(42.6, rel=0.05)
    assert f["top_speed"] == pytest.approx(0.68, abs=0.03) and f["press_n"] == pytest.approx(41, rel=0.05) and f["price_usd"] == 3 * 239 + 3 * 125
    assert all(full["checks"].values()) and full["conditions"] == {} and full["metrics"]["load_kg"]["pm"] > 0
    assert o["load_kg"] < f["load_kg"] and o["stop_load_mm"] > f["stop_load_mm"] and any("85 %" in n for n in own["notes"])   # the driver's 85 %
    assert w["stop_load_mm"] > f["stop_load_mm"] and not heavy["checks"]["load_kg"]
    m = full["maps"]
    assert len(m["load_kg"]) == len(m["stop_mm"]) and np.nanmax(np.array(m["load_kg"], float)) > 4
    with pytest.raises(ValueError, match="work zone"):
        run(cfg, "codesign", job={"zone_min": 1.5, "zone_max": 2.0})


def test_an_mit_design_whose_commands_carry_no_gains_uses_its_drives():
    from robotnode.benchmark import run

    small = {"load": 0.3, "zone_min": 0.1, "zone_max": 0.35, "full_peak": True}
    mit, pd = (run(load(EX / n / f"{n}.yaml"), "codesign", job=small)["metrics"] for n in ("parol6_mit", "parol6_pd"))   # the same arm, drives and gains
    assert mit["stop_load_mm"]["value"] == pytest.approx(pd["stop_load_mm"]["value"], rel=1e-6)


def test_a_design_that_names_no_motors_and_has_no_friction():
    from robotnode.benchmark import run

    cfg = load(EX / "rebot_b601_rs" / "rebot_b601_rs.yaml")
    cfg.runner.actuator = {k: v for k, v in cfg.runner.actuator.items() if k != "motors"}
    r = run(cfg, "codesign")
    assert r["metrics"]["price_usd"]["value"] is None and r["metrics"]["push_hard_n"]["value"] is None
    assert any("no price" in n for n in r["notes"]) and any("friction is 0" in n for n in r["notes"])
