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
    assert len(m["load_kg"]) == int(np.ceil(m["zmax"] / m["cell"]["load_kg"])) and len(m["stop_mm"]) == int(np.ceil(m["zmax"] / m["cell"]["stop_mm"])) and np.nanmax(np.array(m["load_kg"], float)) > 4
    with pytest.raises(ValueError, match="work zone"):
        run(cfg, "codesign", job={"zone_min": 1.5, "zone_max": 2.0})


def test_each_module_alone_gives_the_numbers_of_all_together():
    from robotnode.benchmark import BENCHES, MODULES, run
    from robotnode.codesign import PARTS

    cfg = load(EX / "rebot_reference" / "rebot_reference.yaml")
    whole, got, maps = run(cfg, "codesign"), {}, {}
    for b, p in MODULES.items():
        r = run(cfg, b)
        assert b in BENCHES and set(r["metrics"]) == set(PARTS[p]["metrics"]) and set(r["job"]) == set(PARTS[p]["job"]) and r["conditions"] == {}
        assert bool(r["checks"]) == (p == "load") and any("price" in n for n in r["notes"]) == (p == "price" and r["metrics"]["price_usd"]["value"] is None)
        got.update(r["metrics"])
        for k, v in r["maps"].items():
            maps[k] = {**maps.get(k, {}), **v} if isinstance(v, dict) else v
        assert all(whole[k] == r[k] for k in ("stops", "curve", "feel") if k in r)
    assert got == whole["metrics"] and maps == whole["maps"]
    # a job whose zone the arm does not reach stops the modules that use the zone only
    far = {"zone_min": 1.5, "zone_max": 2.0}
    assert run(cfg, "cd_price", job=far)["metrics"]["price_usd"]["value"] == 3 * 239 + 3 * 125
    with pytest.raises(ValueError, match="work zone"):
        run(cfg, "cd_speed", job=far)


def test_the_simulated_arm_agrees_with_the_equations():
    from robotnode.benchmark import SIMS, run

    cfg = load(EX / "rebot_reference" / "rebot_reference.yaml")
    for b in SIMS:
        n = 24 if b == "sim_load" else 10                                       # (one odd pose near a singular one must not decide)
        r = run(cfg, b, job={"speed": 0.5}, sampling={"sim_poses": n})
        assert set(r["check"]) == set(r["metrics"]) and n / 2 <= len(r["poses"]) <= n
        for k, c in r["check"].items():
            assert c["agree"], (k, c)
            assert abs(c["median_off_pct"]) < 4


def test_methods_that_differ_are_said_to():
    from robotnode.codesign_sim import compare

    same = [[2.0 + 0.1 * i, 2.02 + 0.1 * i] for i in range(20)]
    assert compare("load_kg", same)["agree"]
    assert not compare("load_kg", [[e, 1.1 * s] for e, s in same])["agree"]                         # 10 % everywhere
    odd = compare("load_kg", [[e, s * (1.3 if i > 15 else 1)] for i, (e, s) in enumerate(same)])     # the value alike, 4 of 20 poses not
    assert odd["within"] == 16 and not odd["agree"]
    one = compare("stop_load_mm", [[50.0, None], [None, None]] + [[50.0, 50.0]] * 18)
    assert one["one_stops"] == 1 and one["within"] == 19 and one["simulation"] == 50.0


def test_a_simulated_pose_as_frames():
    from robotnode.codesign import job
    from robotnode.codesign_sim import movie

    cfg, q = load(EX / "rebot_reference" / "rebot_reference.yaml"), [0.3, 1.6, 1.4, 0.2, 0.1, 0.0]
    m = movie(cfg, "load", job(), 0, q, 1.0)
    z = [t[2] for t in m["tool"]]
    assert 0.011 < max(z) - z[0] < 0.014 and abs(z[-1] - z[0]) < 1e-3                               # up 13 mm and back
    assert min(f[2] for f in m["force"]) == pytest.approx(-0.99 * (9.80665 + 2), rel=2e-3)          # its weight and what speeds it up
    m = movie(cfg, "stop", job({"speed": 0.5}), 0, q, None)
    assert m["t"][0] < -0.1 and len({len(m[k]) for k in ("t", "q", "tool", "force", "use")}) == 1 and "0.50 m/s" in m["what"]


def test_samples_and_grid():
    from robotnode.benchmark import run
    from robotnode.codesign import sampling

    cfg = load(EX / "rebot_reference" / "rebot_reference.yaml")
    r = run(cfg, "cd_load", sampling={"poses": 1500, "grid": 0.05})
    assert r["params"]["poses"] == 1500 and r["maps"]["cell"] == {"load_kg": 0.05} and len(r["maps"]["load_kg"][0]) == int(np.ceil(r["maps"]["rmax"] / 0.05))
    for bad in ({"poses": 10}, {"grid": 0.001}, {"grid": "x"}, {"nope": 1}, {"z_min": 0.4, "z_max": 0.4}, {"tilt_min": 90, "tilt_max": 95}, {"r_max": -1}):
        with pytest.raises(ValueError, match="sampling"):
            sampling(bad)


def test_the_talks_charts():
    """The numbers of the talk's slides 14 to 16 (2026-12-23), the reBot RS at the motors' full peak torque: typical and 90 % for an empty hand, 1 kg and 2 kg."""
    from robotnode.benchmark import run

    cfg, full = load(EX / "rebot_reference" / "rebot_reference.yaml"), {"full_peak": True}
    r = run(cfg, "cd_stop", job=full)
    for x, load_kg, typical, p90 in zip(r["stops"], (0, 1, 2), (28, 42, 55), (42, 62, 97)):
        assert x["load"] == load_kg and x["typical"] == pytest.approx(typical, rel=0.05) and x["p90"] == pytest.approx(p90, rel=0.05)
    assert r["maps"]["cell"]["stop_mm"] == pytest.approx(0.06, abs=0.002) and {"stop_mm_0", "stop_mm_1", "stop_mm"} <= set(r["maps"])
    c = run(cfg, "cd_speed", job=full)["curve"]
    for x, typical, p90, fastest in zip(c["loads"], (1.5, 1.1, 0.9), (1.1, 0.9, 0.7), (51, 76, 110)):   # m/s within 50 mm; the typical way from 1.5 m/s
        assert x["top_typical"] == pytest.approx(typical, abs=0.06) and x["top_p90"] == pytest.approx(p90, abs=0.06) and x["typical"][-1] == pytest.approx(fastest, rel=0.05)
        assert all(a < b for a, b in zip(x["typical"], x["typical"][1:]))
    m = run(cfg, "cd_touch")["metrics"]
    assert m["push_easy_n"]["value"] == pytest.approx(1.5, abs=0.2) and m["push_hard_n"]["value"] == pytest.approx(6, abs=0.4)


def test_a_fine_map_has_no_gaps_and_the_values_stay():
    from robotnode.benchmark import run
    from robotnode.codesign import _map

    cfg = load(EX / "rebot_balancer" / "rebot_balancer.yaml")
    coarse, fine = (run(cfg, "cd_load", sampling={"poses": 1500, "grid": g}) for g in (0.1, 0.01))
    assert coarse["metrics"] == fine["metrics"] and fine["maps"]["filled"] and fine["maps"]["poses"]["load_kg"] > 5000 > coarse["maps"]["poses"]["load_kg"]
    A = np.array([[np.nan if v is None else v for v in row] for row in fine["maps"]["load_kg"]])
    P = np.isfinite(np.pad(A, 1, constant_values=np.nan)).astype(int)
    near = sum(np.roll(P, (i, k), (0, 1)) for i in (-1, 0, 1) for k in (-1, 0, 1) if i or k)[1:-1, 1:-1]
    assert np.isnan(A[near >= 7]).sum() <= 0.005 * np.isfinite(A).sum()                              # (1500 poses alone leave most of the 5,400 squares white)
    # a square's value: its own median with enough poses, else with the squares around it; none where the arm does not get
    m = _map(np.r_[np.full(8, 0.05), 0.15], np.full(9, 0.05), np.r_[np.full(8, 1.0), 9.0], 0.5, 0.1, 0.1)
    assert m == [[1.0, 1.0, None, None, None]]
    s = run(cfg, "cd_speed", sampling={"poses": 1500, "grid": 0.01})["maps"]
    assert s["cell"]["top_speed"] == 0.03


def test_a_push_from_zero():
    from robotnode.benchmark import run

    f = run(load(EX / "rebot_reference" / "rebot_reference.yaml"), "sim_touch", sampling={"sim_poses": 10})["feel"]
    F, T = np.array(f["push_n"]), np.array(f["torque_nm"])
    want = np.maximum(0, f["lever_m"] * F - f["friction_nm"])
    assert F[0] == 0 and T[0] == 0 and T[F < 0.95 * f["need_n"]].max() < 0.02 * T[-1]                 # friction hides it, then the motor feels the rest
    assert np.abs(T - want).max() < 0.05 * want[-1]
    for j, x in zip(f["joints"], f["joint_nm"]):                                                      # each joint has its own limit
        if j["need_n"] is not None and j["lever_m"] > 0.05 and j["need_n"] < 0.8 * F[-1]:
            assert np.abs(np.array(x) - np.maximum(0, j["lever_m"] * F - j["friction_nm"])).max() < 0.06 * max(x)


def test_the_smallest_push_over_the_poses():
    from robotnode.benchmark import design_of, run
    from robotnode.codesign import feel_at, push_direction
    from robotnode.codesign_sim import movie

    cfg = load(EX / "rebot_reference" / "rebot_reference.yaml")
    r = run(cfg, "cd_touch", sampling={"poses": 1500})
    M, P, m = r["maps"], r["push"], r["metrics"]
    assert not P["estimate"] and P["easy"][1] == pytest.approx(m["push_easy_n"]["value"], rel=0.15) and P["hard"][1] == pytest.approx(m["push_hard_n"]["value"], rel=0.15)
    assert len(P["joints"]) == 6 and P["joints"][5]["push_n"][1] is None and M["push_j6"][5][5] == -1   # the last joint's axis passes the tool
    typical = [j["push_n"][1] for j in P["joints"][:5]]
    assert max(typical) > 1.3 * min(typical) and P["joints"][0]["push_n"][2] > 3 * P["joints"][0]["push_n"][0]   # other joints, other limits; near its axis joint 1 needs more
    # a square's pose gives about the square's value, and the arm feels no less than its best joint
    kin, *_, B = design_of(cfg, job())
    a, b = 6, 10
    q = np.array(M["pose"][a][b])
    t = kin.tip_pose(q)[0]
    c = M["cell"]["push_easy"]
    assert b * c - 0.002 <= np.hypot(t[0], t[1]) <= (b + 1) * c + 0.002 and a * c - 0.002 <= t[2] <= (a + 1) * c + 0.002
    each = [feel_at(kin, q, B, push_direction(kin, q, B, f"j{j}"))["joints"][j - 1]["need_n"] for j in range(1, 6)]
    easy, hard = (feel_at(kin, q, B, push_direction(kin, q, B, w))["need_n"] for w in ("easy", "hard"))
    assert easy == pytest.approx(min(each)) and hard > easy
    assert each[0] == pytest.approx(M["push_j1"][a][b], rel=0.3)
    f = movie(cfg, "touch", job(), -1, q, None, "push_j2")["feel"]
    assert f["joints"][1]["need_n"] == pytest.approx(each[1]) and len(f["joint_nm"]) == 6
    with pytest.raises(ValueError, match="does not turn joint 6"):
        movie(cfg, "touch", job(), -1, q, None, "push_j6")
    # drives that state no friction: 5 % of the rated torque, and said so
    e = run(load(EX / "rebot_balancer" / "rebot_balancer.yaml"), "cd_touch", sampling={"poses": 1500})
    assert e["push"]["estimate"] and e["feel"]["estimate"] and e["feel"]["need_n"] > 0.5 and e["metrics"]["push_easy_n"]["value"] is None


def test_only_the_tool_poses_of_a_range():
    from robotnode.benchmark import design_of, run
    from robotnode.design_tests import even_poses, tool_direction

    cfg = load(EX / "rebot_reference" / "rebot_reference.yaml")
    kin = design_of(cfg, job())[0]
    Q = even_poses(kin, 300, 1, {"r": (0.2, 0.5), "z": (0.1, 0.4), "tilt": (0, 45)})
    for q in Q:
        t, R = kin.tip_pose(q)
        assert 0.2 <= np.hypot(*t[:2]) <= 0.5 and 0.1 <= t[2] <= 0.4 and -(R @ tool_direction(kin))[2] >= np.cos(np.radians(45)) - 1e-9
    assert np.allclose(even_poses(kin, 200, 1), even_poses(kin, 200, 1, {}))
    whole, low = (run(cfg, "cd_load", sampling={"poses": 1500, **s}) for s in ({}, {"z_max": 0.3}))
    assert whole["range"] == {} and low["range"] == {"z_max": 0.3} and low["maps"]["zmax"] <= 0.3 < whole["maps"]["zmax"]
    s = run(cfg, "sim_stop", job={"speed": 0.5}, sampling={"sim_poses": 10, "z_max": 0.3})
    assert s["range"] == {"z_max": 0.3} and all(p["z"] <= 0.3 for p in s["poses"])
    with pytest.raises(ValueError, match="sample range"):
        even_poses(kin, 300, 1, {"r": (0.0, 0.05), "z": (0.0, 0.05), "tilt": (170, 180)})


def test_every_simulated_load_can_be_replayed():
    """The replay is a simulator of its own: the load found in the run must be lifted there too, to the end (it once depended on the test run before it)."""
    from robotnode.benchmark import run
    from robotnode.codesign_sim import movie

    cfg = load(EX / "rebot_balancer" / "rebot_balancer.yaml")
    r = run(cfg, "sim_load", sampling={"sim_poses": 10})
    for p in r["poses"]:
        m = movie(cfg, "load", job(), p["k"], p["q"], p["v"]["load_kg"][1])
        assert m["t"][-1] == pytest.approx(0.36, abs=0.01) and m["mass"] > 0.93 * p["v"]["load_kg"][1]
    m = movie(cfg, "touch", job(), -1, r["poses"][0]["q"], None, "push_n")
    assert np.linalg.norm(m["force"][0]) == 0 and np.linalg.norm(m["force"][-1]) == pytest.approx(m["feel"]["push_n"][-1], rel=0.01) and m["feel"]["push_n"][-1] > 1.2 * m["feel"]["need_n"] > 0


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


@pytest.mark.parametrize("part", ["load", "stop", "speed", "touch"])
def test_the_graphics_card_gives_the_processors_result(part, monkeypatch):
    """codesign_gpu: every pose's load, push, stop and speed as codesign_sim works them out one by one."""
    from robotnode import codesign_gpu as cg
    from robotnode import codesign_sim as cs
    from robotnode.benchmark import design_of

    monkeypatch.delenv("ROBOTNODE_GPU", raising=False)
    cfg, j = load(EX / "rebot_reference" / "rebot_reference.yaml"), job()
    d = design_of(cfg, j)
    Q = cs.poses(d[0], j, 10)
    try:
        got, how = cg.run(cfg, part, j, Q)
    except cg.NoGpu as e:
        pytest.skip(f"no graphics card: {e}")
    S = cs.Sim(*d)
    assert how["arms"] >= len(Q)
    for k in range(4):
        want = cs.at_pose(S, part, k, Q[k], j)
        assert (want is None) == (got[k] is None)
        for m, (e, s) in (want or {}).items():
            assert got[k][m][0] == pytest.approx(e, rel=1e-9) and got[k][m][1] == pytest.approx(s, rel=0.01)


def test_without_a_graphics_card_the_processor_simulates(monkeypatch):
    from robotnode.benchmark import run
    from robotnode import codesign_gpu as cg
    from robotnode import codesign_sim as cs

    monkeypatch.setenv("ROBOTNODE_GPU", "0")
    with pytest.raises(cg.NoGpu, match="switched off"):
        cg.run(None, "load", {}, [])
    monkeypatch.setattr(cs, "CPU_POSES", 10)
    r = run(load(EX / "rebot_balancer" / "rebot_balancer.yaml"), "sim_touch", sampling={"sim_poses": 12})
    assert r["how"]["device"] == "CPU" and len(r["poses"]) == 10 and any("10 poses, not 12" in n for n in r["notes"])


def test_the_search_of_many_poses_finds_what_the_search_of_one_does():
    from robotnode.codesign_gpu import search
    from robotnode.codesign_sim import largest

    true = np.array([3.0, 0.02, 0.0, 40.0, 1.5, 0.7])
    got = search(lambda X: X <= true[:, None], np.array([3.1, 1.0, 2.0, 2.0, 1.2, 0.71]), 0.01, 50.0)
    np.testing.assert_allclose(got, true, rtol=0.004, atol=1e-12)
    assert search(lambda X: X <= 9.0, np.array([1.0]), 0.01, 1.5)[0] == 1.5 == largest(lambda x: x <= 9.0, 1.0, 0.01, 1.5)


def test_a_load_map_names_a_pose_for_every_square():
    from robotnode.benchmark import run

    r = run(load(EX / "rebot_balancer" / "rebot_balancer.yaml"), "cd_load", sampling={"poses": 1000})["maps"]
    n = sum(p is not None and v is not None for a, b in zip(r["pose"], r["load_kg"]) for p, v in zip(a, b))
    assert n > 100 and np.shape(r["load_kg"]) == (len(r["pose"]), len(r["pose"][0]))
