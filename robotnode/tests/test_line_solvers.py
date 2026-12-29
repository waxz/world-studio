"""robotnode line's solver options (MuJoCo: solver, iterations, parcel_contacts) and its Steel simulator (robotnode/flow/steel_line.py)."""
from pathlib import Path

import numpy as np
import pytest

EXAMPLES = Path(__file__).resolve().parents[2] / "examples"


def test_mujoco_solver_options():
    mujoco = pytest.importorskip("mujoco")
    from robotnode.flow.line import build
    from robotnode.project import load_project

    p = load_project(EXAMPLES / "long_line" / "project.yaml")
    m, d, flow, scene = build(p.world, {**p.line, "solver": "pgs", "iterations": 5, "parcel_contacts": "frictionless"}, None)
    assert m.opt.solver == mujoco.mjtSolver.mjSOL_PGS and m.opt.iterations == 5
    parcel_geoms = [g for g in range(m.ngeom) if "parcel" in (m.body(m.geom_bodyid[g]).name or "")]
    assert parcel_geoms and all(int(m.geom_condim[g]) == 1 for g in parcel_geoms)
    m2, *_ = build(p.world, dict(p.line), None)
    assert m2.opt.solver == mujoco.mjtSolver.mjSOL_NEWTON and all(int(m2.geom_condim[g]) == 3 for g in parcel_geoms)
    with pytest.raises(ValueError, match="line.solver"):
        build(p.world, {**p.line, "solver": "jacobi"}, None)


def test_steel_line_carries_parcels_like_mujoco():
    pytest.importorskip("newton")
    wp = pytest.importorskip("warp")
    if not wp.is_cuda_available():
        pytest.skip("no CUDA card")
    from robotnode.flow.steel_line import SteelLineNode
    from robotnode.link import Bus
    from robotnode.project import load_project

    node = SteelLineNode(load_project(EXAMPLES / "long_line" / "project.yaml"), bus=Bus(), log=lambda *a: None)
    while node.time < 45.0:   # (a parcel reaches the lap eye after about 37 s: 39 m, the curves, 12 m and 20 m at 2 m/s)
        node.step()
    f = node.flow
    X0 = f.s0.body_q.numpy().copy()
    for _ in range(int(0.5 / node.dt)):
        node.step()
    X = f.s0.body_q.numpy()
    act = [s["body"] for s in f.parcels if s["active"]]
    st = f.state()
    assert 130 <= st["units"]["src_north"]["spawned"] <= 160                  # one every 0.3 s while clear (MuJoCo: 192 by 60 s)
    assert st["units"]["eye_lap"]["edges"] >= 10                             # the lap eye sees them come round
    speed = np.linalg.norm(X[act, :2] - X0[act, :2], axis=1) / 0.5
    assert abs(float(np.median(speed)) - 2.0) < 0.05 and np.all(X[act, 2] > 0.7)   # at the belt's speed, on the belts


def test_steel_line_refuses_what_it_cannot_do():
    pytest.importorskip("newton")
    from robotnode.flow.steel_line import SteelFlow
    from robotnode.project import load_project

    p = load_project(EXAMPLES / "pallet_line" / "project.yaml")   # pallets (and the arm that picks from them): MuJoCo's only
    with pytest.raises(ValueError, match="simulator"):
        SteelFlow(p.world, {**p.line, "simulator": "steel"}, None, log=lambda *a: None)
    p = load_project(EXAMPLES / "conveyor_line" / "project.yaml")
    with pytest.raises(ValueError, match="kinematic traction"):
        SteelFlow(p.world, {**p.line, "simulator": "steel", "traction": "friction"}, None, log=lambda *a: None)


def test_steel_noses_on_the_free_ends_only():
    from robotnode.assets.shapes import expand
    from robotnode.flow.line import elements
    from robotnode.flow.steel_line import _noses
    from robotnode.project import load_project

    els = {e["id"]: e for e in elements(load_project(EXAMPLES / "conveyor_line" / "project.yaml").world) if "id" in e}
    curve = _noses(list(expand(els["curve_1"])))      # 18 overlapping segments: a nose at each end of the curve, none between
    assert len(curve) == 2
    ends = sorted(tuple(np.round(n["pos"][:2], 2)) for n in curve)
    assert np.allclose(ends[0], (3.98, 0.0), atol=0.02) and np.allclose(ends[1], (5.0, 1.02), atol=0.02)
    belt = _noses(list(expand(els["belt_in"])))
    assert [round(n["pos"][0], 3) for n in belt] == [0.0, 3.9] and all(n["type"] == "cylinder" and n["size"][1] == 0.6 for n in belt)
    assert all(abs(n["pos"][2] + n["size"][0] - 0.75) < 1e-6 for n in belt)   # the nose's top level with the belt's


def test_chute_slide_meets_the_floor():
    """The slide's top face ends level with the bin's floor: no step at the foot for a parcel's corner to stop on."""
    from robotnode.assets.shapes import expand
    from robotnode.flow.line import elements
    from robotnode.flow.steel_line import _qmat, _top_face
    from robotnode.project import load_project

    els = {e["id"]: e for e in elements(load_project(EXAMPLES / "conveyor_line" / "project.yaml").world) if "id" in e}
    for name in ("chute_side", "chute_reject"):
        parts = {sh["name"].rsplit("/", 1)[-1].rstrip("0123456789"): sh for sh in expand(els[name])}
        (n, x), (_, floor) = (_top_face(parts[k], _qmat(parts[k]["quat"])[:, 2]) for k in ("slide", "floor"))
        f = parts["floor"]                                    # its near edge: half its length back along its own x
        entry = np.asarray(f["pos"], float) - _qmat(f["quat"])[:, 0] * f["size"][0] / 2
        z = x[2] - (n[:2] @ (entry[:2] - x[:2])) / n[2]      # the slide's face over the bin's near edge
        assert z == pytest.approx(floor[2], abs=1e-3), name


def test_steel_surface_tops():
    """_top_face: every conveying surface's top at its conveyor's height, a tilted box's tilted, a wheel's at its highest point."""
    from robotnode.flow.steel_line import _top_face

    up = np.array([0.0, 0.0, 1.0])
    n, p = _top_face({"type": "box", "pos": [1, 2, 0.7], "quat": [1, 0, 0, 0], "size": [3, 0.6, 0.1]}, up)
    assert np.allclose(n, up) and p[2] == pytest.approx(0.75)
    a = np.radians(10) / 2
    n, p = _top_face({"type": "box", "pos": [0, 0, 1], "quat": [np.cos(a), 0, -np.sin(a), 0], "size": [3, 0.6, 0.1]}, up)
    assert n[2] == pytest.approx(np.cos(2 * a)) and np.allclose(p - [0, 0, 1], n * 0.05)
    n, p = _top_face({"type": "cylinder", "pos": [0, 0, 1], "quat": [np.sqrt(0.5), np.sqrt(0.5), 0, 0], "size": [0.035, 0.022, 0]}, up)
    assert np.allclose(n, up) and p[2] == pytest.approx(1.035)


@pytest.mark.parametrize("seam_filter", [True, False])
def test_steel_parcels_cross_a_curves_seams(seam_filter):
    """Parcels round two curves (bench_long_line_steel): they stay down on the belt and on its centre line. Without the seam filter they stub
    against the hidden end faces of the curve's boxes: they jump and drift outwards (this case shows the test would see it)."""
    pytest.importorskip("newton")
    wp = pytest.importorskip("warp")
    if not wp.is_cuda_available():
        pytest.skip("no CUDA card")
    from robotnode.flow.steel_line import SteelFlow
    from robotnode.project import load_project

    p = load_project(EXAMPLES / "bench_long_line_steel" / "project.yaml")
    f = SteelFlow(p.world, {**p.line, "seam_filter": seam_filter}, None, log=lambda *a: None)
    half, curves, lift, off = np.array([s["half"] for s in f.parcels]), [f.units["curve_nw"], f.units["curve_sw"]], [0.0], [0.0]
    for k in range(round(36.0 / f.dt)):
        f.step()
        f.after_steps(f.dt)
        if k % 5 == 0:
            X = f._X[f.p_body]
            for u in curves:
                x = (X[:, :3] - u.t) @ u.R
                r = np.hypot(x[:, 0], x[:, 1])
                on = f.p_active & (np.abs(r - 1.5) < 0.5) & (x[:, 0] < 0) & ((x[:, 1] > 0) == (u is curves[0]))
                lift += (X[on, 2] - half[on, 2] - 0.75).tolist()
                off += np.abs(r[on] - 1.5).tolist()
    assert len(off) > 1000
    if seam_filter:
        assert max(lift) < 0.008 and max(off) < 0.05, (max(lift), max(off))
    else:
        assert max(lift) > 0.01 and max(off) > 0.1, (max(lift), max(off))


def test_steel_line_runs_the_machines_like_mujoco():
    """examples/steel_conveyor_line: the diverter, the elevator and the wheel sorter under its PLC program. MuJoCo's counts at 60 s
    (conveyor_line): eye_1 14, scan_1 14, eye_div 12, chute_reject 6, eye_3 4, chute_side 1, chute_out 2; Steel's are these or one
    fewer (a parcel arriving about then)."""
    pytest.importorskip("newton")
    wp = pytest.importorskip("warp")
    if not wp.is_cuda_available():
        pytest.skip("no CUDA card")
    from robotnode.flow.steel_line import SteelLineNode
    from robotnode.link import Bus
    from robotnode.project import load_project

    node = SteelLineNode(load_project(EXAMPLES / "steel_conveyor_line" / "project.yaml"), bus=Bus(), log=lambda *a: None)
    while node.time < 60.0:
        node.step()
    st = node.flow.state()
    u = st["units"]
    assert all(c["error"] is None and c["running"] for c in st["controllers"])
    mujoco = {"eye_1": 14, "scan_1": 14, "eye_div": 12, "eye_3": 4}
    for name, n in mujoco.items():
        assert n - 1 <= u[name]["edges"] <= n, (name, u[name]["edges"])
    assert 5 <= u["chute_reject"]["count"] <= 6      # the diverter's plate pushes every second parcel off
    assert u["chute_side"]["count"] == 1              # the wheel sorter's wheels turn one off to the side
    assert 1 <= u["chute_out"]["count"] <= 2          # up the elevator, along the upper level
    m = node.flow.units["scan_1"].measure             # the top-down banner measured the last parcel under it
    assert m and 0.1 < m["width"] < 0.5 and 0.1 < m["length"] < 0.5


def test_steels_scan_in_c_is_its_scan_in_numpy(monkeypatch):
    """The contacts by conveyor and the beams against the boxes (flowkern.c, no card needed), on random ones: what numpy finds."""
    from types import SimpleNamespace

    from robotnode.flow import ckernel
    from robotnode.flow.steel_line import SteelFlow

    if ckernel.load() is None:
        pytest.skip("no C compiler")
    monkeypatch.delenv("STUDIO_NO_CKERNEL", raising=False)
    rng = np.random.default_rng(4)
    n_par, n_body, n_shape, n_conv = 40, 60, 200, 7
    array = lambda x: SimpleNamespace(numpy=lambda: x)  # noqa: E731
    f = SimpleNamespace(parcels=[{"half": h} for h in rng.uniform(0.05, 0.2, (n_par, 3))], conv=[None] * n_conv, p_body=rng.permutation(n_body)[:n_par],
                        p_active=rng.random(n_par) < 0.7, _su=np.where(rng.random(n_shape) < 0.4, rng.integers(0, n_conv, n_shape), -1).astype(np.int32),
                        _shape_body=rng.integers(-1, n_body, n_shape).astype(np.int32), body_parcel=np.full(n_body, -1, np.int32), time=0.0)
    f.body_parcel[f.p_body] = np.arange(n_par)
    f._free = lambda X: SteelFlow._free(f, X)
    f._beams = lambda u, X: SteelFlow._beams(f, u, X)
    SteelFlow._kernel_tables(f)
    lib, met, touching = f._lib, 0, 0
    for _ in range(200):
        n = int(rng.integers(0, 300))
        f.contacts = SimpleNamespace(rigid_contact_count=array(np.array([n])), **{f"rigid_contact_shape{k}": array(rng.integers(-1, n_shape, 400).astype(np.int32)) for k in (0, 1)})
        f.p_active[:] = rng.random(n_par) < 0.7
        X = np.zeros((n_body, 7), np.float32)
        X[:, :3], X[:, 3:] = rng.uniform(-1, 1, (n_body, 3)), rng.normal(size=(n_body, 4))
        X[:, 3:] /= np.linalg.norm(X[:, 3:], axis=1, keepdims=True)
        p0 = rng.uniform(-1, 1, (9, 3))
        v = rng.uniform(-1, 1, (9, 3)) * (rng.random((9, 3)) < 0.8) + [0, 0, 0.01]
        got = []
        for f._lib in (lib, None):
            u = SimpleNamespace(beams=list(zip(p0, v)), beam_state=[], edges=0, kind="ir_sensor")
            SteelFlow._sense(f, u, 0.0, X)
            got.append((sorted(zip(*(a.tolist() for a in SteelFlow._pairs_now(f, f.p_active.copy())))), u.beam_state, u.edges,
                        u.beam_first.tolist() if f._lib is not None else SteelFlow._beams(f, u, X).tolist()))
        assert got[0] == got[1]
        met, touching = met + sum(got[0][1]), touching + len(got[0][0])
    assert met > 300 and touching > 1000 and not f._ctab["seen"].any()
