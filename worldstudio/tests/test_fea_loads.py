"""The strength check's load types against beam theory: a 100 x 10 x 10 mm steel bar clamped at one end."""
import numpy as np
import pytest

pytest.importorskip("gmsh")
pytest.importorskip("skfem")
pytest.importorskip("pypardiso")

E, NU = 200e9, 0.3
EMM = E / 1e6
I = 10 * 10 ** 3 / 12
F, L = 100.0, 100.0
END = [[100, 5, 5, 100]]
TOP = [[50, 5, 10, 1000]]


@pytest.fixture(scope="module")
def bar(tmp_path_factory):
    import gmsh

    d = tmp_path_factory.mktemp("bar")
    gmsh.initialize()
    gmsh.option.setNumber("General.Terminal", 0)
    gmsh.model.occ.addBox(0, 0, 0, 100, 10, 10)
    gmsh.model.occ.synchronize()
    gmsh.write(str(d / "bar.step"))
    gmsh.finalize()
    return d


def solve(bar, load):
    from worldstudio import fea_part

    spec = dict(file=str(bar / "bar.step"), match=dict(bbox_mm=[0, 0, 0, 100, 10, 10], vol_cm3=10.0), name="bar", h_mm=2.5,
                material=dict(name="steel", E=E, nu=NU, rho=7850, **{"yield": 250e6}),
                supports=[dict(centres=[[0, 5, 5, 100]])], loads=[load])
    return fea_part.run(spec, bar / "out", log=lambda *a: None)


def near(got, want, tol):
    assert abs(got - want) <= tol * want, (got, want)


def test_end_force_deflection(bar):
    r = solve(bar, dict(centres=END, force=[0, 0, -F], type="force"))
    near(r["umax_um"], F * L ** 3 / (3 * EMM * I) * 1e3, 0.1)
    assert r["balance_error"] < 1e-6


def test_point_force_matches(bar):
    r = solve(bar, dict(centres=TOP, point_mm=[100, 5, 10], radius_mm=3, force=[0, 0, -F], type="point"))
    near(r["umax_um"], F * L ** 3 / (3 * EMM * I) * 1e3, 0.12)


def test_remote_force_adds_its_moment(bar):
    r = solve(bar, dict(centres=END, force=[0, 0, -F], at_mm=[150, 5, 5], type="remote"))
    near(r["umax_um"], (F * L ** 3 / (3 * EMM * I) + F * 50 * L ** 2 / (2 * EMM * I)) * 1e3, 0.1)


def test_torque_twist(bar):
    r = solve(bar, dict(centres=END, moment=[10, 0, 0], type="torque"))
    g = EMM / (2 * (1 + NU))
    near(r["umax_um"], 1e4 * L / (g * 0.1406 * 10 ** 4) * 7.071 * 1e3, 0.15)
    assert r["balance_error"] < 1e-6


def test_torque_about_a_chosen_axis(bar):
    r = solve(bar, dict(centres=END, moment=[10, 0, 0], axis_point_mm=[100, 5, 5], type="torque"))
    g = EMM / (2 * (1 + NU))
    near(r["umax_um"], 1e4 * L / (g * 0.1406 * 10 ** 4) * 7.071 * 1e3, 0.15)
    assert max(abs(x) for x in r["reaction_sum_n"]) < 1e-3  # a pure couple: no net force


def test_axis_of_a_bore_and_a_flange():
    import numpy as np

    from worldstudio.step_parts import PartsView

    t = np.linspace(0, 2 * np.pi, 41)
    c = np.array([0.1, 0.2, 0.3])
    ring = lambda z: np.stack([c[0] + 0.02 * np.cos(t), c[1] + 0.02 * np.sin(t), np.full_like(t, z)], 1)
    P, n3 = [], []
    for i in range(40):
        a, b = ring(0.3)[i], ring(0.3)[i + 1]
        P.append([a, b, a + [0, 0, 0.01]])
        n3.append(np.cross(b - a, [0, 0, 0.01]))
    P, n3 = np.array(P), np.array(n3)
    info = PartsView._axis_of(P, n3, 0.5 * np.linalg.norm(n3, axis=1), P.mean((0, 1)), np.array([0, 0, 1.0]))
    assert info["kind"] == "cylinder" and abs(info["radius_mm"] - 20) < 0.5
    assert np.allclose(info["axis"], [0, 0, 1], atol=1e-3) and np.allclose(info["axis_centre"][:2], c[:2], atol=1e-3)


def test_own_weight_sag(bar):
    from worldstudio import fea_part

    spec = dict(file=str(bar / "bar.step"), match=dict(bbox_mm=[0, 0, 0, 100, 10, 10], vol_cm3=10.0), name="bar", h_mm=2.5,
                material=dict(name="steel", E=E, nu=NU, rho=7850, **{"yield": 250e6}), supports=[dict(centres=[[0, 5, 5, 100]])],
                loads=[], gravity=dict(accel=[0, 0, -9.81]))
    r = fea_part.run(spec, bar / "gout", log=lambda *a: None)
    near(r["umax_um"], 7850 * 9.81 * 1e-4 * 0.1 ** 4 / (8 * E * I * 1e-12) * 1e6, 0.12)
    near(r["reaction_sum_n"][2], 7850 * 9.81 * 1e-5, 0.01)  # the clamp carries the weight, m g


def test_pressure_axial(bar):
    r = solve(bar, dict(centres=END, pressure_mpa=10.0, type="pressure"))
    near(r["umax_um"], 10 * L / EMM * 1e3, 0.1)
    near(r["far_max_mpa"], 10.0, 0.1)
    assert abs(r["reaction_sum_n"][0] - 1000.0) < 1.0  # the clamp pushes back the 10 MPa x 100 mm2


def solve_sup(bar, sups, load):
    from worldstudio import fea_part

    spec = dict(file=str(bar / "bar.step"), match=dict(bbox_mm=[0, 0, 0, 100, 10, 10], vol_cm3=10.0), name="bar", h_mm=2.5,
                material=dict(name="steel", E=E, nu=NU, rho=7850, **{"yield": 250e6}), supports=sups, loads=[load])
    return fea_part.run(spec, bar / "out_s", log=lambda *a: None)


def test_frictionless_supports_give_the_uniaxial_pull(bar):
    """A bar held by three frictionless faces (the symmetry planes of a pulled bar): it stretches by F L / (E A), freely in the other ways."""
    sup = [dict(centres=[[0, 5, 5, 100]], type="frictionless"), dict(centres=[[50, 0, 5, 1000]], type="frictionless"),
           dict(centres=[[50, 5, 0, 1000]], type="frictionless")]
    r = solve_sup(bar, sup, dict(centres=END, pressure_mpa=-10.0, type="pressure"))  # 10 MPa pulling: 1000 N
    near(r["umax_um"], 1000 * 0.1 / (E * 1e-4) * 1e6, 0.03)
    near(r["far_max_mpa"], 10.0, 0.05)
    assert r["balance_error"] < 1e-6
    assert abs(r["reactions_n"][0][0] + 1000) < 1  # the x face carries the pull
    assert abs(r["reactions_n"][1][1]) < 1 and abs(r["reactions_n"][2][2]) < 1  # the symmetry faces carry nothing: no Poisson restraint


def test_cylindrical_support_held_every_way_is_a_clamp(bar):
    sup = [dict(centres=[[0, 5, 5, 100]], type="cylindrical", axis=[1, 0, 0], centre_m=[0, 0.005, 0.005], axial="fixed", tangential="fixed")]
    r = solve_sup(bar, sup, dict(centres=END, force=[0, 0, -F], type="force"))
    near(r["umax_um"], F * L ** 3 / (3 * EMM * I) * 1e3, 0.1)
    assert r["balance_error"] < 1e-6


SYM = [dict(centres=[[50, 0, 5, 1000]], type="frictionless"), dict(centres=[[50, 5, 0, 1000]], type="frictionless")]


def test_elastic_support_adds_its_spring(bar):
    """The pulled bar on a spring support (1e4 N/mm3, i.e. 10 MPa gives 1 micron): 5 micron of stretch plus 1 of the spring."""
    sup = [dict(centres=[[0, 5, 5, 100]], type="elastic", k_normal=1e4, k_tangent=0.0), *SYM]
    r = solve_sup(bar, sup, dict(centres=END, pressure_mpa=-10.0, type="pressure"))
    near(r["umax_um"], 6.0, 0.04)
    assert r["balance_error"] < 1e-6
    assert abs(r["reactions_n"][0][0] + 1000) < 1


def test_prescribed_displacement_stretches_the_bar(bar):
    """The far end moved 10 micron along x with the near end held in x: 10 micron / 100 mm x E = 20 MPa, 2000 N."""
    sup = [dict(centres=[[0, 5, 5, 100]], type="displacement", disp_mm=dict(x=0.0)), dict(centres=END, type="displacement", disp_mm=dict(x=0.01)), *SYM]
    from worldstudio import fea_part

    spec = dict(file=str(bar / "bar.step"), match=dict(bbox_mm=[0, 0, 0, 100, 10, 10], vol_cm3=10.0), name="bar", h_mm=2.5,
                material=dict(name="steel", E=E, nu=NU, rho=7850, **{"yield": 250e6}), supports=sup, gravity=dict(accel=[0, 0, 0]))
    r = fea_part.run(spec, bar / "out_d", log=lambda *a: None)
    near(r["reactions_n"][1][0], 2000.0, 0.03)
    near(r["far_max_mpa"], 20.0, 0.06)


def test_mesh_stats_and_local_refinement(bar):
    from worldstudio import fea_part

    base = dict(file=str(bar / "bar.step"), match=dict(bbox_mm=[0, 0, 0, 100, 10, 10], vol_cm3=10.0), name="bar", h_mm=4.0,
                material=dict(name="steel", E=E, nu=NU, rho=7850, **{"yield": 250e6}), supports=[dict(centres=[[0, 5, 5, 100]])],
                loads=[dict(centres=END, pressure_mpa=1.0, type="pressure")])
    a = fea_part.run(dict(base), bar / "m_a", log=lambda *x: None)
    b = fea_part.run({**base, "refine_mm": 1.0}, bar / "m_b", log=lambda *x: None)
    assert 0 < a["mesh"]["q_min"] <= a["mesh"]["q_mean"] <= 1 and a["mesh"]["q_bad"] == 0
    assert b["mesh"]["tets"] > 2 * a["mesh"]["tets"]  # more elements...
    assert b["mesh"]["edge_min_mm"] < 0.7 * a["mesh"]["edge_min_mm"]  # ...smaller ones, at the support and the load


def test_convergence_study_settles_on_the_beam_answer(bar):
    from worldstudio import fea_part

    spec = dict(file=str(bar / "bar.step"), match=dict(bbox_mm=[0, 0, 0, 100, 10, 10], vol_cm3=10.0), name="bar", h_mm=3.0,
                material=dict(name="steel", E=E, nu=NU, rho=7850, **{"yield": 250e6}), supports=[dict(centres=[[0, 5, 5, 100]])],
                loads=[dict(centres=END, force=[0, 0, -F], type="force")], converge=[6.0, 4.0, 3.0, 2.2])
    r = fea_part.converge(spec, bar / "conv" / "fea_1.json", log=lambda *x: None)
    runs = r["converge"]["runs"]
    assert len(runs) == 4 and runs[0]["tets"] < runs[-1]["tets"]
    assert r["converge"]["verdict"]["u_change_pct"] < 5  # the displacement settles
    near(runs[-1]["umax_um"], F * L ** 3 / (3 * EMM * I) * 1e3, 0.1)
    assert (bar / "conv" / "fea_1.npz").is_file() and not list((bar / "conv").glob("*_c*"))


def test_failure_criteria_pulled_and_pushed(bar):
    """Pulled with 10 MPa the three criteria agree (10 MPa); pushed, nothing is in tension: the max principal stress is zero."""
    sup = [dict(centres=[[0, 5, 5, 100]], type="frictionless"), dict(centres=[[50, 0, 5, 1000]], type="frictionless"),
           dict(centres=[[50, 5, 0, 1000]], type="frictionless")]
    from worldstudio import fea_part

    def run(p, c):
        spec = dict(file=str(bar / "bar.step"), match=dict(bbox_mm=[0, 0, 0, 100, 10, 10], vol_cm3=10.0), name="bar", h_mm=2.5, supports=sup,
                    material=dict(name="steel", E=E, nu=NU, rho=7850, **{"yield": 250e6}), loads=[dict(centres=END, pressure_mpa=p, type="pressure")], criterion=c)
        return fea_part.run(spec, bar / f"crit_{c}{p}", log=lambda *a: None)

    for c in ("vm", "principal", "tresca"):
        near(run(-10.0, c)["far_max_mpa"], 10.0, 0.06)
    pushed = run(10.0, "principal")
    assert pushed["far_max_mpa"] < 0.5 and pushed["criterion"] == "principal" and run(10.0, "vm")["far_max_mpa"] > 9
    assert pushed["peak_s1_mpa"] < 5 and pushed["peak_vm_mpa"] > 9


def _modal(bar, supports, n=4, name="m"):
    from worldstudio import fea_part

    spec = dict(file=str(bar / "bar.step"), match=dict(bbox_mm=[0, 0, 0, 100, 10, 10], vol_cm3=10.0), name="bar", h_mm=2.5, modal=n,
                material=dict(name="steel", E=E, nu=NU, rho=7850, **{"yield": 250e6}), supports=supports, loads=[])
    return fea_part.run(spec, bar / name, log=lambda *a: None)


def test_modal_cantilever_frequencies(bar):
    """A clamped 100 x 10 x 10 mm bar rings at the Euler-Bernoulli frequencies (the two bending directions are a pair)."""
    r = _modal(bar, [dict(centres=[[0, 5, 5, 100]])], 4, "mc")
    rho, A, Lm = 7850.0, 1e-4, 0.1
    i_ = 1e-2 * 1e-2 ** 3 / 12
    f1 = 1.8751 ** 2 / (2 * np.pi) * (E * i_ / (rho * A * Lm ** 4)) ** 0.5
    near(r["freq_hz"][0], f1, 0.06)
    near(r["freq_hz"][1], f1, 0.06)  # (the square section: y and z bending alike)
    near(r["freq_hz"][2] / f1, 6.267, 0.08)  # the second bending mode
    assert r["freq_hz"] == sorted(r["freq_hz"]) and r["rigid_modes_skipped"] == 0
    mf = np.array(r["mass_fraction"])
    assert mf[:2].sum(axis=0)[[1, 2]].max() > 0.5  # the first pair carries most of the mass sideways (y, z), none along x
    assert mf[:, 0].max() < 0.02 and np.load(str(bar / "mc.npz"))["modes"].shape[0] == 4


def test_modal_free_free_bar_skips_the_rigid_modes(bar):
    """No support: six rigid-body modes at ~0 Hz are dropped; the first bending is a free-free beam's 22.373 / (2 pi) ..."""
    r = _modal(bar, [], 2, "mf")
    rho, A, Lm = 7850.0, 1e-4, 0.1
    i_ = 1e-2 * 1e-2 ** 3 / 12
    f1 = 4.7300 ** 2 / (2 * np.pi) * (E * i_ / (rho * A * Lm ** 4)) ** 0.5
    assert r["rigid_modes_skipped"] == 6 and not r["supported"]
    near(r["freq_hz"][0], f1, 0.08)


def test_load_cases_combine_by_superposition(bar):
    """Two cases (a pull down, a push sideways) solved once; the combinations are their factored sums, and the governing one is reported."""
    from worldstudio import fea_part

    spec = dict(file=str(bar / "bar.step"), match=dict(bbox_mm=[0, 0, 0, 100, 10, 10], vol_cm3=10.0), name="bar", h_mm=2.5,
                material=dict(name="steel", E=E, nu=NU, rho=7850, **{"yield": 250e6}), supports=[dict(centres=[[0, 5, 5, 100]])],
                cases=["down", "side"],
                loads=[dict(centres=END, force=[0, 0, -100], type="force", case=0), dict(centres=END, force=[0, -50, 0], type="force", case=1)],
                combos=[dict(name="down", factors=[1, 0]), dict(name="side", factors=[0, 1]), dict(name="mixed", factors=[1.5, 2])])
    r = fea_part.run(spec, bar / "cases", log=lambda *a: None)
    cb = {c["name"]: c for c in r["combos"]}
    assert r["cases"] == ["down", "side"] and set(cb) == {"down", "side", "mixed"}
    near(cb["down"]["umax_um"], F * L ** 3 / (3 * EMM * I) * 1e3, 0.1)
    near(cb["side"]["umax_um"] / cb["down"]["umax_um"], 0.5, 0.02)
    near(cb["mixed"]["umax_um"] / cb["down"]["umax_um"], (1.5 ** 2 + 1.0) ** 0.5, 0.02)  # (1.5 x down + 2 x side: the sides' tip moves are 1.5 and 1.0)
    assert cb["mixed"]["reaction_sum_n"][2] == pytest.approx(150.0, rel=1e-3) and cb["mixed"]["reaction_sum_n"][1] == pytest.approx(100.0, rel=1e-3)
    assert r["governing"] == 2 and r["sf_far"] == pytest.approx(cb["mixed"]["sf_far"]) and cb["mixed"]["balance_error"] < 1e-6
    z = np.load(str(bar / "cases.npz"))
    assert z["vmv_2"].max() == pytest.approx(z["vmv"].max()) and z["vmv_0"].max() < z["vmv_2"].max()


def test_a_torque_and_own_weight_together(bar):
    """(a torque load used to overwrite the density that the own weight needs)"""
    from worldstudio import fea_part

    base = dict(file=str(bar / "bar.step"), match=dict(bbox_mm=[0, 0, 0, 100, 10, 10], vol_cm3=10.0), name="bar", h_mm=3.0,
                material=dict(name="steel", E=E, nu=NU, rho=7850, **{"yield": 250e6}), supports=[dict(centres=[[0, 5, 5, 100]])],
                gravity=dict(accel=[0, 0, -9.81]), loads=[dict(centres=END, moment=[1, 0, 0], type="torque", axis_point_mm=[100, 5, 5])])
    r = fea_part.run(base, bar / "tg", log=lambda *a: None)
    assert r["load_force_n"][2] == pytest.approx(-7850 * 1e-4 * 0.1 * 9.81, rel=0.02)


def test_section_cut_is_closed_and_inside_the_part(bar):
    """The cut of a solved bar: its cap lies on the plane, inside the bar, and the skin plus the cap enclose the kept half."""
    import trimesh
    from worldstudio.step_parts import PartsView

    r = solve(bar, dict(centres=END, force=[0, 0, -F], type="force"))
    z = np.load(str(bar / "out.npz"))
    assert "tet" in z.files
    pos = z["v"].astype(float)
    mesh = trimesh.Trimesh(pos, z["f"], process=False)
    trimesh.repair.fix_winding(mesh)
    vals = dict(vm=z["vmv"].astype(float))
    val = vals["vm"]
    rgb = np.zeros((len(pos), 3))
    out, cols, vv = PartsView._cut(PartsView.__new__(PartsView), mesh, z["tet"], pos, val, rgb, vals, 0.0, 1.0, "vm", {"axis": "x", "frac": 0.5037})
    xs = out.vertices[:, 0]
    assert xs.max() == pytest.approx(0.05037, abs=1e-6) and xs.min() == pytest.approx(0.0, abs=1e-6) and len(cols) == len(out.vertices) == len(vv["vm"])
    out.merge_vertices(digits_vertex=7)  # (the cut points are made per tetrahedron: the same place, twice)
    assert out.is_watertight and out.volume == pytest.approx(0.5037e-5, rel=0.03)


@pytest.fixture(scope="module")
def two_blocks(tmp_path_factory):
    """Two 50 x 10 x 10 mm blocks end to end (a 100 mm bar in two parts): touching at x = 50, as separate solids with their own meshes."""
    import gmsh

    d = tmp_path_factory.mktemp("two")
    gmsh.initialize()
    gmsh.option.setNumber("General.Terminal", 0)
    gmsh.model.occ.addBox(0, 0, 0, 50, 10, 10)
    gmsh.model.occ.addBox(50, 0, 0, 50, 10, 10)
    gmsh.model.occ.synchronize()
    gmsh.write(str(d / "two.step"))
    gmsh.finalize()
    return d


def _asm(two_blocks, m_left, m_right, name):
    from worldstudio import fea_part

    spec = dict(file=str(two_blocks / "two.step"), h_mm=3.0, name="left",
                members=[dict(name="left", material=m_left, match=dict(bbox_mm=[0, 0, 0, 50, 10, 10], vol_cm3=5.0)),
                         dict(name="right", material=m_right, match=dict(bbox_mm=[50, 0, 0, 100, 10, 10], vol_cm3=5.0))],
                supports=[dict(centres=[[0, 5, 5, 100]], type="frictionless", member=0), dict(centres=[[25, 0, 5, 500]], type="frictionless", member=0),
                          dict(centres=[[25, 5, 0, 500]], type="frictionless", member=0)],
                loads=[dict(centres=[[100, 5, 5, 100]], pressure_mpa=-10.0, type="pressure", member=1)])
    return fea_part.run(spec, two_blocks / name, log=lambda *a: None)


def test_assembly_of_one_material_is_one_bar(two_blocks):
    """The same steel in both halves, bonded at x = 50 through meshes that do not match: the bar behaves as one (10 MPa all through)."""
    steel = dict(name="steel", E=200e9, nu=0.3, rho=7850, **{"yield": 250e6})
    r = _asm(two_blocks, steel, steel, "asm1")
    near(r["umax_um"], 10e6 * 0.1 / 200e9 * 1e6, 0.04)
    near(r["far_max_mpa"], 10.0, 0.1)
    assert len(r["members"]) == 2 and r["ties"] and r["ties"][0]["points"] > 20 and r["balance_error"] < 1e-5
    near(r["mass_g"], 2 * 5e-6 * 7850 * 1e3, 0.01)


def test_assembly_of_two_materials_adds_their_flexibilities(two_blocks):
    """Steel then aluminium, bonded: the extension is the two halves' in series (a few % off: the bond holds the lateral contraction of the
    softer half, which a bar of two materials really does), and each half keeps its own yield and mass."""
    steel = dict(name="steel", E=200e9, nu=0.3, rho=7850, **{"yield": 250e6})
    alu = dict(name="alu", E=70e9, nu=0.3, rho=2700, **{"yield": 276e6})
    r = _asm(two_blocks, steel, alu, "asm2")
    near(r["umax_um"], 10e6 * (0.05 / 200e9 + 0.05 / 70e9) * 1e6, 0.08)
    near(r["mass_g"], (5e-6 * 7850 + 5e-6 * 2700) * 1e3, 0.01)
    assert [m["material"] for m in r["members"]] == ["steel", "alu"] and r["members"][1]["mass_g"] == pytest.approx(5e-6 * 2700 * 1e3, rel=0.01)
    assert r["balance_error"] < 1e-5


def test_parts_that_do_not_touch_are_refused(tmp_path):
    import gmsh
    from worldstudio import fea_part

    gmsh.initialize()
    gmsh.option.setNumber("General.Terminal", 0)
    gmsh.model.occ.addBox(0, 0, 0, 50, 10, 10)
    gmsh.model.occ.addBox(51, 0, 0, 49, 10, 10)  # a millimetre apart
    gmsh.model.occ.synchronize()
    gmsh.write(str(tmp_path / "gap.step"))
    gmsh.finalize()
    steel = dict(name="steel", E=200e9, nu=0.3, rho=7850, **{"yield": 250e6})
    spec = dict(file=str(tmp_path / "gap.step"), h_mm=3.0, name="a", members=[
        dict(name="a", material=steel, match=dict(bbox_mm=[0, 0, 0, 50, 10, 10], vol_cm3=5.0)), dict(name="b", material=steel, match=dict(bbox_mm=[51, 0, 0, 100, 10, 10], vol_cm3=4.9))],
        supports=[dict(centres=[[0, 5, 5, 100]], member=0)], loads=[dict(centres=[[100, 5, 5, 100]], force=[0, 0, -10], type="force", member=1)])
    with pytest.raises(ValueError, match="do not touch"):
        fea_part.run(spec, tmp_path / "nt", log=lambda *a: None)


def _grid(x0, y0, z0, x1, y1, z1, step=0.7):
    """Sample points over a rectangle face (a pick on a mesh model: the points of the patch)."""
    import itertools

    ax = [np.arange(a, b + 1e-9, step) if b > a else np.array([a]) for a, b in ((x0, x1), (y0, y1), (z0, z1))]
    return [list(p) for p in itertools.product(*ax)]


def _box_npz(path, boxes):
    """A mesh model's meshes.npz: each box (x0, y0, z0, x1, y1, z1 in mm) a part, vertices in m."""
    import trimesh

    arr = {}
    for i, b in enumerate(boxes):
        m = trimesh.creation.box(extents=[b[3] - b[0], b[4] - b[1], b[5] - b[2]])
        m.apply_translation([(b[0] + b[3]) / 2, (b[1] + b[4]) / 2, (b[2] + b[5]) / 2])
        arr[f"v{i}"] = (m.vertices * 1e-3).astype(np.float32)
        arr[f"f{i}"] = m.faces.astype(np.int32)
    np.savez(path, **arr)


def test_a_bar_from_a_surface_mesh_pulled(tmp_path):
    """A part that is only a triangle mesh (an STL, a URDF link): meshed from its surface, the picked patches found by where they are: a bar pulled
    with 10 MPa is stretched by sigma L / E and its stress is 10 MPa through."""
    from worldstudio import fea_part

    _box_npz(tmp_path / "m.npz", [[0, 0, 0, 100, 10, 10]])
    steel = dict(name="steel", E=200e9, nu=0.3, rho=7850, **{"yield": 250e6})
    spec = dict(h_mm=3.0, name="bar", members=[dict(name="bar", material=steel, surface=dict(npz=str(tmp_path / "m.npz"), pid=0))],
                supports=[dict(patch=_grid(0, 0, 0, 0, 10, 10), type="frictionless", member=0), dict(patch=_grid(0, 0, 0, 100, 0, 10), type="frictionless", member=0), dict(patch=_grid(0, 0, 0, 100, 10, 0), type="frictionless", member=0)],
                loads=[dict(patch=_grid(100, 0, 0, 100, 10, 10), pressure_mpa=-10.0, type="pressure", member=0)])
    r = fea_part.run(spec, tmp_path / "bar", log=lambda *a: None)
    near(r["umax_um"], 10e6 * 0.1 / 200e9 * 1e6, 0.06)
    near(r["far_max_mpa"], 10.0, 0.12)
    near(r["mass_g"], 1e-5 * 7850 * 1e3, 0.01)


def test_an_open_surface_mesh_is_refused(tmp_path):
    import trimesh
    from worldstudio import fea_part

    m = trimesh.creation.box(extents=[10, 10, 10])
    keep = np.abs(m.triangles_center[:, 2]) > 4.9  # only its top and bottom: no inside
    np.savez(tmp_path / "o.npz", v0=(m.vertices * 1e-3).astype(np.float32), f0=m.faces[keep].astype(np.int32))
    steel = dict(name="steel", E=200e9, nu=0.3, rho=7850, **{"yield": 250e6})
    spec = dict(h_mm=3.0, name="o", members=[dict(name="o", material=steel, surface=dict(npz=str(tmp_path / "o.npz"), pid=0))],
                supports=[dict(patch=[[-5, 0, 0]], member=0)], loads=[dict(patch=[[5, 0, 0]], force=[0, 0, -1], type="force", member=0)])
    with pytest.raises(ValueError, match="not closed|closed"):
        fea_part.run(spec, tmp_path / "o", log=lambda *a: None)


def test_the_limit_of_a_case_is_found_exactly(tmp_path):
    """The factor on a case at which the safety factor reaches the target: a bar under 10 MPa of 250 MPa yield, target 2, holds 12.5 times the load."""
    from worldstudio import fea_part

    _box_npz(tmp_path / "m.npz", [[0, 0, 0, 100, 10, 10]])
    steel = dict(name="steel", E=200e9, nu=0.3, rho=7850, **{"yield": 250e6})
    spec = dict(h_mm=3.0, name="bar", members=[dict(name="bar", material=steel, surface=dict(npz=str(tmp_path / "m.npz"), pid=0))], cases=["pull"],
                supports=[dict(patch=_grid(0, 0, 0, 0, 10, 10), type="frictionless", member=0), dict(patch=_grid(0, 0, 0, 100, 0, 10), type="frictionless", member=0),
                          dict(patch=_grid(0, 0, 0, 100, 10, 0), type="frictionless", member=0)],
                loads=[dict(patch=_grid(100, 0, 0, 100, 10, 10), pressure_mpa=-10.0, type="pressure", member=0, case=0)],
                limit=dict(case=0, target_sf=2.0, base=[0.0]))
    r = fea_part.run(spec, tmp_path / "lim", log=lambda *a: None)
    assert r["limit"] and r["limit"]["target_sf"] == 2.0
    near(r["limit"]["factor"], 12.5, 0.15)
