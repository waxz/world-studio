"""A strength study as a file: parts found again by name, picks kept, and the refusals."""
import json
from pathlib import Path

import pytest
import yaml

from worldstudio import design_web as dw

PARTS = [
    {"id": 7, "name": "Link", "bbox_mm": [0, 0, 0, 10, 100, 20], "vol_cm3": 5.0},
    {"id": 9, "name": "Disk", "bbox_mm": [0, 0, 0, 30, 30, 5], "vol_cm3": 3.0},
    {"id": 12, "name": "Disk", "bbox_mm": [50, 0, 0, 80, 30, 5], "vol_cm3": 3.0},  # (a twin elsewhere)
]


def doc(**kw):
    d = {"format": dw.STUDY_FORMAT, "version": 1, "title": "t", "model": "m.step",
         "part": dw._part_ref(PARTS[0]),
         "study": {"material": "aluminium 6061-T6", "h_mm": 3, "supports": [{"label": "s"}], "loads": [{"label": "l", "type": "torque", "torque": 2}],
                   "members": [{"part": dw._part_ref(PARTS[2]), "material": "aluminium 6061-T6"}],
                   "picks": {"support": [[60.0, 10.0, 5.0, 100.0]]}, "pick_parts": {"support": dw._part_ref(PARTS[2])}}}
    d.update(kw)
    return d


@pytest.fixture
def env(tmp_path):
    out = tmp_path / "cache"
    out.mkdir()
    (out / "parts.json").write_text(json.dumps({"parts": PARTS}), encoding="utf-8")
    return tmp_path / "design", [tmp_path], tmp_path / "m.step", out


def run(env, d, **kw):
    folder, roots, path, out = env
    return dw._cad_study_file("design_cad_study_import", {"text": yaml.safe_dump(d), **kw}, None, folder, roots, path, out)


def test_import_finds_the_parts_by_name_and_place(env):
    r = run(env, doc())
    assert r["id"] == 7 and r["members"] == [12]  # the twin disk that is where the study said, not the first by name
    st = json.loads((env[3] / "study_7.json").read_text(encoding="utf-8"))
    assert st["members"] == [{"id": 12, "material": "aluminium 6061-T6"}] and st["pick_parts"] == {"support": 12}
    assert st["picks"]["support"][0][0] == 60.0


def test_import_asks_before_replacing_and_clears_old_results(env):
    run(env, doc())
    (env[3] / "fea_7.json").write_text("{}", encoding="utf-8")
    r = run(env, doc())
    assert r.get("exists") and (env[3] / "fea_7.json").exists()  # nothing written, nothing lost
    run(env, doc(), replace=True)
    assert not (env[3] / "fea_7.json").exists()


@pytest.mark.parametrize("bad, why", [
    ({"format": "other"}, "not a World Studio"),
    ({"part": {"name": "Nope", "bbox_mm": [0] * 6, "vol_cm3": 1}}, "no part named"),
    ({"version": 9}, "newer"),
])
def test_import_refusals(env, bad, why):
    with pytest.raises(ValueError, match=why):
        run(env, doc(**bad))


def test_unknown_material_is_refused(env):
    d = doc()
    d["study"]["material"] = "unobtainium"
    with pytest.raises(ValueError, match="material"):
        run(env, d)


def test_a_file_outside_the_study_folders_is_refused(env, tmp_path):
    f = Path(tmp_path.parent / "x.study.yaml")
    f.write_text("a: 1", encoding="utf-8")
    folder, roots, path, out = env
    with pytest.raises(PermissionError):
        dw._cad_study_file("design_cad_study_import", {"file": str(f)}, None, folder, [tmp_path / "sub"], path, out)


def test_the_shown_parts_come_back_with_the_study(env):
    d = doc(view={"shown": [dw._part_ref(PARTS[0]), dw._part_ref(PARTS[2])], "selected": [dw._part_ref(PARTS[0])]})
    r = run(env, d)
    assert r["shown"] == [7, 12] and r["selected"] == [7] and r["pose"] is None


def test_a_folder_of_stl_files_and_a_urdf_are_listed_as_models(tmp_path):
    import trimesh

    (tmp_path / "print").mkdir()
    for n in ("a", "b"):
        trimesh.creation.box(extents=(1, 1, 1)).export(tmp_path / "print" / f"{n}.stl")
    (tmp_path / "arm.urdf").write_text("<robot name='x'/>")
    kinds = {Path(f["path"]).name: f["kind"] for f in dw._cad_files([tmp_path])}
    assert kinds == {"print": "folder", "arm.urdf": "urdf"}  # (the two STL files belong to their folder)
