"""bom_check: the BOM's tables read, names and specifications matched to an assembly's parts, the counts compared (docs/bom-check-workflow.md)."""
import json

from worldstudio.bom_check import Rules, check, main, norm, read_bom, report, _score, Row

BOM = """# Arm

| Date | Version | File Name |
|---|---|---|
| 2026-07-09 | v1.0 | arm.step |

## 3D Printed Parts

| Part Description | Image | File Name | Material | Qty | Notes |
|----------|------|--------|------|----------|------|
| Base Plate | <img src="a.png"> | 01-BASE-Plate.step | ABS | 1 | |
| Finger | | `01_Finger.step` | ABS | 2 | |
| Cable clip | | [clip.stp](./clip.stp) | ABS | 2 | optional |
| - | Reference Price | Average **50$** | | | |

## Purchased Parts

| Name | Specification / Model | Quantity | Reference Price | Notes |
|------|----------|------|----------|------|
| Brushless motor | DM4310(V4) | 4 | 120 $/unit | [shop](https://x) |
| Bearing | 6803ZZ | 2 | 13 $ | |
| Silicone pad | 30x9x2mm | 1 | 10 $ | |
| Screw | HM3-12mm screw | 14+ | | |
| Screw | HM3-25mm screw | 6+ | | |
| Screw | KM3*9mm screw | 5+ | | |
| Dowel pin | M4*8mm | Several | | |
| CAN-USB driver board | | 1 | 15 $ | |

## Power Supply

| Name | Specification | Qty |
|---|---|---|
| Power Supply | LRS-350-24 | 1 |
"""


def parts(**counts):
    out, k = [], 0
    for name, n in counts.items():
        for _ in range(n):
            out.append({"id": k, "name": name.replace("__", "-"), "ext_mm": [10.0, 5.0, 2.0]})
            k += 1
    return out


ASM = parts(**{"01_BASE_Plate": 1, "01_Finger": 2, "DM__J4310": 4, "6__BEARING__F6803ZZ__OD26ID17H5": 2, "SILICONE__L30W9H2": 2,
               "HM3__12": 7, "HM3__26": 6, "KM3__9": 6, "PIN__D4L7": 3, "S__M4__5__JIMI": 2})


def test_tables_read_with_sections_files_and_quantities(tmp_path):
    f = tmp_path / "README.md"
    f.write_text(BOM)
    rows = read_bom(f)
    assert [r.file for r in rows if r.file] == ["01-BASE-Plate", "01_Finger", "clip"]            # the changelog and price lines left out
    by = {r.spec: r for r in rows if r.spec}
    assert by["HM3-12mm screw"].qty == 14 and by["HM3-12mm screw"].at_least
    assert by["M4*8mm"].any_qty and by["M4*8mm"].qty is None
    assert by["LRS-350-24"].section == "Power Supply" and rows[0].section == "3D Printed Parts"
    csvf = tmp_path / "bom.csv"
    csvf.write_text("Name,File,Qty\nBase,01_BASE_Plate.step,1\nScrew M3,,8+\n")
    c = read_bom(csvf)
    assert c[0].file == "01_BASE_Plate" and c[1].qty == 8 and c[1].at_least


def test_names_and_specifications_matched():
    assert norm("01-Rail-Bracket.step") == norm("01_Rail_Bracket") == "01_rail_bracket"
    s = lambda spec, part, name="": _score(Row("", name, spec=spec), part)  # noqa: E731
    assert s("HM3-12mm screw", "HM3-12")[0] >= 3 and s("HM3-12mm screw", "7-HM3-12")[0] >= 3
    assert s("KM3*8mm Socket Micro Profile Head Screw", "KM3-8-XIAO")[0] >= 3
    assert s("DM4310(V4)", "DM-J4310")[0] >= 3 and s("RobStride RS00", "9-M-RS00")[0] >= 3
    assert s("30x9x2mm", "SILICONE-L30W9H2", "Silicone pad")[0] >= 3
    sc, note = s("6803ZZ", "6-BEARING-F6803ZZ-OD26ID17H5", "Bearing")
    assert sc >= 3 and "F6803ZZ" in note                                                          # flanged: a variant to check
    assert 1.5 <= s("HM3-25mm screw", "HM3-26")[0] < 3                                            # the same family: offered, not taken
    assert s("MGN9-170mm", "RAIL-170", "Linear rail")[0] >= 3 and s("MGN9", "SLIDER", "Slider block")[0] >= 3
    assert s("HM3-12mm screw", "KM3-16")[0] < 1.5


def test_counts_compared_and_leftovers(tmp_path):
    f = tmp_path / "README.md"
    f.write_text(BOM)
    rules = Rules(skip_sections=["power supply"], optional=["clip"])
    res = check(ASM, read_bom(f), rules)
    st = {(x.row.file or x.row.spec): x for x in res["lines"]}
    assert st["01-BASE-Plate"].status == "ok" and st["01_Finger"].status == "ok"
    assert st["clip"].status == "optional"
    assert st["DM4310(V4)"].status == "ok" and st["DM4310(V4)"].parts == ["DM-J4310"]
    assert st["6803ZZ"].status == "ok" and "variant" in st["6803ZZ"].note
    assert st["30x9x2mm"].status == "differs"                                                     # 2 in the assembly, 1 listed
    assert st["HM3-12mm screw"].status == "spares"                                                # 7 of 14+
    assert st["HM3-25mm screw"].status == "missing" and "HM3-26" in st["HM3-25mm screw"].candidates
    assert st["KM3*9mm screw"].status == "more"                                                   # 6 against 5+
    assert st[""].status == "not_modelled"                                                        # the driver board (no spec)
    left = {n for n, *_ in res["unaccounted"]}
    assert {"HM3-26", "S-M4-5-JIMI"} <= left and "PIN-D4L7" in left | {p for x in res["lines"] for p in x.parts}
    assert res["summary"]["skipped_rows"] == 1
    text = report(res, "test", "arm.step", "README.md")
    assert "**not in the BOM**" in text and "HM3-26" in text


def test_command_line_exit_status(tmp_path):
    bom = tmp_path / "README.md"
    bom.write_text(BOM)
    pj = tmp_path / "parts.json"
    pj.write_text(json.dumps({"parts": ASM}))
    rules = tmp_path / "rules.yaml"
    rules.write_text("skip_sections: [power supply]\noptional: [clip]\nnotes: {HM3-26: 'the BOM says 25'}\n")
    out, js = tmp_path / "r.md", tmp_path / "r.json"
    assert main([str(pj), str(bom), "--rules", str(rules), "--out", str(out), "--json", str(js)]) == 1   # differences: 1
    assert "the BOM says 25" in out.read_text() and json.loads(js.read_text())["summary"]["differ"] >= 3
    clean = tmp_path / "ok.md"
    clean.write_text("## Parts\n\n| Name | File | Qty |\n|---|---|---|\n| Base | 01_BASE_Plate.step | 1 |\n")
    one = tmp_path / "one.json"
    one.write_text(json.dumps({"parts": parts(**{"01_BASE_Plate": 1})}))
    assert main([str(one), str(clean)]) == 0
    assert main([str(one), str(tmp_path / "missing.md")]) == 2


def test_exploded_page_carries_parts_meshes_and_rows(tmp_path):
    import base64
    import re

    import numpy as np

    from worldstudio.bom_report import build, simplify

    # a fine sphere-ish mesh: simplified below the budget, its winding and its box kept
    t, f = np.meshgrid(np.linspace(0, np.pi, 60), np.linspace(0, 2 * np.pi, 120), indexing="ij")
    V = np.stack([np.sin(t) * np.cos(f), np.sin(t) * np.sin(f), np.cos(t)], -1).reshape(-1, 3)
    F = np.array([[i * 120 + j, (i + 1) * 120 + j, i * 120 + (j + 1) % 120] for i in range(59) for j in range(120)])
    Vs, Fs = simplify(V, F, 2000)
    assert len(Fs) <= 2000 and len(Fs) > 100 and np.allclose(Vs.min(0), V.min(0), atol=0.2)
    asm = [{"id": 0, "name": "01_BASE_Plate", "group": "Arm / Base / Printed", "ext_mm": [10, 10, 10], "bbox_mm": [0, 0, 0, 10, 10, 10], "vol_cm3": 1, "tris": len(F)},
           {"id": 1, "name": "HM3-26", "group": "Arm / Base / Bought", "ext_mm": [3, 3, 26], "bbox_mm": [0, 0, 0, 3, 3, 26], "vol_cm3": 0.1, "tris": len(F), "kind": "small"}]
    np.savez(tmp_path / "meshes.npz", v0=(V * 5e-3).astype(np.float32), f0=F.astype(np.int32), v1=(V * 1e-3).astype(np.float32), f1=F.astype(np.int32))
    bom = tmp_path / "README.md"
    bom.write_text("## Parts\n\n| Name | File | Qty |\n|---|---|---|\n| Base | 01_BASE_Plate.step | 1 |\n")
    res = check(asm, read_bom(bom))
    html = build(asm, tmp_path / "meshes.npz", res, "test arm", "arm.step", "README.md")
    data = json.loads(re.search(r'<script id="data" type="application/json">(.*?)</script>', html, re.S).group(1))
    by = {p["name"]: p for p in data["parts"]}
    assert by["01_BASE_Plate"]["status"] == "agree" and by["HM3-26"]["status"] == "extra" and by["HM3-26"]["sub"] == "Base"
    blob = base64.b64decode(re.search(r'atob\("([A-Za-z0-9+/=]*)"\)', html).group(1))
    m = by["01_BASE_Plate"]["mesh"]
    assert m["vo"] % 4 == 0 and m["io"] % 4 == 0 and m["io"] + m["in"] * (4 if m["i32"] else 2) <= len(blob)
    q = np.frombuffer(blob, np.uint16, m["vn"] * 3, m["vo"]).reshape(-1, 3)
    assert q.max() == 65535 and q.min() == 0                     # positions packed across the part's box
    assert "__MESH_B64__" not in html and "/*__DATA__*/" not in html


def test_studio_serves_only_a_runs_own_files(tmp_path, monkeypatch):
    from worldstudio import bom_web

    runs = tmp_path / "design" / "bom"
    (runs / "arm").mkdir(parents=True)
    (runs / "arm" / "explode.html").write_text("<html></html>")
    (runs / "arm" / "meta.json").write_text("{}")
    (tmp_path / "secret.txt").write_text("no")
    monkeypatch.setattr(bom_web, "runs_dir", lambda app: runs)
    assert bom_web.page_file(None, "arm/explode.html") == (runs / "arm" / "explode.html").resolve()
    for bad in ("arm/meta.json", "../secret.txt", "arm/../../secret.txt", "arm", "../../secret.txt/explode.html", "x/explode.html"):
        assert bom_web.page_file(None, bad) is None, bad
    md = tmp_path / "README.md"
    md.write_text("| Name | File | Qty |\n|---|---|---|\n| a | a.step | 1 |\n")
    notes = tmp_path / "notes.md"
    notes.write_text("# notes\n\nno table here\n")
    assert bom_web._looks_like_bom(md) and not bom_web._looks_like_bom(notes)


def test_cad_folders_added_kept_and_guarded(tmp_path):
    import pytest as _pt

    from worldstudio import bom_web, design_web as dw

    ws = tmp_path / "ws"
    cad = tmp_path / "parts" / "arm"
    (cad / "sub").mkdir(parents=True)
    (cad / "arm.step").write_text("ISO-10303-21;")
    (cad / "sub" / "plate.stp").write_text("ISO-10303-21;")
    (ws / "design").mkdir(parents=True)
    assert dw.cad_folders(ws) == []
    dw.save_cad_folders(ws, [str(tmp_path / "parts"), str(tmp_path / "parts")])            # kept once
    assert dw.cad_folders(ws) == [str((tmp_path / "parts").resolve())]
    assert (tmp_path / "parts").resolve() in dw._cad_roots(ws)                                # the CAD cards look there
    found = {s["label"] for s in bom_web._step_files([(tmp_path / "parts").resolve()])}
    assert found == {"arm/arm.step", "arm/sub/plate.stp"}
    for bad, err in (("/", PermissionError), ("/etc", PermissionError), ("relative/path", ValueError), (str(tmp_path / "missing"), ValueError)):
        with _pt.raises(err):
            dw.check_cad_folder(bad)
    out = bom_web._folders(ws, "bom_dirs", {"path": str(tmp_path / "parts") + "/"}, dw)
    assert out["dirs"] == [str(cad.resolve())] and out["is_dir"] and out["steps_here"] == 2
    assert sorted(out["step_names"]) == ["arm/arm.step", "arm/sub/plate.stp"] and out["parent"] == str(tmp_path.resolve())
    root = bom_web._folders(ws, "bom_dirs", {"path": "/"}, dw)                                # the browser at the root: no system folders
    assert root["parent"] is None and not any(d in ("/etc", "/proc", "/usr", "/sys") for d in root["dirs"])
    assert bom_web._folders(ws, "bom_dirs", {"path": "/etc/"}, dw) == {**bom_web._folders(ws, "bom_dirs", {"path": "/etc/"}, dw), "dirs": [], "system": True}
