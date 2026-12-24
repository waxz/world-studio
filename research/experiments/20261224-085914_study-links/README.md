# study-links

**Question:** How far do reBot's upper arm and forearm let the tool drop under 2 kg with their real parts, and how much stiffer are closed links that use the same screw holes?

## What it says

- With 2 kg at the stretched tool, both links together let the tool drop 1.97 to 8.07 mm as built and 0.59 mm with closed links on the same screws.

## Results

| Metric | Group | Value | Unit | Change | How |
|---|---|---|---|---|---|

## Record

- **Run:** 20261224-085914_study-links
- **Question:** How far do reBot's upper arm and forearm let the tool drop under 2 kg with their real parts, and how much stiffer are closed links that use the same screw holes?
- **Started:** 2026-12-24T08:59:14-05:00
- **Duration:** 316.0 s
- **Command:** tools/study_links.py
- **Code:** commit 5505e8cbdc, all committed
- **Python:** 3.12.3, coal 3.0.3, libpinocchio 4.1.0, matplotlib 3.10.9, mujoco 4.1.0, numpy 2.5.2, pandas 3.0.5, pin 4.1.0, plotly 7.2.0, pydantic 2.12.5, PyYAML 6.0.3, scipy 1.17.1, torch 2.14.1+cu130, trimesh 4.12.2, xlsxwriter 3.3.7
- **Computer:** AMD Ryzen 9 8945HX with Radeon Graphics, Linux
- **Note:** –

## Settings

```json
{
 "load_kg": 2,
 "mesh_mm": 5.0,
 "E_MPa": 70000.0,
 "abs_MPa": {
  "solid": 2200.0,
  "printed": 700.0
 },
 "filling": 0.3
}
```

## Do it again

```
python tools/exprec.py verify 20261224-085914_study-links
python tools/exprec.py rerun 20261224-085914_study-links
```
