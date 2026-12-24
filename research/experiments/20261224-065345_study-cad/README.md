# study-cad

**Question:** What do the published CAD files of robot arms show about their construction, and how do two separate link plates compare with a closed tube?

## What it says

- The 15 mm jog in reBot's upper-arm plates makes the pair 9 times softer in the plane of motion and 12 times softer in twist than straight strips, if nothing ties the middles of the plates.
- A stiff spacer between the middles makes the pair 19 times stiffer in twist but only 1.6 times in the plane of motion; a closed tube of the same mass would be 19 times stiffer than the pair with spacer, with a wall of only 0.83 mm.

## Results

| Metric | Group | Value | Unit | Change | How |
|---|---|---|---|---|---|

## Record

- **Run:** 20261224-065345_study-cad
- **Question:** What do the published CAD files of robot arms show about their construction, and how do two separate link plates compare with a closed tube?
- **Started:** 2026-12-24T06:53:45-05:00
- **Duration:** 57.0 s
- **Command:** tools/study_cad.py
- **Code:** commit becb512c62, 4 of 4 source files not committed (copies in code/)
- **Python:** 3.12.3, coal 3.0.3, libpinocchio 4.1.0, matplotlib 3.10.9, mujoco 4.1.0, numpy 2.5.2, pandas 3.0.5, pin 4.1.0, plotly 7.2.0, pydantic 2.12.5, PyYAML 6.0.3, scipy 1.17.1, torch 2.14.1+cu130, trimesh 4.12.2, xlsxwriter 3.3.7
- **Computer:** AMD Ryzen 9 8945HX with Radeon Graphics, Linux
- **Note:** –

## Settings

```json
{
 "aluminium_g_cm3": 2.68,
 "volume_grid_mm": 4,
 "wall_points": 4000
}
```

## Do it again

```
python tools/exprec.py verify 20261224-065345_study-cad
python tools/exprec.py rerun 20261224-065345_study-cad
```
