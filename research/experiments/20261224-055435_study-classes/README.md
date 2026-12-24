# study-classes

**Question:** Which strengths and limits do the published values of all surveyed arms show, by class?

## What it says

- Published values only. A missing value means not found in the documents read, not absent.

## Results

| Metric | Group | Value | Unit | Change | How |
|---|---|---|---|---|---|

## Record

- **Run:** 20261224-055435_study-classes
- **Question:** Which strengths and limits do the published values of all surveyed arms show, by class?
- **Started:** 2026-12-24T05:54:35-05:00
- **Duration:** 0.1 s
- **Command:** tools/study_classes.py
- **Code:** commit becb512c62, 2 of 2 source files not committed (copies in code/)
- **Python:** 3.12.3, coal 3.0.3, libpinocchio 4.1.0, matplotlib 3.10.9, mujoco 4.1.0, numpy 2.5.2, pandas 3.0.5, pin 4.1.0, plotly 7.2.0, pydantic 2.12.5, PyYAML 6.0.3, scipy 1.17.1, torch 2.14.1+cu130, trimesh 4.12.2, xlsxwriter 3.3.7
- **Computer:** AMD Ryzen 9 8945HX with Radeon Graphics, Linux
- **Note:** –

## Settings

```json
{
 "need": [
  3.0,
  0.65
 ],
 "light": 10.0,
 "eur": 1.0678,
 "duration": {
  "kinova_gen3": "2 kg continuous",
  "galaxea_a1x": "3 kg continuous at 0.6 m",
  "openarm2": "4.1 kg for 1 min",
  "berkeley_blue": "2 kg for about 2 min",
  "raipal": "5 kg for 25 min"
 }
}
```

## Do it again

```
python tools/exprec.py verify 20261224-055435_study-classes
python tools/exprec.py rerun 20261224-055435_study-classes
```
