# study-example

**Question:** Can one pose be calculated by hand, and do program and MuJoCo agree?

## What it says

- Masses and places are read from the model (the drawing); the hand calculation is independent only in its formulas.

## Results

| Metric | Group | Value | Unit | Change | How |
|---|---|---|---|---|---|

## Record

- **Run:** 20261223-152223_study-example
- **Question:** Can one pose be calculated by hand, and do program and MuJoCo agree?
- **Started:** 2026-12-23T15:22:23-05:00
- **Duration:** 21.1 s
- **Command:** tools/study_example.py
- **Code:** commit becb512c62, 25 of 32 source files not committed (copies in code/)
- **Python:** 3.12.3, coal 3.0.3, libpinocchio 4.1.0, matplotlib 3.10.9, mujoco 4.1.0, numpy 2.5.2, pandas 3.0.5, pin 4.1.0, plotly 7.2.0, pydantic 2.12.5, PyYAML 6.0.3, scipy 1.17.1, torch 2.14.1+cu130, trimesh 4.12.2, xlsxwriter 3.3.7
- **Computer:** AMD Ryzen 9 8945HX with Radeon Graphics, Linux
- **Note:** –

## Settings

```json
{
 "load": 2.0,
 "accel": 2.0,
 "speed": 1.0
}
```

## Do it again

```
python tools/exprec.py verify 20261223-152223_study-example
python tools/exprec.py rerun 20261223-152223_study-example
```
