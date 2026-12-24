# study-cookbook

**Question:** What does each design step of a small robot arm give in numbers, for an arm that carries 1 kg at 0.5 m; and how much does the real plate shape change the deflection stated for the reBot?

## What it says

- With 2 kg at the stretched tool, reBot's real upper-arm plates let the tool move 3.6 to 5.9 mm; the straight beam of the study gave 0.85 mm.
- In the example arm, the drives cause 92 % of the tool's drop and the tubes 8 % (joint stiffness assumed).

## Results

| Metric | Group | Value | Unit | Change | How |
|---|---|---|---|---|---|

## Record

- **Run:** 20261224-080522_study-cookbook
- **Question:** What does each design step of a small robot arm give in numbers, for an arm that carries 1 kg at 0.5 m; and how much does the real plate shape change the deflection stated for the reBot?
- **Started:** 2026-12-24T08:05:22-05:00
- **Duration:** 17.2 s
- **Command:** tools/study_cookbook.py
- **Code:** commit 5505e8cbdc, all committed
- **Python:** 3.12.3, coal 3.0.3, libpinocchio 4.1.0, matplotlib 3.10.9, mujoco 4.1.0, numpy 2.5.2, pandas 3.0.5, pin 4.1.0, plotly 7.2.0, pydantic 2.12.5, PyYAML 6.0.3, scipy 1.17.1, torch 2.14.1+cu130, trimesh 4.12.2, xlsxwriter 3.3.7
- **Computer:** AMD Ryzen 9 8945HX with Radeon Graphics, Linux
- **Note:** –

## Settings

```json
{
 "load_kg": 1.0,
 "gripper_kg": 0.3,
 "lengths_m": [
  0.25,
  0.17,
  0.08
 ],
 "seed": 7
}
```

## Do it again

```
python tools/exprec.py verify 20261224-080522_study-cookbook
python tools/exprec.py rerun 20261224-080522_study-cookbook
```
