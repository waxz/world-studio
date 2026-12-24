# study-prices

**Question:** What do the motors and parts of the arm cost, and what do the motor sets cost on several price bases?

## What it says

- Prices of one day, one country, single pieces, without shipping; sellers are not verified. Belts and spring ASSUMED.

## Results

| Metric | Group | Value | Unit | Change | How |
|---|---|---|---|---|---|

## Record

- **Run:** 20261224-014834_study-prices
- **Question:** What do the motors and parts of the arm cost, and what do the motor sets cost on several price bases?
- **Started:** 2026-12-24T01:48:34-05:00
- **Duration:** 0.3 s
- **Command:** tools/study_prices.py
- **Code:** commit becb512c62, 2 of 2 source files not committed (copies in code/)
- **Python:** 3.12.3, coal 3.0.3, libpinocchio 4.1.0, matplotlib 3.10.9, mujoco 4.1.0, numpy 2.5.2, pandas 3.0.5, pin 4.1.0, plotly 7.2.0, pydantic 2.12.5, PyYAML 6.0.3, scipy 1.17.1, torch 2.14.1+cu130, trimesh 4.12.2, xlsxwriter 3.3.7
- **Computer:** AMD Ryzen 9 8945HX with Radeon Graphics, Linux
- **Note:** –

## Settings

```json
{
 "yen_per_dollar": 161.76250234126238,
 "spring": 40,
 "belts": 90,
 "kit": 1799,
 "parts": {
  "boards": 30,
  "bearings": 51,
  "rail, sliders, gear, pad": 97,
  "machined parts (B601-DM)": 250,
  "printed parts (B601-DM)": 50,
  "power supply": 96.98999999999998
 }
}
```

## Do it again

```
python tools/exprec.py verify 20261224-014834_study-prices
python tools/exprec.py rerun 20261224-014834_study-prices
```
