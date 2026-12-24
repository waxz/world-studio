# study-diligence

**Question:** What do published values say about industrial, collaborative and open arms: reliability, handling time, price against stand-still?

## What it says

- Published values only. The price of an hour of stand-still is ASSUMED. The handling times are lower limits for the slower speeds.

## Results

| Metric | Group | Value | Unit | Change | How |
|---|---|---|---|---|---|

## Record

- **Run:** 20261224-061754_study-diligence
- **Question:** What do published values say about industrial, collaborative and open arms: reliability, handling time, price against stand-still?
- **Started:** 2026-12-24T06:17:54-05:00
- **Duration:** 0.8 s
- **Command:** tools/study_diligence.py
- **Code:** commit becb512c62, 2 of 2 source files not committed (copies in code/)
- **Python:** 3.12.3, coal 3.0.3, libpinocchio 4.1.0, matplotlib 3.10.9, mujoco 4.1.0, numpy 2.5.2, pandas 3.0.5, pin 4.1.0, plotly 7.2.0, pydantic 2.12.5, PyYAML 6.0.3, scipy 1.17.1, torch 2.14.1+cu130, trimesh 4.12.2, xlsxwriter 3.3.7
- **Computer:** AMD Ryzen 9 8945HX with Radeon Graphics, Linux
- **Note:** –

## Settings

```json
{
 "usd_per_eur": 1.0678,
 "standstill_usd_h": 100.0
}
```

## Do it again

```
python tools/exprec.py verify 20261224-061754_study-diligence
python tools/exprec.py rerun 20261224-061754_study-diligence
```
