# study-market

**Question:** Which arms are offered on AliExpress, at which price, and do they satisfy case 1?

## What it says

- Search-list prices of one day; versions, completeness and sellers not verified.

## Results

| Metric | Group | Value | Unit | Change | How |
|---|---|---|---|---|---|

## Record

- **Run:** 20261224-053459_study-market
- **Question:** Which arms are offered on AliExpress, at which price, and do they satisfy case 1?
- **Started:** 2026-12-24T05:34:59-05:00
- **Duration:** 0.1 s
- **Command:** tools/study_market.py
- **Code:** commit becb512c62, 2 of 2 source files not committed (copies in code/)
- **Python:** 3.12.3, coal 3.0.3, libpinocchio 4.1.0, matplotlib 3.10.9, mujoco 4.1.0, numpy 2.5.2, pandas 3.0.5, pin 4.1.0, plotly 7.2.0, pydantic 2.12.5, PyYAML 6.0.3, scipy 1.17.1, torch 2.14.1+cu130, trimesh 4.12.2, xlsxwriter 3.3.7
- **Computer:** AMD Ryzen 9 8945HX with Radeon Graphics, Linux
- **Note:** –

## Settings

```json
{
 "eur": 1.0678,
 "yen": 161.76250234126238,
 "need": [
  3.0,
  0.65
 ]
}
```

## Do it again

```
python tools/exprec.py verify 20261224-053459_study-market
python tools/exprec.py rerun 20261224-053459_study-market
```
