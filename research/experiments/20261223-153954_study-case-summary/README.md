# study-case-summary

**Question:** How sure is the answer for case 1?

## Results

| Metric | Group | Value | Unit | Change | How |
|---|---|---|---|---|---|

## Record

- **Run:** 20261223-153954_study-case-summary
- **Question:** How sure is the answer for case 1?
- **Started:** 2026-12-23T15:39:54-05:00
- **Duration:** 0.4 s
- **Command:** tools/study_case_summary.py research/experiments/20261223-153625_study-case-draws-0 research/experiments/20261223-153721_study-case-draws-1 research/experiments/20261223-153812_study-case-draws-2 research/experiments/20261223-153903_study-case-draws-3
- **Code:** commit becb512c62, 2 of 2 source files not committed (copies in code/)
- **Python:** 3.12.3, coal 3.0.3, libpinocchio 4.1.0, matplotlib 3.10.9, mujoco 4.1.0, numpy 2.5.2, pandas 3.0.5, pin 4.1.0, plotly 7.2.0, pydantic 2.12.5, PyYAML 6.0.3, scipy 1.17.1, torch 2.14.1+cu130, trimesh 4.12.2, xlsxwriter 3.3.7
- **Computer:** AMD Ryzen 9 8945HX with Radeon Graphics, Linux
- **Note:** –

## Settings

```json
{
 "runs": [
  "research/experiments/20261223-153625_study-case-draws-0",
  "research/experiments/20261223-153721_study-case-draws-1",
  "research/experiments/20261223-153812_study-case-draws-2",
  "research/experiments/20261223-153903_study-case-draws-3"
 ]
}
```

## Do it again

```
python tools/exprec.py verify 20261223-153954_study-case-summary
python tools/exprec.py rerun 20261223-153954_study-case-summary
```
