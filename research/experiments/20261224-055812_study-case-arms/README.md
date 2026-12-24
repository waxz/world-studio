# study-case-arms

**Question:** How do conventional, collaborative and light open arms differ in payload per own mass, in the distance to keep from a person, and at the hand?

## What it says

- Stops of different kinds and speeds: the distances show orders of size, they are no ranking. Reaction time ASSUMED. The hand values are calculated, not measured.

## Results

| Metric | Group | Value | Unit | Change | How |
|---|---|---|---|---|---|
| apparent_kg | reBot B601-RS | 0.4228 | kg |  | median of `hand.apparent_kg` |
| apparent_kg | UR5e | 10.88 | kg |  | median of `hand.apparent_kg` |
| links_only_kg | reBot B601-RS | 0.3808 | kg |  | median of `hand.links_only_kg` |
| links_only_kg | UR5e | 1.322 | kg |  | median of `hand.links_only_kg` |
| push_n | reBot B601-RS | 2.366 | N |  | median of `hand.push_n` |
| push_n | UR5e | 22.24 | N |  | median of `hand.push_n` |

## Record

- **Run:** 20261224-055812_study-case-arms
- **Question:** How do conventional, collaborative and light open arms differ in payload per own mass, in the distance to keep from a person, and at the hand?
- **Started:** 2026-12-24T05:58:12-05:00
- **Duration:** -0.9 s
- **Command:** tools/study_case_arms.py
- **Code:** commit becb512c62, 10 of 17 source files not committed (copies in code/)
- **Python:** 3.12.3, coal 3.0.3, libpinocchio 4.1.0, matplotlib 3.10.9, mujoco 4.1.0, numpy 2.5.2, pandas 3.0.5, pin 4.1.0, plotly 7.2.0, pydantic 2.12.5, PyYAML 6.0.3, scipy 1.17.1, torch 2.14.1+cu130, trimesh 4.12.2, xlsxwriter 3.3.7
- **Computer:** AMD Ryzen 9 8945HX with Radeon Graphics, Linux
- **Note:** –

## Settings

```json
{
 "walk_m_s": 1.6,
 "reaction_s": 0.1,
 "poses": 300
}
```

## Do it again

```
python tools/exprec.py verify 20261224-055812_study-case-arms
python tools/exprec.py rerun 20261224-055812_study-case-arms
```
