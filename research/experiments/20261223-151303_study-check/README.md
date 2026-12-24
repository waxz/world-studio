# study-check

**Question:** Do the programs of the studies agree with MuJoCo and with second formulas?

## What it says

- The same mass data in both engines: this checks the programs, not the data.

## Results

| Metric | Group | Value | Unit | Change | How |
|---|---|---|---|---|---|

## Record

- **Run:** 20261223-151303_study-check
- **Question:** Do the programs of the studies agree with MuJoCo and with second formulas?
- **Started:** 2026-12-23T15:13:03-05:00
- **Duration:** 33.4 s
- **Command:** tools/study_check.py
- **Code:** commit becb512c62, 26 of 33 source files not committed (copies in code/)
- **Python:** 3.12.3, coal 3.0.3, libpinocchio 4.1.0, matplotlib 3.10.9, mujoco 4.1.0, numpy 2.5.2, pandas 3.0.5, pin 4.1.0, plotly 7.2.0, pydantic 2.12.5, PyYAML 6.0.3, scipy 1.17.1, torch 2.14.1+cu130, trimesh 4.12.2, xlsxwriter 3.3.7
- **Computer:** AMD Ryzen 9 8945HX with Radeon Graphics, Linux
- **Note:** –

## Settings

```json
{
 "arms": {
  "reBot": {},
  "B belt": {
   "d": {
    "elbow_at": "shoulder"
   },
   "ground": true,
   "loss": 0.1,
   "parts": 0.3,
   "usd": 60.0
  },
  "B belt + motor 4 at the elbow": {
   "d": {
    "elbow_at": "shoulder",
    "m4_at": "elbow"
   },
   "ground": true,
   "loss": 0.1,
   "parts": 0.3,
   "usd": 60.0
  },
  "J2 DM-J8009P": {
   "d": {
    "m2": "damiao_dm_j8009p_2ec"
   }
  },
  "J3 N 9->13.5": {
   "d": {
    "m3": "robstride_rs06@13.5"
   }
  },
  "upper arm x 0.9, walls x 0.7": {
   "d": {
    "lu": 0.9,
    "wu": 0.7,
    "wf": 0.7
   }
  },
  "spring for 1 kg": {
   "spring": {
    "kg": 1,
    "fr": 0.0
   }
  }
 },
 "samples": 60
}
```

## Do it again

```
python tools/exprec.py verify 20261223-151303_study-check
python tools/exprec.py rerun 20261223-151303_study-check
```
