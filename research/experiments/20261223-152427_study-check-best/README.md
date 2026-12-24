# study-check-best

**Question:** Do the programs of the studies agree with MuJoCo and with second formulas?

## What it says

- The same mass data in both engines: this checks the programs, not the data.

## Results

| Metric | Group | Value | Unit | Change | How |
|---|---|---|---|---|---|

## Record

- **Run:** 20261223-152427_study-check-best
- **Question:** Do the programs of the studies agree with MuJoCo and with second formulas?
- **Started:** 2026-12-23T15:24:27-05:00
- **Duration:** 25.2 s
- **Command:** tools/study_check.py best
- **Code:** commit becb512c62, 28 of 35 source files not committed (copies in code/)
- **Python:** 3.12.3, coal 3.0.3, libpinocchio 4.1.0, matplotlib 3.10.9, mujoco 4.1.0, numpy 2.5.2, pandas 3.0.5, pin 4.1.0, plotly 7.2.0, pydantic 2.12.5, PyYAML 6.0.3, scipy 1.17.1, torch 2.14.1+cu130, trimesh 4.12.2, xlsxwriter 3.3.7
- **Computer:** AMD Ryzen 9 8945HX with Radeon Graphics, Linux
- **Note:** –

## Settings

```json
{
 "arms": {
  "spring": {
   "spring": {
    "kg": 1,
    "fr": 0.5
   },
   "usd": 40.0
  },
  "wrist": {
   "d": {
    "wrist_at": "elbow"
   },
   "usd": 90.0
  },
  "J2 N13.5 + J4 N12.5": {
   "d": {
    "m2": "robstride_rs06@13.5",
    "m4": "robstride_rs00@12.5"
   }
  },
  "spring + J4 N12.5": {
   "spring": {
    "kg": 1,
    "fr": 0.5
   },
   "usd": 40.0,
   "d": {
    "m4": "robstride_rs00@12.5"
   }
  },
  "wrist + spring + J4 N12.5": {
   "d": {
    "wrist_at": "elbow",
    "m4": "robstride_rs00@12.5"
   },
   "usd": 130.0,
   "spring": {
    "kg": 1,
    "fr": 0.5
   }
  },
  "bars + wrist + J4 N12.5": {
   "d": {
    "elbow_at": "shoulder",
    "wrist_at": "elbow",
    "m4": "robstride_rs00@12.5"
   },
   "ground": true,
   "loss": 0.0,
   "parts": 0.25,
   "usd": 170.0,
   "window": [
    28,
    153
   ]
  },
  "wrist + belt + J4 N12.5": {
   "d": {
    "wrist_at": "elbow",
    "elbow_at": "shoulder",
    "m4": "robstride_rs00@12.5"
   },
   "usd": 150.0,
   "ground": true,
   "loss": 0.1,
   "parts": 0.3
  }
 },
 "samples": 60
}
```

## Do it again

```
python tools/exprec.py verify 20261223-152427_study-check-best
python tools/exprec.py rerun 20261223-152427_study-check-best
```
