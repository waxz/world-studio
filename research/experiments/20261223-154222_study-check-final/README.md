# study-check-final

**Question:** Do the programs of the studies agree with MuJoCo and with second formulas?

## What it says

- The same mass data in both engines: this checks the programs, not the data.

## Results

| Metric | Group | Value | Unit | Change | How |
|---|---|---|---|---|---|

## Record

- **Run:** 20261223-154222_study-check-final
- **Question:** Do the programs of the studies agree with MuJoCo and with second formulas?
- **Started:** 2026-12-23T15:42:22-05:00
- **Duration:** 24.4 s
- **Command:** tools/study_check.py final
- **Code:** commit becb512c62, 28 of 35 source files not committed (copies in code/)
- **Python:** 3.12.3, coal 3.0.3, libpinocchio 4.1.0, matplotlib 3.10.9, mujoco 4.1.0, numpy 2.5.2, pandas 3.0.5, pin 4.1.0, plotly 7.2.0, pydantic 2.12.5, PyYAML 6.0.3, scipy 1.17.1, torch 2.14.1+cu130, trimesh 4.12.2, xlsxwriter 3.3.7
- **Computer:** AMD Ryzen 9 8945HX with Radeon Graphics, Linux
- **Note:** –

## Settings

```json
{
 "arms": {
  "spring + J4 J4340P + J1 RS00": {
   "spring": {
    "kg": 1,
    "fr": 0.5
   },
   "usd": 40.0,
   "d": {
    "m4": "damiao_dm_j4340p_2ec_24v",
    "m1": "robstride_rs00"
   }
  },
  "wrist + spring + J4 J4340P + J1 RS00": {
   "d": {
    "wrist_at": "elbow",
    "m4": "damiao_dm_j4340p_2ec_24v",
    "m1": "robstride_rs00"
   },
   "usd": 130.0,
   "spring": {
    "kg": 1,
    "fr": 0.5
   }
  },
  "J2 J8009P + J4 J4340P + J1 RS00": {
   "d": {
    "m2": "damiao_dm_j8009p_2ec",
    "m4": "damiao_dm_j4340p_2ec_24v",
    "m1": "robstride_rs00"
   }
  }
 },
 "samples": 60
}
```

## Do it again

```
python tools/exprec.py verify 20261223-154222_study-check-final
python tools/exprec.py rerun 20261223-154222_study-check-final
```
