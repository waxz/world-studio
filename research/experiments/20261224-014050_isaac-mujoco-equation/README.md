# isaac-mujoco-equation

**Question:** Do the equations, MuJoCo and Isaac Sim give the same stop distance?

## What it says

- Single directions of few poses, joint end stops off: not the page's 90 % value.

## Results

| Metric | Group | Value | Unit | Change | How |
|---|---|---|---|---|---|
| Stop, 90 % of the stops, equation | reBot RS, 2 kg | 67.42 | mm |  | p90 of `stops.equation_mm` |
| Stop, 90 % of the stops, equation | reBot RS, empty | 38.43 | mm |  | p90 of `stops.equation_mm` |
| Stop, 90 % of the stops, equation | reBot DM, 0.5 kg | 61.13 | mm |  | p90 of `stops.equation_mm` |
| Stop, 90 % of the stops, equation | PAROL6, 0.3 kg | 26.41 | mm |  | p90 of `stops.equation_mm` |
| Stop, 90 % of the stops, equation | UR5e, 3 kg | 34.17 | mm |  | p90 of `stops.equation_mm` |
| Stop, 90 % of the stops, MuJoCo | reBot RS, 2 kg | 66.75 | mm |  | p90 of `stops.mujoco_mm` |
| Stop, 90 % of the stops, MuJoCo | reBot RS, empty | 38.75 | mm |  | p90 of `stops.mujoco_mm` |
| Stop, 90 % of the stops, MuJoCo | reBot DM, 0.5 kg | 60.83 | mm |  | p90 of `stops.mujoco_mm` |
| Stop, 90 % of the stops, MuJoCo | PAROL6, 0.3 kg | 26.2 | mm |  | p90 of `stops.mujoco_mm` |
| Stop, 90 % of the stops, MuJoCo | UR5e, 3 kg | 34.01 | mm |  | p90 of `stops.mujoco_mm` |
| Stop, 90 % of the stops, Isaac Sim | reBot RS, 2 kg | 66.78 | mm |  | p90 of `stops.isaac_mm` |
| Stop, 90 % of the stops, Isaac Sim | reBot RS, empty | 38.73 | mm |  | p90 of `stops.isaac_mm` |
| Stop, 90 % of the stops, Isaac Sim | reBot DM, 0.5 kg | 60.46 | mm |  | p90 of `stops.isaac_mm` |
| Stop, 90 % of the stops, Isaac Sim | PAROL6, 0.3 kg | 26.23 | mm |  | p90 of `stops.isaac_mm` |
| Stop, 90 % of the stops, Isaac Sim | UR5e, 3 kg | 33.96 | mm |  | p90 of `stops.isaac_mm` |
| Isaac Sim against MuJoCo, typical | reBot RS, 2 kg | -0.03975 | % |  | median of `stops.isaac_vs_mujoco_pct` |
| Isaac Sim against MuJoCo, typical | reBot RS, empty | -0.0696 | % |  | median of `stops.isaac_vs_mujoco_pct` |
| Isaac Sim against MuJoCo, typical | reBot DM, 0.5 kg | -0.1005 | % |  | median of `stops.isaac_vs_mujoco_pct` |
| Isaac Sim against MuJoCo, typical | PAROL6, 0.3 kg | -0.03055 | % |  | median of `stops.isaac_vs_mujoco_pct` |
| Isaac Sim against MuJoCo, typical | UR5e, 3 kg | -0.1203 | % |  | median of `stops.isaac_vs_mujoco_pct` |
| Isaac Sim against MuJoCo, lowest | reBot RS, 2 kg | -1.146 | % |  | min of `stops.isaac_vs_mujoco_pct` |
| Isaac Sim against MuJoCo, lowest | reBot RS, empty | -1.482 | % |  | min of `stops.isaac_vs_mujoco_pct` |
| Isaac Sim against MuJoCo, lowest | reBot DM, 0.5 kg | -4.161 | % |  | min of `stops.isaac_vs_mujoco_pct` |
| Isaac Sim against MuJoCo, lowest | PAROL6, 0.3 kg | -0.8095 | % |  | min of `stops.isaac_vs_mujoco_pct` |
| Isaac Sim against MuJoCo, lowest | UR5e, 3 kg | -2.892 | % |  | min of `stops.isaac_vs_mujoco_pct` |
| Isaac Sim against MuJoCo, highest | reBot RS, 2 kg | 0.7965 | % |  | max of `stops.isaac_vs_mujoco_pct` |
| Isaac Sim against MuJoCo, highest | reBot RS, empty | 0.5549 | % |  | max of `stops.isaac_vs_mujoco_pct` |
| Isaac Sim against MuJoCo, highest | reBot DM, 0.5 kg | 1.737 | % |  | max of `stops.isaac_vs_mujoco_pct` |
| Isaac Sim against MuJoCo, highest | PAROL6, 0.3 kg | 0.8109 | % |  | max of `stops.isaac_vs_mujoco_pct` |
| Isaac Sim against MuJoCo, highest | UR5e, 3 kg | 2.337 | % |  | max of `stops.isaac_vs_mujoco_pct` |
| Equation against Isaac Sim, typical | reBot RS, 2 kg | -0.5338 | % |  | median of `stops.equation_vs_isaac_pct` |
| Equation against Isaac Sim, typical | reBot RS, empty | -0.6412 | % |  | median of `stops.equation_vs_isaac_pct` |
| Equation against Isaac Sim, typical | reBot DM, 0.5 kg | -0.8717 | % |  | median of `stops.equation_vs_isaac_pct` |
| Equation against Isaac Sim, typical | PAROL6, 0.3 kg | -0.6025 | % |  | median of `stops.equation_vs_isaac_pct` |
| Equation against Isaac Sim, typical | UR5e, 3 kg | -0.1888 | % |  | median of `stops.equation_vs_isaac_pct` |

## Record

- **Run:** 20261224-014050_isaac-mujoco-equation
- **Question:** Do the equations, MuJoCo and Isaac Sim give the same stop distance?
- **Started:** 2026-12-24T01:40:50+09:00
- **Duration:** 358.1 s
- **Command:** tools/isaac_check.py 40
- **Code:** commit 4a650e513c, 17 of 31 source files not committed (copies in code/)
- **Python:** 3.12.16, coal 3.0.2, isaacsim 6.2.0.0, libpinocchio 3.9.0, matplotlib 3.10.8, mujoco 3.12.0, numpy 2.5.1, pandas 3.0.5, pin 3.9.0, plotly 6.9.0, pydantic 2.14.0a1, PyYAML 6.0.3, scipy 1.17.0, torch 2.11.0+cu130, trimesh 4.11.1
- **Computer:** Intel(R) Core(TM) i7-8700K CPU @ 3.70GHz, Linux
- **Note:** –

## Settings

```json
{
 "cases": [
  {
   "name": "reBot RS, 2 kg",
   "config": "rebot_reference/rebot_reference",
   "job": {},
   "full_peak": true
  },
  {
   "name": "reBot RS, empty",
   "config": "rebot_reference/rebot_reference",
   "job": {
    "load": 0
   },
   "full_peak": true
  },
  {
   "name": "reBot DM, 0.5 kg",
   "config": "rebot_b601_dm/rebot_b601_dm",
   "job": {
    "load": 0.5
   },
   "full_peak": false
  },
  {
   "name": "PAROL6, 0.3 kg",
   "config": "parol6_mit/parol6_mit",
   "job": {
    "load": 0.3,
    "zone_min": 0.1,
    "zone_max": 0.35,
    "speed": 0.5
   },
   "full_peak": false
  },
  {
   "name": "UR5e, 3 kg",
   "config": "robots/ur5e_teleop",
   "job": {
    "load": 3.0,
    "zone_max": 0.8
   },
   "full_peak": false
  }
 ],
 "poses": 40,
 "pose_seed": 7,
 "step_s": 0.0002
}
```

## Do it again

```
python tools/exprec.py verify 20261224-014050_isaac-mujoco-equation
python tools/exprec.py rerun 20261224-014050_isaac-mujoco-equation
```
