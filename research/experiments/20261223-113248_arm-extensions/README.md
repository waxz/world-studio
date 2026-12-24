# arm-extensions

**Question:** How much load and stop distance does each change of the reBot RS give, alone?

## What it says

- Calculated with ideal parts; the friction of the spring and the losses of the belt are assumed. No collisions.

## Results

| Metric | Group | Value | Unit | Change | How |
|---|---|---|---|---|---|
| Load in 90 % of the poses, outer zone | reBot RS | 2.456 | kg | +0.0 % | p10 of `outer.load_kg` |
| Load in 90 % of the poses, outer zone | elbow motor at the shoulder | 2.754 | kg | +12.1 % | p10 of `outer.load_kg` |
| Load in 90 % of the poses, outer zone | elbow motor on the base | 3.76 | kg | +53.1 % | p10 of `outer.load_kg` |
| Load in 90 % of the poses, outer zone | walls x 0.7 | 2.586 | kg | +5.3 % | p10 of `outer.load_kg` |
| Load in 90 % of the poses, outer zone | walls x 1.3 | 2.349 | kg | -4.4 % | p10 of `outer.load_kg` |
| Load in 90 % of the poses, outer zone | one spring, arm | 3.545 | kg | +44.3 % | p10 of `outer.load_kg` |
| Load in 90 % of the poses, outer zone | one spring, arm + 1 kg | 3.627 | kg | +47.6 % | p10 of `outer.load_kg` |
| Load in 90 % of the poses, outer zone | two springs, arm | 3.667 | kg | +49.3 % | p10 of `outer.load_kg` |
| Load in 90 % of the poses, outer zone | two springs, arm + 1 kg | 3.717 | kg | +51.3 % | p10 of `outer.load_kg` |
| Load in 90 % of the poses, outer zone | one spring, 5 % friction | 3.51 | kg | +42.9 % | p10 of `outer.load_kg` |
| Load in 90 % of the poses, outer zone | one spring, 27 % friction | 3.272 | kg | +33.2 % | p10 of `outer.load_kg` |
| Load in 90 % of the poses, outer zone | base motor + one spring | 3.78 | kg | +53.9 % | p10 of `outer.load_kg` |
| Load in 90 % of the poses, outer zone | base motor + spring, 5 % | 3.78 | kg | +53.9 % | p10 of `outer.load_kg` |
| Load in 90 % of the poses, outer zone | 7th joint's weight | 2.372 | kg | -3.4 % | p10 of `outer.load_kg` |
| Load in 90 % of the poses, whole zone | reBot RS | 2.872 | kg | +0.0 % | p10 of `poses.load_kg` |
| Load in 90 % of the poses, whole zone | elbow motor at the shoulder | 3.141 | kg | +9.4 % | p10 of `poses.load_kg` |
| Load in 90 % of the poses, whole zone | elbow motor on the base | 3.904 | kg | +35.9 % | p10 of `poses.load_kg` |
| Load in 90 % of the poses, whole zone | walls x 0.7 | 2.973 | kg | +3.5 % | p10 of `poses.load_kg` |
| Load in 90 % of the poses, whole zone | walls x 1.3 | 2.76 | kg | -3.9 % | p10 of `poses.load_kg` |
| Load in 90 % of the poses, whole zone | one spring, arm | 3.734 | kg | +30.0 % | p10 of `poses.load_kg` |
| Load in 90 % of the poses, whole zone | one spring, arm + 1 kg | 3.796 | kg | +32.2 % | p10 of `poses.load_kg` |
| Load in 90 % of the poses, whole zone | two springs, arm | 3.857 | kg | +34.3 % | p10 of `poses.load_kg` |
| Load in 90 % of the poses, whole zone | two springs, arm + 1 kg | 3.877 | kg | +35.0 % | p10 of `poses.load_kg` |
| Load in 90 % of the poses, whole zone | one spring, 5 % friction | 3.712 | kg | +29.3 % | p10 of `poses.load_kg` |
| Load in 90 % of the poses, whole zone | one spring, 27 % friction | 3.592 | kg | +25.1 % | p10 of `poses.load_kg` |
| Load in 90 % of the poses, whole zone | base motor + one spring | 3.91 | kg | +36.2 % | p10 of `poses.load_kg` |
| Load in 90 % of the poses, whole zone | base motor + spring, 5 % | 3.91 | kg | +36.2 % | p10 of `poses.load_kg` |
| Load in 90 % of the poses, whole zone | 7th joint's weight | 2.783 | kg | -3.1 % | p10 of `poses.load_kg` |
| Stop with 2 kg, 90 % of the poses | reBot RS | 100.1 | mm | +0.0 % | p90 of `poses.stop_2kg_mm` |
| Stop with 2 kg, 90 % of the poses | elbow motor at the shoulder | 90.27 | mm | -9.8 % | p90 of `poses.stop_2kg_mm` |
| Stop with 2 kg, 90 % of the poses | elbow motor on the base | 61.55 | mm | -38.5 % | p90 of `poses.stop_2kg_mm` |
| Stop with 2 kg, 90 % of the poses | walls x 0.7 | 95.58 | mm | -4.5 % | p90 of `poses.stop_2kg_mm` |
| Stop with 2 kg, 90 % of the poses | walls x 1.3 | 105.8 | mm | +5.7 % | p90 of `poses.stop_2kg_mm` |
| Stop with 2 kg, 90 % of the poses | one spring, arm | 73.69 | mm | -26.4 % | p90 of `poses.stop_2kg_mm` |
| Stop with 2 kg, 90 % of the poses | one spring, arm + 1 kg | 70.78 | mm | -29.3 % | p90 of `poses.stop_2kg_mm` |
| Stop with 2 kg, 90 % of the poses | two springs, arm | 70.65 | mm | -29.4 % | p90 of `poses.stop_2kg_mm` |
| Stop with 2 kg, 90 % of the poses | two springs, arm + 1 kg | 68.31 | mm | -31.7 % | p90 of `poses.stop_2kg_mm` |
| Stop with 2 kg, 90 % of the poses | one spring, 5 % friction | 74.1 | mm | -25.9 % | p90 of `poses.stop_2kg_mm` |
| Stop with 2 kg, 90 % of the poses | one spring, 27 % friction | 76.97 | mm | -23.1 % | p90 of `poses.stop_2kg_mm` |
| Stop with 2 kg, 90 % of the poses | base motor + one spring | 61.28 | mm | -38.8 % | p90 of `poses.stop_2kg_mm` |
| Stop with 2 kg, 90 % of the poses | base motor + spring, 5 % | 61.29 | mm | -38.7 % | p90 of `poses.stop_2kg_mm` |
| Stop with 2 kg, 90 % of the poses | 7th joint's weight | 104.2 | mm | +4.2 % | p90 of `poses.stop_2kg_mm` |
| Stop with 2 kg, typical pose | reBot RS | 55.58 | mm | +0.0 % | median of `poses.stop_2kg_mm` |
| Stop with 2 kg, typical pose | elbow motor at the shoulder | 54.26 | mm | -2.4 % | median of `poses.stop_2kg_mm` |
| Stop with 2 kg, typical pose | elbow motor on the base | 45.27 | mm | -18.5 % | median of `poses.stop_2kg_mm` |
| Stop with 2 kg, typical pose | walls x 0.7 | 54.65 | mm | -1.7 % | median of `poses.stop_2kg_mm` |
| Stop with 2 kg, typical pose | walls x 1.3 | 56.62 | mm | +1.9 % | median of `poses.stop_2kg_mm` |
| Stop with 2 kg, typical pose | one spring, arm | 50.9 | mm | -8.4 % | median of `poses.stop_2kg_mm` |
| Stop with 2 kg, typical pose | one spring, arm + 1 kg | 49.68 | mm | -10.6 % | median of `poses.stop_2kg_mm` |
| Stop with 2 kg, typical pose | two springs, arm | 49.64 | mm | -10.7 % | median of `poses.stop_2kg_mm` |
| Stop with 2 kg, typical pose | two springs, arm + 1 kg | 48.68 | mm | -12.4 % | median of `poses.stop_2kg_mm` |
| Stop with 2 kg, typical pose | one spring, 5 % friction | 51.12 | mm | -8.0 % | median of `poses.stop_2kg_mm` |
| Stop with 2 kg, typical pose | one spring, 27 % friction | 52.35 | mm | -5.8 % | median of `poses.stop_2kg_mm` |
| Stop with 2 kg, typical pose | base motor + one spring | 45.07 | mm | -18.9 % | median of `poses.stop_2kg_mm` |
| Stop with 2 kg, typical pose | base motor + spring, 5 % | 45.09 | mm | -18.9 % | median of `poses.stop_2kg_mm` |
| Stop with 2 kg, typical pose | 7th joint's weight | 56.11 | mm | +0.9 % | median of `poses.stop_2kg_mm` |
| Stop, empty hand, 90 % of the poses | reBot RS | 42.66 | mm | +0.0 % | p90 of `poses.stop_empty_mm` |
| Stop, empty hand, 90 % of the poses | elbow motor at the shoulder | 38.38 | mm | -10.0 % | p90 of `poses.stop_empty_mm` |
| Stop, empty hand, 90 % of the poses | elbow motor on the base | 29.72 | mm | -30.3 % | p90 of `poses.stop_empty_mm` |
| Stop, empty hand, 90 % of the poses | walls x 0.7 | 40.28 | mm | -5.6 % | p90 of `poses.stop_empty_mm` |
| Stop, empty hand, 90 % of the poses | walls x 1.3 | 45.52 | mm | +6.7 % | p90 of `poses.stop_empty_mm` |
| Stop, empty hand, 90 % of the poses | one spring, arm | 38.67 | mm | -9.4 % | p90 of `poses.stop_empty_mm` |
| Stop, empty hand, 90 % of the poses | one spring, arm + 1 kg | 38.62 | mm | -9.5 % | p90 of `poses.stop_empty_mm` |
| Stop, empty hand, 90 % of the poses | two springs, arm | 38.16 | mm | -10.6 % | p90 of `poses.stop_empty_mm` |
| Stop, empty hand, 90 % of the poses | two springs, arm + 1 kg | 38.64 | mm | -9.4 % | p90 of `poses.stop_empty_mm` |
| Stop, empty hand, 90 % of the poses | one spring, 5 % friction | 38.82 | mm | -9.0 % | p90 of `poses.stop_empty_mm` |
| Stop, empty hand, 90 % of the poses | one spring, 27 % friction | 39.78 | mm | -6.8 % | p90 of `poses.stop_empty_mm` |
| Stop, empty hand, 90 % of the poses | base motor + one spring | 29.49 | mm | -30.9 % | p90 of `poses.stop_empty_mm` |
| Stop, empty hand, 90 % of the poses | base motor + spring, 5 % | 29.51 | mm | -30.8 % | p90 of `poses.stop_empty_mm` |
| Stop, empty hand, 90 % of the poses | 7th joint's weight | 44.22 | mm | +3.7 % | p90 of `poses.stop_empty_mm` |
| Load held for hours, typical pose | reBot RS | 0.5224 | kg | +0.0 % | median of `hold.hours_kg` |
| Load held for hours, typical pose | elbow motor at the shoulder | 0.6665 | kg | +27.6 % | median of `hold.hours_kg` |
| Load held for hours, typical pose | elbow motor on the base | 1.408 | kg | +169.5 % | median of `hold.hours_kg` |
| Load held for hours, typical pose | walls x 0.7 | 0.5699 | kg | +9.1 % | median of `hold.hours_kg` |
| Load held for hours, typical pose | walls x 1.3 | 0.4733 | kg | -9.4 % | median of `hold.hours_kg` |
| Load held for hours, typical pose | one spring, arm | 1.453 | kg | +178.2 % | median of `hold.hours_kg` |
| Load held for hours, typical pose | one spring, arm + 1 kg | 1.5 | kg | +187.2 % | median of `hold.hours_kg` |
| Load held for hours, typical pose | two springs, arm | 2.18 | kg | +317.3 % | median of `hold.hours_kg` |
| Load held for hours, typical pose | two springs, arm + 1 kg | 2.401 | kg | +359.7 % | median of `hold.hours_kg` |
| Load held for hours, typical pose | one spring, 5 % friction | 1.426 | kg | +173.1 % | median of `hold.hours_kg` |
| Load held for hours, typical pose | one spring, 27 % friction | 1.263 | kg | +141.8 % | median of `hold.hours_kg` |
| Load held for hours, typical pose | base motor + one spring | 1.408 | kg | +169.5 % | median of `hold.hours_kg` |
| Load held for hours, typical pose | base motor + spring, 5 % | 1.408 | kg | +169.5 % | median of `hold.hours_kg` |
| Load held for hours, typical pose | 7th joint's weight | 0.4611 | kg | -11.7 % | median of `hold.hours_kg` |

## Record

- **Run:** 20261223-113248_arm-extensions
- **Question:** How much load and stop distance does each change of the reBot RS give, alone?
- **Started:** 2026-12-23T11:32:48-05:00
- **Duration:** 24.3 s
- **Command:** tools/extension_estimates.py
- **Code:** commit becb512c62, 16 of 23 source files not committed (copies in code/)
- **Python:** 3.12.3, coal 3.0.3, libpinocchio 4.1.0, matplotlib 3.10.9, mujoco 4.1.0, numpy 2.5.2, pandas 3.0.5, pin 4.1.0, plotly 7.2.0, pydantic 2.12.5, PyYAML 6.0.3, scipy 1.17.1, torch 2.14.1+cu130, trimesh 4.12.2, xlsxwriter 3.3.7
- **Computer:** AMD Ryzen 9 8945HX with Radeon Graphics, Linux
- **Note:** –

## Settings

```json
{
 "baseline": {
  "m1": "robstride_rs06",
  "m2": "robstride_rs06",
  "m3": "robstride_rs06",
  "m4": "robstride_rs00",
  "m5": "robstride_rs00",
  "m6": "robstride_rs00",
  "elbow_at": "elbow",
  "wrist_at": "joints",
  "tu": 1.0,
  "tf": 1.0,
  "lu": 1.0,
  "lf": 1.0,
  "la": 1.0,
  "lb": 1.0
 },
 "cases": {
  "reBot RS": {},
  "elbow motor at the shoulder": {
   "elbow_at": "shoulder"
  },
  "elbow motor on the base": {
   "elbow_at": "shoulder",
   "ground": true
  },
  "walls x 0.7": {
   "tu": 0.7,
   "tf": 0.7
  },
  "walls x 1.3": {
   "tu": 1.3,
   "tf": 1.3
  },
  "one spring, arm": {
   "spring": [
    1,
    0
   ]
  },
  "one spring, arm + 1 kg": {
   "spring": [
    1,
    1.0
   ]
  },
  "two springs, arm": {
   "spring": [
    2,
    0
   ]
  },
  "two springs, arm + 1 kg": {
   "spring": [
    2,
    1.0
   ]
  },
  "one spring, 5 % friction": {
   "spring": [
    1,
    0
   ],
   "rub": 0.05
  },
  "one spring, 27 % friction": {
   "spring": [
    1,
    0
   ],
   "rub": 0.27
  },
  "base motor + one spring": {
   "elbow_at": "shoulder",
   "ground": true,
   "spring": [
    1,
    0
   ]
  },
  "base motor + spring, 5 %": {
   "elbow_at": "shoulder",
   "ground": true,
   "spring": [
    1,
    0
   ],
   "rub": 0.05
  },
  "7th joint's weight": {
   "seventh": true
  }
 },
 "job": {
  "zone_min": 0.3,
  "zone_max": 0.65,
  "load": 2.0,
  "press": 20.0,
  "reach": 0.75,
  "speed": 1.0,
  "stop_within": 0.05,
  "full_peak": false
 },
 "poses": 6000,
 "pose_seed": 1,
 "hold_poses": 3000,
 "hold_seed": 3,
 "controller": {
  "kp": [
   300.0,
   450.0,
   300.0,
   60.0,
   60.0,
   30.0
  ],
  "kd": [
   15.0,
   22.0,
   15.0,
   3.0,
   3.0,
   1.5
  ]
 },
 "torque": "the motors' full peak"
}
```

## Do it again

```
python tools/exprec.py verify 20261223-113248_arm-extensions
python tools/exprec.py rerun 20261223-113248_arm-extensions
```
