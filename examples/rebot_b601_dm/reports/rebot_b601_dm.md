# Design check

Robot `model/rebot_b601_dm.urdf`; payload 1.5 kg; required safety factor 1.5; motion limits: speed x0.3, accel {'joint[1-3]': 3, '*': 5} rad/s^2.

## Mass budget

| link (joint) | structure kg | drive kg |
|---|---:|---:|
| link1 (joint1) | 0.16 | 0.00 |
| link2 (joint2) | 1.33 | 0.00 |
| link3 (joint3) | 0.84 | 0.00 |
| link4 (joint4) | 0.52 | 0.00 |
| link5 (joint5) | 0.38 | 0.00 |
| link6 (joint6) | 0.75 | 0.00 |
| finger_left_link (finger_left) | 0.06 | 0.00 |

Base and fixed parts 0.89 kg; payload 1.50 kg; **total 6.43 kg** (without payload 4.93 kg). Payload to arm mass 0.30.

## Torque budget

Peak: the larger of holding and moving at the limits, the worst of the sampled poses. RMS: a pick-and-place-like cycle. Capability: motor torque x gear x efficiency.

| joint | hold N m | moving N m | peak N m | RMS N m | peak cap. N m | cont. cap. N m | peak margin | cont. margin | speed rad/s | speed margin |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| joint1 | 0.0 | 12.4 | 12.4 | 0.9 | 27.0 | 9.0 | 2.18 | 10.03 | 1.00 | 3.80 |
| joint2 | 26.9 | 40.9 | 40.9 | 13.2 | 27.0 | 9.0 | 0.66 | 0.68 | 1.00 | 3.80 |
| joint3 | 14.8 | 23.6 | 23.6 | 12.2 | 27.0 | 9.0 | 1.14 | 0.74 | 1.00 | 3.80 |
| joint4 | 5.9 | 10.4 | 10.4 | 4.6 | 7.0 | 3.0 | 0.67 | 0.65 | 1.50 | 8.40 |
| joint5 | 3.5 | 5.9 | 5.9 | 0.8 | 7.0 | 3.0 | 1.18 | 3.63 | 1.50 | 8.40 |
| joint6 | 0.7 | 1.0 | 1.0 | 0.3 | 7.0 | 3.0 | 7.02 | 11.86 | 1.50 | 8.40 |
| finger_left | 14.7 | 31.5 | 31.5 | 7.9 | - | - | - | - | 0.05 | - |

Payload the motors carry: **0.6 kg** (first limit: joint2).

## Verdict

- FAIL joint2: peak torque margin 0.66 (<1)
- FAIL joint2: continuous torque margin 0.68 (<1)
- FAIL joint2: hold margin 0.33 (<1)
- warn joint3: peak torque margin 1.14 (<1.2)
- FAIL joint3: continuous torque margin 0.74 (<1)
- FAIL joint3: hold margin 0.61 (<1)
- FAIL joint4: peak torque margin 0.67 (<1)
- FAIL joint4: continuous torque margin 0.65 (<1)
- FAIL joint4: hold margin 0.51 (<1)
- warn joint5: peak torque margin 1.18 (<1.2)
- FAIL joint5: hold margin 0.87 (<1)
