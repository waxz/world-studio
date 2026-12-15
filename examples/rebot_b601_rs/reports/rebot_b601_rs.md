# Design check

Robot `model/rebot_b601_rs.urdf`; payload 2.5 kg; required safety factor 1.5; motion limits: speed x0.3, accel {'joint[1-3]': 3, '*': 5} rad/s^2.

## Mass budget

| link (joint) | structure kg | drive kg |
|---|---:|---:|
| link1 (joint1) | 0.47 | 0.00 |
| link2 (joint2) | 1.96 | 0.00 |
| link3 (joint3) | 1.03 | 0.00 |
| link4 (joint4) | 0.68 | 0.00 |
| link5 (joint5) | 0.53 | 0.00 |
| link6 (joint6) | 0.57 | 0.00 |
| gripper_left (gripper_joint1) | 0.06 | 0.00 |
| gripper_right (gripper_joint2) | 0.06 | 0.00 |

Base and fixed parts 1.20 kg; payload 2.50 kg; **total 9.05 kg** (without payload 6.55 kg). Payload to arm mass 0.38.

## Torque budget

Peak: the larger of holding and moving at the limits, the worst of the sampled poses. RMS: a pick-and-place-like cycle. Capability: motor torque x gear x efficiency.

| joint | hold N m | moving N m | peak N m | RMS N m | peak cap. N m | cont. cap. N m | peak margin | cont. margin | speed rad/s | speed margin |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| joint1 | 0.0 | 16.4 | 16.4 | 1.4 | 36.0 | 11.0 | 2.20 | 8.10 | 1.00 | 10.50 |
| joint2 | 32.7 | 49.3 | 49.3 | 18.3 | 36.0 | 11.0 | 0.73 | 0.60 | 1.00 | 10.50 |
| joint3 | 19.2 | 31.6 | 31.6 | 16.1 | 36.0 | 11.0 | 1.14 | 0.68 | 1.00 | 10.50 |
| joint4 | 8.1 | 14.3 | 14.3 | 6.5 | 14.0 | 5.0 | 0.98 | 0.77 | 1.50 | 7.00 |
| joint5 | 4.6 | 7.9 | 7.9 | 1.1 | 14.0 | 5.0 | 1.78 | 4.51 | 1.50 | 7.00 |
| joint6 | 1.3 | 1.7 | 1.7 | 0.4 | 14.0 | 5.0 | 8.40 | 11.74 | 1.50 | 7.00 |
| gripper_joint1 | 0.5 | 1.1 | 1.1 | 0.3 | - | - | - | - | 0.05 | - |
| gripper_joint2 | 25.1 | 49.5 | 49.5 | 14.0 | - | - | - | - | 0.05 | - |

Payload the motors carry: **1.5 kg** (first limit: joint2).

## Verdict

- FAIL joint2: peak torque margin 0.73 (<1)
- FAIL joint2: continuous torque margin 0.60 (<1)
- FAIL joint2: hold margin 0.34 (<1)
- warn joint3: peak torque margin 1.14 (<1.2)
- FAIL joint3: continuous torque margin 0.68 (<1)
- FAIL joint3: hold margin 0.57 (<1)
- FAIL joint4: peak torque margin 0.98 (<1)
- FAIL joint4: continuous torque margin 0.77 (<1)
- FAIL joint4: hold margin 0.62 (<1)
- warn joint5: hold margin 1.08 (<1.2)
