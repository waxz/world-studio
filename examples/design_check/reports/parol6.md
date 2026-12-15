# Design check

Robot `../parol6/model/parol6_print.urdf`; payload 0.5 kg; required safety factor 2; motion limits: speed x0.3, accel [2, 2, 2, 3, 3, 3] rad/s^2.

## Mass budget

| link (joint) | structure kg | drive kg |
|---|---:|---:|
| shoulder_link (base_joint) | 1.99 | 0.00 |
| upper_arm_link (shoulder_joint) | 1.33 | 0.00 |
| forearm_link (elbow_joint) | 0.69 | 0.00 |
| wrist_1_link (wrist_1_joint) | 0.58 | 0.00 |
| wrist_2_link (wrist_2_joint) | 0.52 | 0.00 |
| wrist_3_link (wrist_3_joint) | 0.19 | 0.00 |

Base and fixed parts 1.00 kg; payload 0.50 kg; **total 6.81 kg** (without payload 6.31 kg). Payload to arm mass 0.08.

## Torque budget

Peak: the larger of holding and moving at the limits, the worst of the sampled poses. RMS: a pick-and-place-like cycle. Capability: motor torque x gear x efficiency.

| joint | hold N m | moving N m | peak N m | RMS N m | peak cap. N m | cont. cap. N m | peak margin | cont. margin | speed rad/s | speed margin |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| base_joint | 0.0 | 0.6 | 0.6 | 0.1 | 2.8 | 2.0 | 4.82 | 37.50 | 0.69 | 3.33 |
| shoulder_joint | 7.6 | 8.3 | 8.3 | 2.8 | 8.8 | 7.1 | 1.06 | 2.55 | 0.37 | 3.33 |
| elbow_joint | 3.1 | 3.4 | 3.4 | 2.5 | 5.5 | 4.4 | 1.61 | 1.80 | 0.52 | 3.33 |
| wrist_1_joint | 0.1 | 0.2 | 0.2 | 0.1 | 1.2 | 1.0 | 8.11 | 12.49 | 0.74 | 3.33 |
| wrist_2_joint | 0.1 | 0.1 | 0.1 | 0.1 | 1.2 | 1.0 | 12.26 | 15.01 | 0.74 | 3.33 |
| wrist_3_joint | 0.0 | 0.0 | 0.0 | 0.0 | 1.1 | 1.0 | 78.94 | 144.15 | 0.80 | 3.33 |

Payload the motors carry: **0.6 kg** (first limit: shoulder_joint).

## Verdict

- warn shoulder_joint: peak torque margin 1.06 (<1.2)
- FAIL shoulder_joint: hold margin 0.93 (<1)
