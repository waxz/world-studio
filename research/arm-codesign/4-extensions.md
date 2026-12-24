# 4 Extensions of the search: overview

Four ways to give the search more freedom. Each has its own chapter with papers, equations, a checked model and our calculations.

| Chapter | Idea | Result of our calculation | Status of the model |
|---|---|---|---|
| [4a Linkage and belt](4a-linkage.md) | move the elbow motor, best to the base side | load +53 %, stop −27 % **with assumed losses and equal joint stiffness** | equations agree with an exactly closed loop |
| [4b Spring](4b-spring.md) | carry the weight without current | load +33 to +44 %, stop −23 to −26 % | spring law and two-link balance checked; friction assumed |
| [4c Seven joints](4c-seven-joints.md) | a humanoid arm with a free elbow | twice as many tool poses; more load if the elbow is chosen well | load and reach; no stop, no collisions yet |
| [4d Link thickness](4d-link-thickness.md) | thinner walls, with FEA | load +5 % for 30 % lighter links | beam estimate only |

![Estimated change of load and stop distance](media/extensions.png)

## All single changes in one table

The reBot RS with one change, same six motors, `tools/extension_estimates.py`. The losses of the linkage are in 4a.

| Change | Load | Stop with 2 kg | Load for hours, typical pose | Poses where it holds its own weight for hours |
|---|---|---|---|---|
| reBot RS | 2.46 kg | 100 mm | 0.5 kg | 71 % |
| Elbow motor on the upper arm, at the shoulder (belt) | 2.75 (+12 %) | 90 (−10 %) | 0.7 kg | 82 % |
| **Elbow motor on the base side (parallelogram)**, ideal | **3.76 (+53 %)** | **62 (−38 %)** | **1.4 kg** | **100 %** |
| Links 30 % lighter | 2.59 (+5 %) | 96 (−4 %) | 0.6 kg | 74 % |
| Links 30 % heavier | 2.35 (−4 %) | 106 (+6 %) | 0.5 kg | 67 % |
| Shoulder spring, no friction | 3.54 (+44 %) | 74 (−26 %) | 1.5 kg | 100 % |
| Shoulder spring, 5 % friction | 3.51 (+43 %) | 74 (−26 %) | 1.4 kg | 100 % |
| Shoulder spring, 27 % friction | 3.27 (+33 %) | 77 (−23 %) | 1.3 kg | 100 % |
| Springs at shoulder and elbow, no friction | 3.67 (+49 %) | 71 (−29 %) | 2.2 kg | 100 % |
| Base-side motor + shoulder spring, 5 % friction | 3.78 (+54 %) | 61 (−39 %) | 1.4 kg | 100 % |
| 7th joint, its weight only (0.46 kg) | 2.37 (−3 %) | 104 (+4 %) | 0.5 kg | 67 % |

**Correction (23 December 2026).** The stops of the base-side motor in this table and in the picture use the same gains at the *motors*. This makes the shoulder joint stiffer (750 instead of 450 N m/rad), so the controller helps, too. With the same stiffness in the *joints* and the same poses, the change is **−30 % (ideal) and −27 % (with losses)**, not −38 and −33 % (run `20261223-125317_base-side-controller`). The load does not change.

Two standard deviations from the sampled poses: load about ±0.1 kg, stop about ±2 to 4 mm.

## Why the base-side motor helps so much

| Arm stretched out | reBot | A, on the upper arm | B, base side |
|---|---|---|---|
| Shoulder motor holds the arm's own weight | 15.3 N m | 13.9 N m | **6.6 N m** |
| Lever of the load at the shoulder motor | 0.765 m | 0.765 m | **0.236 m** |
| Static load limit from the shoulder motor | 2.8 kg | 3.0 kg | 12.7 kg |
| Static load limit from the elbow / wrist motor | 5.5 / 4.3 kg | 5.2 / 4.3 kg | 5.2 / **4.3 kg** |

The weak point moves from the shoulder to the wrist.

## How the extensions act on each other

| | Spring | Seven joints | Link thickness |
|---|---|---|---|
| **Base-side linkage** | same bottleneck: load does not add up, but the heat in the shoulder falls to 3 % | **conflict:** the upper-arm yaw joint blocks the parallelogram | links must carry the bar forces, up to about 1,900 N |
| **Spring** | – | works only while the arm moves in its plane | small |
| **Seven joints** | | – | torsion in the upper arm becomes important |

So adding one change after the other to the best arm of the last step is not enough. The search must change them **together**, in two families: a strong 6-joint lifter and a 7-joint humanoid arm ([4c, section 6](4c-seven-joints.md)).

## New variables

| Block | Variables | Kind |
|---|---|---|
| Today | 6 motor types, 4 lengths | 6 discrete, 4 continuous |
| Motor place | elbow: at the joint, A or B; wrist: at the joint or at the elbow | 2 discrete |
| Transmission | belt or linkage, crank length, middle of the range | 1 discrete, 2 continuous |
| Springs | torque and angle at the shoulder, free length, optional second spring | 1 discrete, 3 to 5 continuous |
| Link sections | wall or height of two links | 2 continuous |
| Seventh joint | joint orders, 2 tilts, offsets, 1 motor | 3 discrete, 3 continuous |
