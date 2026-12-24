# Can the workflow verify a robot design? A test against published numbers

2026-12-22. Rules and published values: `protocol.yaml` (round 1 written before the first run). Reproduce: `tools/validate_design.py`, `tools/design_study.py`.

## Answer

- **Comparing designs of one arm: yes.** Which drives, and where to put them: the ranking survives drive values that are wrong by up to 25 % (friction by up to 2 times).
- **Absolute numbers from datasheet values alone: only roughly.** Payload 3 of 8 within 25 %, tip mass 3 of 5, stop times 5 of 15, back-drive 0 of 1.
- **With the friction published for the UR5e, and nothing fitted by us: better.** 11 of 15 stop times within 25 % (5 with datasheet values, 8 once the joints that hold still
  are limited too). See section 5b, which corrects how much of round 2's gain is identification.
- **After identifying one value ourselves (round 2):** One friction (37.3 N m) from one published UR5e stop: 12 of the other 14 stop times within 25 %, against 4 of the same 14 without it.
  Half of that gain is the holding rule, not the identified value: with the rule alone 7 of the same 14 are right.

25 % is our bar. For comparison, PACT's own prototype differs from its own prediction by up to 24.5 % (arXiv 2611.05302).

## 1. What the papers do

| Paper | Design idea | How they checked it | Used here |
|---|---|---|---|
| Aalborg 2011 (Mechatronics 21) | Choose motors and gears from a catalogue for all joints together | RMS torque under the rated, peak torque under the peak; simulation only: arm 16.7 → 10.2 kg | The rated / peak torque budget |
| Robodimm 2026 (2603.06864) | Motor sizing, repeated once the motors' own weight is in | Two models compared, simulation only | Each design is recomputed with its own drive masses |
| AthenaZero 2026 (2609.19194) | Low gear ratios, motors moved toward the body | Effective mass, pendulum impact on the real robot and on an FR3 | Tip mass targets |
| Salamander limb 2026 (2611.30026) | Motors moved to the hip, cables | Against a direct-drive limb: mass −20.4 %, yaw inertia −31.9 % | Direction of the relocation effect |
| Bowden hand 2025 (2512.24657) | Hand motors moved to the torso | Prototype | Background |
| PACT 2026 (2611.05302) | One strong QDD at the wrist, three small ones in the palm; tendon routing chosen with the drives | Force coverage over 8 poses, prototype within 24.5 % | The bar for "good agreement" |
| Hybrid 4-DoF finger 2026 (2610.10180) | Rigid links for the base joint, wires for the far joints | Fingertip forces, prototype | Background |
| DexWrist 2026 (2507.01008) | 13:1 QDD wrist, motors in the forearm | Rated 3.75 N m, back-drive 0.33 N m, measured | Back-drive target |
| Forte 2025 (2507.15693) | 3D-printed, steppers near the base and elbow, cables | Payload 0.63 kg measured, 0.96 kg by theory | Payload target |

Each paper tests its own robot its own way. No common test compares them; that is the gap the benchmark is for.
Also downloaded, only the abstract read: 2609.22795 (geared actuator co-design), 2405.04821 (ATDM aerial arm), 2405.18730 (QDD hand). The others were read in part: the design, the numbers and the tests.

## 2. Payload

| Arm | What | Published | Predicted | Error | Within 25 % |
|---|---|---:|---:|---:|---|
| reBot B601-RS | round 1: the limits of our config (85 % of the datasheet peak) *(not counted)* | 2.5 kg | 1.85 kg | -26% | **no** |
| reBot B601-DM | round 1: the limits of our config (85 % of the datasheet peak) *(not counted)* | 1.5 kg | 0.707 kg | -53% | **no** |
| reBot B601-RS | rated payload (peak torque, 90 % of poses) *(not counted)* | 2.5 kg | 2.61 kg | +4% | yes |
| reBot B601-DM | rated payload (peak torque, 90 % of poses) | 1.5 kg | 1.24 kg | -18% | yes |
| UR5e | rated payload (peak torque, 90 % of poses) | 5 kg | 7.15 kg | +43% | **no** |
| Franka FR3 | rated payload (peak torque, 90 % of poses) | 3 kg | 2.93 kg | -2% | yes |
| OpenArm 2.0 nominal | load held, arm stretched out | 4.1 kg | 1.41 kg | -66% | **no** |
| OpenArm 2.0 peak | load held, arm stretched out | 6 kg | 4.01 kg | -33% | **no** |
| Forte | holding torque, forearm level (elbow), against the authors' own theory | 0.96 kg | 1.18 kg | +23% | yes |
| PAROL6 | rated payload at the full holding torque | 0.5 kg | 0.652 kg | +30% | **no** |
| PAROL6 | rated payload at Forte's usable share of the torque (55%) | 0.5 kg | 0 kg | -100% | **no** |

- The rule (peak torque, 2 m/s², 90 % of poses) was set on the reBot B601-RS, so that arm is not counted. Round 1 used the limits of our config (85 % of the datasheet peak) by mistake; both are shown.
- **OpenArm "nominal" 4.1 kg is not a continuous load by our model**: stretched out it needs about 35 N m at the shoulder; the motor is rated 20 and peaks at 40. It is held for one minute.
  Where the maker's load sat is not published: with the load at the wrist instead of at the full reach the model gives 2.2 kg (rated) and 6.9 kg (peak).
- UR5e: the motors could carry more than the rating. A maker also limits for gear life, stopping and accuracy, which a torque budget does not see.
- **The stepper margin does not transfer.** Forte loses steps at 55 % of its theoretical elbow torque; the same share makes the PAROL6 carry nothing, which is false. Failed; needs its own measurement.

## 3. Mass felt at the tool (back-drive while moving)

| Arm | What | Published | Predicted | Error | Within 25 % |
|---|---|---:|---:|---:|---|
| Franka FR3 | max in the arm's plane, links + rotors | 29.96 kg | 30 kg | +0% | yes |
| Franka FR3 | max in the arm's plane, links only | 7.72 kg | 8.03 kg | +4% | yes |
| UR5e | max in the arm's plane, links + rotors | 33.3 kg | 34.9 kg | +5% | yes |
| UR5e | max in the arm's plane, links only | 5.21 kg | 6.63 kg | +27% | **no** |
| Franka FR3 | sideways push at the wrist, MEASURED (pendulum impact, 5 trials) | 3.3 kg | 4.36 kg | +32% | **no** |

- The method agrees with the authors' where the rotors count (0–5 %). "Links only" for the UR5e differs because the link data in the two public models differ.
- For the measured FR3 push our value is 32 % too high, the authors' own model 9 %; the exact contact point on the wrist is not published.

## 4. Safe stop: datasheet values only (round 1)

| Arm | What | Published | Predicted | Error | Within 25 % |
|---|---|---:|---:|---:|---|
| UR5e | joint 0, 5 kg, 100% extension, 33% speed: time | 0.056 s | 0.0676 s | +21% | yes |
| UR5e | joint 0, 5 kg, 100% extension, 33% speed: distance | 0.026 m | 0.0298 m | +14% | yes |
| UR5e | joint 0, 5 kg, 100% extension, 66% speed: time | 0.11 s | 0.135 s | +23% | yes |
| UR5e | joint 0, 5 kg, 100% extension, 66% speed: distance | 0.096 m | 0.119 m | +24% | yes |
| UR5e | joint 0, 5 kg, 100% extension, 100% speed: time | 0.164 s | 0.205 s | +25% | yes |
| UR5e | joint 0, 5 kg, 100% extension, 100% speed: distance | 0.22 m | 0.273 m | +24% | yes |
| UR5e | joint 0, 5 kg, 66% extension, 100% speed: time | 0.098 s | 0.117 s | +19% | yes |
| UR5e | joint 0, 5 kg, 66% extension, 100% speed: distance | 0.093 m | 0.103 m | +11% | yes |
| UR5e | joint 0, 5 kg, 33% extension, 100% speed: time | 0.058 s | 0.059 s | +2% | yes |
| UR5e | joint 0, 5 kg, 33% extension, 100% speed: distance | 0.033 m | 0.026 m | -21% | yes |
| UR5e | joint 0, 3.3 kg, 100% extension, 100% speed: time | 0.14 s | 0.179 s | +28% | **no** |
| UR5e | joint 0, 1.65 kg, 100% extension, 100% speed: time | 0.12 s | 0.154 s | +28% | **no** |
| UR5e | joint 1, 5 kg, 100% extension, 33% speed: time | 0.08 s | 0.194 s | +142% | **no** |
| UR5e | joint 1, 5 kg, 100% extension, 33% speed: distance | 0.039 m | 0.0828 m | +112% | **no** |
| UR5e | joint 1, 5 kg, 100% extension, 66% speed: time | 0.168 s | 0.388 s | +131% | **no** |
| UR5e | joint 1, 5 kg, 100% extension, 66% speed: distance | 0.158 m | 0.331 m | +110% | **no** |
| UR5e | joint 1, 5 kg, 100% extension, 100% speed: time | 0.288 s | 0.588 s | +104% | **no** |
| UR5e | joint 1, 5 kg, 100% extension, 100% speed: distance | 0.393 m | 0.76 m | +93% | **no** |
| UR5e | joint 1, 3.3 kg, 100% extension, 100% speed: time | 0.21 s | 0.405 s | +93% | **no** |
| UR5e | joint 1, 1.65 kg, 100% extension, 100% speed: time | 0.164 s | 0.29 s | +77% | **no** |
| UR5e | joint 2, 5 kg, 100% extension, 33% speed: time | 0.054 s | 0.0319 s | -41% | **no** |
| UR5e | joint 2, 5 kg, 100% extension, 33% speed: distance | 0.0135 m | 0.0067 m | -50% | **no** |
| UR5e | joint 2, 5 kg, 100% extension, 66% speed: time | 0.108 s | 0.0638 s | -41% | **no** |
| UR5e | joint 2, 5 kg, 100% extension, 66% speed: distance | 0.053 m | 0.0268 m | -49% | **no** |
| UR5e | joint 2, 5 kg, 100% extension, 100% speed: time | 0.162 s | 0.0967 s | -40% | **no** |
| UR5e | joint 2, 5 kg, 100% extension, 100% speed: distance | 0.123 m | 0.0615 m | -50% | **no** |

The equation and a MuJoCo simulation of the whole arm agree within a few percent, except joint 1 at the higher speeds, where the equation keeps the arm level and the simulation lets gravity fall off as it swings down. So the errors are in the inputs and assumptions, not in the arithmetic.
Worked back from the published times, joints 0 and 1 brake with about 150–220 N m; the datasheet limit is 150.

## 5. Safe stop: one value identified (round 2)

| Arm | What | Published | Predicted | Error | Within 25 % |
|---|---|---:|---:|---:|---|
| UR5e | joint 0, 5 kg, 100% extension, 33% speed: time | 0.056 s | 0.0541 s | -3% | yes |
| UR5e | joint 0, 5 kg, 100% extension, 66% speed: time | 0.11 s | 0.108 s | -2% | yes |
| UR5e | joint 0, 5 kg, 100% extension, 100% speed: time *(not counted)* | 0.164 s | 0.164 s | +0% | yes |
| UR5e | joint 0, 5 kg, 66% extension, 100% speed: time | 0.098 s | 0.0937 s | -4% | yes |
| UR5e | joint 0, 5 kg, 33% extension, 100% speed: time | 0.058 s | 0.0472 s | -19% | yes |
| UR5e | joint 0, 3.3 kg, 100% extension, 100% speed: time | 0.14 s | 0.143 s | +2% | yes |
| UR5e | joint 0, 1.65 kg, 100% extension, 100% speed: time | 0.12 s | 0.123 s | +3% | yes |
| UR5e | joint 1, 5 kg, 100% extension, 33% speed: time | 0.08 s | 0.111 s | +39% | **no** |
| UR5e | joint 1, 5 kg, 100% extension, 66% speed: time | 0.168 s | 0.223 s | +32% | **no** |
| UR5e | joint 1, 5 kg, 100% extension, 100% speed: time | 0.288 s | 0.337 s | +17% | yes |
| UR5e | joint 1, 3.3 kg, 100% extension, 100% speed: time | 0.21 s | 0.256 s | +22% | yes |
| UR5e | joint 1, 1.65 kg, 100% extension, 100% speed: time | 0.164 s | 0.196 s | +19% | yes |
| UR5e | joint 2, 5 kg, 100% extension, 33% speed: time | 0.054 s | 0.0658 s | +22% | yes |
| UR5e | joint 2, 5 kg, 100% extension, 66% speed: time | 0.108 s | 0.132 s | +22% | yes |
| UR5e | joint 2, 5 kg, 100% extension, 100% speed: time | 0.162 s | 0.199 s | +23% | yes |

- Round 2 was designed **after** seeing round 1. It adds the friction, and the condition that the joints which hold still stay within their own peak (the shoulder limits the elbow's stop).
- "Friction" is our reading of the missing torque; the published data cannot show whether it is friction or a higher motor limit.
- It depends on which stop is used: identified from each stop of joints 0 and 1 in turn, 7 to 14 of 14 are right (9 of 12 choices give 11 or more). A slow or folded stop identifies badly: the test must excite the arm.
- The published times are read by eye from graphs (about ±0.002 s).

## 5b. Safe stop: the friction published by others (round 3)

We did **not** identify the UR5e's drives. Clochiatti, Scalera, Boscariol and Gasparetto (Robotica 42(7), 2024, doi 10.1017/S0263574724000833) did, from the motor currents of a real
UR5e on two motions (fitted on one, checked on the other). Their friction and inertia go into our model unchanged; the maker's 15 stop times are only compared with.

| Prediction uses | Within 25 % | Median error |
|---|---:|---:|
| Datasheet torque only | 5 of 15 | 40 % |
| + the joints that hold still stay within their peak | 8 of 15 | 25 % |
| + published friction and motor inertia | 11 of 15 | 22 % |
| (round 2: our one value instead, one stop used to fit it) | 13 of 15 | 19 % |

- All seven stops of joint 0 are right; 4 of 5 of joint 1 are not (the real one stops faster).
- Friction averaged over a full-speed stop of joint 0: 15 N m (Clochiatti), 21 to 36 (Gnad and Carricato, IEEE Access 2026; range from the listing, full text not read). Our fitted
  37 N m is above both, so it also stands for something else: a higher torque limit while braking, or errors in the inertia.
- With Gnad and Carricato's range: 10 of 15 (low end) and 13 of 15 (high end).

## 6. Back-drive torque

| Arm | What | Published | Predicted | Error | Within 25 % |
|---|---|---:|---:|---:|---|
| DexWrist (arXiv 2507.01008) | torque to turn the joint by hand | 0.33 N m | 0.497 N m | +51% | **no** |

One value only, and it fails: the library's friction (5 % of the rated torque, 0.02 N m motor drag) is an estimate. Back-drivability is usable for ranking, not as a number, until friction is measured.

## 7. The workflow used on a design question: which drives, and where?

The reBot B601-RS with its wrist drives swapped, and moved from the joints to the elbow. The transmission of a moved drive is assumed: 0.05 kg, 0.1 N m friction, 5 % loss.

| Design | Wrist drives | Payload kg | at 80–100 % reach | Own weight within rated torque | Hardest back-drive push N | Mass felt kg | Stop from 1 m/s mm |
|---|---|---:|---:|---:|---:|---:|---:|
| All QDD (as built) | at the joints | 2.71 | 2.12 | 76 % of poses | 6.2 | 0.37 | 25 |
| All QDD (as built) | at the elbow | 2.87 | 2.34 | 85 % of poses | 6.8 | 0.35 | 19 |
| Hybrid: QDD arm, 40:1 wrist | at the joints | 2.49 | 1.89 | 69 % of poses | 9.3 | 1.13 | 31 |
| Hybrid: QDD arm, 40:1 wrist | at the elbow | 2.78 | 2.26 | 82 % of poses | 9.9 | 0.99 | 20 |
| All 40:1 | at the joints | 1.07 | 0.71 | 59 % of poses | 14.3 | 1.19 | 66 |
| All 40:1 | at the elbow | 1.34 | 0.94 | 65 % of poses | 15.0 | 1.05 | 37 |

Out of 100 draws with every drive's torque and inertia wrong by up to ±25 % and friction and moving cost by up to 2 times, how often the first is better:

| Statement | Payload | Stop path | Hardest push | Mass felt |
|---|---:|---:|---:|---:|
| wrist drives at the elbow beat at the joints (All QDD (as built)) | 78 | 100 | 0 | 100 |
| wrist drives at the elbow beat at the joints (Hybrid: QDD arm, 40:1 wrist) | 100 | 100 | 0 | 100 |
| all QDD beats the hybrid | 88 | 100 | 100 | 100 |
| all QDD beats all 40:1 | 97 | 100 | 100 | 100 |

- **Moving the wrist drives to the elbow** shortens the stop and raises the payload; the price is a slightly harder push by hand (never better in any draw). The papers report the same direction (AthenaZero, the salamander limb).
- **A 40:1 wrist on a QDD arm** costs payload far out, triples the mass felt and makes it stiffer to push. Moving its drives to the elbow wins the payload back (2.78 kg against 2.71 as built).
- **All 40:1** is worst on every test here.
- Simulation only: no relocated arm has been built. The errors drawn are independent guesses, not measured spreads.

## 8. Link length is a trade-off (`tools/payload_workspace.py`, `tools/design_effects.py`)

The same motors and walls, both links scaled; 12,000 poses per arm; the space (m³) where the arm carries a load at its motors' peak torque.

| Links | Empty hand | 2 kg | 3 kg | Stop from 1 m/s | Bending |
|---|---:|---:|---:|---:|---:|
| 0.7 × | 0.75 | 0.75 | 0.75 | 15 mm | 0.51 |
| today | 1.24 | 1.24 | 0.91 | 26 mm | 1.00 |
| 1.4 × | 2.19 | 1.49 | 1.10 | 53 mm | 2.00 |

Shorter links carry more but lose workspace; longer ones reach far where they carry little. So reach is a goal and the chosen design must keep today's.

## 9. An automatic search (`tools/design_optimize.py`, `tools/design_robust.py`)

Variables: motor type (18, shoulder / elbow / wrist), motor place, both link lengths, both wall thicknesses. Goals: payload, reach, stopping path. NSGA-II, 3,840 designs, against
random search with as many: 2.5 times the hypervolume.

- **Result** (2,500 poses, 8 sets): payload 2.52 → 2.94 kg (+17 %), stopping path 26 → 20 mm (−21 %), same reach, same weight. The elbow motor goes to the shoulder.
- **What is not limited gets worse.** Without limits on weight and hand-pushing: arm +34 % heavier, 2.2 times harder to push.
- **Wrong datasheet values** (torque and inertia ±25 %, friction ×0.5–2, link mass ±15 %; 200 draws): shorter stop in 200, higher payload in only 146.
- **Pose noise:** with 80 to 120 poses the payload comparison moved by about 15 % with the pose set (a first run gave 96 of 200). Compare payloads with 700 poses or more.
- **A flaw found in the benchmark:** an arm stopped by its self-collision guard scored a perfect repeatability for standing still. The benchmark now refuses such a run.
- **Algorithm layer:** largest path error, old gains → tuned: today's arm 3.4 → 1.5 mm, optimized 2.5 → 1.8 mm. Bodies must be compared after tuning.
- Assumed: link stiffness and mass follow the wall of a tube; a moved motor's belt 0.05 kg, 0.1 N m, 5 %. The search does not check self-collision. Nothing has been built.

## Not tested

Motor heat over time, link bending, gear life, hands (we have no hand model with drive data), and any arm of our own: every published number above comes from someone else's robot.
