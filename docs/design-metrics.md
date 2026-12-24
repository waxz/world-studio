# Hand push, safe stop, hand force: definition, measurement, benchmark, and what is new

Date: 2026-12-22. Code: `robotnode/design_tests.py`, `robotnode/contact.py`. Tools: `tools/push_stop_case.py`, `tools/validate_contact.py`, `tools/validate_design.py`.

## 1. Short answer

- **The single metrics are not new.** Each one has been published before, and some were measured on real robots.
- **What we did not find elsewhere is the chain:** one definition that is (1) computed before the arm exists, (2) measured on the simulated arm as on a test bench, (3) checked against published
  measurements with a pass limit, and (4) used as a limit or goal in an automatic design search.
- **Best evidence:** our hand-force rule predicts ten forces measured on a real Franka arm with a typical error of 8 %; 9 of 10 are within 25 %. Nothing was fitted.
- **But not for every robot:** on a real UR10e the same rule gets 76 of 151 conditions and is 25 % too low, because its motors keep pushing during the hit. After identifying contact and motors from two hits,
  146 of the other 149 are right (`contact-models.md`, section 5a-2).
- **Weakest:** hand push. The definition is clear, but the only published measurement we tested was missed.

## 2. The metrics

| Metric | Definition | How to measure it on a bench | Same test in simulation, against the definition | Against real, published measurements (limit 25 %) |
|---|---|---|---|---|
| **Hand push** (N) | Drives off, weight carried. The smallest push on the tool that makes one joint give, `min_i B_i / abs(J^T u)_i`. Median over poses, easiest and hardest direction | Pull the tool with a force gauge, slowly, until it moves | within 0.02 % | **0 of 1** (DexWrist) |
| **Safe stop** (ms, mm) | Arm level and stretched out, tool at 1 m/s and moving down. One joint brakes; every joint stays within its peak torque. Worst joint | Stop command at speed; log joint angles | within 3 % | **11 of 15** (UR5e, with published friction) |
| **Hand force** (N) | Tool moving down on a trapped hand: `F = v sqrt(k m)`, `k` = 75 N/mm, `m` the arm's apparent mass with rotor inertia | Press on a spring with a load cell | within 0.2 % | **9 of 10** (Franka), **76 of 151** (UR10e; 146 of 149 after identifying two hits) |
| Payload (kg) | Largest tip mass moved at 2 m/s² within peak torque at 90 % of poses | Weights | earlier check, within 2 % | **3 of 8** (datasheet values only) |

`B`: torque that turns an unpowered joint from outside. `J`: Jacobian. `u`: direction.

"Against the definition" shows that the program and the formula agree. Only the last column says something about reality.

## 3. Study case: today's reBot arm and the optimized arm

| | Today | Optimized | Change |
|---|---:|---:|---:|
| Hand push, easiest / hardest direction (search values, 8 × 2,500 poses) | 1.5 / 6.0 N | 1.5 / 6.2 N | about the same |
| Safe stop, time | 52 ms | 41 ms | −21 % |
| Safe stop, path of the tool | 26 mm | 20 mm | −21 % |
| Hand force, trapped, 0.25 m/s (400 poses) | 47 N | 51 N | **+7 %, worse** |
| Payload | 2.5 kg | 2.9 kg | +17 % |

- The optimized arm stops shorter and carries more, but it hits a trapped hand a little harder. The search did not know the hand force.
- This is the reason to test several metrics together: the search moves the cost to what it does not measure.
- Half of the poses stay below these values. The worst poses reach about 150 N for both arms. This is a design comparison, **not** a safety assessment.

## 4. The hand force against real measurements

Kirschner, Mansfeld, Abdolshah and Haddadin (arXiv 2203.02706, Table II) pressed a Franka arm on a spring with a load cell, at two places, two springs and three speeds. The rule was written in
`protocol.yaml` before the run; the measured values were known.

| Prediction | Within 25 % | Typical error |
|---|---:|---:|
| **Our rule: rigid arm with rotor inertia, no push from the drives** | **9 of 10** | 8 % (too high) |
| Links only, no rotors | 10 of 10 | 11 % (8 % too low) |
| Our older rule, in the Drive study: the drives keep pushing until the monitor stops them | **0 of 10** | 55 % too high |
| ISO/TS 15066 with the free hand's mass (0.6 kg, or 40 kg for the back) | 6 of 10 | 15 % |

- It also gets the order right: the near place gives more force than the far place in 5 of 5 pairs.
- **The older rule should be used with care.** Trapped-hand forces in the Drive study card are probably too high for an arm like this one.
- Unknowns: the height of the test device is not published. Between 0 and 0.4 m our prediction moves by about −11 to +13 %. The model is an FR3, the paper's arm an earlier Franka.
- Ten values from one robot are not ten independent tests.

## 5. Who did it before

| Work | What it has | What it does not have |
|---|---|---|
| Kirschner et al. 2021 (IROS), *Reference Framework for Tactile Robot Performance and Safety Benchmarking* | Force sensing, force control and collision tests on UR10e, UR5e, Franka | Tests **existing** robots; not a prediction before building (abstract read) |
| Kirschner et al. 2021 (ISR), 2022 | Measured force maps on real robots; show that the ISO model can be wrong by more than 100 N | No design |
| **Gingras et al. 2025** (closest) | Reflected mass as the goal of a gear-ratio optimization, wrist motors moved to the elbow; collision model checked on two real arms (R² 0.94 and 0.97) | One metric; no stopping, no hand push, no payload over the workspace, no link length |
| TinyARM-X 2026 | Measures breakaway and running push on a real arm (1.4 N and 0.7 N) | No prediction, no design search |
| Vemula et al. 2018 | A design metric for impact: power per contact area | Checked on pendulum data, not on a robot; no optimization |
| ISO 10218-1, Annex B (as described by NIST) | How to report stopping time and distance by speed and load | A test standard, not a design tool |
| MIT Cheetah, Wensing et al. 2017 | Impact mitigation factor | Not read; known from a search summary |

## 6. What we may claim

> We propose a benchmark for robot arm **designs**: hand push, safe stop, hand force and payload, each with one definition that is computed before building, measured in simulation as on a bench,
> checked against published measurements, and used as a limit in the design search.

- Say **"benchmark method"**, not "new metrics".
- Say **"we did not find"**, not "first". Eleven searches are not a systematic review.
- The claim becomes strong when the same bench tests are done on one real arm before and after a design change.

## 7. Next steps

0. Measure the reBot arm itself: the arms in the published hits have 100:1 gears, ours 9:1 (`contact-models.md`, 5a-3). Add the motors' push to the hand-force rule. The values for the reBot arm in section 3 leave it out and may be too low.

1. Put the hand force into the search as a limit.
2. Measure hand push on the real reBot arm with a force gauge. It is cheap and is the weakest point now.
3. Repeat the check on the UR5e: its force curves are published, but as plots only.

## Sources

[arXiv 2203.02706](https://arxiv.org/abs/2203.02706) · [Kirschner 2021, constrained collisions](https://iliad-project.eu/publications/2021-2/experimental-analysis-of-impact-forces-in-constrained-collisions-according-to-isots-15066/) ·
[reference framework](https://ieeexplore.ieee.org/abstract/document/9636329) · [Gingras 2025](https://pmc.ncbi.nlm.nih.gov/articles/PMC12176604/) · [TinyARM-X](https://arxiv.org/abs/2611.24554) ·
[Vemula 2018](https://pmc.ncbi.nlm.nih.gov/articles/PMC5966502/) · [NIST on stopping](https://pmc.ncbi.nlm.nih.gov/articles/PMC5117641/)

## Are these metrics only about the mechanical design?

No. `tools/metric_layers.py` changes one thing at a time on the reBot RS arm (`docs/design-validation/metric_layers.json`; change against today's arm with an ideal controller):

| Layer | Change | Payload | Reach | Push (hard) | Stop distance |
|---|---|---|---|---|---|
| Body | links 20 % longer | -25 % | +12 % | -14 % | +43 % |
| Motor | elbow motor RS00 | -60 % | same | -10 % | +62 % |
| Control | torque limit 70 % of the peak | -57 % | same | same | +109 % |
| Control | friction compensation 70 % | same | same | -70 % | same |
| Control | reaction time 50 ms | same | same | same | +193 % |

- Only the reach without a load is purely geometric (the table's; with a load it follows the torque, see "Payload and reach are coupled"). Payload and stop depend on body, motor and torque limit; push on the motor's friction, its compensation and the pose; stop also on the reaction time and the gains.
- The benchmark has no controller (full brake at once, motors off): it is the limit of the hardware, not what the arm does with a given controller.
- At the rated (continuous) torque the arm does not carry any load at 2 m/s^2 in 90 % of the poses: the payload is a short-time value.
- The optimized arm stops 21 % shorter with a perfect brake, 6 % with today's position gains (38 to 36 mm), 18 % with three times the stiffness (30 to 24 mm; not checked for stability on a real arm). With 50 ms of reaction time the gain is 7 %.
- Consequence: the body and the controller have to be tuned together; a stop measured on a real arm must state its controller, its delay and its torque limit.

## The controller as the inner loop

`tools/codesign_control.py` tunes the position controller for today's arm and for the 15 arms of the search that are at least as good on all goals (`docs/design-validation/codesign_control.json`). Tuned: per joint the most damping that is stable with all gains doubled (6 dB) in 200 poses with the delay of the drive's loop, and a stiffness/damping rate from a grid. Goal: the tool's way after the reference is frozen at 1 m/s.

| Stop distance (mm) | Today's gains | Tuned gains |
|---|---|---|
| Today's arm | 38.6 | 28.6 |
| New arm (balanced) | 36.5 | 23.3 |

- Body only: -6 %. Control only: -26 %. Both: -40 %.
- With a 1 ms loop the order of the arms stays close to the one with a full brake (rank correlation 0.93), but another arm is then the best by about 1 mm.
- With a 3 ms loop (gains sent over the bus) the chosen arm stops in 51 mm, the longest of the 15; the best one in 44 mm. The best body depends on the loop delay.
- Limits: 1 and 3 ms are placeholders, not measured; rigid joints, no encoder noise, so a real arm allows less gain; the best stiffness rate is near the grid's edge, where the stop hardly changes; today's gains do not have the 6 dB margin in this model at 1 ms. The search itself still assumes a full brake: the inner loop is run for the best 15 only.

## Bounds of the mechanics from ideal controllers

**Correction:** the "payload at the rated torque" below is not a no-controller value, as the slides once said. It is a limit by heat, with a controller holding the arm: the shoulder drive gives 11 N m for hours, and the stretched arm
needs 15.3 N m for its own weight. With the motors off the arm falls and holds nothing. The controller hardly changes the load (3 to 4 % in the detailed simulation, from friction); it changes the stop and the sensing.

`tools/metric_bounds.py` (`docs/design-validation/metric_bounds.json`). An ideal controller gives the best side of each metric for a body and its motors; the other side needs its own definition (motors off; the torque that can be held for long).

| Arm | Payload: rated, still / peak, 2 m/s^2 / peak, still | Push: motors off / friction fully compensated | Stop: motors off / today's gains / tuned / perfect brake |
|---|---|---|---|
| today | 0.0 / 2.5 / 3.6 kg | 1.5-6.4 N / 0 N (the felt mass stays) | falls / 39 / 29 / 26 mm |
| new | 0.0 / 2.9 / 3.8 kg | 1.5-6.2 N / 0 N (the felt mass stays) | falls / 36 / 23 / 20 mm |

- The empty reach is the same on both sides; the reach with 2 kg is not (rated torque: under 0.3 m; peak at 2 m/s^2: 0.72 m; peak, still: the full reach).
- Use: near the ideal, only the body can bring more; far from it, the controller can. An arm whose ideal value is worse than the best tuned arm need not be tuned: 6 of 15 for the stop. None of the 16 tuned arms stops shorter than its ideal.
- The stop bound holds for controllers that keep the arm's shape (one joint brakes, the others hold). With every joint free to move the tool alone could stop in 2-4 mm, the wrist thrown back while the arm goes on: not a safe stop, but it shows the bound belongs to the rule.
- The other side is not a worst case: an unstable or stiff controller can be worse than motors off (a position controller resists a push up to its torque limit).
- Payload at 0 kg: at the rated torque some of the 90 % of poses are not held even without a load; the median pose holds 1.1 kg.

## Payload and reach are coupled

A joint carries the load times its distance, and the arm's own weight grows with the reach too: the payload is a curve over the reach, not one number. `tools/payload_reach.py` (`docs/design-validation/payload_reach.json`): peak torque, 2 m/s^2, the load that 90 % of the poses at a distance move.

| Arm | At 0.33 m | Farthest 5 cm | Full reach, empty | Reach with 2 kg | with 2.5 kg |
|---|---|---|---|---|---|
| today | 4.0 kg | 2.0 kg | 0.78 m | 0.72 m | 0.59 m |
| new | 3.4 kg | 2.3 kg | 0.78 m | 0.78 m | 0.69 m |
| links 0.7 | 4.0 kg | 3.1 kg | 0.65 m | 0.65 m | 0.65 m |
| links 1.2 | 4.0 kg | 1.2 kg | 0.87 m | 0.64 m | 0.56 m |
| links 1.4 | 3.8 kg | 0.7 kg | 0.96 m | 0.57 m | 0.51 m |
| today, torque limit 70 % | 2.4 kg | 0.7 kg | 0.78 m | 0.44 m | under 0.3 m |
| elbow motor RS00 | 1.1 kg | 0.9 kg | 0.78 m | under 0.3 m | under 0.3 m |
| reBot DM | 1.7 kg | 0.8 kg | 0.79 m | under 0.3 m | under 0.3 m |
| OpenArm 2.0 | 8.9 kg | 6.1 kg | 0.56 m | 0.56 m | 0.56 m |

- With 2 kg the arm with 40 % longer links reaches less far than today's: a longer empty reach is not a longer useful reach.
- The arm of the search carries more beyond about 0.5 m and less nearer to the base: its +17 % is an average over the workspace.
- The benchmark's payload (90 % of all poses) is one point of this curve. Arms of different size are to be compared at the same distance.
- The search uses this payload and the empty reach as goals. The reach with the task's load would be the better goal; not done yet.

## The stop has two cases

- **Active stop:** the system finds an error or an emergency and the controller stops the arm. Measure: the distance (mm).
- **Passive stop:** the arm hits something. Measure: the force on it (N).

`tools/stop_two_cases.py` (`docs/design-validation/stop_two_cases.json`) runs both with the same controllers. Passive: a trapped hand, 75 N/mm, met at 0.25 m/s; the highest force, median of 116 poses (90th percentile in brackets). The reaction starts 10 ms after the touch (assumed).

| Arm | Controller | Active stop | No reaction | Holds | Lets go |
|---|---|---|---|---|---|
| today | soft | 120 mm | 48 (69) N | 48 (69) N | 48 (69) N |
| today | today's gains | 39 mm | 62 (114) N | 50 (75) N | 50 (75) N |
| today | tuned for a short stop | 29 mm | 87 (137) N | 56 (78) N | 48 (71) N |
| new | soft | 114 mm | 51 (71) N | 51 (71) N | 51 (71) N |
| new | today's gains | 36 mm | 61 (99) N | 52 (74) N | 52 (74) N |
| new | tuned for a short stop | 23 mm | 81 (117) N | 56 (79) N | 51 (74) N |

- The two cases want different controllers: stiff gains stop short and press hard, soft gains the other way round.
- The first 10 ms are about 50 N for every controller: the arm's felt mass and the speed. After that the controller decides.
- With a reaction after 10 ms the force stays near the first peak also for the stiff controller; it must be noticed first.
- Limits: the detection is not modelled, only assumed; the arm's mass matrix is held at the pose; one hand model; the passive stop is not a goal or limit of the search yet.

## Back-drivability is about sensing, not about motors that are off

An outside force that passes the gear acts on the motor, and the motor's current shows it: the motor is the force sensor (Gealy et al. 2019, arXiv 1904.03815: external forces "act on the motor" and can be sensed from
the current; friction degrades this). Mohammad et al. 2024 (arXiv 2408.15831) rate it by the force that the motor current can detect. "Motors off, push until it moves" is one way to measure the friction behind it, not the
definition. The benchmark's number is the same friction seen from the tool: **the smallest force that reaches a motor**. It is also what a hand must overcome to move the arm unpowered.

`tools/force_sensing.py` (`docs/design-validation/force_sensing.json`), median of 300 poses, one random direction each:

| Arm | No friction model | With one (assumed: 70 % known, noise 0.01 N m at the rotor) | A hit at 0.25 m/s passes this after |
|---|---|---|---|
| reBot RS (ours) | 2.4 N | 1.9 N | 0.1 ms |
| new arm | 2.3 N | 1.9 N | 0.1 ms |
| reBot DM | 2.7 N | 3.0 N | 0.2 ms |
| OpenArm 2.0 | 7.4 N | 4.2 N | 0.3 ms |
| UR5e (geared) | 22.2 N | 14.4 N | 0.8 ms |

- The third column also has the gear's load friction (part of the gravity torque), so it can be higher than the second (reBot DM).
- The last column is the mechanics only: no current filter, no control loop, no bus. The 10 ms used for the passive stop is still an assumption.
- UR5e: the first three joints; its wrists' friction is not published.
- Not modelled: torque ripple, cogging as a function of angle, friction that changes with temperature. Not measured on our arm.
- `tools/metric_animations.py OUT sense` shows it in MuJoCo with the motors on: no motor torque until the push passes the friction (1.3 N in that pose), then in proportion.

## Equations

Rendered for the slides by `tools/render_equations.py`; checked against the code and a step-by-step hit by `tools/check_equations.py` (`docs/design-validation/check_equations.json`): below 0.001 % apart, current arm and design B.

- **Load** at a pose: $P(q)=\max m_L$ with $|M(q)\ddot q+\tau_g(q)+J^T m_L(a+g)|\le\tau_{peak}$ at every joint, $a=\pm2$ m/s² vertical. The benchmark takes the value of 90 % of the poses. Load at the torque limit: Wang and Ravani 1988, J. Dyn. Syst. Meas. Control 110(1), 46-52, doi 10.1115/1.3152647.
- **Smallest force it feels:** $F_s=\min_i \tau_{f,i}/|(J^Te)_i|$, $\tau_{f,i}$ the friction of joint i seen from outside, $e$ the push direction. The motor as force sensor: Gealy et al. 2019; rated by motor current: Mohammad et al. 2024.
- **Active stop:** $a_b=r\,(\tau_{peak}-|\tau_g|)/M_j$ at the tool, $d=v^2/(2a_b)$, plus $v$ times a reaction time. $r$: from the joint to the tool. Current arm, shoulder: 0.765 x (36 - 15.3) / 0.82 = 19.3 m/s², 26 mm. (An earlier slide left out $r$.) It holds for the joint with the longest stop; at the elbow and wrist the *holding* joints are the limit, which the code checks (elbow: 19.6 mm, the equation alone gives 8.7 mm).
- **Passive stop,** first peak: $F_h\approx v\sqrt{k\,m_e}$, the form of ISO/TS 15066 for a hand that cannot move; felt mass $m_e=1/(e^TJM^{-1}J^Te)$, Khatib 1995, IJRR 14(1), 19-36.
- **One arm from the front:** $x^*=\arg\min_x\sum_i w_i f_i(x)/|f_i(x_0)|$; survey of such weights: Marler and Arora 2004, Struct. Multidisc. Optim. 26.
- **NSGA-II:** Deb et al. 2002, IEEE Trans. Evol. Comput. 6(2), 182-197, doi 10.1109/4235.996017: limits first, domination, crowding distance. The way new arms are made is our own simple version, not Deb's.

## The search with a job and a budget

`tools/design_task.py` (`docs/design-validation/design_task.json`): min [-P, d, C] over the body x, with P >= 2 kg and F >= 20 N over 0.3-0.65 m, level reach >= 0.75 m, and mass, bending, sensed force and own-weight holding not worse than today's.
C is the price of the six motors. NSGA-II, 96 arms, 60 rounds, three seeds: 17,280 arms, 3,298 allowed, 59 on the front. The job's numbers are examples.

| Arm (checked with 3,000 poses) | Load at the work distance | Stop | Motors | Force, short time | Reach | Sensed force, hard |
|---|---|---|---|---|---|---|
| today | 2.36 kg | 25.9 mm | 1,092 USD | 41 N | 0.79 m | 6.37 N |
| first search | 2.96 kg | 20.5 mm | 1,534 USD | 40 N | 0.79 m | 6.02 N |
| equal | 3.04 kg | 19.6 mm | 1,092 USD | 43 N | 0.76 m | 6.36 N |
| load first | 3.04 kg | 19.6 mm | 1,092 USD | 43 N | 0.76 m | 6.36 N |
| stop first | 3.12 kg | 17.5 mm | 1,374 USD | 41 N | 0.75 m | 6.00 N |
| price first | 2.85 kg | 19.8 mm | 1,028 USD | 41 N | 0.76 m | 7.00 N |

- Names on the slides: current arm = today, design A = first search, design B = equal, design C = stop first.
- With equal weights the motors stay today's: the elbow motor at the shoulder, upper arm 16 % shorter, walls changed. The three seeds agree (3.16 to 3.18 kg, 19.5 to 19.7 mm in the search's own coarser score).
- The arm of the first search needs motors for 40 % more money. That search did not know the price.
- "Load first" gives the same arm as equal weights. "Price first" (1,028 USD) **fails** the back-drivability limit by 10 % in the finer check, so it is not shown as a result.
- No allowed arm was found below 1,028 USD.
- Prices: lowest single-piece USD price seen in web searches on 2026-12-22, several shops; some shops ask twice as much, and driver, tax and shipping may be missing. AK40-10: no price found, left out. The list with its shops is in the tool.
- The force is at peak torque, for seconds. For long polishing or pressing the rated torque counts, which today's arm does not even have for its own weight in 27 % of the poses.

## One change at a time (the examples on the slides)

`tools/evolution_example.py` (`docs/design-validation/evolution_example.json`): the current arm with one link length or one motor type changed. Inertia and weight torque: at the shoulder, arm stretched out.

| Change | Arm | Inertia | Weight torque | Load | Stop | Motors | Broken limits | Beats / beaten by the current arm |
|---|---|---|---|---|---|---|---|---|
| current | 4.82 kg | 0.820 kg m² | 15.3 N m | 2.36 kg | 25.9 mm | 1,092 USD | none | neither |
| upper arm 199 mm | 4.71 kg | 0.707 kg m² | 14.1 N m | 2.62 kg | 22.1 mm | 1,092 USD | smallest force, reach | beaten |
| upper arm 212 mm | 4.75 kg | 0.746 kg m² | 14.5 N m | 2.46 kg | 23.4 mm | 1,092 USD | none | beats |
| upper arm 283 mm | 4.97 kg | 0.980 kg m² | 16.8 N m | 2.24 kg | 31.5 mm | 1,092 USD | weight, bending, own weight | beaten |
| forearm 182 mm | 4.68 kg | 0.704 kg m² | 13.9 N m | 2.65 kg | 22.1 mm | 1,092 USD | reach | beaten |
| forearm 274 mm | 4.97 kg | 0.947 kg m² | 16.6 N m | 2.25 kg | 30.2 mm | 1,092 USD | weight, bending, own weight | beaten |
| elbow motor at the shoulder | 4.87 kg | 0.786 kg m² | 13.9 N m | 2.71 kg | 23.2 mm | 1,092 USD | weight, smallest force | beaten |
| elbow robstride_rs00 | 4.51 kg | 0.802 kg m² | 14.6 N m | 1.06 kg | 41.8 mm | 978 USD | own weight, load, force | beaten |
| elbow damiao_dm_j4340p_2ec_24v | 4.58 kg | 0.806 kg m² | 14.7 N m | 2.46 kg | 24.7 mm | 1,028 USD | smallest force | beaten |
| elbow cubemars_ak70_9_v3_kv60 | 4.74 kg | 0.815 kg m² | 15.1 N m | 2.42 kg | 25.5 mm | 1,252 USD | smallest force | beaten |
| elbow cubemars_ake80_8_kv30 | 4.77 kg | 0.817 kg m² | 15.2 N m | 2.39 kg | 25.6 mm | 1,193 USD | none | neither |
| elbow damiao_dm_j8009p_2ec | 5.13 kg | 0.837 kg m² | 16.0 N m | 2.18 kg | 27.4 mm | 1,248 USD | weight, smallest force, own weight | beaten |
| elbow cubemars_ak10_9_v3_kv60 | 5.14 kg | 0.838 kg m² | 16.0 N m | 2.17 kg | 27.4 mm | 1,748 USD | weight, smallest force, own weight | beaten |
| wrist cubemars_ake60_8_kv80 | 4.67 kg | 0.774 kg m² | 14.5 N m | 2.47 kg | 23.5 mm | 1,374 USD | none | neither |
| wrist damiao_dm_j4310_2ec | 4.79 kg | 0.811 kg m² | 15.1 N m | 1.47 kg | 25.4 mm | 1,092 USD | load | beaten |
| wrist damiao_dm_j4340p_2ec_24v | 5.02 kg | 0.879 kg m² | 16.3 N m | 2.20 kg | 29.2 mm | 1,242 USD | weight, smallest force, own weight | beaten |
| wrist robstride_rs06 | 5.76 kg | 1.102 kg m² | 20.3 N m | 1.63 kg | 45.8 mm | 1,434 USD | weight, smallest force, own weight, load | beaten |
| child | 4.61 kg | 0.713 kg m² | 13.8 N m | 2.64 kg | 21.6 mm | 1,374 USD | none | neither |
| shoulder damiao_dm_j8009p_2ec | 5.44 kg | 0.819 kg m² | 15.3 N m | 2.96 kg | 21.7 mm | 1,404 USD | weight, smallest force | beaten |
| shoulder cubemars_ak10_9_v3_kv60 | 5.46 kg | 0.818 kg m² | 15.3 N m | 3.61 kg | 14.2 mm | 2,404 USD | weight, smallest force | beaten |
| shoulder damiao_dm_j4340p_2ec_24v | 4.33 kg | 0.848 kg m² | 15.3 N m | 0.93 kg | 47.3 mm | 964 USD | smallest force, own weight, load | beaten |

- A stronger elbow motor (AK10-9, 53 against 36 N m) makes the arm worse: it is 0.32 kg heavier and sits at the elbow, where the shoulder carries it.
- Good changes do not simply add up: the upper arm at 199 mm alone breaks the limits on the smallest force and (by a hair) on reach; design B has that length with a longer forearm and the elbow motor at the shoulder.

### Showing the search

Two goals on a scatter hide the third goal and the limits. `tools/search_history.py` repeats seed 2 of the search (the one that found designs B and C) and keeps the group of 96 after each round; `tools/search_charts.py` draws

- `search_rounds.png`: stop, load and, as colour, price at rounds 1, 10, 20 and 60. Allowed arms: 0, 31, 96, 96. Median price: 1,938, 1,534, 1,374, 1,310 USD. Design B appears in round 42.
- `search_all.png`: parallel axes, one line per arm, the better end up, with the limits. Coarse values (120 poses); design A's are typed in from `design_task.py`'s print.

## Every motor its own choice

The search above chose three motor types (joints 1-2, 3, 4-6). `tools/design_six.py` makes each of the six motors a variable (17^6 = 24 million sets), three seeds of 120 rounds, 34,560 arms.
Its fast score (120 poses) flatters its own winners: the first pick broke the limit on the smallest force by 7 % when measured with 1,200 poses. So `tools/design_six_check.py` measures the last groups again (277 arms, 1,200 and
3,000 poses, limits from the current arm measured the same way) and picks among the 152 that still pass. **Designs B and C on the slides are these** (`docs/design-validation/design_six_checked.json`).

| Arm | Motors J1-J6 | Load | Stop | Motors | Reach | Sensed force, hard | Press force | Weight |
|---|---|---|---|---|---|---|---|---|
| B (equal weights) | rs06, rs06, rs06, rs00, ak45_10_v3_kv75, dm_j4310_2ec | 3.13 kg | 18.3 mm | 1,142 USD | 0.750 m | 6.28 N | 34 N | 4.53 kg |
| load first | rs06, rs06, rs06, rs00, ak45_10_v3_kv75, ak45_10_v3_kv75 | 3.16 kg | 17.8 mm | 1,192 USD | 0.750 m | 5.95 N | 34 N | 4.52 kg |
| C (stop first) | rs06, rs06, rs06, ake60_8_kv80, ak45_10_v3_kv75, ake60_8_kv80 | 2.92 kg | 14.1 mm | 1,330 USD | 0.764 m | 6.12 N | 33 N | 4.75 kg |
| price first | rs00, rs06, dm_j4340p_2ec_24v, rs00, ak45_10_v3_kv75, dm_j4310_2ec | 2.99 kg | 24.2 mm | 964 USD | 0.751 m | 6.00 N | 23 N | 4.23 kg |
| current arm | rs06, rs06, rs06, rs00, rs00, rs00 | 2.36 kg | 25.9 mm | 1,092 USD | 0.786 m | 6.37 N | 41 N | 4.82 kg |
| three motor groups, equal | rs06, rs06, rs06, rs00, rs00, rs00 | 3.04 kg | 19.6 mm | 1,092 USD | 0.757 m | 6.36 N | 43 N | 4.75 kg |
| three motor groups, stop first | rs06, rs06, rs06, ake60_8_kv80, ake60_8_kv80, ake60_8_kv80 | 3.12 kg | 17.5 mm | 1,374 USD | 0.752 m | 6.00 N | 41 N | 4.57 kg |

- The gain over three groups is small at equal weights (3.04 to 3.13 kg, 19.6 to 18.3 mm, 50 USD more) and larger for the stop (17.5 to 14.1 mm, 44 USD less). C carries its wrist motors at the elbow.
- B's reach is at the limit (0.75 m); it presses with 34 N in place of 41 N.

## Static hold and dynamic move

`tools/payload_cases.py`: the load the arm holds (rated torque: hours; peak torque: seconds) and moves (peak torque, 2 m/s^2), by equation and in a MuJoCo time simulation (current arm, 60 poses at 0.3-0.65 m).

| Case | Typical | In 90 % of poses | Simulation against equation (median; 10th to 90th percentile) |
|---|---|---|---|
| Hold for hours | 0.48 kg | 0.00 kg | +0.02 % (-0.04 to +0.05), 37 poses |
| Hold for seconds | 5.63 kg | 4.13 kg | -0.00 % (-0.03 to +0.03), 60 poses |
| Move | 4.38 kg | 2.88 kg | +1.71 % (+1.22 to +2.36), 37 poses |

- Dynamic test: 6 cm up and down, tool within 2 mm of its path. 23 of 60 paths go through a singular pose (a joint faster than 10 rad/s) and are left out: no load decides those.
- The motors' torque is not lowered with speed in the model.

**Calculated or simulated?** The search and the tables use equations on a rigid-body model (about 20 ms per arm); MuJoCo is not run in the loop. MuJoCo time simulations check load, smallest force and stop; stops and hits with a controller come from
our own step-by-step simulation. Agreement between the two says nothing about a real arm.

## Against the two original reBot arms

`tools/rebot_compare.py`, the same rules for all three:

| Arm | Load at 0.6 m | Stop | Reach | Smallest force | Press force | Own weight for hours | Motors |
|---|---|---|---|---|---|---|---|
| Design B | 3.13 kg | 18.3 mm | 0.75 m | 1.6-6.3 N | 34 N | 95 % of poses | 1,142 USD |
| reBot RS | 2.36 kg | 25.9 mm | 0.79 m | 1.5-6.4 N | 41 N | 76 % of poses | 1,092 USD |
| reBot DM | 0.98 kg | 52.8 mm | 0.79 m | 1.7-7.4 N | 21 N | 62 % of poses | 900 USD |

The DM's maker states 1.5 kg payload.

## Do the equations agree with simulation?

`tools/metric_agreement.py` (`docs/design-validation/metric_agreement.json`), 40 poses at 0.3-0.65 m. **Simple**: MuJoCo with the equations' own assumptions, which checks the arithmetic only (the 0.02 to 2 % quoted before are
these). **Detailed**: the config's PD gains, friction, delays (2 ms command, 1 ms measurement), a 2 ms current loop, bits, 5 arcmin of play; typical values, not measured. Median, and 10th to 90th percentile of the difference.

| Arm | Metric | Equation | Simple | Detailed | Simple - equation | Detailed - equation |
|---|---|---|---|---|---|---|
| current arm | Hold for hours | 1.12 | 1.12 | 1.35 | +0.02 % | +19 % (+15 to +36) |
| current arm | Hold for seconds | 5.81 | 5.81 | 6.00 | +0.02 % | +4 % (+3 to +5) |
| current arm | Move, 2 m/s^2 | 5.32 | 5.41 | 5.41 | +1.63 % | +3 % (-3 to +9) |
| current arm | Press force | 54.17 | 54.18 | 56.76 | +0.02 % | +4 % (+3 to +6) |
| current arm | Smallest force it feels | 2.51 | 2.51 | 3.24 | +0.05 % | +30 % (+24 to +36) |
| current arm | Hit, first peak | 46.83 | 46.82 | 51.41 | +0.00 % | +10 % (+7 to +12) |
| design B | Hold for hours | 1.01 | 1.01 | 1.24 | +0.00 % | +22 % (+17 to +81) |
| design B | Hold for seconds | 5.54 | 5.54 | 5.76 | +0.01 % | +4 % (+3 to +6) |
| design B | Move, 2 m/s^2 | 4.65 | 4.72 | 4.45 | +1.58 % | +2 % (-4 to +12) |
| design B | Press force | 36.64 | 36.64 | 38.67 | +0.03 % | +5 % (+5 to +6) |
| design B | Smallest force it feels | 2.04 | 2.04 | 2.82 | +0.05 % | +31 % (+24 to +63) |
| design B | Hit, first peak | 46.90 | 46.91 | 51.99 | +0.02 % | +9 % (+6 to +12) |
| current arm | Stop, normal gains (mm) | 25.9 | 25.8 | 38.3 | -0.1 % | +48 % |
| design B | Stop, normal gains (mm) | 18.3 | 18.3 | 33.9 | -0.2 % | +85 % |

- Friction helps to hold (it is not in the equations), so the holding loads are a little higher. The motor needs 0.2 N m of a clear signal, so it feels a push later. A hit is harder: the servo keeps pushing in the first 10 ms.
- The stop is a property of the arm and its controller. With the normal gains the PD law itself makes the difference; friction, delay and play change it by 1 to 3 mm (`tools/stop_detail.py`).
- **Correction:** the gains tuned in `codesign_control.py` (1 ms loop, no current loop) make design B unstable and the current arm vibrate once the 2 ms current loop is added. Tuned inside the detailed simulation instead
  (`tools/stop_detail_tune.py`: still after the stop, also with gains x 1.5, each joint its own, two rounds of coordinate search, so not a proven optimum):

| Arm | Equation | Normal gains | Tuned |
|---|---|---|---|
| current arm | 25.9 mm | 38.3 mm | 29.5 mm |
| design A | 20.5 mm | 35.9 mm (no margin of 1.5) | 24.4 mm |
| design B | 18.3 mm | 33.9 mm (no margin of 1.5) | 23.7 mm |
| design C | 14.1 mm | 27.7 mm | 18.4 mm |

- The order of the four arms is the equations'. Design B's shorter stop is 20 % against the current arm, not the equations' 29 %.
- **Torque limit:** the project's own drive file runs the motors at 85 % of the datasheet peak; the metrics use 100 %. At 85 % the current arm moves 1.60 kg (below the 2 kg job), design B 2.36 kg.
- The press force is the least of pushing up, outward and sideways (down is easier); an earlier text said "pressed down".
- Not in either simulation: torque falling with speed, bending, ripple, heating.

## The active stop with a minimal controller

One rule, as a drive in position mode does it: at the stop signal the command becomes the present position, the speed command 0; tau = Kp (q_stop - q) - Kd dq + gravity, within the peak torque. The normal gains, the same for every arm, no tuning.
`tools/stop_minimal.py` (`docs/design-validation/stop_minimal.json`), the tool's largest way from 1 m/s, worst joint:

| Arm | Perfect brake | Short calculation (mass matrix and weight of the stop pose) | MuJoCo, controller and torque limit only | MuJoCo, every detail | Without the gravity term | Damping only |
|---|---|---|---|---|---|---|
| current arm | 25.9 mm | 38.0 mm | 38.6 mm | 38.3 mm | 73.1 mm | 78.9 mm |
| design A | 20.5 mm | 35.8 mm | 36.5 mm | 35.9 mm | 67.0 mm | 75.6 mm |
| design B | 18.3 mm | 33.5 mm | 34.1 mm | 33.9 mm | 60.7 mm | 67.6 mm |
| design C | 14.1 mm | 27.4 mm | 28.0 mm | 27.7 mm | 48.1 mm | 52.0 mm |

- Friction, delays, current loop, bits and play change it by less than 2 %: they can be left out **of this metric, with these gains**. They cannot with stiffer gains (design B became unstable, see above).
- The short calculation (about 40 ms an arm in plain Python) is within 2 % of the simple simulation, so the search could use it in place of the perfect brake. Not done yet: designs B and C were chosen with the perfect brake.
- The order of the four arms is the same as with the perfect brake; design B's advantage over the current arm is 12 %, not 29 %.
- Same gains for every arm is a rule, not the best controller: a lighter arm could take other gains.

## The active stop over the workspace and the load

The stop, like the payload, is coupled: d(q, m_L) = max over the direction e and the time t of |J(q) (q(t) - q_stop)|, with (M + m_L J'J) q'' + tau_g + m_L J'g = tau and the minimal controller above (gravity term includes the load).
`tools/stop_map.py` (`docs/design-validation/stop_map.json`, picture `tools/stop_map_picture.py`): 3,000 poses even over reach and height, the tool at 1 m/s in six directions without turning, the worst counts; directions that need more than 10 rad/s at a joint are left out. Zone 0.3 to 0.65 m, typical / 90 % of the poses, mm:

| Arm | Empty | 1 kg | 2 kg |
|---|---|---|---|
| current arm | 28 / 42 | 42 / 62 | 55 / 97 |
| design B | 25 / 35 | 39 / 52 | 54 / 82 |
| design C | 22 / 35 | 35 / 51 | 52 / 86 |
| reBot DM | 37 / 62 | 67 / 133 | 137 / 539 |

- Current arm: 16 mm (0.2 m, empty) to 182 mm (0.7 m, 2 kg). Down is the worst direction in about 70 % of the poses.
- Design B against the current arm: 15 to 17 % shorter at 90 % of the poses, 3 to 11 % in a typical pose. The 29 % of the search holds for one pose, empty, with a perfect brake.
- Check, only poses where all six directions are possible (about 600 of 1,400 in the zone): B 14 to 20 % at 90 %; the values of the current arm, B and C move by up to 13 mm, and their order with 2 kg stays the same (current 95, C 81, B 76).
- MuJoCo, 150 random samples of the current arm (controller and torque limit only): the short calculation differs by -1 to +3 % (10th to 90th percentile), at most 13 %.
- Not done: designs B and C were chosen with the single-pose, perfect-brake stop; the search has not been run with this metric.

## The active stop over the speed, and the highest speed that stops in time

The third part of the coupling: d(q, m_L, v). `tools/stop_speed.py` (`docs/design-validation/stop_speed.json`, picture `tools/stop_speed_picture.py`): the poses, directions and controller above, 0.1 to 1.5 m/s.
Turned round it is one map for each load: v_max(q, m_L) = max v with d(q, m_L, v) <= d_max; d_max = 50 mm is an example value. Zone 0.3 to 0.65 m, v_max typical / in 90 % of the poses (m/s, capped at 1.5):

| Arm | Empty | 1 kg | 2 kg |
|---|---|---|---|
| current arm | 1.47 / 1.11 | 1.15 / 0.87 | 0.93 / 0.69 |
| design B | 1.50 / 1.30 | 1.23 / 0.96 | 0.94 / 0.75 |
| design C | 1.50 / 1.24 | 1.30 / 0.98 | 0.97 / 0.74 |

- Current arm, 2 kg: 1.3 m/s at 0.2 m, 0.5 m/s at 0.7 m.
- Slow: the way grows in proportion to the speed (slope of log d over log v 1.0), the controller being linear. Near 1.5 m/s the motors are at their torque limit: slope 1.7 (empty) to 1.9 (2 kg). From 0.75 to 1.5 m/s the way is 2.6 to 2.9 times longer in a typical pose, 3.0 to 3.7 at 90 % of the poses.
- MuJoCo, 240 random samples of the current arm, 60 a speed (0.2, 0.5, 1, 1.5 m/s): median difference 0.7 to 3.4 %, 10th to 90th percentile within -5 and +7 %, at most 15 %.
- Not in it: reaction time (adds v times the delay); torque falling with the joint speed (joints reach 15 rad/s at 1.5 m/s). For the RS06 this does not matter: the maker's curve gives the full 36 N m up to 280 rpm (29 rad/s); the RS00's 14 N m fall to about 12 at 15 rad/s. The reBot DM is left out: its J4340P motors turn at most 52 rpm (5.4 rad/s) at 24 V.

## The motor list against the makers' documents (2026-12-22)

`tools/motor_check.py` (sources in its header, numbers in `docs/design-validation/motor_check.json`). 17 motors:

- **Gear, rated and peak torque, mass:** 15 of 17 agree with the maker's page, manual or catalogue. The two MyActuator motors came from reseller listings; corrected from the maker's sheets (X8: 10 / 25 N m and 0.710 kg, not 9 / 22.5 N m and 0.568 kg; X6: 0.350 kg, not 0.335). Both are discontinued; no design uses them.
- **Inertia:** the maker's for all CubeMars. RobStride's and DAMIAO's were stand-ins from CubeMars motors of the same size; now RobStride's own (at the output: RS06 0.012, RS00 0.001 kg m^2; before 0.0100 and 0.0016) and, for the DM-J4310 and J4340(P), Seeed's table (rotor 1.8e-5 and 2.0e-5). The DM-J8009P has no published value: still a stand-in.
- **Friction:** given by six CubeMars and the two MyActuator. For the other nine it is an ESTIMATE, 5 % of the rated torque, among them the RS06 and RS00 of the current arm.
- **Efficiency:** 0.9 a planetary stage is an assumption for all.
- **Rated torque** holds with the motor on an aluminium plate (RS06 200 x 200 mm, RS00 150 x 150 mm): in an arm it may be less.

What the corrected values change: load at most 0.01 kg, stop at most 1 mm, for the current arm and designs B and C. With the inertia that others measured on RobStride motors (0.020 for both, github.com/MotomindKR/bello-stack pull request 157): load at most 0.06 kg, stop at most 2 mm. The same people measured a friction of 0.16 (RS06) and 0.10 N m (RS00) against our estimates 0.55 and 0.25: the smallest force the arm feels may be two to three times lower than ours. To be measured on our own motors.
The reBot DM: with its real speed limit (90 % of 52 rpm) it can move at 1 m/s in 80 % of the poses, not 89 %; there it stops in 53 / 119 / 470 mm (empty / 1 kg / 2 kg, 90 % of the poses), not 62 / 133 / 539.

## Is the makers' data enough, or is system identification needed?

Enough to choose an arm, not to control one or to state its numbers. `tools/motor_uncertainty.py` (`docs/design-validation/motor_uncertainty.json`): 300 random errors in the motor values, one factor for each motor type (peak torque 0.9 to 1.1, mass 0.97 to 1.03, inertia 0.5 to 2 and the RS00's to 20, friction 0.3 to 1.5), design B against the current arm with the same errors:

- Load at the work distance: B better in 96 % (change +1 / +21 / +27 % at 5 / 50 / 95 %). Stop with 2 kg: B better in 99.7 % (-20 / -12 / -4 %). Smallest force, hard direction: 54 %, no winner.
- One value at a time, current arm: peak torque +-10 %: load 2.1 to 3.1 kg, stop with 2 kg 79 to 130 mm; friction: smallest force 3.1 to 8.1 N; inertia: stop 98 to 101 mm; mass: load 2.6 kg either way.
- So measure first the peak torque (the torque constant), then the friction, then the delay (not in any datasheet); the inertia matters for stiffer control, little for these measures.
- Fewer poses than elsewhere (120 / 600 / 500), so the nominal values differ a little from the tables. The error ranges are assumptions, and only B against the current arm was tested, not the whole search. The delay was not varied here.

## Is design B still the choice with the new stop?

A review of the talk asked it: the search used the stop of one pose, empty, with a perfect brake. `tools/design_new_stop.py` (`docs/design-validation/design_new_stop.json`): the 277 arms of the search's last groups measured again, 153 allowed, sorted with the same equal weights (load, stop, price) but the new stop (hold, 1 m/s, 2 kg, worst direction, 90 % of the poses).

- Design B: number 2 with the old stop, number 22 of 153 with the new one. It still beats the current arm (83 against 96 mm, 3.12 against 2.35 kg).
- New number 1: $964, 3.00 kg, 80 mm, but a press force of 23 N (B 34, current arm 41).
- Rank correlation of the old and new stop among these arms: -0.07. They were all led to by the old stop, so this holds only inside this group. 112 of 153 stop shorter than the current arm with 2 kg, at best 26 %.
- **So designs B and C are examples; the search must be run again with the new stop.** Not done.
- Design B with one change taken back: both walls as now: 2.94 kg (allowed); forearm wall only: 2.94 kg (too heavy); elbow motor back at the elbow: 2.81 kg; lengths as now: 2.91 kg (bends 13 % more, not allowed). The thin forearm (x 0.50) gives about a quarter of the extra load. Strength is not checked.
- 700 poses here against 3,000 in the stop map, so 83 / 96 mm against 82 / 97 mm.

## The baseline: what the reBot is in the search

The reBot B601-RS is not itself an arm of round 1: that is 96 random designs (`tools/design_six.py`, `random_design`), but random inside a range built around the reBot, which every later design keeps too. The range is our choice; the motor types and places alone are 17^6 x 4, about 97 million. Design B's forearm wall (0.505) is at the range's edge (0.5). It is the model that is changed (URDF: link lengths 236 and 228 mm x 0.7 to 1.4, walls x 0.5 to 2, one of 17 motors for each joint, the elbow's and the wrist's motor places), the source of the limits (mass, bending, sensed force, own weight for hours) and the unit of the goals (each divided by its value). Joint order, joint ranges, base and gripper stay. Not tested: the reBot itself in round 1.
Maker's data (github.com/Seeed-Projects/reBot-DevArm, read 2026-12-22): RS 2.5 kg, 754 mm, 6.7 kg, below +-0.1 mm, 48 V; DM 1.5 kg, 767 mm, 4.5 kg, below +-0.2 mm, 24 V; recommended workspace 70 % of the reach. Seeed's RS motor kit (3 RS06, 3 RS00) costs $929 without tax, against the $1,092 of the single prices used here.

## Where the motors sit: a belt in the model, a linkage possible

On the reBot every motor sits at its joint. A moved motor (`elbow_at: shoulder`, `wrist_at: elbow` in `tools/design_optimize.py`) sits on the link before, near its other end, and turns its joint by a 1:1 belt: 0.05 kg a belt, 0.1 N m more friction, 5 % less torque. All three are assumptions.
Over the elbow's full 180 degrees a simple linkage would meet a dead point; the job does not need them (below). Not in the model: the belt's stretch, slip and play, the pulleys' inertia, and the wrist belts having to pass the other wrist joints (design C). At the RS06's peak (34 N m after the loss) and a 30 mm pulley radius the belt pulls about 1,100 N: not designed, not checked.
Design B with the elbow motor back at the elbow: 2.81 instead of 3.12 kg, stop with 2 kg 87 instead of 83 mm.
Pictures: `tools/motor_place_pictures.py`. The motor at the elbow costs the shoulder 0.621 x 9.81 x 0.236 = 1.4 N m, the arm stretched out; on the shoulder's axis nothing. (Corrected 2026-12-22: an earlier slide said that near its dead points only 9 % of a linkage's force works. With two equal cranks the angle and the torque pass 1:1 at every angle; what grows is the force in the bar, T / (r sin).)

`tools/elbow_range.py` (`docs/design-validation/elbow_range.json`): a task is a place (reach 0.3 to 0.65 m, height 0 to 0.7 m, 4 cm cells) with the tool down, 45 degrees down or forward (each within 15 degrees). The smallest elbow window for 90 / 95 / 99 % of the tasks that the whole range reaches: 105 / 125 / 150 degrees for the current arm (95 %: 20 to 145, 0 = straight), 105 / 120 / 140 for design B.

| Elbow motor at the shoulder | Belt | Linkage, cranks of 40 mm, middle of the window at 90 degrees |
|---|---|---|
| Range | 180 degrees | about 125 |
| Force at full torque | 1,140 N (30 mm pulley); a 25 mm Gates AT5HF belt allows 1,151 N | 880 N in the middle, 1,910 N at the ends |
| Stretch at full torque, tool 0.55 m away | 0.8 degrees, 7.7 mm (pretensioned) | 0.04 to 0.18 degrees, 0.4 to 1.7 mm (10 x 10 mm aluminium bar, bearings rigid) |
| Design B: load | 3.12 kg | 3.10 kg (assumed 0.10 kg, 2 % loss) |
| Reach | 0.750 m | about 7 mm less, under the 0.75 m limit |

So a linkage is a serious alternative; the search has only the belt. Bearing play, the bar's space beside the arm and collisions are not checked.

## The search with only what can be changed now (2026-12-22, replaces designs A, B, C in the talk)

`tools/design_direct.py` (`docs/design-validation/design_direct.json`). Variables: the six motor types (17 each) and four lengths: upper arm, forearm x 0.7 to 1.4, wrist link 1 (joint 4 to 5, 104 mm) x 0.6 to 1.4, wrist link 2 (joint 5 to 6, 60 mm) x 0.8 to 1.4. Motors stay at their joints (another place needs a belt or a linkage) and walls as they are (another wall needs a strength analysis): both are for later, so is the controller.
Goals: load, stop from 1 m/s with 2 kg (normal controller, worst direction, 90 % of the poses), price. Limits: job, mass, bending, sensed force, own weight, and room for the motors: joint 4-5 at least (D4 + D5) / 2 + 5 mm, joint 5-6 at least (D5 + H6) / 2 + 5 mm (RS00: 62 and 59 mm; the reBot has 104 and 60). 3 runs x 96 arms x 80 rounds; 273 last arms measured again, 214 good.

Three picks (`tools/new_arm.py`, `tools/new_arm_load.py`, `new_arm.json`), chosen AFTER the results were seen: equal weights alone gave an arm that stops later than the reBot with an empty hand. Rule: no stop longer than the reBot's (1, 2); at most the reBot's price (1), at most 1.5 times (2).

| | reBot RS | 1 same price | 2 strong | 3 cheap |
|---|---|---|---|---|
| Six motors | $1,092 | $1,092 | $1,633 | $914 |
| Load (48,000 poses) | 2.46 kg | 2.59 (+5 %) | 3.26 (+32 %) | 2.67 (+9 %) |
| Stop with 2 kg, 90 % / typical | 98 / 56 mm | 91 / 53 | 75 / 53 | 97 / 73 |
| Stop empty, 90 % | 42 mm | 39 | 36 | 50 |
| Press force | 41 N | 42 | 36 | 23 |
| Level reach | 0.786 m | 0.760 | 0.753 | 0.761 |

MuJoCo, 100 stops of each: median +0.4 to +0.9 %, at most 9 %. 300 random motor errors: the strong arm better in load 96 %, in stop 99 %; the same-price arm 94 % and 99.7 %; the smallest force has no winner or is slightly worse.
So with only these changes the reBot is close to the front at its price; larger gains cost money or need the changes left for later.

**Lengths** (`tools/wrist_effect.py`, 2,400 tasks, the tool at the same place and direction for every arm): wrist link 1 x 0.8: load +4 %, stop -4 %; x 1.2: -5.5 %, +5 %. Link 2 x 1.2: 0 %, -1 % (it stands mostly across the arm). Both x 1.4: -12 %, +11 %. Reason: joint 4 (RS00, 14 N m) has the load on the lever arm r4 = 87 + 37 + 166 mm (stretched out): m_L = (tau_peak - tau_g4) / (r4 (g + a)) (`tools/wrist_example.py`). A first test with random poses (`tools/link_effect.py`) could not show this: its noise is 2 to 3 %. Base height: load 1 to 3 %, within that noise.
The size rule is simplified: round motors, no brackets, no cables.

**How sure is the stop value?** (`tools/stop_sure.py`, "sure" in `new_arm.json` and `evolution_direct.json`.) One set of 3,000 poses moves the 90 % stop by about 2 mm (sd), so an upper arm of 0.90 x gave 94 mm and 0.91 x gave 102 mm. With 8 sets of 12,000 poses (sd of a set 0.3 to 1.3 mm), the same sets for every arm:

| | reBot RS | same price | strong | cheap |
|---|---|---|---|---|
| Stop with 2 kg, 90 % | 98.6 mm | 92.8 (-6 %) | 74.3 (-25 %) | 98.5 (0 %) |
| Stop empty, 90 % | 42.6 mm | 39.3 | 36.1 | 49.6 |
| Load | 2.45 kg | 2.58 (+5 %) | 3.25 (+33 %) | 2.67 (+9 %) |

The talk uses these; the table above has the first ones. The search itself used the small sets, so its order of near-equal arms is noisy. The example of one evolution step: child 2.67 kg, 95.4 mm; parents 2.56 kg, 96.9 mm and 2.57 kg, 96.4 mm.
`tools/check_talk.py`: |J (q - q_s)| against the tool's true way -0.6 to +2.3 %; the wrist slide's load is 3 to 5 % above the full model (it leaves out the wrist's own acceleration).

## In the studio (2026-12-23)

Control tab, Benchmark card, part 3: five modules (`robotnode/codesign.py`: Load, Stop, Highest speed, Touch, Price; benches `cd_load`, `cd_stop`, `cd_speed`, `cd_touch`, `cd_price`), each with its own run buttons and result, measure any design of the workspace with the rules above. A module depends only on the values of the job it uses, so a new tool speed leaves a load result as it is (`python -m robotnode.benchmark` also takes `codesign`: all in one run, the same numbers). They give: load, stop with a load (the design's own position gains), highest speed that stops within a way, press force, smallest force felt, first peak of a hit, price. The job (work zone, workpiece, press force, reach, speed, way) is set in the card; a module compares only runs with the same values. The modules give each goal against a reference design, the job's limits, which design no other beats, and side-view maps of load and stop.
Two differences from the talk: by default the torque limit is what the design's driver allows (its actuator's `current`, 85 % of the motors' peak in the examples), the talk uses the full peak (the card's tick box); and 6,000 poses are drawn, so a value carries its own +- (one standard deviation), and a difference below twice that is called "about the same". `tools/codesign_check.py` compares the module with the talk's four arms: load within 3 %, stop within 3 %. `tools/codesign_audit.py` checks four arms (reBot RS and DM, PAROL6, UR5e) in MuJoCo: at the load and at the press force the weakest joint is at 1.0000 of its peak; the stop of a single pose is -1 % off (median), -5 to +2 % (10 to 90 %), at worst -15 %.

**Isaac Sim (PhysX) against MuJoCo and the equations** (`tools/isaac_check.py`, `isaac_check.json`; w1, Isaac Sim 6.2, 2026-12-23). The same URDF, load, drives and controller in all three, 40 poses, 178 to 222 stops an arm, step 0.2 ms:

| | stops, 90 %: equation / MuJoCo / Isaac | Isaac against MuJoCo, each stop: median (worst) | equation against Isaac: median (10 to 90 %, worst) |
|---|---|---|---|
| reBot RS, 2 kg | 67.4 / 66.7 / 66.8 mm | 0.0 % (-1.1) | -0.5 % (-2.4 to +2.1, -9.7) |
| reBot RS, empty | 38.4 / 38.8 / 38.7 mm | -0.1 % (-1.5) | -0.6 % (-2.2 to +0.4, -6.6) |
| reBot DM, 0.5 kg | 61.1 / 60.8 / 60.5 mm | -0.1 % (-4.2) | -0.9 % (-3.7 to +1.4, -9.7) |
| PAROL6, 0.3 kg, 0.5 m/s | 26.4 / 26.2 / 26.2 mm | 0.0 % (-0.8) | -0.6 % (-2.4 to +1.0, -5.6) |
| UR5e, 3 kg | 34.2 / 34.0 / 34.0 mm | -0.1 % (-2.9) | -0.2 % (-1.8 to +1.1, -4.6) |

Joint inertia and weight torque in PhysX agree with the equations' to 0.001 % (PAROL6 0.07 %), so the load limit does too. PhysX's joint speeds jitter by some 0.004 rad/s a step. Joint end stops are off in all three: with them on, an arm that brakes next to one hits it (seen in Isaac: up to 60 % shorter ways); the metrics leave that out. (The 90 % values are over single directions of few poses, not the page's worst direction of 6,000.)
The price needs the motors' ids in the actuator file (`motors:`, `actuator_library.yaml`, which now holds the prices).

**Charts.** The same charts as in the talk's slides 13 to 16, drawn with Plotly (from the Python package `plotly`; no copy in this repository): maps of the load; of the stop with an empty hand, half the workpiece and the workpiece; of the highest speed, empty and with the workpiece; the stop distance over the speed; and a push that grows from zero. Colours: by default orange where the arm misses the job and green to blue where it meets it (load against the workpiece, stop against the distance, highest speed against the tool speed), with the other limits put where each colour gets about the same share of the squares; or yellow to violet by value; or the slides' red with the slides' limits. Above each table stands the result in a sentence. *To get the slides' numbers, choose `rebot_reference` and tick "full peak torque"*: with the driver's 85 % the arm is weaker.

| Studio (6,000 poses) / slide | empty hand | 1 kg | 2 kg |
|---|---|---|---|
| stop from 1 m/s, typical | 28.7 / 28 mm | 42.0 / 42 mm | 55.4 / 55 mm |
| stop from 1 m/s, 90 % | 42.4 / 42 mm | 62.5 / 62 mm | 99.6 / 97 mm |
| highest speed within 50 mm, typical | 1.48 / 1.5 m/s | 1.13 / 1.1 m/s | 0.93 / 0.9 m/s |
| highest speed within 50 mm, 90 % | 1.11 / 1.1 m/s | 0.86 / 0.9 m/s | 0.68 / 0.7 m/s |

Load 2.47 kg (slide: 2.5), smallest push 1.6 to 6.2 N (slide: 1.5 to 6).

**Smallest push over the poses.** Maps like those of the load (`codesign.push_maps`; squares of a 20th of the reach, never finer than 30 mm). A joint feels a push once its torque passes the joint's friction, at `friction / lever arm`. The page shows one map at a time, for the direction picked. *Easiest*, *hardest direction*: the first joint counts, in the best and in the worst of 100 directions. *To turn joint n*: the push this joint alone needs, along its own best direction; "never felt" where its lever arm to the tool is under 5 mm (the last joint of most arms: its axis passes the tool). Typical over the poses of the reBot RS: joint 1 2.3 N, joint 2 1.6, joint 3 2.0, joint 4 2.0, joint 5 2.5; joint 1 needs over 8 N in a tenth of the poses, those near its axis. A design whose drives state no friction gets 5 % of the rated torque, the talk's estimate, and the page says so.

**Try it on the robot.** Below the map of the smallest push, and of the load, the arm of one pose is drawn with the force on its tool: a typical pose, or that of the square clicked. "Move the robot here" sends the simulated robot of the open project there. "Push until it moves" lets the force grow from zero; the slider and the two buttons hold a force of your choice, for example 10 % under and 10 % over the smallest one (`worldstudio/pushlive.py`, and the runner's task `disturb` with `rate`; MuJoCo only). *Push*: the drives are off and the weight is carried, so only the joints' friction holds the arm. It is the friction the maps count with, also where that is the estimate. *Load*: the drives hold the pose and know the load, as a controller does that was told of its tool; past the limit a motor gives its peak torque and the arm sinks. Seen on the reBot with a balancer, 5 poses in up to 5 directions: the arm stood still at 0.9 times the calculated force in every case, and the calculated joint gave way at 2 to 8 % more than calculated, because the force goes on growing while the joint gets going. Drives that shake at rest are refused with a message (the reference reBot after a move: joint 6, whose damping gain is too high for its small inertia).

**Static and dynamic friction.** `friction` in the actuator file is the dynamic friction, what drags on a joint that turns; `friction_static` (N m at the joint, at least the dynamic one; none: the same) is what first turns it from rest. A stated static friction is the torque the smallest push must overcome, taken as it is; without one the maps use the dynamic friction with the motor's own drag through the gearing, as before.

**Push from zero.** At a typical pose (the middle one of 300 by its smallest push) a hand pushes the tool outward, harder and harder; a click on a square of the push maps takes a pose of that square, pushed in the map's direction. Each joint has a line: its motor gets `lever arm x push - friction`, never less than 0. The chart shows that torque, or divided by the lever arm: the force this joint alone would report. Checked against the simulated arm (reBot RS, 60 poses, two directions each, 361 joint limits within the push): 358 within 3 %; the others are joints with lever arms under 50 mm, which the giving of the other joints changes.

**Tool poses, samples, grid.** The poses can be limited to a range of distance from the base axis, height, and tilt of the tool (0: it points straight down, along the last joint's axis; 90: level). Results of different ranges are not compared. The number of poses (1500 to 24000) and the size of a map's square (automatic: a 30th of the reach for the load, a 15th for the stop and the speed) take effect at the next run, the colours at once. **Squares without a pose** get poses of their own (`design_tests.fill_poses`: up to 300,000 random poses are tried until each square holds 4, or 2 when it is smaller than 20 mm). Only the maps use them; the values, their +- and the curves rest on the chosen samples as before. A square with fewer than 8 poses also counts those of the squares around it, so a map with small squares is a little smoothed. The highest-speed maps are never finer than 30 mm, because each of their poses takes 14 stops. With squares of 10 mm: 12,000 instead of 6,000 poses, 3 to 5 s more (reBot).

**All poses at once.** With an NVIDIA graphics card and MuJoCo Warp of MuJoCo's own version (`mujoco-warp`), the simulations run side by side on the card (`robotnode/codesign_gpu.py`): every pose with 16 loads, pushes or speeds at a time, up to 2000 poses. Seen on a laptop RTX 5060: the load at 1000 poses 23 s (134,000 simulated arms, two other tests running at the same time); the processor needs about 0.4 s of one core a pose. About 5 s of each run are the start; the very first run compiles for longer. The results are the processor's: over 24 poses of each test on two arms, load, press force, stop, highest speed, hit and smallest push differ by 0.5 % at most, which is about the search's own step. Without a card the processor simulates, 200 poses at most, and the page says why. `ROBOTNODE_GPU=0` switches the card off.

**Equations against simulation.** "▶ simulation" puts the same question to a simulated arm (MuJoCo, `robotnode/codesign_sim.py`, benches `sim_load`, `sim_stop`, `sim_speed`, `sim_touch`) and compares it with the equations at the same poses of the work zone. "Agree" means: the value 90 % of the poses reach (touch: the middle one) is within 5 % (stops and highest speed: 10 %), and so are 9 of 10 poses. The simulated arm has what the equations leave out: inertia and weight that change as it moves, Coriolis and centrifugal forces. Both use the same URDF and drives and leave out friction while lifting and stopping, self-collisions, speed limits and bending, so their agreement is no proof for a real arm.

| Seen with 24 poses | Load | Press force | Stop with the load | Highest speed | First peak of a hit |
|---|---|---|---|---|---|
| typical difference of a pose, four arms (reBot with a balancer, reference reBot, PAROL6, UR5e) | 0.6 to 1.3 % | 0.2 % | 0.6 to 1.4 % | 0.1 to 0.6 % | under 0.1 % |

They differ where a stop is long: the reference reBot from 1 m/s with 2 kg, 220 mm by the equations, 188 mm simulated, because the equations keep the inertia and weight of the stop pose. A single load near a singular pose can differ more (one of 20 poses: 14 %): the simulated arm gets through a torque shortfall of 80 ms, the equations do not allow it. After a simulation the arm plays in the 3D view, see-through blue, with the force on its tool as an arrow, slowed down and again and again until Stop; a click on a dot of the plot shows that pose. (Until 2026-12-24 some replays ended after some hundredths of a second: the test's servo took its stiffness from the load of the test before. The results were hardly touched by it.)
