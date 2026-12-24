# Simulation-based co-design: related research, and what this project adds

Date: 2026-12-22. Adds the co-design papers to `research-proposal.md`, section 2, and checks its contribution list against them and against what is built.

**How far to trust this.** Seven web searches for this topic. "Not found" means these searches did not show it. How much of each paper was read is in the last column.

## 1. Short answer

- **Not new:** optimizing the robot's body and controller together in simulation, a two-layer loop, robustness to wrong inputs, choosing catalogue motors, and correcting a simulator from
  real tests. Each has a published example, several with real robots.
- **Possibly new, and partly shown here:** testing the *design numbers* of a simulator (payload, stopping time) against published robot data, and showing *which part of the model*
  makes them right or wrong.
- **Not shown:** that identification leads to a *better design decision*, or that our chosen design is better when built. Until then the project is a verification workflow with
  promising evidence, not a proven co-design method.

## 2. The closest work

| Work | What it does | Real hardware | What it leaves open for us | Read |
|---|---|---|---|---|
| Fadini et al., RA-L 2022 | Two layers: genetic search for hardware, optimal control inside; simulations with disturbances; actuator model with friction and bandwidth. One case is a manipulator | None found in what we read | Disturbances are assumed, not measured | Abstract and poster |
| RoboBuilder (Nehme et al. 2026), arXiv 2611.23855 | AI agents design, build, test, then **correct the simulator** and redesign | 135 robots. Public part data: 0 of 15 passing designs worked. With the learned simulator 66 % of passing designs worked; one repair round (levels 1 and 2): 73 → 93 % | Small mobile robots, pass or fail on a course. No arm, no payload or stopping numbers | Main parts |
| Dogger (Boekel et al. 2026), arXiv 2611.02462 | Leg geometry and springs, one learned controller for all designs | Yes: energy per distance −18.6 % real, −12.6 % predicted | Legs. Its simulator is randomized, not identified per motor | Main parts |
| Task-oriented geared actuators 2026, arXiv 2609.22795 | Motor and gearbox designed for a jump task | Yes: built. Measured torque constant 6.8 % lower and no-load speed 12.1 % lower than the model | The measured values are not fed back into a new design; one leg | Main parts |
| L2D (Fay et al. 2026), arXiv 2612.06259 | A language model proposes changes, physics decides how much; arms, hands, legs | Two added printed parts. **Link, joint and motor changes: simulation only** (own statement) | Says itself that wear, backlash and heat are invisible to the loop | Main parts |
| Heavy-duty arm co-design 2026, arXiv 2610.36996 | Link geometry, joint mechanism, catalogue motor and gearbox, with motor mass fed back | None (own statement) | No stopping, no push by hand, no uncertainty (named as a limitation) | Main parts |
| Fixed-wing drone co-design 2026, arXiv 2603.11130 | Design and trajectory robust to 5 to 10 % wrong parameters and wind | None | Size of the error is assumed | Parts |
| PACT (Kumar et al. 2026), arXiv 2611.05302 | Robot finger: tendon routing chosen together with the drive limits | Yes: prototype up to 24.5 % from the prediction, **mainly because of transmission losses that were not modelled** | A direct argument for measuring friction before designing. One finger, no motor search | Earlier round |
| **Gingras et al. 2025**, Front. Robot. AI 12:1581651 | Gear ratio optimized for the lowest reflected mass; wrist motors moved to the elbow | Yes: collision model checked on a UR5 and another arm (R² 0.97, 0.94) | One goal only (felt mass). Payload fixed, reach varied by hand; no stopping. **Back-drivability is "beyond the scope"** (own statement) | First third in full, the rest as a summary by a reader |
| AthenaZero 2026, arXiv 2609.19194 | Motors moved toward the body by hand design | Yes: felt mass measured by a pendulum | No automatic search | Earlier round |
| Human-Level Actuation 2025, arXiv 2511.06796 | A proposed standard score for actuators | Protocol and a worked example | Scores actuators, not whether a *simulator* predicts them | Abstract, intro |

**The strongest competitor is RoboBuilder.** "Learn the simulator from measurements, then design with it" is its idea, shown on real robots. We must not claim that idea. The difference left to
us is narrower: manipulator arms, continuous design numbers instead of pass or fail, and named physical parts (friction, inertia, torque limits) that can be measured once per motor and reused.

## 3. Our claims, checked

| Possible claim | Verdict | Evidence we have | What is missing |
|---|---|---|---|
| A two-layer co-design loop | **Not new** | Fadini 2022 and others | |
| Automatic search over motor, motor place, link length and wall | **Combination may be new, the method is not** (NSGA-II) | 3,840 designs; payload +17 %, stopping path −21 %, same reach | A built arm. The nearest arm paper has no stopping or hand-push limits |
| Robust to wrong inputs | **Not new** | Shorter stop in 200 of 200 draws, higher payload in 146 of 200 | Our error ranges (±25 %) are assumed too, the same weakness as in the others |
| Test the simulator's design numbers on published robots | **Best candidate, partly shown** | UR5e stopping times, pass limit fixed before round 1: 5 → 8 → 11 of 15. Datasheet values only: payload 3 of 8, tip mass 3 of 5, back-drive torque 0 of 1 | More robots; payload and back-drive are still poor. Rounds 2 and 3 were planned after seeing round 1, so they need a fresh robot |
| Hand push, safe stop and hand force as design tests with a physical contact force | **Good candidate, partly shown** | Hand push and stop are in the search; the hand-force rule meets 9 of 10 forces measured on a real Franka arm (others' data), typical error 8 %, but only 76 of 151 on a UR10e until contact and motors are identified from two hits (then 146 of 149). The single metrics are not new, the chain is: see `design-metrics.md` | The hand force is not yet a limit in the search; hand push misses the one measured value; Gingras et al. 2025 optimize one of these metrics |
| Tell which model part matters for which design number | **Good candidate, partly shown** | Holding-joint limit +3 stops, published friction and inertia +3 | One robot, one number; 4 of 5 shoulder stops still wrong |
| Identification improves the *design* | **Not shown** | It improves a prediction | Whether the chosen design changes, and changes for the better |
| Certified risk, calibrated safety factor, measurement planning (C1 to C3 in the proposal) | **Plan only** | The mathematics is written | No code for them was found in the repository |
| One benchmark in the web tool for both simulators | **Useful tool, not a research result** | Works; agreement checks between MuJoCo, Isaac and equations | |

## 4. Suggested contribution statement

> We ask how accurate an actuator model must be before a simulator can be trusted to choose a robot arm's design. We test predicted design numbers against published robot data, separate the
> effect of each model part, and use the tested simulator to search motors, motor placement and link size.

This is true today except for "how accurate must it be", which needs the first experiment below.

## 5. What would turn it into a contribution (cheapest first)

1. **Does better actuator data change the decision?** Run the same search twice, with datasheet values and with identified-type friction and inertia. Compare the chosen motors and lengths, then score
   both choices in the better model. Simulation only. *If the choice does not change, identification does not matter for this design problem, and that is an honest and useful result.*
2. **A fresh robot, rules fixed first.** Another arm with published stopping data and published friction, no change to the model after seeing it.
3. **Replace the assumed ±25 % by measured spread.** Bench-test a few motors of the types in the catalogue.
4. **One real change on an arm.** Move one motor or change one link, predict payload and stopping path before, measure after. The two automatic arm searches
   above (L2D for links and motors, heavy-duty arms) did not do this, so it is the most valuable step.

## 6. Risks

- RoboBuilder or L2D may move to arms soon. The careful per-part study and the measured arm are what they lack today.
- One-robot evidence (UR5e, 15 values read by eye from graphs) is thin.
- A search always finds the simulator's mistakes: without limits ours made the arm 34 % heavier. The final design needs a higher-detail check.

## Sources

- Fadini, Flayols, Del Prete, Souères, *Simulation Aided Co-Design for Robust Robot Optimization*, RA-L 2022, doi 10.1109/LRA.2022.3200142; [poster](https://www.ieee-ras.org/images/Technical_Committee_Images/model-based-optimization/2022_posters/Gabriele.pdf)
- [RoboBuilder](https://arxiv.org/abs/2611.23855), [Dogger](https://arxiv.org/abs/2611.02462), [geared actuators](https://arxiv.org/abs/2609.22795), [L2D](https://arxiv.org/abs/2612.06259),
  [heavy-duty arms](https://arxiv.org/abs/2610.36996), [fixed-wing](https://arxiv.org/abs/2603.11130), [AthenaZero](https://arxiv.org/abs/2609.19194), [Human-Level Actuation](https://arxiv.org/abs/2511.06796)
- Our numbers: `docs/design-validation/report.md`

## 7. Are the metrics really not studied? (checked 2026-12-22, second round)

Seven more searches, two of them only on stopping distance in design. Words: *goal / limit* = inside an automatic search; *fixed* = given; *measured* = tested; – = not found in what was read.

| Work | Robot | Search | Payload, reach | Push by hand | Active stop (distance) | Passive stop (hit) | Real test | Read |
|---|---|---|---|---|---|---|---|---|
| Berkeley Blue 2019 | QDD arm | no | fixed (2 kg) | measured (0.89 N m per joint) | – | – | built | word search of the full text |
| AthenaZero 2026 | QDD arm | no | fixed | felt mass | – | measured: 124 N, Franka 208 N, 1 kg pendulum | built | impact part in full |
| [Bhatia, Mason, Johnson 2022](https://arxiv.org/abs/2212.03469) | direct-drive and QDD actuators, hands | no | – | – | – | measured: the impulse of a hit from structure, sensing **and control** | yes | main parts |
| [Zhou and Bai 2015](https://doi.org/10.1115/1.4028292) | 5-joint light arm | yes (Complex method): motors, gearboxes, dimensions | fixed (5 kg, reach 1 m) | – | – | – | built | main parts |
| [Mohammad, Seel, Schappler 2024](https://arxiv.org/abs/2408.15831) | parallel robots | yes (particle swarm, Pareto) | fixed (2 kg, given space) | goal: smallest force found from motor current | – | goal: felt mass, clamping distance | no | main parts |
| Gingras et al. 2025 | UR5e-like cobot | yes: gear ratios | fixed | – (own statement: beyond the scope) | – | goal: felt mass; force model checked | hit tests | a third in full, rest summarized |
| [Nouhi et al.](https://ieeexplore.ieee.org/document/11346934/) (IEEE; January 2026 by a listing) | flexible cobot link | yes: link section **and controller gains** | fixed load | – | – | limit: ISO thresholds | yes | search summary of the abstract only |
| Bahari et al. 2026 | heavy-duty arm | yes (NSGA-II) | fixed, screened 20 to 140 kg | – | – | – | no | main parts |
| **This work** | QDD arm | yes (NSGA-II) | goal | limit | goal | checked after the search | not yet | |

Also seen, by title or abstract only: Lee, Kim, Song 2013 (collision model from design parameters, felt mass and manipulability); Zinn, Shin, Khatib and others on human-friendly actuation (payload and safety);
Stein et al. 2023 (arXiv 2310.03132, motors and motions); Sim4RAD 2026 (arXiv 2610.17534, sizing, no stop); a DLR study of worst-case braking of motion simulators (no design).

**Corrections to what we said before**
- "Easy to push: yes" for Gingras et al. was wrong. "Stop: no" for AthenaZero was wrong for the hit force. "Payload, reach: yes" was too generous for all: it is a given value, not a goal.
- The passive stop, and that the controller changes it, is **not** ours. Tuning hardware and gains together for safety is not new either (Nouhi et al.).

**What is left to say**
- We found no design search with the stopping distance as a goal or limit, and none that joins it with payload, reach and push for a QDD arm. A new combination, not a new metric. "Not found" is not "does not exist": paid papers were seen by abstract only.
- To read before a paper is written: Nouhi et al., Lee et al. 2013, Fadini 2022 (full text not open to us), the Stanford hybrid-actuation design papers.

**Continued (2026-12-23)** in `research/arm-codesign/`: a standalone research document with the four extensions (motor place, link thickness, seven joints, balancing spring).
