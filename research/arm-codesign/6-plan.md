# 6 Plan

## 6.1 Hypotheses

Each one can turn out to be wrong, and we say before the test what would show it.

| | Hypothesis | Wrong if |
|---|---|---|
| H1 | With the same six motors, moving the elbow motor to the base side gives at least 15 % more load on the poses of the job, at 85 % torque, and the stop does not become longer. *(Changed: the first version, +25 % and −20 % on random poses, does not hold on job poses. Estimate now: +23 % and −14 %. See the [report](../report/report.pdf), section 4.1.)* | one of the two limits is missed in a closed-loop simulation with measured losses and collisions |
| H2 | One shoulder spring lets the reBot hold its own weight for hours in all work poses, and the arm feels a push at most 10 % worse. *This needs less than about 0.17 to 0.33 N m friction in the spring's guide (corrected, see 4b).* | the measured friction of a real guide is larger |
| H3 | Base-side motor and spring do not add up in load (less than 10 % more than the better one), but together they lower the heat of the shoulder motor by more than 90 % | more load, or less heat saved |
| H4 | For the reBot's size, link thickness changes load and stop by less than 5 %, when bending and 2.5 mm minimum wall are respected | the gain is larger |
| H5 | At equal reach and motor price, the best 7-joint arm reaches at least 1.5 times more tool poses than the best 6-joint arm, and carries at least the same at shared tasks. *First test without collisions: 2 times, and +6 or +35 % load with a small or a strong extra motor.* | one of the two is not true with a collision check |
| H6 | The best 6-joint lifter (base-side motor, spring) carries more for the same money than the best 7-joint arm: there are two families, not one best arm | one family wins in load, stop, reach **and** price |

All of these come *after* our first estimates, so a fair test needs the better model, and at the end another arm.

## 6.2 Experiments

| Step | What | Needs | Result |
|---|---|---|---|
| E1 | Motor places A and B in the model: coupling $G$, losses, stiffness, elbow range. *Done: equations, resting poses. Open: a full stop in MuJoCo with the closed linkage, play, collisions* | our code | H1 in simulation |
| E2 | Spring with friction and payload change in the model and the controller. *Done: law, two-link balance, size, friction limit. Open: controller and stop with friction* | our code | H2, H3; stop tests in MuJoCo and Isaac Sim |
| E3 | Search again: motors, lengths, places and springs together | E1, E2 | a new Pareto front; compare with part 3 |
| E4 | **Bench test:** one RS06 motor with a belt, a parallelogram, and a spring | motor, parts, force sensor | measured loss, stiffness, play and friction; replaces our assumptions |
| E5 | Beam model of the links, FEA of the finalists, load test of one link | our FEA code, one link | H4; error of the beam model |
| E6 | Seven joints: task sampling with the swivel angle. *Done: load and reach of one example. Open: stop, collisions, search over joint order and shoulder tilt* | our code | H5, H6 |
| E7 | Build the best change on one real arm, predict before, measure after | E3, E4 | the first real proof |

**Order:** E1 and E2 first (large effect, only software). E4 as early as possible, because every estimate depends on it. E6 can run in parallel. E5 last.

## 6.3 Time and cost of computing

One arm with all metrics (6,000 poses) takes about 9 seconds on one core. The search uses smaller pose sets. A beam model adds little time; one FEA of a link takes much longer, so only finalists get it. FEA needs much memory: one run has crashed our WSL before, so it runs alone and with a limit.

## 6.4 Risks

| Risk | What we do |
|---|---|
| The search uses a hole in the new physics (for example a spring without friction) | losses from the start; a second simulator; look at the winners by hand |
| Ideal parts give too nice numbers | bench test E4 before any claim |
| Many variables, slow search | add blocks one by one; brute force on small parts to check |
| Other groups are close: L2D, RoboBuilder, Kumar et al. | our narrow point: stop distance and feeling a push, for QDD arms with moved motors and springs |
| Unread papers already did it | read the list in 5.6 and search again before writing |

## 6.5 What we may claim today

- A benchmark for load, stop and touch that agrees between equations and two simulators.
- A search that shows how little motors and lengths alone can improve a good open arm at the same price.
- *First estimates* that carrying the weight differently (motor on the base side, or a spring) can matter more than stronger motors.

We may **not** claim: a better real arm, a proven payload, or that nobody has done this before.
