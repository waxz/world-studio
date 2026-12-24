# Automatic design of robot arms: benchmark, search and extensions

Research document, version 2 (2026-12-23). The academic report built on it, with two reviews: [../report](../report/report.pdf). This folder stands alone: text, pictures and the list of papers are all here.

## The question

Can a computer find a better robot arm before we build it, and can we trust its answer?

We let an algorithm change the body of an arm, measure every candidate with the same benchmark in simulation, and keep the good ones. The baseline is the reBot B601-RS, an open 6-joint arm with
quasi-direct-drive (QDD) motors: strong motors with a small gear, so they can feel an outside force.

## Short answer so far

1. **The benchmark works in simulation.** Load, stop distance and touch agree between equations, MuJoCo and Isaac Sim (typically within 1 %, [part 1](1-problem-and-metrics.md)).
2. **With motors and link lengths only, the reBot is already good for its price.** At the same price and the *same reach*: no clear load gain (+1 %), −6 % stop distance. (The +5 % load reported before came mostly from a shorter arm, run `20261223-131612_report-equal-reach`.) For 50 % more money: +33 % and −25 % ([part 3](3-results.md)).
3. **The next step should change how the weight is carried, not the size of parts.** First estimates with the *same* motors:

![Estimated change of load and stop distance for each extension](media/extensions.png)

*Our own calculation, each change alone on the reBot RS. Thin lines: what the sampled poses leave open (two standard deviations). Nothing is designed in detail or built.*

| Extension | Our calculation | Main risk | Priority |
|---|---|---|---|
| [Elbow motor on the base side](4a-linkage.md), parallelogram | **on poses of the job: load +23 %, stop −14 %** (85 % torque, assumed losses; +13 % and −14 % at full torque). On random poses +53 % and −27 % (corrected, see 4a) | play in the pins, stiffness, space for the bar | **1** |
| [Balancing spring](4b-spring.md) at the shoulder | load +33 to +44 %, stop −23 to −26 %; holds its own weight for hours | friction in the spring's guide (limit: about 0.17 to 0.33 N m) | **2** |
| [7th joint](4c-seven-joints.md), humanoid arm | reaches 2 times more tool poses; load at the same tasks +6 % (small extra motor) or +35 % (strong one), if the elbow is chosen well | needs a strong extra motor; collisions not checked | **3** |
| Elbow motor on the upper arm at the shoulder, belt | load +12 %, stop −10 % | belt stretch and tooth jump | 4 |
| [Thinner links](4d-link-thickness.md), with FEA | 30 % lighter links: load +5 % | bending, manufacturing | 5 |

4. **The extensions act on each other.** The base-side motor and the spring do not add up in load, but together they lower the heat in the shoulder motor to 3 %. A humanoid arm with an upper-arm yaw joint cannot use the base-side parallelogram. So we expect **two families**: a strong 6-joint lifter and a 7-joint humanoid arm.

**Important (23 December 2026).** The table and the picture use *random* poses. On poses that come from the job (tool forward, 45° down, down) the gain of the base-side motor is about half as large or less (run `20261223-134224_report-job-tasks`). The other rows have not been calculated on job poses yet. Expect smaller gains there, too.

## Contents

| Part | What it answers |
|---|---|
| [1 Problem and metrics](1-problem-and-metrics.md) | What is a good arm? Equations, sampling, checks against simulators |
| [2 Auto research](2-auto-research.md) | How does the computer search? How do other papers do it? Rules against wrong conclusions |
| [3 Results so far](3-results.md) | Three arms from the first search, and what they teach |
| [4 Extensions: overview](4-extensions.md) | All changes in one table, and how they act on each other |
| [4a Linkage and belt](4a-linkage.md) | Where the elbow motor sits; four-bar equations, checked; force, play, dead points |
| [4b Spring](4b-spring.md) | Balancing one and two links; real springs; how strong; is it nonlinear; how much friction |
| [4c Seven joints](4c-seven-joints.md) | The free elbow, new metrics, 6 against 7 joints, two families |
| [4d Link thickness](4d-link-thickness.md) | Strength check, beam model, FEA |
| [5 Literature](5-literature.md) | Every paper: what it did, key numbers, how far it was read |
| [6 Plan](6-plan.md) | Hypotheses, experiments, what counts as failure, risks |

## Where do the numbers come from?

Each of these numbers can be traced to raw data, settings and code. How it works: [guidance for experiment records](../experiments/GUIDE.md).

| Numbers in | Run in `research/experiments/` |
|---|---|
| Part 4, table of all changes; chart above | `20261223-113248_arm-extensions` |
| Part 4a, model check and losses | `20261223-113228_elbow-linkage` |
| Part 4a, fair comparison of the stop | `20261223-125317_base-side-controller` |
| Part 4b, strength, heat and friction | `20261223-113140_shoulder-spring` |
| Part 4c, free elbow, 6 against 7 joints | `20261223-113016_seven-joints` |
| Part 1, Isaac Sim against MuJoCo | `20261224-014050_isaac-mujoco-equation` |
| Part 3 (the search, three arms), 4a tables of play and force, 4d | *not recorded yet: only results and scripts* |

## How sure is this?

- Everything about our arms is **calculated**. No new arm is designed in detail, built or tested.
- The extension numbers are **first estimates**: simple friction, assumed losses, no collision check. They tell us where to look, not what to expect from a real arm.
- Compared with published robots, the payload of our method was right (within 25 %) in only 3 of 8 cases. Comparisons between two arms in the same model are safer than single values.
- The 45 new papers were read by AI readers, partly in full and partly in sections ([part 5](5-literature.md) says which). The key numbers were then checked in the paper texts. Read the original before you cite a paper.
