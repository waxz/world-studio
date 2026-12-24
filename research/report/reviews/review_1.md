# Review 1 of the research report (supervisor)

Report: *Automatic co-design of low-cost quasi-direct-drive robot arms for load, stopping distance and touch*, version 1, 23 December 2026.
Read: all sections and the 30 rendered pages, plus the evidence files named below.

## Verdict: MAJOR REVISION

The report is unusually open about its limits, and nearly all of its numbers are copied correctly. It cannot go to the committee yet, for five reasons:

1. It misses a 1993 paper that did a large part of what N1 and N2 call new.
2. It says that the motor place was never searched. The project's own files contain three searches that did it.
3. Its headline search result is reproduced by shortening one link.
4. Its stop metric is limited by the fixed gains to a large extent, and this is not stated.
5. Several tests cannot give the verdict they promise.

None of this kills the topic. The load gain of the base-side elbow motor is solid *in the model*. My own check suggests that most of the stop gain also survives equal joint stiffness.

**My own calculations.** Numbers marked **[R]** are mine: the project's code, one thread, under a minute per run, scripts not stored in the repository. They are review checks. Repeat them as recorded runs before you quote them.

## Strengths

- Status labels [S]/[E]/[P], a section "what is not new", a withdrawn claim (wall thickness), and two self-reported weaknesses. Keep all of this.
- The coupling model is right. I derived it again (table C). Limits and rotor inertia are applied at the motors in the code.
- The mechanism is explained correctly: what matters is where the reaction torque goes, not only where the mass is.
- Traceability: `// src:` comments and recorded raw data let me check almost every number.
- The main claim has a second failure condition (a hand design is equally good). That is the right question.

---

## Major points, in order of importance

### M1. Novelty: the closest prior work is missing
**Place:** 3.1.3, Table 6 (G1, G2), 5.2 (N1, N2), Figure 2, abstract, conclusion.

**Problem.** Park and Asada, "Concurrent design optimization of mechanical structure and control for high speed robots" (American Control Conference 1993, pp. 2673–2679; journal version J. Dyn. Syst. Meas. Control 116(3), 1994, 344–356), is not cited. According to its abstract it
- optimizes **arm link geometry, actuator locations and feedback gains** together,
- with the **settling time** of the controlled arm as the goal,
- and **builds and tests a prototype**.

Settling time after a fast motion is a close relative of your closed-loop stop. "Actuator location" is your motor place.

**Consequences.**
- "Closed-loop stopping behaviour as a goal of mechanical design" cannot be presented as a new kind of goal. What may be left of N1: distance instead of time, load in the hand, torque saturation, the 90 % value over a work space, catalogue motors.
- "Where should the torque act?" (4.1) is not a new question.
- What may be left of N2: the combination with a spring, a catalogue, and the *base-side reaction* (case B).

Other lines a committee member will name, none of them cited:
- *Safe brachistochrone*, Bicchi and Tonietti 2004: mechanism and control chosen together for minimum time under an injury limit.
- *Distributed macro-mini actuation*, Zinn, Khatib et al.: main actuator moved to the base, for safety.
- Vermeulen and Wisse 2010: intrinsically safe low-cost arm with spring balancing and very small motors.

Your protocol admits that other words for "stopping distance" may have been missed. "Settling time" is that word.

**Demand.** Obtain and read Park and Asada in full. Add these works to 3.1, Table 5 and Figure 2. Rewrite G1, G2, N1 and N2 as differences from them. Search again with: settling time, structure/control design, actuator location, intrinsically safe arm, macro-mini. Read Bowling and Khatib 2003, which you call "the closest root" but know only from the abstract; a search lists the PDF on the authors' own site.

### M2. The report misstates what has already been searched
**Place:** Table 3 ("one case each … did not search"), 2.2 ("Today only the first two groups are searched"), Figure 2 ("this work, today"), 4.6, 6.2 ("The first search").

**Evidence.**

| Earlier search | Arms | Variables beyond motors and lengths | Reported result |
|---|---:|---|---|
| `design_optimize.py`, validation report section 9 | 3,840 | motor place, walls | load +17 %, stop −21 %; "the elbow motor goes to the shoulder" |
| `design_task.py`, `design_task.json` | 17,280 | motor place, walls, price as a goal | same motors and price: 2.36 → 3.04 kg (+29 %), 25.9 → 19.6 mm |
| `design_six.py`, `design_six_checked.json` | 34,560 | elbow and wrist motor place, walls, six motors | design B: 3.13 kg at $1,142, elbow motor at the shoulder |

These used case A with an assumed belt, and a stop with a perfect brake in one pose. That is a good reason to distrust their stop values. It is not a reason to say that they do not exist. The search of 6.2 is about the fourth, not "the first".

**Why it matters.**
- It is a factual error about your own work, and it is easy to find.
- It changes H7. The earlier searches with case A and walls gave about +29 % load at the same price. So a large part of the 20 % threshold was already known to be reachable.
- It contradicts H4 and "thinner walls bring little": `docs/design-metrics.md` says the thin forearm gives "about a quarter of the extra load" of design B.
- It hides how many searches, metrics and selection rules were tried before the present ones.

**Demand.** Add a table of *all* searches (date, variables, goals, stop model, arms, result, why it was replaced). Correct Table 3 and Figure 2. Discuss H4 and H7 in this light.

### M3. "+5 % load, −6 % stop at the same price" is mostly a shorter arm
**Place:** abstract, 6.2, Table 9, conclusion Q2, E0.

**Problem.** Arm 1 has a level reach of 0.760 m, the baseline 0.786 m (−3.3 %). The reach limit is 0.75 m, so the search may sell reach for load. Table 9 shows the reach, but the text never says that it pays for the gain.

**Evidence [R]**, 12,000 poses, one set:

| Arm | Reach | Load | Stop d90 | Typical stop |
|---|---:|---:|---:|---:|
| Baseline | 0.786 m | 2.47 kg | 99.9 mm | 55.0 mm |
| Baseline, only the upper arm × 0.89 | 0.760 m | **2.61 kg** | 95.7 mm | 54.4 mm |
| Arm 1 of the search | 0.760 m | **2.58 kg** | 93.3 mm | 53.3 mm |

One standard deviation is about 0.025 kg and 1.1 to 1.3 mm. After 23,040 arms the search has no load advantage over shortening one link, and perhaps 2 mm in the stop. (The shortened arm misses the touch limit by about 2 %.) Your notes already contain this effect: upper arm 212 mm alone gave 2.46 against 2.36 kg.

**Demand.** Compare at equal reach, or make reach a goal. Add "baseline scaled to the same reach" as a control in E0 and Table 9. Rewrite the answer to Q2; the honest version may be "no gain at equal reach and price". That is a publishable negative result.

### M4. The stop metric is limited by the fixed gains, not only by the mechanics
**Place:** 7.2, N1, 5.2 last paragraph, 6.3, H1, H7, test (d).

**Problem.** `Kp` and `Kd` are the same for every arm. Then the distance has a part that no motor can remove. If the torque is unlimited, the stop is that of a linear spring-damper and depends on gains and inertia only.

**Evidence [R]**, 2 kg, 809 poses, only directions valid for both arms:

| Case | d90 | Typical |
|---|---:|---:|
| Baseline | 104.5 mm | 55.7 mm |
| Baseline, **unlimited torque** | 61.9 mm | 46.7 mm |
| Case B, equal joint stiffness, unlimited torque | 62.0 mm | 46.4 mm |

- In a typical pose about 47 of 56 mm come from gains and inertia. This is why the typical stop hardly moves in Tables 9 and 10.
- Case B in Table 10 (62.6 mm) already sits at this floor. Further mechanical improvement will hardly be visible, so the metric saturates where the extended search should work.
- Your notes say the same and the report does not: "Body only: −6 %. Control only: −26 %. Both: −40 %" (another pose, an earlier design). Tuning the controller gave more than any same-price body found by the search.

**The evidence given for N1 does not support it.** Sections 4.6 and 5.2 say that the best design fell to number 22 of 153 "when the real controller was used". In `design_new_stop.py` the old stop is *one pose, empty hand, perfect brake*. The new stop is *many poses, 2 kg, worst of six directions, controller*. Several things changed at once, so the rank change cannot be assigned to the controller. When only the brake model changed, `design-metrics.md` reports "the order of the four arms is the same as with the perfect brake", and a rank correlation of 0.93 for a tuned 1 ms controller. This contrary evidence is left out.

**Demand.**
- Report the floor beside every stop value.
- Repeat the ranking test with *only* the brake model changed, same poses and load. This is test (d) and it is cheap: do it now, not in month 8. If the order is the same, drop N1.
- Choose and defend a gain rule: a common stability margin for each arm, or gains scaled with inertia. "Same gains" favours light arms and hides what the motors can do.

### M5. The first self-reported weakness can be resolved now
**Place:** 6.3.1, E1, abstract, risk table.

You write "We do not know how large this part is" and plan three months. The simple version takes seconds.

**Evidence [R]**, same setting as M4, ideal parts:

| Case | d90 | Change | Typical |
|---|---:|---:|---:|
| Baseline | 104.5 mm | | 55.7 mm |
| B, same gains at the motors (as in the report) | 59.5 mm | −43 % | −21 % |
| **B, same joint stiffness and damping** | 69.6 mm | **−33 %** | **−13 %** |
| Baseline with B's joint stiffness and damping | 97.1 mm | −7 % | −5 % |

About three quarters of the gain remains, so it is mainly mechanical. When only directions valid for both arms count, the gain becomes larger (−43 % instead of −37 %), so your second weakness works *against* you. These are ideal parts, one sample, constant mass matrix. With 10 % loss the value will be lower, and it must be calculated against the −20 % of H1.

**Demand.** Do this as a recorded run and put it in section 6. Reserve E1 for what is really open: a full stop with the closed loop, collisions, bar mass, losses. Remove "can end the idea early" unless a result can still do so.

### M6. The baseline does not meet the job with its own driver limit
**Place:** last paragraph of 7.5; Tables 9 and 10; E7.

**Problem.** The drive configuration of this very arm limits the motors to 85 % of the peak. Then the baseline moves 1.60 kg, below the 2 kg job. This is one sentence at the end of the metrics section. It belongs in the problem definition, because it decides whether the baseline is an allowed design.

**Evidence [R]**, 3,000 poses:

| Torque limit | Baseline load / d90 | Case B load / d90 |
|---|---:|---:|
| 100 % | 2.31 kg / 97 mm | 3.79 kg / 64 mm |
| 85 % | 1.54 kg / 156 mm | 3.11 kg / 88 mm |

Relative gains depend strongly on this assumption: the load gain goes from about +60 % to about +100 % in this sample. All percentages are therefore conditional on it.

Also, the maker states a *maximum* load of 5 kg beside the rated 2.5 kg (same shop page). Your P is a short-time value at peak torque, so 5 kg may be the fairer comparison. The report omits it.

**Demand.** State both torque limits in every main table, or choose the real one. Add the 5 kg. Say how E7 can be done at full peak torque on the real drive, or predict E7 at 85 %.

### M7. The touch metric is weak exactly where N3 and H2 need it
**Place:** eq. (11), 6.5, Table 4 (0.5 N m), H2, H7, N3.

1. **Equation (11) is wrong for case B.** With coupled motors the push must be mapped to the motors: $F_s=\min_i \tau_{f,i}/|(G^{-\top}J^\top e)_i|$. The code does this; the report does not.
2. **The metric cannot see a blind joint.** It takes the *minimum* over joints. Your own data show it: spring friction of 1, 2 and 3 N m all give the same 6.99 N (`feel.csv`). So the felt push can never rise by more than 13 %, however bad the spring is. Your notes say that "the arm can become blind" in some directions. The report leaves this out. A limit of 10 % on a quantity with a ceiling of 13 % is hardly a test.
3. **The 0.5 N m limit rests on an assumed motor friction.** The motor friction is an estimate (0.55 and 0.25 N m). Your notes cite measurements by others of 0.16 and 0.10 N m on the same motor types, and call the felt push possibly "two to three times lower". The report does not mention this. **[R]** With the measured values the hard direction goes from 3.28 to 3.81 N at 0.5 N m of spring friction: **+16 %**, not +7 %. Already 0.25 N m gives +13 %. **H2 would fail at the friction limit that you chose.**
4. $\tau_f$ is not defined precisely. The code uses the torque to back-drive the joint (0.81 N m for the RS06: gear efficiency and motor drag included), not "5 % of the rated torque".

**Demand.** Correct the equation. Use a metric that sees the loss: per joint, a high percentile over directions, or the error of an estimated contact force. Give results for both friction values. Derive the spring limit relative to the motor friction. Measure the friction of one RS06 and one RS00 first; it is cheap.

### M8. Several tests cannot give the verdict they promise
**Place:** 7.1, 8.1, 8.2, Table 13.

- **Pose bootstrap as evidence.** The poses are evenly spread computed points, not a sample from a population of robots. The interval describes numerical integration error and shrinks as 1/√N. With 6,000 poses nearly every difference becomes "supported". The rule "do not add poses until it fits" shows that you see the problem. The real uncertainty is in the parameters and the model. *Demand:* fix N by a convergence criterion, call the interval "sampling error", and base verdicts on the parameter draws.
- **H7, second condition.** "Hand design equally good (difference inside the interval)" is almost impossible to meet, for the same reason. The hand design is also weak: case B is limited by the wrist motor. **[R]** Changing only motor 4 to the RS06 raises its load from 3.79 to 4.65 kg (+23 %, at higher price). *Demand:* a margin fixed now (for example 10 %), and a strong hand design (B plus the obvious wrist change, at equal price).
- **H7, "the best arm".** A Pareto front has no best arm. The selection rule is missing, and your own Table 9 shows that a rule added later changed the choice. *Demand:* write the rule now, or compare fronts at fixed price and reach.
- **Thresholds sit below known results.** H1: 25 % and 20 % after seeing 53 % and 33 %. H3: under 10 % after seeing 0.5 %. H5: 1.5 after seeing 2.0. You admit that they are post hoc, but "experiments that can refute our claims" is then too strong. *Demand:* for each hypothesis, state what result would surprise you and why the added physics could produce it.
- **H1 to H6 without correction.** Acceptable if they are called exploratory. "Supported" is then the wrong word.
- **E4 with two assemblies.** A 95 % interval over two assemblies uses t = 12.7 (one degree of freedom). It will contain almost any threshold, so the result will be "undecided". *Demand:* at least four or five assemblies, or a descriptive result without a verdict.
- **E7 cannot measure P or d90.** These are percentiles over hundreds or thousands of poses. Twelve poses are not enough, and "largest load moved" fits badly with "2 loads". There is no power estimate. *Demand:* predict each of the 12 poses, choose them to spread the *predicted change*, include poses where the stop should get **longer** (17 % of poses in your data), and estimate the repeat scatter first.
- **E7, "half of the predicted size"** means that a model wrong by a factor of two passes.
- **E0 success** ("+5 % and −6 % inside the new intervals") tests repeatability of a hand-picked arm and conflicts with M3.

### M9. The validation table is kinder than the evidence
**Place:** Table 8, abstract, conclusion Q1.

- **Payload "3 of 8":** one of the three is Forte, compared "against the authors' own theory" (0.96 kg). The *measured* value is 0.63 kg. Your 1.18 kg is then 87 % too high. Another is the reBot DM, sister of the arm on which the rule was set. Against published ratings or measurements it is 2 of 8.
- **Felt mass "3 of 5":** the three hits agree with other authors' *models*. The only *measured* value was missed (+32 %).
- **Stopping time "11 of 15":** the holding-joint rule was added *after* the first comparison and alone gives 8 of 15. Published friction adds only three. "Better inputs help" is half of the story. Joint 1, the shoulder and the critical joint of your arm, is right in only 1 of 5.
- **"The central assumption is that changes are predicted better"** has no evidence at all. Say so in the abstract, because every percentage depends on it.

**Demand.** Split Table 8 into measured, rated, and other authors' model. Mark post-hoc rules. Show the shoulder joint separately.

---

## Medium and minor points

**m1. Background, relevance of the stop (medium; 1.2, 7.2).** You never show how much 30 mm matters. In speed and separation monitoring the person also walks, usually taken as 1.6 m/s, during reaction and stopping time. For 0.1 s reaction and about 0.2 s stopping, that alone is about 0.5 m, plus 0.1 m of robot travel before braking. Your −33 mm is then a few per cent. The shorter stopping *time* may be worth more. Add this calculation, and consider stopping time as a metric. Also say that a position hold without a safety-rated drive is not the stop that the standard means; this appears only in 7.2.

**m2. Touch in the title is only a limit (medium).** Eq. (2) has load, stop and price as goals; touch is a constraint. Change the title or the formulation.

**m3. "Ideal parts without losses" (minor; Figure 7, Table 10).** Not true for cases A and B. The code already applies 5 % torque loss, 0.1 N m friction and 0.05 kg to the moved motor. The "10 % loss" case comes on top of this.

**m4. Contradiction on touch for arm 1 (minor; 6.2, conclusion Q2).** "Feels a push worse in all draws (+6 %)". The nominal values in `new_arm.json` for the hard direction are 6.11 N against 6.37 N, so 4 % *better*; my values are equal within 1 %. The two calculations use different pose numbers. State the direction and explain the sign, or remove "it costs some touch".

**m5. Equations (minor).**
- Eq. (5): the sign in $G_B$ holds only if both joint axes point the same way. On the reBot they are opposite and the code uses −1. State the convention.
- Eq. (8): written without $G$. The remark in brackets is not enough, since case B is the main result.
- Eq. (7): $a+g$ is right only if the $g$ vector points up. Say so.
- Eq. (8): the controller knows the load exactly. An unknown load is the normal case and would lengthen the stop. Your notes show 38 → 73 mm without the gravity term. State this in 7.5 and test a wrong load in E1.

**m6. Safety of the base-side linkage and spring (medium; 9.3, 9.4).** Missing: what happens when a bar or belt breaks, when power fails (QDD arms fall, no brakes are mentioned), and pinch points of an open parallelogram beside a person. The last one is ironic in a report about safety; Mohammad et al. use clamping as a design goal.

**m7. Shop price (minor; Table 1).** $1,712.80 is correct but is the *assembled kit with gripper* ($1,619.10) plus power supply and clamp. The report says "arm kit". The other rows are parts costs. The model's level reach (0.786 m) differs from the maker's reach (0.7547 m); explain.

**m8. ISO 10218 (minor; 1.2).** The cited comparison says that the new stopping-data annex applies *only* to robots without the functions that limit stopping time or distance. This qualification is missing.

**m9. G4 and N4 (minor).** Correcting a simulator from tests and searching again is what RoboBuilder did. N4 is good practice, not a novelty. G4 is a missing measurement, not a research gap by itself.

**m10. Feasibility of the plan (medium; 9.2).** Twelve months for one student with eight work packages, two of them with hardware, is too much. H5/H6 (seven joints) and H4 (walls) do not serve the main claim. E3 also needs five removal studies with 10 starts each, and their computing time is not estimated. Cut E5 and E6 to an outlook, or show why they are needed. No budget is given for E4.

**m11. Readability.**
- 30 pages with 19 tables. Table 5 (7.6 pt), Table 7 and Table 13 are hard to read. Move Table 5 to the appendix and keep Figure 2. Merge Tables 6 and 7.
- "What we did not find" appears in the abstract, 3.3, 5.2 and 10. Once is enough.
- Metrics (section 7) come after the results (section 6) that use them. A reader meets $d_{90}$, $P$, "outer zone" and "felt push" before their definition. Put section 7 before section 6.
- Undefined or late terms for an outside reader: hypervolume, brute force, Mann-Whitney, mixed model, swivel angle, CMA-ES.
- Figure 1 has no colour legend, only words in the caption. Figure 6 spends two of four panels on empty rounds. In Figure 8, right panel, "fitted to the arm" is printed over the curve. Pages 10, 22 and 23 are half empty.
- `refs.bib` has three entries that are never cited (dinev2021, lee2024, akande2026).

**m12. Structure asked for.** All requested parts are present. "Breakthrough" is claimed as a change of question (4.1), which M1 weakens. State it as: *quantify how much of an arm's load, stop and heat is decided by where the elbow reaction goes, and test it on hardware.* That is narrower, defensible, and already half supported.

---

## What I expect in version 2 (in this order)

1. Park and Asada and the other missing works; novelty rewritten (M1).
2. Complete history of the searches (M2).
3. Equal-reach control and new answer to Q2 (M3).
4. Recorded runs: equal joint stiffness, gain floor, ranking with only the brake model changed, 85 % torque (M4 to M6).
5. Corrected touch metric with both friction values (M7).
6. Repaired tests and selection rule (M8); split validation table (M9).
7. A shorter plan centred on E1, E4 and E7 (m10).

---

## Check tables

### A. Numbers against the files

| # | Report | Source checked | Result |
|---:|---|---|---|
| 1 | 1,030 stops, 5 cases | `isaac-mujoco-equation/raw/stops.csv` | correct (40 poses per case) |
| 2 | simulators differ by at most 4.2 % | same | correct (4.16) |
| 3 | equation at most 9.8 %, 95 % within 3.8 % | same | correct (9.75; 3.77) |
| 4 | medians 0.03–0.12 % and 0.2–0.9 % | same | correct |
| 5 | baseline 2.46 kg, 100.1 mm | `arm-extensions/raw` | correct |
| 6 | case B 3.76 kg, 62.6 mm, −37 % on shared poses | same | correct (3.760; 62.55; −37.5 %) |
| 7 | case A 2.75 kg, 90.3 mm | same | correct |
| 8 | typical stop −18 %, longer in 17 % of poses | same | correct (−18.2; 16.6 %) |
| 9 | 405 and 246 of 2,846 poses without a value | same | correct |
| 10 | spring 3.55 / 3.27 kg, 73.7 / 77.0 mm | same | correct |
| 11 | walls 2.59 kg, 95.6 mm; 7th joint 2.37 kg, 104.2 mm | same | correct |
| 12 | with losses +53 %, 67 mm, −33 % | `elbow-linkage/metrics.csv` | correct (+52.5; 67.3; −32.8) |
| 13 | RMS torque 17.7 / 7.1 / 2.9 N m; 3 % heat | `shoulder-spring/metrics.csv` | correct (2.7 %) |
| 14 | felt push 6.2 / 6.7 / 7.0 N | `feel.csv` | correct, but constant from 1 to 3 N m, not stated (M7) |
| 15 | linkage error 0.09 N m; 0.3–0.5 % | `elbow-linkage/metrics.csv`, notes 4a | correct |
| 16 | reach 14 % and 28 %; 3.3 / 3.5 / 4.4 kg; 2.7 to 5.8 kg | `seven-joints/metrics.csv` | correct |
| 17 | 23,040 arms, 273 measured, 214 allowed | `design_direct.json` | correct |
| 18 | Table 9, arm 1 and baseline | `new_arm.json` | correct |
| 19 | 96 / 99 % and 94 / 99.7 % of draws | `new_arm.json` | correct |
| 20 | arm 1 feels worse, +6 % | `new_arm.json` | in the file (+6.2 %), but the nominal value has the opposite sign (m4) |
| 21 | peak ±10 %: 2.1–3.1 kg, 130–79 mm | `motor_uncertainty.json` | correct |
| 22 | number 22 of 153 | `design-metrics.md`, `design_new_stop.py` | number correct, **explanation wrong** (M4) |
| 23 | 3 of 8; 3 of 5; 5 → 11 of 15; 0.50 / 0.33 N m | `report.md` | counts correct, **kinds of evidence mixed** (M9) |
| 24 | 15.3 N m own weight; 11 and 36 N m | `design-metrics.md` | correct |
| 25 | 1.60 kg at 85 % | `design-metrics.md` | correct; mine 1.54 ± 0.10 |
| 26 | motor place "one case each", not searched | `design_optimize.py`, `design_task.json`, `design_six.py` | **wrong** (M2) |
| 27 | "ideal parts without losses" | `design_optimize.drives()` | **wrong for A and B** (m3) |

### B. Citations

| # | Claim | Checked in | Result |
|---:|---|---|---|
| 1 | IFR: 603,307; 5,079,078; 655,000; 806,000 | IFR PDF | correct |
| 2 | cobots 66,000, 11 %, +7 % | IFR page | correct |
| 3 | EU 34.5 and 59.7 | Eurostat page | correct |
| 4 | Seeed price, 2.5 kg, 754.7 mm, 6.7 kg | shop page | correct; kit type and 5 kg maximum missing (m7, M6) |
| 5 | DROID 76,000, 350 h, 50 people, 12 months | abstract | correct; "one type of arm" is not in the abstract |
| 6 | ISO 10218: limits, 33/66/100 % | full text of the comparison | correct, qualification missing (m8) |
| 7 | MEVION 7.6 kg, OpenArm 4.5 kg, prices | paper text | correct |
| 8 | ARMADA $3,040, 2.5 kg, 1:1 parallelogram | paper text | correct |
| 9 | Blue below $5,000, 2 kg | paper text | correct; the price assumes a run of more than 1,500 arms, not stated |
| 10 | Zhou 2012: −41 % | paper text | correct (16.7 → 9.92 kg) |
| 11 | Lee and Yoo: 73 %, 21 %, friction 27 % | paper text | correct |
| 12 | Abbadi: more than 40 % | paper text | correct |
| 13 | X2-N: +54.5 %, −55.9 % | paper text | correct |
| 14 | LIMS: 2,420 and 1,440 N m/rad | paper text | correct |
| 15 | constant four-bar ratio only 1 | paper text | correct |
| 16 | Kumar: 3 kg only with limits at the motors | paper text | roughly correct; the 3 kg also needed new belt ratios |
| 17 | Lutz: the robot fell | paper text | correct (torque sent without the converted gains) |
| 18 | RoboBuilder: none of 15; 66 % | paper text | correct |
| 19 | Bahari: 68 motors, 100 kg, 12 poses, NSGA-II | paper text | correct |

### C. Physics derived again

| Item | Result |
|---|---|
| Payload | Stretched arm, static shoulder limit: (36 − 15.3)/(0.765 × 9.81) = 2.8 kg; case B: (36 − 6.6)/(0.236 × 9.81) = 12.7 kg. Agrees with the notes. |
| Motor coupling | From $\theta_3=q_2+q_3$ and virtual work: $\tau=G^\top u$, $u_2=\tau_2-R\tau_3$. Eqs. (4) and (5) are correct. |
| Reflected inertia | $G^\top J_mG$ is correct, with off-diagonal terms. At 0.012 kg m² it is small beside the arm. |
| Gains | $G^\top K_pG$ gives 750 N m/rad at the shoulder, and $G^{-\top}K_pG^{-1}$ restores the joint stiffness. Both correct. The damping also rises, from 22 to 37 N m s/rad; the report does not say this. |
| Active stop | Eqs. (8) and (9) are consistent with the code. Limits: M4, m5. |
| Spring | Eq. (6) follows from the energy ½k(s − s₀)². Correct, also in sign. |
| Bar force | 34 N m / (0.04 m × sin 28°) ≈ 1.8 kN. Consistent with "near 1,900 N". |
| Contact force | $v\sqrt{k m_e}$ is correct for a lossless spring hit without motor push. The UR10e result (76 of 151) shows the limit of this. |
| Back-drivability | Eq. (11) is correct for motors in the joints, **wrong for case B** (M7). |

### D. My searches against the novelty claim

| # | Topic | Found |
|---:|---|---|
| 1 | arm design with stopping or braking distance as the goal | only control and safety-zone work; supports the narrow wording of G1 |
| 2 | safe arm, motor relocation, spring, co-design | Vermeulen and Wisse 2010; Buondonno et al. 2017 (choice of elastic actuation by optimal control) |
| 3 | safe brachistochrone | mechanism and control designed together for speed under a safety limit |
| 4 | discrete motors, motor location, belt, spring, genetic algorithm | no paper with all of them; led to "actuator locations, feedback gains, and arm link geometry" |
| 5 | Park and Asada | **confirmed; damages N1 and N2** (M1) |
| 6 | plant and controller design with gravity balancing | Ravichandran, Heppler and Wang: planar arm and PD gains designed together |
| 7 | QDD arm, Pareto, catalogue motors | no direct hit for a QDD arm |
| 8 | actuator placement, springs, settling time | thesis work on balancing and settling time; nothing with the full combination |
| 9 | macro-mini and hybrid actuation | relocated main actuators for safety; hand designs |

I found no work that searches motor type, motor place, transmission *and* spring together for a QDD arm. The narrow form of G2 survives my search.

## Not checked

- Full texts of Park and Asada, Bowling and Khatib 2003, Vermeulen and Wisse, and the safe-brachistochrone papers: I know them only from abstracts or search results. Two pages could not be opened (certificate error, login).
- Zhou and Bai 2015, Gulec, Marchal, Kim/Min/Song, Fadini, Lu, Sartore, Külz, Gingras, Clochiatti, Hamad, Wang and Ravani, Deepak, Kirschner, Marvel, Elias, Kim H., RAIPAL, L2D, AthenaZero: claims not verified in detail.
- Motor prices and data sheets; the hit-force counts (compared with the project's notes only); the bootstrap intervals of Table 10 (centres checked, brackets not recalculated).
- The claim of bit-identical repeats, beyond the statement in GUIDE.md.
- The search itself was not rerun. No Isaac Sim, FEA, closed-loop linkage or collision calculation was done.
- My calculations use one pose set each, constant mass matrix, and ideal parts unless stated.
