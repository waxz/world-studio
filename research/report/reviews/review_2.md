# Review 2 of the research report (version 2, 23 December 2026)

Reviewer: supervisor. Read: all sections and the rendered PDF (32 pages), `response_1.md`, the seven scripts, the raw data of the recorded runs.
**[R]** marks my own light calculations. They are not recorded runs. Do not quote them; repeat them in a recorded run.

## 1. Verdict

**Minor revision in the text, but one major correction to the main claim. Not yet ready for an external committee.**

The revision is good work. Eight of the nine major points are solved. The new scripts are correct where I checked them, and nearly all numbers match the raw data. The report now says clearly what is calculated and what is not.

The problem is the main claim in 4.1. The student's own data already contradict it in three ways:

1. **The stop half fails on job-like tasks.** On tasks with the tool between forward and down, case B with losses shortens d90 by only 13 to 16 % at 85 % torque, not 25 % [R].
2. **The parallelogram already breaks the 90 % rule.** An elbow range of 125° keeps at most 81 % of the report's tasks [R]. E1 demands 90 %.
3. **The 90 %-of-draws rule is not met today.** Both limits hold in 66.5 % of the recorded draws, and in about 85 % when the driver limit is fixed at 85 % [R].

The load half looks sound: +45 to +59 % on job-like tasks at 85 % torque [R].

This is not a reason to drop the project. The claim must be stated on the right tasks, with load as the main effect. The work is one recorded run on existing code, plus text.

## 2. Status of the major points

| Point | Status | Remark |
|---|---|---|
| M1 novelty | solved | Honest. Park and Asada is known from the abstract only, and the report says so. The full text is needed before a paper is submitted. |
| M2 search history | solved | Table 6 is complete and self-critical. |
| M3 equal reach | solved | The partial rejection is **justified**. Load +1.0 % [−0.1, 2.5] and stop −5.7 % [−7.2, −3.9] are confirmed. |
| M4 stop metric and gains | solved | The partial rejection is **justified**: equal joint gains isolate the mechanics. One wrong explanation remains (F6). |
| M5 equal joint stiffness | solved | −29.6 % is right. My −33 % came from a smaller sample of 809 poses. |
| M6 driver limit | solved | |
| M7 touch | solved | G is in the equation, both friction values are shown, and the spring is out of the plan. |
| M8 tests and limits | **partly solved** | One main claim, draws, and pose-by-pose prediction are right. The limits, the task set and the rules do not fit together (F1 to F5). |
| M9 validation | solved | 2 of 8, 0 of 1 and joint 1 are now visible. |

The other rejections:

- **Hand design with the J4340P instead of the RS06:** justified. With the RS06, load is lower (3.97 against 4.09 kg) and the stop is longer (77.2 against 72.1 mm). But see F7.
- **m4 (touch of arm 1):** justified, 6.21 against 6.25 N.
- **m10 (twelve months):** acceptable with three tests.

## 3. Are the scripts correct?

| Script | Result |
|---|---|
| `report_core.py` | Correct. Gains, torque limits, load, wrong load and proportional brake follow the equations of section 6. |
| `report_reach.py` | Correct. Each group uses tasks that all its arms reach and directions that all can start. Loads use all reached outer tasks. The outer sample of the equal-reach group is small: 211 tasks (207 for arm 2). Table 7 does not say this. |
| `report_brakes.py` | Correct. Both brake models get the same starts. Each design has its own poses, which is fine for comparing two rules on one design. |
| `report_touch.py` | Correct. The push is converted with G. E_F adds the errors of all joints, so it is an upper bound. |
| `report_draws.py` | Correct. The same motor errors go into both arms. It does not test the limits of the main claim (F3). |
| `report_load_error.py`, `controller_fairness.py` | Correct. The two independent programs give the same −29.6 % and −26.7 %. |

**The two task sets.** The numbers are right. The smaller set was cut by the reach of arms 1 and 2, which have nothing to do with the question A against B. The missing tasks are where the gain is largest: there the stop at 85 % falls by 63 %, and the load doubles [R].

## 4. Which task set should decide?

**Neither of the two.**

- *The small set (1,319)* is cut by other arms. That is an accident of the first program. It is a useful warning, not a basis for a verdict.
- *The large set (2,846)* is better for comparing A and B, because it does not depend on the candidates. But it comes from random joint positions of the baseline. Only 11 % of its tools point more than 30° down, and 21 % point more than 30° up [R]. That is not the job "move 2 kg over a table".
- *The deciding set must come from the job.* The project already has such a definition in `tools/elbow_range.py`: height 0 to 0.7 m, tool down, 45° down or forward, each within 15°. The report does not use it.

I filtered the raw data of run `131612` by tool direction (baseline → case B with losses) [R]:

| Tasks | Load / stop tasks | P, 100 % | P, 85 % | d90, 100 % | d90, 85 % |
|---|---|---|---|---|---|
| all (Table 8) | 704 / 2,441 | +53 % | +78 % | −27 % | −41 % |
| set of 1,319 | 195 / 1,286 | +22 % | +36 % | −15 % | −19 % |
| job definition of `elbow_range.py` | 61 / 227 | +29 % | +45 % | −15 % | **−13 %** |
| wider: forward to down, up to 30° sideways | 175 / 669 | +40 % [33, 54] | +59 % [51, 102] | −13 % [8, 18] | **−16 %** [9, 20] |

In the last row the stop is longer in 48 % of the tasks at 85 % torque, and the typical stop does not improve (+3 % [−2, 7]).

*Limits of this check:* the job samples are small, they are weighted by random joint positions, and I chose the wider filter myself. A recorded run must sample the job directly.

**So the claim is not yet decided honestly.** The report does give the bad numbers of the small set and admits that the limits were chosen afterwards. But it calls them "easier tasks", which suggests that the difficult tasks are the relevant ones. The tasks closest to the job also show the small stop gain.

## 5. Must fix now

### F1. Define the deciding tasks by the job, and calculate them (one recorded run)

Sample places and tool directions directly: 0.30 to 0.65 m, height 0 to 0.7 m, tool down, 45° down and forward, each within 15°. Weight places and directions evenly. Use at least 500 outer tasks. Run the baseline, A, B and B with losses at 85 % and 100 %. Put the result beside Table 8 and in the abstract. Text for 6.1:

> "The deciding tasks come from the job, not from an arm: [definition]. A task that an arm cannot reach is counted as lost and reported; it is not removed silently. The set of random joint positions is kept as a second, wider set."

### F2. Restate the main claim (4.1, 8.1, 8.2, Table 14, conclusion)

The 25 % limit for the stop cannot stay if F1 confirms my check. I recommend load as the claim and the stop as a condition:

> "**Main claim (to be tested).** With the same six motors, lengths and joint stiffness, at 85 % torque and on the job tasks, an elbow motor with its reaction on the base side gives at least [X] % more load P, and the stop d90 does not become longer. The size of the stop gain is reported without a limit, because it depends strongly on the tasks: −41 % on random poses, about [Y] % on job tasks."

Set X after F1, at about two thirds of the new estimate, and say again that it was chosen afterwards. Test it in E1 with a new random start.

Also remove these contradictions:

- 4.1 says the claim is wrong if a number "is missed". 8.1 says it fails only below 50 % of the draws and is undecided up to 90 %. Use the rule of 8.1 in both places.
- 8.2 says a gain below the limits "would surprise us", and four sentences later that both limits "were already missed". Delete the word "surprise".

### F3. Say what the draws already show about the limits (7.3.3)

The text reports that B is better in 200 of 200 draws. It does not say how often the limits of the claim are met. From the same raw data: load ≥ +50 % in 68.5 %, stop ≤ −25 % in 72.5 %, **both in 66.5 %**. By the report's own rule that is "undecided". Repeat the run with the driver limit fixed at 85 % and the tasks of F1. My 146 draws at 85 % on the old tasks gave 85 % for both limits [R]. Add:

> "B was better in all draws, but the limits of the claim were met together in only 66.5 % of them. By the rule of 8.1 the claim is undecided today, even before collisions."

### F4. The 90 % rule against the 125° elbow range (4.1, 8.2, Table 16)

E1 fails the parallelogram if it loses more than 10 % of the tasks. With the report's own values, the best 125° window keeps **81.3 %** of the 2,846 tasks, and 130° keeps 83.6 % [R]. For 529 lost tasks I looked for another arm posture inside the window and found none. So E1 is lost for the parallelogram before it starts.

The project's note says that 125° is enough for 95 % of the job. That is no contradiction: it allows ±15° in tool direction and 4 cm in place. With exact tool directions, the job tasks also keep only about 80 % [R].

Choose one, and write it down:

- (a) make the **belt**, which keeps 180°, the main version of case B, with the parallelogram as the alternative; or
- (b) define "kept" with a tolerance in direction and place, and give the number now.

I recommend (a). Change the risk "takes away important poses" from "medium" to "high" for the parallelogram.

### F5. E7: say what the line is fitted to (8.4)

Stops are measured with 0 and 2 kg, and loads in only 4 poses. The verdict does not say which data give the slope. Add:

> "The verdict uses the stopping distance with 2 kg in all 12 poses. The stops with an empty hand and the four loads are reported without a verdict."

If load becomes the main claim (F2), measure the load in all 12 poses and give it its own verdict.

### F6. Wrong explanation in 7.4

The text says that with an empty hand only 1 of the 10 best "good" arms is shared "because these arms are very close to each other". The raw data say otherwise: the best arm by the brake is **number 33** by the controller, and its stop is **19.4 % longer** than the best. Replace with:

> "One exception: with an empty hand the choice does depend on the brake model. Only 1 of the 10 best 'good' arms is shared, and the brake's best arm stops 19 % later than the controller's best arm. With 2 kg, the load of our job, both models choose the same arm."

Also write "the controller is not needed to rank arms **with 2 kg in the hand**". Limit abstract point (4) and the last part of the conclusion in the same way.

### F7. The stronger motor 4 (7.3, "the next limit is the wrist")

"Raises the load by another 9 %" is true only for the 10th percentile. The same run shows a **lower** load in 71 % of the outer tasks and a longer stop in 56 %. At 85 % torque the gain is 6 %, with a lower load in 75 %. Add this to the bullet. The outlook uses this arm as the hand design to beat, so the reader must know it.

### F8. Small corrections

- **Abstract and conclusion:** "9 % shorter" and "31 %" are values at 100 % torque but follow the numbers for 85 %. Add "at full torque". At 85 % they are 18 % and 30 %.
- **7.3, "1,319 tasks":** add that the stop uses 1,286 and the load only 195 of them. Replace "easier" by "smaller" in the abstract, 4.1 and the conclusion.
- **7.3.1, last sentence:** −27.8 % is the ideal case B. Table 10 shows −24 % (−23.5 %) for the same tasks, with losses. Write "−27.8 % without and −23.5 % with the added losses".
- **7.3.2:** "No motor and no linkage can remove them" is too strong. The floor also depends on inertia: it falls from 62.2 to 58.9 mm with the other motor 4, and by 3.8 % for arm 1. Write "More torque cannot remove them".
- **Table 7:** give the number of load tasks (211 and 207).
- **Appendix C:** the bracket after "uses one of them" lists all five runs. Write "Five earlier runs exist (…). Only `131113` is used, for the warning in 7.3." Add that run `20261224-014050` carries the clock of a computer in another time zone. Otherwise a reader sees a run dated after the report.

## 6. Future work (not needed for this version)

- Full text of Park and Asada 1994, before any paper is submitted.
- Closed loop, collisions, bar mass and stopping time (E1), as planned.
- Friction and peak torque of the two motors (E4a). Start with this: it is cheap, and touch and load depend on it.
- Gains tuned for each arm, as planned in 8.5.

## 7. Fit for a committee? Easy to read?

**After F1 to F8, yes.** The language is plain, terms are explained, and the limits are stated openly. A roboticist from another field can follow it. The withdrawn claims make it more credible.

All requested parts are in the table of contents:

| Requested | Section |
|---|---|
| Background, importance, value | 1 |
| Problem definition | 2 |
| Existing advances | 3.1 |
| Limitations; problem analysis and solutions of others | 3.2, Table 4 |
| Proposed method, "breakthrough" | 4, claim in 4.1 |
| Innovation, why we can do it | 5 |
| Evaluation metrics | 6 |
| Feasibility, proof of concept | 7 |
| Experiments | 8 |

No part is missing. The half-empty pages (9, 29) are not a problem.

## 8. Check table

Recomputed from the raw CSV files, not from the logs, unless noted. Differences of 0.1 mm are rounding.

| # | Statement | Report | My value | Result |
|---|---|---|---|---|
| 1 | P, baseline, 100 / 85 % | 2.46 / 1.72 kg | 2.46 / 1.72 | right |
| 2 | P, B with losses | 3.75 / 3.05 kg (+53 / +78 %) | 3.75 / 3.05 (+52.5 / +77.6 %) | right |
| 3 | d90, baseline | 100.1 / 168.5 mm | 100.1 / 168.5 | right |
| 4 | d90, B with losses | 73.4 / 99.1 mm (−27 / −41 %) | 73.35 / 99.1 (−26.7 / −41.2 %) | right |
| 5 | Stop longer in | 31 % | 31.2 % (85 %: 30.1 %) | right |
| 6 | Floor of d90, baseline and B | 62.2 mm | 62.2 / 62.2 | right |
| 7 | Case A | 2.75 kg, 90.3 mm | 2.75, 90.3 | right |
| 8 | B with J4340P | 4.09 kg, 72.1 mm | 4.09, 72.1 | right; incomplete (F7) |
| 9 | Table 7, arm 1 | 2.99 / 2.22 kg, 81.3 / 120.8 mm | 2.99 / 2.22, 81.2 / 120.8 | right |
| 10 | Table 7, arm 2 | 3.62 / 2.77 kg, 69.4 / 96.2 mm | 3.62 / 2.77, 69.4 / 96.1 | right |
| 11 | Small set | +22 / −15 %; +36 / −19 % | +22.4 / −15.2 %; +35.7 / −19.4 % | right; task count unclear (F8) |
| 12 | Table 9, joint stiffness, half, double (losses) | −26.7 / −12.9 / −28.6 % | −26.7 / −12.9 / −28.6 % | right |
| 13 | Draws, load 5 / 50 / 95 % | 33 / 59 / 109 % | 32.6 / 59.3 / 108.7 % | right |
| 14 | Draws, stop; baseline moves 2 kg | −18 / −31 / −53 %; 54 % | −18.4 / −31.3 / −53.0 %; 53.5 % | right |
| 15 | Share of draws that meet both limits | not stated | 66.5 % | **missing** (F3) |
| 16 | Table 10, both arms, 0 / 1 / 2 / 3 kg | 111.9 … 79.6 mm | all eight equal | right |
| 17 | Rank correlation, brake → controller, 2 kg | 0.99 / 0.90 | 0.99 / 0.90 | right |
| 18 | Rank correlation, 0 → 2 kg; all changes | 0.41 / 0.43; 0.43 / 0.24 | the same | right |
| 19 | Reason for "1 of 10" with an empty hand | arms very close | place 33, 19.4 % longer (`orders.csv`) | **wrong** (F6) |
| 20 | Touch, baseline and B, estimated friction | 6.0 / 1.7 / 18.7; 5.3 / 3.4 / 17.6 N | 6.02 / 1.69 / 18.68; 5.32 / 3.44 / 17.56 | right |
| 21 | Spring 0.5 N m, least push | +11 / +26 % | +11 / +26 % | right |
| 22 | Friction limit for +10 % force error | 0.33 / 0.17 N m | 0.33 / 0.17 | right |
| 23 | 125° elbow range against the 90 % rule | rule could still be met | at most 81.3 % kept [R] | **contradiction** (F4) |
| 24 | "All new calculations in less than five minutes" | – | not checked | open |
