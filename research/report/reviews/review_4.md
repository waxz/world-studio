# Review 4: report version 5

Reviewer: supervisor. 23 December 2026. Read: version 5 (45 pages, appendix only in part), `response_3.md`, the new programs `study_reach.py` and `study_dir.py`, and the logs of the new runs.

## Rating: MINOR revision, with one calculation that must be added

The nine points were handled seriously. The report now corrects itself openly (old gap, lathe part, 97 %), and the main case fits the requirement much better. One new result is too strong: **"95 % reach with the tool down" holds only if the gripper may stand at any angle around its own axis.** This is the first part of the main claim, so it must be repaired first.

---

## 1. The nine points of review 3

| Point | Status | Evidence |
|---|---|---|
| M1 tool down | **Solved** | Table 8 shows 0 of 278. Table 17 shows every direction. R6 is a real need, and the arm as sold fails it. New weakness: see N1. |
| M2 base height | **Solved** | Base +0.2 m is the main case from 8.5 on (run `161432`: 51.1 % reached). Sections 8.2-8.4 still use base 0, and the text says so (p. 20). |
| M3 "97 %" | **Solved** | Table 18 gives four error ranges and warns about the first line. The 99 / 53 / 42 / 31 % agree with my earlier 98 / 54 / 42 / 27 %. |
| M4 push as payload | **Solved** | Rows and stars are gone, lesson 1 is rewritten. |
| M5 three sources | **Solved** | F03, F15, W19 and the item count are corrected in the csv and the text. |
| M6 voltage | **Solved as far as possible** | The price is "open" in 8.4, Table 21 and the abstract. |
| M7 stop | **Solved** | 2 kg, common starts, falling torque. It is no longer in the claim. The less favourable result (median 51 → 89 mm) is shown. |
| M8 cool pose | **Partly** | The claim is now a difference. But no planned test measures this difference, see N2. |
| M9 market gap | **Solved** | Sources opened, see section 4. Section 3.4 is honest and useful. |

---

## 2. New errors: MUST

### N1. "Gripper at 90° and base 0.3 m: 95 %" leaves out one requirement and one obstacle

**What is correct.** I repeated the search and checked the postures with the kinematics library.
- I find 95.1 %. Place and tool direction are right within 0.00001. All angles lie inside the joint ranges, joint 6 included.
- My rough distance check (centre lines, not housings) finds no contact between hand, upper arm, base column and table.
- Forward does not suffer in total: 78 % of the forward places are reached, against 57 % for the arm as sold at +0.2 m.

So the result is not a programming artefact.

**What is missing: the angle of the gripper around its own axis.** The program asks only where the tool points. A gripper with two fingers must also be turned to fit the part. With the straight gripper joint 6 does this freely. With the 90° mount joint 6 no longer turns the gripper about the vertical. Joint 5 must do it, and it has only ±90°.

I took every fourth place of R6 (144 places) and also fixed the finger angle. A half turn counts as the same grip.

| Mount | Finger angle free | 0° | 45° | 90° | 135° | All four angles |
|---|---|---|---|---|---|---|
| As sold, base 0.2 m | 38 % | 38 % | 38 % | 38 % | 38 % | **38 %** |
| Gripper 90°, base 0.3 m | 92 % | 33 % | 67 % | 71 % | 67 % | **9 %** |

- For a part that lies at a given angle, the turned mount reaches about 33 to 71 % of these places, not 95 %.
- For parts at **any** angle the arm as sold is better: 38 % against 9 %.
- With six angles, the turned mount gets 6 %. The variant with a 60° gripper and 10 % longer links gets 59 to 92 % for one angle, and 59 % for all six. This variant is much more robust, and the report rejects it only because two links must be made new.

**The second omission: the crate.** With the straight gripper, joints 5 and 6 stand almost above the part, and joint 4 is 0.28 m higher. With the turned mount the wrist lies level, only 0.16 to 0.21 m above the part (joint centres), and leads back towards the base. The wall of a deep crate is then in the way. This matters, because p. 20 says the hole is mainly "at crates and shelves". My estimate: walls higher than about 0.10 to 0.13 m above the part become a problem.

**What it costs the motors.** Table 17 already shows it, but the text should say it in one sentence. The unchanged arm loses load (2.21 → 2.00 kg) and stations at 15 s (69 → 54 %). Set A gains (3.56 → 3.89 kg, and 36 → 72 % at 6 s).

**Change**
1. Add a recorded run with fixed finger angles. Show both columns in Figure 6, Table 21 and Section 8.1: "finger angle free" and "finger angle given".
2. Say in the abstract, 8.1, 9.3 and 11.2 that 95 % is valid only for round parts, or for a gripper that may take the part at any angle, such as a suction cup. For other parts R6 is **not passed**.
3. Compare again with the 60° mount and 10 % longer links. A 90° mount with an extra turning joint at the gripper is a third option. Then choose with a rule that includes the finger angle.
4. Test T0 must fix the finger angle for each of the 30 places, and must use a real crate.

### N2. The claim can fail on paper, but the planned test does not test all of it (p. 29-31)

- **Can it fail?** Yes. Elbow motor below 28 N m or below 8.0 N m, fewer places reached, or less load. The numbers in the claim, in Table 22 and in the runs agree. The limits are declared as set after the results, which is honest.
- **The gap.** Parts 2 and 3 are differences: the old motors carry 3 kg in "fewer than half" of the places, and set A keeps "at least 20 points more" stations. The rule in 9.5 looks only at the changed arm. T1 runs the unchanged arm, but **without** the turned mount. So no planned test can refute these differences.
- "90 % of the stations" is also not tested by "4 hours of case 1", which is a single run.
- Part 2 is a load test at one moment. Peak torque of a short lift does not show the 85 % limit of the driver.

**Change:** in T6 measure the **old motors on the turned mount** in the same 12 positions before the parts are exchanged. For heat choose at least three stations: one that both arms should pass, and two that only set A should pass. Compare temperatures. Write both results into the rule in 9.5.

### N3. The recommended arm is not checked against its own requirements (Table 21)

"Set A, turned mount" is the arm of the claim. For R3 and R4 its column says "not calculated". The chain promises that every requirement is checked, and both values cost seconds with the present programs. My orientation values, not for quotation:

| Turned mount | As sold | Set A | Set B |
|---|---|---|---|
| R4 push, median | 6.2 N | 8.2 N | 8.6 N |
| R3 stop with 2 kg, 48 V, falling torque (186 places) | 196 mm | 114 mm | 107 mm |

So R3 probably passes and R4 fails, as with the straight gripper.

**Change:** add a recorded run and fill the column.

---

## 3. NICE

- **The requirement behind R6.** The source supports "mostly down" (card 11). The distance 0.30-0.50 m and the 90 % are assumed. The upper limit is also the distance at which the arm as sold stops reaching (95 % of its places lie nearer than 0.50 m). Say this in 4.4, because it makes R6 easier than case 1, which goes to 0.65 m. There the turned mount reaches 29 % of the tool-down places.
- **p. 28-29.** The heading and introduction of the claim stand on p. 28, the claim box on p. 29. Keep them together.
- **p. 10 and 31.** Large gaps before Figure 4 and Table 24.
- **Figure 6.** Several numbers cover each other or the bars.
- **11.2, point 1.** "A turned gripper and a higher base can" needs the condition from N1.

## 4. Sources opened

| Source | Result |
|---|---|
| Fairino manual, tables 3.1-1 and 3.1-2 | FR5: joint 1 0.51 rad / 420 ms, joint 2 0.63 / 500, joint 3 0.60 / 480. FR3: 0.47 / 400, 0.60 / 470, 0.56 / 450. Conditions: 100 % extension, 180°/s, maximum payload. **All as in the report and in `robots.csv`.** 0.51 rad × 0.92 m = 0.47 m is correct. |
| Doosan A0509(S), stop category 0 | Joint 1 0.286 rad / 166 ms, joint 2 0.544 / 309, joint 3 0.163 / 92. **Correct.** |
| Small addition | The Fairino manual also gives a "safety stop", which is a little longer (FR5 joint 1: 0.54 rad / 450 ms). And joint 1 is not the worst case: joint 2 turns 0.63 rad. Say "joint 1" and "joint 2" side by side on p. 7-8. |

"10 of 69 arms have stopping data" agrees with the table (10 filled rows). Below 10 kg only the Meca500 is left, as the report says.

## 5. Consistency

I compared the abstract, Tables 8, 16-18, 21 and 22, the claim and the conclusion with the logs of runs `161432`, `161836`, `163034`, `163124`, `163214`, `163312` and `163402`. **I found no wrong number.** Two sentences can mislead:
- **Abstract:** "in 7 of 100 places … in all of the far places" belongs to the straight gripper at +0.2 m. The claim uses the turned mount (4 % and 99 %). Use one arm in the abstract, best the arm of the claim.
- **Abstract:** "In this direction the arm reaches only 38 %" already includes the raised base. As delivered, on the table, it is 14 %. Add "even on a base 0.2 m high".

## 6. Three places that a layman still does not follow

| Place | Problem | Better sentence |
|---|---|---|
| p. 25-26, Table 18, "peak 0.8-1.1, rated 0.6-1.1" | A reader does not know what is varied | "We pretend that the true motor is up to 20 % weaker than its data sheet for a short lift, and up to 40 % weaker for a whole day. In 42 of 100 such cases set A still does the job." |
| p. 26, 8.8, "only starts that both arms can make", "torque falls in a straight line to zero" | Two new ideas in one paragraph without a picture | "A motor that already turns at full speed has no strength left. So we assume: the faster it turns, the weaker it brakes. And we compare only movements that both arms can really do." |
| p. 29, claim part 3, "at least 20 points more" | Points or per cent? | "Of 100 workplaces, set A must stay cool in at least 90, and in at least 20 more workplaces than the arm with its old motors." |

---

**Limits of this review.** My values in N1 to N3 come from short calculations with a part of the places (144 of 575 for the finger angle, one place in 60 for the stop). They show the direction and the size. Repeat them as recorded runs before you quote them. The crate limit in N1 is an estimate from joint centres. The appendix was only skimmed, and the MuJoCo checks were not repeated.
