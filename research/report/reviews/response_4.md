# Response to review 4

Report: version 6 (final), `report.pdf`. The reviewed version is `report_v5.pdf`. All three MUST points are accepted and done. N1 was right: "the turned mount repairs the reach" holds only for round parts and suction cups.

New recorded runs in `research/experiments/`, prefix `20261223-`: `165833`, `165947`, `170057`, `170205` (grid, one run for each base height), `170319`, `170547`, `171059` (whole job, equal mounts, new places), `170858`, `170937` (load and heat, old and new places), `171016` (stop, touch), `171216` (wrong motor data, breaking points). Programs: `tools/study_jaw.py`, `tools/study_mounts.py`.

| Point | What was done | Place |
|---|---|---|
| N1, jaw angle | R6 is split: R6a any jaw angle, R6b a given angle (six angles, a half turn is the same grip). Our values for the turned mount agree with yours: 33-71 % for one angle, 5 % for all six, mean 64 %. | 4.4, 8.1, Figure 6, Table 21 |
| N1, new choice | Fixed grid of gripper angle, base height, link length, wrist length, joint range, motor 6 behind the bracket, 7th motor. The rule (points for the size of a change) was fixed before the run. With 2 points nothing passes; the best is the gripper as sold with links x 1.3 and base 0.4 m, 89.6 %. The rule chooses the **long mount**: gripper 75°, base 0.3 m, links x 1.3: **92 %** as the mean, 70 % for the worst angle, 60 % for all six. The **7th motor** (gripper 90°, base 0.3 m) reaches **92 % at every angle**. New places: 92 and 90 %. | 8.1 |
| N1, crate | Said in words, with your estimate marked [E]. The claim excludes deep crates. T0 uses a real crate and a fixed jaw angle for each place. | 8.1, 9.3, 10.1, 11 |
| N1, cost for the motors | Old motors: 2.21 kg as sold, 1.65 kg on the long mount, 1.84 kg with the 7th motor; stations at 15 s 69, 28, 45 %. Set A: 3.56, 3.39, 3.51 kg, 100 % at 15 s. | 8.6 |
| N1, wording | The condition stands in the abstract, 8.1, 8.10, 9.3 and 11.2. | |
| N2 | T6 measures the old motors on the same mount first: the same 12 positions at 85 % current and the same three heat stations (one that both should pass, two that only set A should pass). Both results are in the rule. The text says that three stations cannot prove "90 of 100". | 9.5, 10.1 |
| N3 | R3 and R4 are calculated for the new mounts. R3 passes (129 mm), R4 fails (6.6 and 7.6 N). Lifting cell and sanding were not repeated on the new mounts; the caption says so. | 8.8, Table 21 |
| NICE | Done: limit of 0.50 m explained (4.4); claim heading and box together; Figure 6 drawn again; joint 1 and 2 of the FR5 side by side (3.3). | |
| Layman | Your sentences for Table 18, for the stop and for claim part 3 are used. The abstract uses the arm of the claim (3 of 100 places with the old motors) and names 14 % and 38 % with their base heights. | |

## What became weaker

- Set A has less reserve on the long mount. The claim now falls at 33 N m peak and 9.4 N m rated (before 28 and 8.0). With wider motor errors it passes in 71, 35, 27 and 20 % of the calculations.
- The long mount needs two new links. They have no drawing and no price, and bend about twice as much [E].
- A gripper of 1.5 kg already brings set A on this mount down to 85 % of the far places.

## Not done

- No collision calculation, no crate model.
- Park and Asada still only as an abstract.
