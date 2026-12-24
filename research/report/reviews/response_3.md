# Response to review 3

Report: version 5, 23 December 2026 (`report.pdf`; the reviewed version is `report_v4.pdf`). All nine MUST points are accepted and done. The review was right that the chain was broken between Chapter 2 and Chapter 4. Repairing it changed the main result: **reach with the tool down is the first problem of this arm, before motors.**

New recorded runs in `research/experiments/`, prefix `20261223-`: `161432`, `161836`, `162209`, `162358`, `162456`, `162553`, `162623`, `162730`, `162828`, `163034`, `163124`, `163214`, `163312`, `163402`, `163640`, `163806`.

## MUST

| Point | What was done | Place |
|---|---|---|
| M1 | Table of far places by direction (0 of 278 with the tool down). Load, heat and stop for each direction; for "down" the zone 0.40-0.50 m, because 95 % of the reached places lie nearer than 0.50 m. R6 is now a real need: tool down, 0.30-0.50 m, 90 % of the places. **The arm as sold fails with 38 %** (14 % with the base at the table). Seven base heights and the design choices were tested with the same tasks. No motor, spring, gear or link length alone passes. Gripper turned by 90° and base 0.3 m high: **95 %**. | 4.3, 4.4, 8.1, 8.6, 8.8, 9.3, 11.2, abstract |
| M2 | Base +0.2 m is the main case for everything from 8.5 on. Base 0 is given for comparison. Table of case 1, repeated errors and margins are recalculated. | 4.3, 8.5-8.10, 9.4, F |
| M3 | "97 %" is removed as support. A table with four ranges stands in 8.7: set A 99 / 53 / 42 / 31 %, with the turned mount 100 / 88 / 67 / 52 %. The text says why the first line is not a proof. | 8.7 |
| M4 | Clip and sanding rows and stars are removed; lesson 1 is now "a push is not a payload"; sanding: short push possible, for hours not. The "strong arm" gap rests on 6 kg loads only. | 2.2, 3.1-3.3, 8.9 |
| M5 | W19 (80 N) removed. F15 is a lifting cell; the lathe has its real 0.5 kg. F03 counted again: three shifts 9, two to three 2, two 6, one to two 2, one 2. Corrected in `work_data.csv`, `requirements.md` (section 6 lists every correction) and the matching. `market.md` had no wrong value; one half sentence on NIST was added. | 1.1, 2.2, 4.2, 8.9 |
| M6 | $175 is the 24 V motor. A 48 V version exists, but no price could be read: two shop pages refused automated access, a third gives one price for "24V/48V". R5 is "open". | 8.4, 8.10 |
| M7 | Stop with 2 kg, only starts that both arms can make, torque falling with speed: 183 → 115 mm (set A), 102 mm (set B). But from slow starts set A stops later (median 51 → 89 mm). **Part 3 is no longer in the claim.** The motor at joint 4 stays, because it gives the load. | 8.8, 9.3 |
| M8 | Both arms get the same mount and the same cool pose. The claim is a difference: at 15 s at least 90 % of the stations and at least 20 points more than the old motors (calculated 100 against 54 %). The free effect of the cool pose is a range, about 55-90 %. This range is lower at the bottom than your 75-90 %, because the raised base and the turned gripper make the arm as sold hotter. | 8.5, 9.3 |
| M9 | The Doosan sections and the Fairino manual were opened. **The Fairino FR5 (4,900 EUR) publishes its stop, so our old gap is wrong**, and the text says so. Now 10 of 69 arms have stopping data. The gap left is narrower: a *light* arm (10 kg or less) with load for hours and a known stop. Section 3.4 answers "why improve this arm?"; the answer is honest: for 2 kg beside a person the FR5 is the better choice today, and our reasons are weak one by one. `robots.csv` and `robots.md` are corrected. | 3.3, 3.4, 11.1 |

## NICE

| Point | Result |
|---|---|
| N1, N2, N3, N4, N5 | Done: part of the shelf (4.2), W16 as filling shelves at one site (1.1, 2.2), people of S07 (2.3), welding over three years (1.2), reach with and without gripper (3.1, 4.1) |
| N6 | `work_data.csv` corrected to 112,632 |
| N7 | Share of stations only (8.9) |
| N8 | Own paragraph "Touch is given up on purpose" (8.10) |
| N9 | Gripper, share of the peak torque and acceleration (9.4) |
| N10 | "Peak and rated torque", "link length" and "wall thickness" are in the subtitle |
| Technique | What the heat rule leaves out (5.4); vibration and side friction (5.2); spring mass at the base, estimated (7.3); share of the peak torque varied (9.4) |
| Literature | 6.2 and 9.2 say that Park and Asada must be read in full. **Not done:** no open full text was found. |
| NIST, RAIPAL, Kinova | "Cases with much lower cost" added. The 25 minutes of RAIPAL stand in the text of the paper, not in the abstract. |

## Layman and layout

- Abstract shortened to about ten numbers. Your sentences are used for percentiles, Equation 1, the matrix, the three items, the controller, "station" and the repeated calculations. Equation 7 is deleted, Equation 6 is in the appendix.
- New by-hand box in 8.5: one item and one station through set A. The left part of Figure 8 shows one place, and its parts add up.
- Appendix D is half a page with a link to `report_v3.pdf`. Section 11.2 is shorter. Tables may now move to the top or bottom of a page, so most empty areas are gone; the table of known work stays in one piece.

## What stays weak

1. Everything is calculated. The turned gripper has no drawing, and its collisions are not checked.
2. The distance and the limit of R6 are our own choice. The sets, the mount and the limits of the claim were chosen after results were known. A repeat with new places (seed 2027) gives the same result, but this only excludes luck with the sample.
3. If the true motor torque is 20 to 30 % below the data sheet, set A fails in many of the calculations. Only the bench test decides.
4. Sections 8.2 to 8.4 (single choices and pairs) still use the simple job with the base at the table. The main choices were repeated for case 1 with the raised base (8.5).
5. For work every 6 s set B passes with middle values, but only in 38 to 74 % of the calculations with errors, and its belts are not drawn.
