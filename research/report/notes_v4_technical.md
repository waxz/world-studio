# Technical notes for version 4: every joint and every design choice

For the author of the report. No report text. All numbers are calculated ([S]); nothing was measured on a robot. Values marked ASSUMED are our choice.
Runs: `research/experiments/<name>`; programs: `tools/study_*.py`; job: `tools/study_job.yaml`.

Words used in the tables:

| Word | Meaning |
|---|---|
| load | largest load that 90 % of the 296 outer tasks (0.55 to 0.65 m) can move at 2 m/s² with 85 % of the peak torque; "typical" = median |
| endless load | load of a pick-and-place cycle in which the effective (RMS) torque of every motor stays at or below its rated torque; typical = median of 200 cycles, p10 = nine of ten cycles |
| stop | way of the tool after a stop signal at 1 m/s with 2 kg, worst direction, 90 % of the reached tasks; "typical" = median |
| push | force a person needs to move the unpowered arm in its hardest direction, median |
| J2 | joint 2 (shoulder); J3 elbow; J4 to J6 wrist; J1 base |

All changes are given against the reBot B601-RS, on the tasks that both arms can do.

## S0. The job is a data file

- **Question.** Can every study be repeated when the real requirements arrive?
- **Method.** `tools/study_job.yaml`: places, tool directions, load 2 kg, speed 1 m/s, acceleration 2 m/s², torque share 0.85, cycle. All programs read only this file.
- **Now in it.** The job tasks of report version 3: 3,000 drawn tasks, 1,195 (39.8 %) reached, 296 in the outer zone. Cycle: move, 0.5 s hold, move back, 0.5 s hold, 1.0 s rest; base turn 30 to 120°. The times and the turn are ASSUMED.
- **For the next step.** The ranking below is valid for this job only. Put in the real requirements, then run again.
- **Limits.** The load is a point on the tool axis. No tool torque, no pressing force, no load beside the axis. This favours small motors in joints 1, 5 and 6.

## S1. What does each joint need?

- **Question.** Which joint limits what, and how much reserve has each?
- **Equations.** Torque of a motor: `tau = weight + load + acceleration`, from `tau = M(q) a + g(q) + m J^T (a_tool + g)`. Heat: `tau_rms = sqrt(sum(tau^2 dt) / T) <= rated torque`. The square of `tau_rms` is a quadratic function of the load, so the endless load has a closed solution. Speed: joint speed for 1 m/s at the tool against the rated speed.
- **Run.** `20261223-145538_study-demand`. Cycle time median 5.0 s, move 1.5 s.

| | J1 | J2 | J3 | J4 | J5 | J6 |
|---|---|---|---|---|---|---|
| motor | RS06 | RS06 | RS06 | RS00 | RS00 | RS00 |
| rated / peak, N m | 11 / 36 | 11 / 36 | 11 / 36 | 5 / 14 | 5 / 14 | 5 / 14 |
| own weight, p90, N m | 0 | 10.5 | 7.1 | 1.9 | 0.1 | 0.0 |
| 2 kg load, p90 | 0 | 11.5 | 10.1 | 5.6 | 0.8 | 0 |
| acceleration, p90 | 0 | 4.4 | 3.6 | 1.5 | 0.2 | 0 |
| together, p90 | 0 | 25.9 | 20.8 | 9.0 | 1.1 | 0.0 |
| use of 85 % peak | 0 % | **85 %** | 68 % | 76 % | 9 % | 0 % |
| effective torque in the cycle, median, N m | 1.1 | 12.2 | 11.6 | 4.8 | 0.4 | 0.0 |
| use of rated torque, median (p90) | 10 (13) % | **111 (144) %** | **106 (116) %** | 97 (108) % | 8 (13) % | 0 % |
| the same, empty hand | 6 % | 64 % | 59 % | 35 % | 4 % | 0 % |
| starts too fast for rated speed (1 m/s) | 0 % | 3 % | 11 % | 3 % | 0 % | 0 % |
| limits the load in … of the outer tasks | 0 | 66 % | 0 | 34 % | 0 | 0 |
| limits the endless load in … of the cycles | 0 | 59 % | 36 % | 5 % | 0 | 0 |
| peak torque can fall to, without less load | ≤ 0.3 | 1.0 | 0.8 | 0.9 | ≤ 0.3 | ≤ 0.3 |

The parts are p90 values, so they do not add up to the p90 of the sum. J1 has 0 in the peak rows because the load test moves the tool only up and down.

| Whole arm | 90 % of cases | typical |
|---|---|---|
| load at 85 % peak | 2.36 kg | 2.78 kg |
| endless load in the cycle | 0.52 kg | 1.41 kg |
| load held still for hours | – | 0.22 kg |
| stop | 144 mm | 101 mm |

- **Meaning.** Heat is the first limit, not peak torque: the arm lifts 2.4 kg but can cycle only 1.4 kg for ever in a typical cycle. More than half of the shoulder's and elbow's rated torque goes into the arm's own weight. Joints 1, 5 and 6 are far too large for this job. So: look at J2 first, then J4 (peak) and J3 (heat).
- **Limits.** The endless load needs rated torque at the real cooling of the arm. Makers give it on a test plate; the housing of the reBot was not tested. A cycle with less holding is easier.

## S2. One change at a time

- **Question.** What does each design choice change alone?
- **Runs.** `20261223-150114` (motors J1, J2), `-150206` (J3, J4), `-150301` (J5, J6), `-150424` (ratio), `-150727` (limits), `-150955`, `-151136` (lengths), `-150645` (walls), `-145813` (places), `-152107` (wrists), `-145844` (springs); names end in `study-changes-…`. Every table holds all changes; below only the ones that teach something.

### (a) Motor in each joint (17 priced catalogue types)

| Change | $ | kg | load | endless, typ. | stop | limit moves to |
|---|---|---|---|---|---|---|
| J1 RS00 | −114 | 0 | 0 | 0 | 0 (typ. +1 %) | – |
| J1 DM-J4310, AK45-10 | −114, −64 | 0 | 0 | 0 | **+46 %** | J1 in the stop |
| J2 DM-J8009P | +156 | +0.31 | +20 % | +25 % | −13 % | J4 (peak), J3 (heat) |
| J2 AK10-9 | +656 | +0.32 | +21 % | +25 % | −19 % | J4, J3 |
| J2 AKE80-8 | +101 | −0.05 | −30 % | +11 % | +100 % | stays J2 |
| J3 DM-J8009P, AK10-9 | +156, +656 | +0.3 | −3 % | +5 % | +4 % | J2 |
| J3 AKE80-8 | +101 | −0.05 | +1 % | +7 % | −1 % | J2 |
| J4 DM-J4340P | +50 | +0.07 | −2 % | −3 % | −3 % (typ. −22 %) | J2; speed: only 16 % of starts within rated speed |
| J4 RS06 | +114 | +0.31 | −8 % | −17 % | +9 % (typ. −16 %) | J2 |
| J5 or J6 AK45-10 | +50 | −0.05 | +1 % | +3 % | −3 % | – |
| J6 RS06 | +114 | +0.31 | −10 % | −24 % | +20 % | J2 |

Only two of the 16 other types improve the load as J2 motor. Every heavier motor at the elbow or wrist lowers the load, because J2 must carry it; a stronger J4 motor shortens the typical stop. For J5 only 4 other types fit in the space (rule `dd.room`), for J6 13.

### (b) Reduction ratio

- **Model (documented rule of robotnode).** `torque x N`, times 0.9 for each further planetary stage (ASSUMED), `speed / N`, `rotor inertia x N^2`, friction with the output torque, 0.0023 kg per N m for a further stage. The price is left unchanged. Nobody sells these motors, and the gear must also carry the higher torque.
- **Check with a real pair.** The rule turns DM-J4310 (N 10) into N 40; DM-J4340 is the catalogue motor (`20261223-152516_study-check-ratio`): rated torque +20 %, peak −7 %, rotor inertia −10 %, friction +20 %, mass −1 %, speed −17 %. So the rule is good to about 20 %.

| Change | load | endless, typ. | stop | push | starts within rated speed |
|---|---|---|---|---|---|
| J2 N 9 → 7.2 | −36 % | −50 % | +165 % | −9 % | 88 % |
| J2 N 9 → 11.2 | +20 % | +13 % | −13 % | +13 % | 87 % |
| **J2 N 9 → 13.5** | **+21 %** | **+22 %** | **−17 %** | +22 % | 85 % (from 88 %) |
| J2 N 9 → 18 | +21 % | +25 % | −19 % | +40 % | 76 % |
| J3 N 9 → 13.5 | −1 % | +6 % | +2 % | 0 | 74 % |
| J4 N 10 → 12.5 | −1 % | −2 % | −4 % (typ. −17 %) | +11 % | 87 % |
| J1, J5, J6 up or down | 0 to −2 % | 0 to −4 % | 0 to +4 % | – | – |

A J2 ratio of about 11 to 14 gives nearly all the gain. Above that only friction and speed loss grow.

### (c) Peak and rated torque

| +20 % of … | load | endless, p10 / typ. | stop, p90 / typ. |
|---|---|---|---|
| J2 peak | +21 % | 0 | −16 / −7 % |
| J4 peak | 0 | 0 | −7 / −22 % |
| J3 peak | 0 | 0 | 0 / −4 % |
| J2 rated | 0 | +137 / +18 % | 0 |
| J3 rated | 0 | 0 / +6 % | 0 |
| J1, J5, J6, any | 0 | 0 | 0 |
| all peaks (use 100 % and not 85 %) | +32 % | 0 | −32 % |
| all rated (better cooling) | 0 | +137 / +53 % | 0 |

Peak torque buys load and stop; rated torque buys work for hours. They are two different purchases. Cooling is the cheapest open question: +20 % rated torque in all joints gives more typical endless load (+53 %) than any single change in this list (best: +40 %).

### (d) Lengths

| Change | places reached (of the job; now 39.8 %) | load | endless, typ. | stop |
|---|---|---|---|---|
| upper arm × 0.8 / × 1.2 | 33.4 / 44.5 % | +3 / −3 % | +2 / −3 % | −7 / +9 % |
| forearm × 0.8 / × 1.2 | 32.1 / 45.8 % | 0 / +1 % | +5 / −19 % | +1 / −2 % |
| wrist 4–5 × 0.6 | 38.7 % | +1 % | +7 % | −12 % (typ. −26 %) |
| same level reach: upper × 0.8, forearm × 1.22 | 39.0 % | +4 % | −18 % | −7 % |
| same level reach: upper × 1.2, forearm × 0.78 | 35.8 % | −4 % | −4 % | +9 % |

Length changes what can be reached, hardly the load at the same place. The present split of upper arm and forearm is near a flat best. Only a shorter wrist is attractive (stop). Its mass rule is optimistic: the whole wrist part is scaled.

### (e) Wall thickness

- **Model.** Only the machined tube scales: 0.20 of 0.72 kg of the upper arm, 0.43 of 0.72 kg of the forearm. Beam: `stress = M c / I`, bend `= F L^3 / (3 E I)` for two tubes, `f1 = sqrt(k / m) / 2 pi`; I scales with the wall.

| Wall, both tubes | kg | load | endless, typ. | stop | stress (safety to 276 MPa) | bend at 2 kg, weak / strong axis | first frequency |
|---|---|---|---|---|---|---|---|
| × 1 (about 2.8 mm) | 0 | 0 | 0 | 0 | 25 MPa (10.9) | 1.2 / 0.2 mm | 13.3 Hz |
| × 0.7 (2.0 mm) | −0.19 | +2 % | +4 % | −4 % | 36 MPa (7.7) | 1.7 / 0.3 mm | 11.1 Hz |
| × 0.5 (1.4 mm) | −0.31 | +4 % | +6 % | −5 % | 50 MPa (5.5) | 2.4 / 0.4 mm | 9.4 Hz |
| × 2 (5.6 mm) | +0.63 | −8 % | −13 % | +11 % | 13 MPa (21.9) | 0.6 / 0.1 mm | 18.8 Hz |

Strength is not the limit. Bending is small beside the give of the position controller under the same 2 kg (71 mm). Nearly all the gain comes from the **forearm** wall. Thin walls also need a check of bolts, bearing seats, local dents and machining; that is not done here. Earlier text ("+5 % load for −30 % wall mass") scaled the whole structure and is too high.

### (f) Place of the motors, belt and linkage

| Change | $ | kg | load | endless, p10 / typ. | stop | push / shoulder push |
|---|---|---|---|---|---|---|
| elbow motor on the upper arm | +60 | +0.05 | +6 % | +37 / −4 % | −9 % | 0 / 0 |
| elbow motor on the base side, no belt parts or extra loss | 0 | +0.05 | +21 % | +141 / +12 % | −17 % | −14 / +107 % |
| the same, belt, extra loss 0 / 5 / 10 / 20 % | +60 | +0.35 | +21 / +21 / +20 / **0 %** | typ. +12 / −1 / −15 / −42 % | −17 / −16 / −13 / **+24 %** | −14 / +107 % |
| the same, linkage, elbow range 28 to 153° | +80 | +0.30 | +21 % | +140 / +11 % | −17 % | −14 / +107 % |
| wrist motors at the elbow | +90 | +0.15 | +11 % | +116 / **+40 %** | −14 % (typ. −18 %) | +10 / 0 % |
| the same, extra loss 5 / 10 / 20 % | +90 | +0.15 | +11 / +8 / −5 % | typ. +34 / +27 / +11 % | −7 / +3 / +40 % | +10 / 0 % |
| the same, 0.4 kg more parts on the forearm | +90 | +0.55 | +4 % | typ. +34 % | −7 % | +10 / 0 % |
| only motor 4 at the elbow | +40 | +0.05 | +2 % | +32 / +11 % | +4 % | +10 / 0 % |

- "Extra loss" comes on top of the 5 % and 0.1 N m that every moved motor already pays. The linkage has no extra loss (ASSUMED) and costs reach: 37.1 instead of 39.8 % of the places.
- Belts to joints 5 and 6 run over joint 4, so their motors also load joint 4. All four sign cases were calculated: the load stays at +11 %, the stop changes from −14 to between −12 and −14 %.
- **Stretch** (`20261223-152311_study-example`): `k = 2 EA r^2 / L`. Belt to the elbow (EA 287,775 N, L 213 mm, r 30 mm): 2,430 N m/rad, 0.8° and 8 mm at the tool at 34 N m. Belt to joint 4 (L 228 mm, r 20 mm, ASSUMED): 1,010 N m/rad, 0.7° and 3.4 mm at 11.9 N m; pull 595 N. Small beside the controller, not small for a precise job.

### (g) Spring at the shoulder

- **Model.** `tau_spring = K sin(q2 + c)`, fitted to the weight torque of the arm with 0, 1 or 2 kg in the hand: K = 9.8, 14.3, 19.1 N m.

| Change ($40, ASSUMED) | load | endless, typ. | stop | push / shoulder push |
|---|---|---|---|---|
| spring for 1 kg, friction 0 | +21 % | +25 % | −18 % | 0 / 0 |
| the same, friction 0.5 N m | +21 % | +25 % | −18 % | **+27 / +68 %** |
| the same, friction 2.9 N m | +21 % | +25 % | −18 % | +77 / +397 % |
| base-side elbow (belt) + spring | +20 % | −15 % | −14 % | +22 / +248 % |

The value of K matters little for load. Friction costs touch, not load. The spring and the base-side elbow do the same job; the second one adds nothing.

### Ranking with uncertainty

- **Method.** 60 draws; the same errors for the reBot and the changed arm. ASSUMED ranges, one factor for each motor type: peak 0.9 to 1.1, rated 0.8 to 1.1, rotor inertia 0.5 to 2, friction 0.3 to 1.5; extra belt loss 5 to 20 %; spring friction × 0.4 to 2; price of added parts × 0.5 to 2. Stop on every fifth task, 60 cycles. Runs `study-draws-0` to `-3`, `20261223-152013_study-ranking`.
- Median change (5 to 95 % of the draws). "Per $100", "per kg": % gain of load.

| Single change | $ | load | endless, typ. | stop | load per $100 | load per kg |
|---|---|---|---|---|---|---|
| spring | +40 | +22 (1 to 44) | +19 (6 to 34) | −16 (−30 to −4) | 51 | no moving mass |
| J2 N 13.5 | 0 | +22 (1 to 44) | +17 (6 to 24) | −15 (−29 to −3) | no price known | 195 |
| linkage, base-side elbow | +80 | +22 (1 to 42) | +8 (2 to 12) | −15 (−28 to −4) | 25 | 72 |
| J2 DM-J8009P | +156 | +19 (0 to 43) | +19 (6 to 34) | −13 (−30 to 0) | 12 | 62 |
| belt, base-side elbow | +60 | +12 (1 to 32) | −27 (−54 to −6) | −4 (−17 to **+26**) | 17 | 35 |
| wrist motors at the elbow | +90 | +11 (3 to 13) | **+37** (15 to 98) | −13 (−17 to −9) | 11 | 75 |
| elbow motor on the upper arm | +60 | +6 (1 to 8) | −9 (−14 to +2) | −8 (−10 to −2) | 9 | 124 |
| walls × 0.7 | 0 | +2 (0 to 3) | +4 (0 to 7) | −3 (−5 to −1) | no price known | lighter |
| J4 N 12.5 | 0 | −1 (−1 to +1) | −2 (−4 to +13) | −4 (−19 to +1) | – | – |
| J3 AKE80-8 | +101 | 0 (−6 to +1) | +10 (−16 to +23) | 0 (−1 to +31) | 0.5 | lighter |

- **Meaning.** Order for load: relieve or strengthen J2 (spring, ratio, linkage, larger motor: the same +20 %, because then J4 stops the gain). Order for work over hours: wrist motors at the elbow first, then spring or J2 torque. The wide range of the J2 changes probably comes from the ratio of the real peak torques of J2 and J4, which are varied separately (not tested on its own). The belt is the only one of the top changes that can make things worse.
- **Limits.** The loss of the wrist transmission is not in the draws; above about 10 % extra loss its benefit for the stop is gone (table f).

## S3. Which changes add up?

- **Runs.** `20261223-151420_study-pairs-pairs` (34 pairs), `20261223-151509_study-pairs-sets` (16 sets). The sets were chosen after S2 was seen. No search. Middle values of all assumed numbers.

| Set | $ | kg | load: together (sum of singles) | endless, typ. | stop, p90 |
|---|---|---|---|---|---|
| spring + J4 N 12.5 | +40 | +0.04 | **+39 %** (+20) | +24 (+23) % | −35 (−23) % |
| J2 N 13.5 + J4 N 12.5 | 0 | +0.15 | **+39 %** (+20) | +20 (+20) % | −33 (−21) % |
| linkage + J4 N 12.5 | +80 | +0.34 | **+39 %** (+20) | +9 (+9) % | −33 (−22) % |
| belt + J4 N 12.5 | +60 | +0.39 | +20 % (+19) | −17 (−17) % | −14 (−18) % |
| wrist + spring | +130 | +0.15 | +23 % (+32) | +58 (+64) % | −27 (−32) % |
| spring + belt | +100 | +0.35 | +20 % (**+41**) | −15 (+10) % | −14 (−31) % |
| spring + J2 N 13.5 | +40 | +0.11 | +21 % (**+41**) | +25 (+46) % | −19 (−35) % |
| wrist + spring + J4 N 12.5 | +130 | +0.19 | **+40 %** (+31) | **+71** (+63) % | **−40** (−36) % |
| wrist + linkage + J4 N 12.5 | +170 | +0.49 | +40 % (+31) | +59 (+49) % | −44 (−35) % |

**About the same price** (J1 becomes an RS00, −$114): wrist + spring + J4 N 12.5 + J1 RS00: +$16, load 3.31 kg (+40 %), endless typical 2.41 kg (+71 %), stop 96 mm (−34 %), same reach. Spring + J4 N 12.5 + J1 RS00: −$74, load +39 %, endless +24 %, stop −25 %.
With catalogue motors only: wrist + spring + J1 RS00: +$16, load +23 %, endless +58 %, stop −27 %.

In the draws, wrist + spring + J4 N 12.5 has more load and a shorter stop in all 60: load +41 % (18 to 66), endless +66 % (39 to 136), stop −39 % (−48 to −34).

- **Meaning.** Three rules. (1) Changes for the *same* joint cancel: spring, larger J2 motor, J2 ratio and base-side elbow are alternatives; choose one. (2) Changes for the *next* limiting joint multiply: J4 N 12.5 alone gives −1 %, after relief of J2 it gives +18 points. (3) A saving is free only as long as that joint does not limit: J1 RS00 costs nothing on the reBot, but with spring + J4 N 12.5 the stop goes from 94 to 108 mm.
- **Limits.** J4 N 12.5 is not a product; the price of a change of ratio is unknown, so these sets are not yet at equal price. The spring and the moved wrist motors have ASSUMED prices and no drawing.

## S4. One pose by hand

Task 2128: tool forward, 0.62 m from the base, 0.03 m high; the shoulder limits it at 2.36 kg, the same as the 90 % value. The arm turns in the shoulder only. Run `20261223-152311_study-example` (all parts with mass and lever in table `parts`).

| Step | By hand | hand | program | MuJoCo |
|---|---|---|---|---|
| 1 own weight at the shoulder | sum of mass × 9.81 × level distance, 8 parts, 4.88 kg | 11.35 N m | 11.36 | 11.36 |
| 2 load | 2 × 9.81 × 0.600 | 11.77 N m | 11.77 | 11.77 |
| 3 acceleration 2 m/s² | (0.435 + 0.745 + 0.012 kg m²) × 2 / 0.6 | 3.97 N m | 4.14 | 4.14 |
| 4 together | 11.35 + 11.77 + 3.97 | 27.09 N m | 27.27 | 27.27 |
| 5 largest load | (30.6 − 12.84) / 7.126 | 2.49 kg | 2.47 | 2.47 |
| 6 joint 4, still, 2 kg | 1.83 + 2 × 9.81 × 0.281 | 7.34 N m | 7.35 | 7.35 |
| 7 motor choice | 27.1 / 0.85 = 31.9 N m peak: RS06 (36, $239), DM-J8009P (40, $395), AK10-9 (53, $895) | RS06 | – | – |
| 8 ratio 9 → 13.5 | 36 × 1.5 × 0.9 | 48.6 N m | 48.6 | – |
| 8 speed for 1 m/s | 1 / 0.6 × 60 / 6.283 | 15.9 rpm | 15.9 | 15.9 |
| 9 heat: half the time 2 kg, half empty | √((23.12² + 11.35²) / 2) | 18.2 N m | 18.2 | 18.2 |
| 9 endless load, rated 11 | own weight 11.35 > 11 | 0 kg | 0 | 0 |
| 9 the same, N 13.5 (rated 14.85) | (√(2 × 14.85² − 11.35²) − 11.35) / 5.886 | 1.07 kg | 1.07 | 1.07 |
| 10 shortest stop, shoulder only, 1 m/s down | ω² I / (2 (30.6 − 23.12)) × 0.610 m | 135 mm | 141 | 132 |
| 10 stop with the position controller, worst direction | – | – | 204 mm | 185 |

- **For a layman.** The arm holds 4.9 kg of itself before it holds anything else. In this pose its own weight alone is more than the shoulder motor can carry all day.
- **Limits.** The hand calculation leaves out the own inertia of each part (inertia −11 %, sum of torques −0.7 %). Masses and levers come from the model, so only the formulas are independent.

## Checks

Runs `20261223-151303_study-check` (7 arms) and `20261223-152427_study-check-best` (the 7 best changes and sets).

| Check | Second way | Result |
|---|---|---|
| joint torques, 200 random motions an arm | MuJoCo inverse dynamics | largest difference 2 × 10⁻⁸ N m |
| load, 60 tasks an arm | load put on the tool in MuJoCo; the worst motor must be exactly at its limit | 0.00 % |
| effective torque, 20 cycles an arm | MuJoCo, four times finer steps | within 0.06 % |
| endless load | put back into the RMS formula | rated torque, 0.00 % |
| stop, 60 starts an arm | full simulation in MuJoCo with the same controller and torque limit | median within 0.5 %; 5 to 95 % of the starts within about −7 to +10 %; largest 13 % |

The stop program keeps inertia and weight fixed during the stop; that is its error. The 90 % value of many tasks is better than one single stop. MuJoCo gets the same masses, inertias, coupling, friction and limits. The checks prove the programs, not the data.

## What is assumed or weak

1. **Data.** Friction and rotor inertia of most motors are estimates. Rated torque depends on cooling in the real housing. No motor was measured here.
2. **Price and mass of added parts.** Belt $60, linkage $80, spring $40, wrist belts $90, motor 4 belt $40; 0.30 kg belt parts, 0.25 kg linkage. All ASSUMED, no quotes, no drawings.
3. **Ratios.** The best sets need a J4 (or J2) motor with a ratio that nobody sells. Gear strength at the higher torque is not checked.
4. **Wrist motors at the elbow.** Three belts, two of them over joint 4 and with a change of axis direction, have to fit in the forearm. Not designed. Good only below about 10 % extra loss.
5. **Spring.** Stop and touch include its friction; its own mass, the end stops and the case of a broken spring are not included.
6. **Job.** No offset load, no tool torque, no pressing. So "J1, J5, J6 are too large" holds for this job only. J1 is loaded only by the turn of the base.
7. **Speed.** Torque does not fall with speed in the model; the share of starts over rated speed shows where this matters.
8. **No collisions** between arm, belts, linkage and table. No fatigue, no bearing life, no backlash.
9. The candidates for draws and sets were chosen after the single results were seen.

## The chain in one view

real job → `study_job.yaml` → S1: heat before peak, J2 first → S2: four different ways to help J2, all +20 % → S3: choose one, then help J4; pay for it with a smaller J1 → next: quotes, drawing and a measured motor (rated torque in the housing, friction, transmission loss) before any claim.

Record keeping: `20261223-145932_study-changes-lengths` is an incomplete run (stopped by me after 7.5 minutes, too slow) without results; do not cite it. The first places run (`20261223-145728`) was deleted by me and replaced by `20261223-145813`, which holds the same changes and two more. `20261223-152223_study-example` has a small error in the levers (measured along x, not square to the shoulder axis); use `-152311`.

## Part A of version 4: the chain closed with real cases

Runs: `20261223-153425_study-robot-match` (robots), `-153433_study-mount` (height of the base), `-155137_study-case-light`, `-154255_study-case-lathe`, `-154351_study-case-sanding` (cases), `-154421`, `-153506_study-case-check` (MuJoCo with drawn items), `-155019_study-case-sample` (other samples), `-154914_study-case-summary` (60 draws), `-155259_study-margin` (breaking points), `-154149_study-changes-final`, `-154222_study-check-final` (sets with DM-J4340P). Older runs of the same cases: `-153112`, `-154027`, `-153303`, `-153233`, `-153954`.

- **Changes against S2 and S3.** (1) DM-J4340P at J4, a motor on sale, does nothing alone (-2 % load) but +50 % together with the spring (sum of both alone: +19 %). S3 did not contain this pair; "the best sets need a ratio that nobody sells" is no longer true. (2) Set A = spring + J4 DM-J4340P + J1 RS00 (-$24): load 3.53 kg. Set B = A + wrist motors at the elbow (+$66): 4.05 kg. (3) After relief of the shoulder the elbow motor (J3) is the critical one: the claim falls at 89 % of its peak or 80 % of its rated torque.
- **Heat.** The program and MuJoCo agree (median 0.6 to 0.9 %, largest 4.9 %). Waiting in a cool pose lifts the reBot from 12 to 86 % of the stations at 15 s.
- **Difference to the quick check of the coordinator** (reBot 3 % at 5 s, 24 % at 15 s waiting at the pick place): ten other samples of 120 cycles give 0 to 3 % and 10 to 22 %, main run 1 % and 12 %. So most of the difference can be the sample; 24 % lies just outside. For the wrist + spring + J4 N12.5 + J1 RS00 set: 78 to 88 % and 100 % against 88 % and 100 %.
- **Weak.** The stop with DM-J4340P: its speed limit is not in the stop model. Touch gets worse (push 5.4 to 8.4 N) for set A.

## Addition for version 5 (after review 3)

The main case now has a base 0.2 m above the table (`tools/study_job_bench.yaml`). These notes above still hold for the simple job with the base at the table. New programs: `study_reach.py` (reach by direction and repairs), `study_dir.py` (load, heat, stop by direction; `final` = new places), `study_sure.py` (wider errors, breaking points), `study_byhand.py`, `study_sketch.py`. Results and run names: report version 5, Sections 8 and 9 and Appendix F. The lathe case with 3.5 kg, the 80 N push and the "97 % of the draws" are withdrawn.

## Addition for version 6 (after review 4)

The jaw angle was missing in every reach number before. "Turned mount: 95 %" is right for any jaw angle (round parts, suction) only; with a given jaw angle it is 64 % (mean of six angles) and 5 % for all six. `study_jaw.py` searches mounts with a given jaw angle; `study_mounts.py` gives load, heat, stop, touch and breaking points on the long mount (75°, base 0.3 m, links x 1.3) and with a 7th motor. Results: report version 6, Sections 8.1, 8.6 to 8.10, 9.4.
