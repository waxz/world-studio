#import "lib.typ": *
= Contribution and falsifiable claim <sec:claim>

#startbox[Which elements of this work are new, and which observation would refute its main result?][The results of @sec:results and the open questions of @tab:choices.]

== Relation to existing knowledge

Larger motors, modified gear ratios, belts, linkages, springs, motors close to the base, thinner walls, the selection of motors from a catalogue, and the concurrent design of an arm and its controller are all known (@sec:related). The governing equations are standard, and the use of a folded idle pose is an obvious measure.

== Contributions

+ *Traceability from application to motor.* Every requirement has a source or is marked as assumed, and is stored as an entry in a task file. If an entry changes, all calculations can be repeated.
+ *Comparison of all design variables for one arm on the same task.* It distinguishes interchangeable changes, which relieve the same joint, from mutually reinforcing changes, which relieve the next limiting joint.
+ *Evaluation of reachability by tool orientation before strength.* The sequence of mount first and motors second follows from the task and not from the arm.
+ *Thermal load as a design objective with a realistic distribution of items*, separated from the improvement that is obtained by the idle pose alone.
+ *Documentation of unfavourable cases.* The same changes are evaluated for a lifting cell and for sanding, where they are insufficient or detrimental.
+ *Numerical limits that can be refuted by a bench test* (@sec:refute).

No comparable study of a lightweight low-cost arm was found. This statement is limited by the scope of the search. The closest known work, by Park and Asada, is known to us only from its abstracts and must be read in full before a claim of novelty is made in a thesis or publication.

#block(breakable: false)[
== Main claim

The claim is intended to test hardware changes in isolation. Both arms therefore use the same *long mount* (gripper at 75°, base 0.3 m above the table, both links 30 % longer) and the same low-torque idle pose, and differ only in motors and spring.

#block(stroke: .8pt + rgb("#444"), inset: 10pt, width: 100%, breakable: false)[
  *Claim.* For new, randomly drawn tasks of case 1:
  + *Reachability.* With the long mount, the arm reaches at least *90 %* of the target poses with the *tool pointing down*, 0.30 to 0.50 m from the axis and up to 0.70 m above the table, with a *specified jaw angle*. The value is the mean over all angles; for the least favourable angle it is lower.
  + *Payload.* With set A (spring at the shoulder, DM-J4340P at joint 4, RS00 at joint 1), the arm carries *3 kg* (a 2 kg item and a 1 kg gripper) in at least *90 %* of the outer target poses that it reaches. With its original motors on the same mount, it does so in *fewer than half* of its outer target poses.
  + *Thermal load.* At one item every *15 s*, set A stays within its rated torque in at least *90 of 100 stations*, and in at least *20 more stations* than the arm with its original motors, which uses the same low-torque idle pose.
]
]

The calculation yields: (1) 92 %, and 70 % for the least favourable angle; (2) 100 % compared with 3 %; (3) 100 % compared with 28 %. The claim refers to freely accessible target poses; deep crates are excluded. Closer to the base, at 0.40 to 0.50 m with the tool pointing down, the original motors already carry 3 kg in 78 % of the target poses, so that the increase in payload is relevant mainly in the outer zone. // run 165947, 170858

*Alternative mounts.* With the _seventh motor_, part 1 holds for every jaw angle, and parts 2 and 3 are also satisfied in the calculation (100 compared with 1 %; 100 compared with 45 %). With the _rotated mount_, which has the original links, part 1 holds *only for round parts and suction grippers*.

*Status of the limits.* The numerical limits of the claim were set after the results were known, and the sets were also defined after the first results. The selection rule for the mount was fixed before the corresponding run. The calculation can therefore not confirm the claim; confirmation requires a test.

*Exclusions.* The claim does not include the price (no public price was accessible for the 48 V motor, and no quotation exists for the longer links), the shorter stopping distance (@sec:stop), or operation at 6 s. For operation at 6 s, the result for set B is not robust (@sec:new).

== Limits of refutation <sec:refute>

To identify the critical parameters, one value at a time was reduced until the payload or the thermal criterion fell below 90 % (@tab:margin).

#figure(
  table(
    columns: (2.3fr, 1.2fr, 1.2fr, 1.2fr, 1.5fr),
    table.header(table.hline(), [*Parameter and value below which set A fails*], [*Long mount*], [*Seventh motor*], [*Original gripper*], [*Assessment*], table.hline(stroke: .5pt)),
    [Peak torque of the *elbow motor* RS06 (data sheet 36 N m)], [*92 %: 33 N m*], [89 %: 32 N m], [88 %: 32 N m], [most critical parameter],
    [Rated torque of the *elbow motor* in the housing of the arm (11 N m)], [*85 %: 9.4 N m*], [82 %: 9.0 N m], [80 %: 8.8 N m], [heat dissipation in a closed housing may be lower than on the manufacturer's test plate],
    [Peak torque of the shoulder motor], [80 %: 29 N m], [81 %: 29 N m], [75 %: 27 N m], [moderate margin],
    [Peak torque of the DM-J4340P], [42 %], [53 %], [53 %], [large margin],
    [Torque of the spring; rated torque of the other motors], [not above 40 %], [not above 41 %], [not even at 40 %], [not critical],
    table.hline(),
  ),
  caption: [Limits of refutation for set A, one parameter varied at a time. Runs `20261223-171216_study-mounts-sure`, `-163402_study-sure`.],
) <tab:margin>

Once the shoulder is relieved by the spring, the *elbow motor* becomes the critical component. The claim can therefore be refuted by a bench test of a single motor with a price of \$239.

Three further parameters are relevant:

- *Gripper mass.* On the long mount, set A carries a 2 kg item in 85 % of the outer target poses with a gripper of 1.5 kg, and in 55 % with a gripper of 2 kg. A low gripper mass is therefore a precondition.
- *Permitted share of the peak torque*, nominally 85 %. At 80 %, set A still carries 3 kg in 95 % of the outer target poses; at 75 %, in 81 %.
- *Acceleration.* At 3 instead of 2 m/s², the share is 88 %, and at 4 m/s² it is 64 %.

== Predefined decision rule

The original motors are tested first on the long mount. The motors and the spring are then replaced, and the same arm is tested again in the same 12 outer positions and at the same three stations. The stations are selected so that, according to the calculation, both arms satisfy the thermal criterion at one of them and only set A at the other two.

- *Upheld:* the elbow motor exceeds both limits for the long mount with the lower bound of the 95 % interval; _and_ the arm reaches at least 27 of 30 marked positions, each with its own randomly drawn jaw angle; _and_ set A carries 3 kg in at least 11 of the 12 positions, and the original motors in at most 5; _and_ set A stays below its temperature limit at all three stations for 4 hours, and the original motors do not at two of them.
- *Refuted:* one motor value lies below its limit with the upper bound of the interval; or the arm reaches fewer than 24 of 30 positions; or set A carries 3 kg in fewer than 9 positions; or the original motors perform as well as set A in payload _or_ thermal load.
- *Undecided:* all other outcomes. In this case the measured values are reported and the claim is not maintained.

Three stations cannot demonstrate a share of 90 %. They test whether the thermal calculation is correct in both directions, that is, at stations for which it predicts compliance and at stations for which it predicts overheating.

#endbox[The contribution is the traceable comparison of all design variables for one task, not an individual design change. The claim refers to the long mount and set A with a specified jaw angle; the elbow motor can refute it.][Runs `-165947`, `-170858` and `-171216`. The first two rows of @tab:margin can be tested by anyone with an RS06 motor and a torque sensor.][A list of tests, ordered by their value for the decision.]
