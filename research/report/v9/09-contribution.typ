#import "lib.typ": *
= Contribution and falsifiable claim <sec:claim>

#startbox[Which elements of this work are new, and which observation would refute its main result?][The results of @sec:results and the open questions of @tab:choices.]

== Relation to existing knowledge

Larger motors, modified gear ratios, belts, linkages, springs, motors close to the base, thinner walls, the selection of motors from a catalogue, and the concurrent design of an arm and its controller are all known (@sec:related). The governing equations are standard, and the use of a folded idle pose is an obvious measure.

The closest works differ in their objective. Zhou, Bai and Hansen select motors and gearboxes from a catalogue in order to minimize the mass @zhou2012. Stein et al. optimize the motors and motions of a six-joint arm for a _set_ of tasks, so that design for several tasks is not new either; they design the motor itself, whereas catalogue motors, springs, links and the mount are treated here @stein2023. A patent describes collaborative arms with a gear ratio of 25:1 or less at the main joints @lowratiopatent; low ratios for safety are therefore known.

== Innovation and contributions <sec:innovation>

The innovation of this work is not a component. It is *a method that begins with documented work and ends with the motor of each joint, and that states the result in a form that can be refuted*. Each element has predecessors; the _combination_ of the following four was not found in the search:

+ *Order of design decisions.* Reachability by tool orientation is evaluated first, the mount second, and the motors last. Most of the studies examined vary one or two design variables and fix the others (@sec:related). The calculation shows why the order matters: the long mount raises reachability with the tool down from 38 to 92 %, but reduces the share of stations within the rated torque from 69 to 28 %.
+ *Joint-by-joint allocation with an interaction rule.* Changes that relieve the same joint are interchangeable; changes that relieve the next limiting joint reinforce each other. The rule explains why a spring at the shoulder and a higher gear ratio at joint 4 alone achieve 53 and 17 %, whereas set A achieves 100 % of the outer target poses.
+ *Payload as a share of real work.* The payload is not stated as one number, but as the share of target poses and of stations in which it can be handled, with the item masses of real orders, a cycle time and a thermal limit.
+ *A claim with a limit of refutation.* The peak torque of a single motor of about \$200 decides on the main claim (@sec:refute).

@tab:innovation connects each limitation found in the survey with the corresponding contribution and its status.

#figure(placement: auto,
  [#show table: set text(size: 7.8pt)
  #table(
    columns: (1.45fr, 1.35fr, 1.75fr, 1.75fr, 1fr),
    align: left,
    inset: (x: 3.5pt, y: 3.5pt),
    table.header(table.hline(), [*Limitation of existing arms*], [*Known solution*], [*Contribution of this work*], [*Result*], [*Status*], table.hline(stroke: .5pt)),
    [Light arms do not satisfy case 1 (1 of 23)], [heavier arm; larger motors], [allocation of motor, gear ratio and spring to each joint], [3 kg in 7 → 100 % of the outer poses; own mass about 7 kg (estimate) instead of 6.7 kg], [calculated],
    [Reach stated as one number], [workspace diagrams], [reachability by tool orientation and jaw angle], [tool down: 38 → 92 % with the long mount], [calculated; collisions not checked],
    [Payload without duration (64 of 69 arms)], [manufacturer-specific definitions], [thermal limit with real item masses and cycle times], [stations at 15 s: 69 → 100 %, idling in a low-torque pose], [calculated; housing temperature unknown],
    [Light arms without stopping data (24 of 25)], [tables of heavier arms], [stopping distance as a result of the design], [183 → 129 mm with 2 kg from 1 m/s], [calculated],
    [Requirements of design studies often not traced to real work], [assumed tasks], [requirements with source, stored in task files], [seven tasks, three cases], [completed; reach and gripper mass assumed],
    [Closed designs and data], [open hardware], [open data on 69 arms, scripts and recorded runs], [every principal statement with a run or source], [completed],
    table.hline(),
  )],
  caption: [From the limitations of existing arms to the contributions of this work. Results: baseline compared with set A on the long mount (@tab:check); base height 0.2 m for the baseline and 0.3 m for the long mount. Own mass: the model gives +0.25 kg for the moving parts; the assumed spring (+0.3 kg) and the smaller motor at joint 1 (−0.3 kg) cancel; the bracket for the higher base is not included.],
) <tab:innovation>

*A data sheet for lightweight arms.* As a practical contribution, @tab:sheet proposes five values that a manufacturer of a lightweight arm should publish, each with its conditions. The entries for the arm under study are calculated and serve as an example; they are to be replaced by measured values (@sec:plan).

#figure(placement: auto,
  [#show table: set text(size: 8pt)
  #table(
    columns: (1.5fr, 2.6fr, .9fr, 1.1fr, 1.3fr),
    align: left,
    inset: (x: 3.5pt, y: 3.5pt),
    table.header(table.hline(), [*Quantity*], [*Condition to be stated*], [*Baseline*], [*Set A, long mount*], [*Found for existing arms*], table.hline(stroke: .5pt)),
    [Usable reach], [share of target poses with the tool down, 0.30–0.50 m, specified jaw angle], [38 %], [92 %], [not recorded],
    [Payload], [share of outer poses in which 3 kg, including gripper, can be moved], [7 %], [100 %], [one number: 63 of 69],
    [Continuous work], [share of stations within the rated torque, one item every 15 s], [69 %], [100 %], [any duration: 5 of 69],
    [Stopping distance], [90 % value, 2 kg, tool speed 1 m/s], [183 mm], [129 mm], [any stopping data: 13 of 69],
    [Contact threshold], [force at the tool that moves the arm], [5.8 N], [6.6 N], [not recorded],
    table.hline(),
  )],
  caption: [Proposed data sheet for lightweight arms, with calculated values for the arm under study (@tab:check).],
) <tab:sheet>

*Unfavourable results are part of the contribution.* The same changes are evaluated for a lifting cell and for sanding, where they are insufficient or detrimental. Set A also raises the contact threshold and the price. It is therefore not a better arm in general, but one that is better suited to case 1.

*What is not claimed.* The survey does not show that a light arm with these properties is impossible to purchase: the BIG YAM satisfies case 1 according to the values of a reseller, and measured data for it could make the modification of the reBot unnecessary for users. Transfer of the rules to other light arms is expected, because several of them use motors of the same type, but it was not examined.

*Novelty.* No comparable study of a lightweight low-cost arm was found. This statement is limited by the scope of the search. The closest known work, by Park and Asada, is known to us only from its abstracts and must be read in full before a claim of novelty is made in a thesis or publication.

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

*Exclusions.* The claim does not include the price (set A costs \$15 to \$151 more than the original motors, and no quotation exists for the longer links), the shorter stopping distance (@sec:stop), or operation at 6 s. For operation at 6 s, the result for set B is not robust (@sec:new).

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

Once the shoulder is relieved by the spring, the *elbow motor* becomes the critical component. The claim can therefore be refuted by a bench test of a single motor with a price of \$168 to \$210 (@tab:motorprices).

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

#endbox[The innovation is a method and not a component: the order of the design decisions, the joint-by-joint allocation with an interaction rule, the payload as a share of real work, and a claim that can be refuted. The claim refers to the long mount and set A with a specified jaw angle; the elbow motor can refute it.][Runs `-165947`, `-170858` and `-171216`. The first two rows of @tab:margin can be tested by anyone with an RS06 motor and a torque sensor.][A list of tests, ordered by their value for the decision.]
