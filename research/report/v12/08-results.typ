#import "lib.typ": *
= Results <sec:results>

#startbox[Which modification removes the deficiency in reachability? Which joints limit the arm, and which changes relieve them? Do the resulting configurations satisfy requirements R1 to R6?][The performance measures of @tab:measures, all calculated.]

The results are presented in the order in which the limitations arise: reachability, payload and thermal load.

== Reachability with the tool pointing down [S] <sec:repair>

With its base raised by 0.2 m, the baseline arm reaches 38 % of the target poses of requirement R6 (tool down, 0.30 to 0.50 m from the axis). *This value is determined by geometry and cannot be changed by motors, springs or gear ratios.* The upper arm and the forearm have a length of 0.24 m each. The distance from joint 4 to the tool tip is 0.29 m and must be oriented vertically, so that joint 4 must be located 0.29 m above the part. For parts on a raised shelf level, this position lies outside the range of the two links.

*Jaw angle.* Position and tool direction do not fully define a grasp with a parallel gripper; the jaws must also be aligned with the part. Round parts and suction grippers accept an arbitrary angle (*R6a*), whereas boxes require a specified angle (*R6b*). Six jaw angles in steps of 30° are therefore examined; a rotation by 180° yields the same grasp. With the original gripper, joint 6 rotates the jaws freely and both measures coincide. With a gripper mounted at 90°, this is no longer the case, and the range of joint 5 is limited to ±90°.

#figure(
  image("../figures/v7_repair.svg", width: 100%),
  caption: [Reachability with the tool pointing down. Numbers at the right: arbitrary jaw angle, specified jaw angle (mean of six), and all six jaw angles. Runs `20261223-165833`, `-165947`, `-170057_study-jaw-grid-…`.],
) <fig:repair>

Changes of *base height, wrist length or joint range alone* do not satisfy the requirement. A *gripper mounted at 90° with a base height of 0.3 m* (the _rotated mount_) reaches 95 % for an arbitrary jaw angle, because the distal links can remain horizontal (@fig:sketch). For a specified jaw angle, the share is only 64 % (33 to 71 %, depending on the angle), and for all six angles 5 %. *This mount is therefore suitable for round parts and suction grippers, but not for boxes.*

#figure(
  image("../figures/v7_sketch.svg", width: 72%),
  caption: [Effect of a rotated gripper on reachability, side view, for a target 0.45 m from the axis at a height of 0.35 m with the tool pointing vertically down. Blue: links. Green: gripper. Run `20261223-163806_study-sketch`.],
) <fig:sketch>

*Modifications for a specified jaw angle (R6b).* A fixed grid was evaluated: gripper angles of 0, 30, 45, 60, 75 and 90°; base heights of 0.2 to 0.5 m; both links in original length or extended by 10, 20 or 30 %; a shorter wrist; joints 4 and 5 with a range of ±120° (assumed to be feasible); motor 6 relocated behind the bracket, so that it again rotates the jaws; and a seventh motor at the gripper. The effort of each modification was rated in points before the run: bracket 1, relocation of motor 6 1, different wrist or joint range 2, new links 2, seventh motor 3, base height 0. The variant with the fewest points that reaches 90 % is selected. Among variants with equal points, the one with the highest reachability over the entire case 1 with a specified jaw angle is preferred.

- *Two points or fewer: requirement not satisfied.* The best variant retains the original gripper orientation, with a base height of 0.4 m and links extended by 30 %. It reaches 89.6 % for every jaw angle, and 86 % on new target poses, and thus fails narrowly. It is also the most suitable variant for deep crates, because the wrist remains above the part. However, only 25 % of the target poses with forward orientation are reached.
- *Three points: the _long mount_ is selected.* Gripper at 75°, base height 0.3 m, both links extended by 30 %. R6b is *92 %* (70 to 100 % for the individual angles, 60 % for all six), and 89 % of the entire case is reached. A gripper angle of 60° yields nearly the same result.
- *Four points: the _seventh motor_.* Gripper at 90°, base height 0.3 m, original links. R6b is *92 % for every jaw angle*, and 80 % of the entire case is reached.

According to the selection rule, the long mount is preferred. The seventh motor is the better alternative if parts occur at all angles and new links are to be avoided. On new target poses, the two variants reach 92 % and 90 %, respectively. Both satisfy the requirement with little margin. // runs 170319 job, 170547 tie, 171059 final

*Limitations of the modified mounts.* With a rotated gripper, the wrist is oriented horizontally close above the part and extends back towards the base, where it can interfere with the wall of a deep crate. A rough estimate from the joint centres indicates interference for walls higher than about 0.10 to 0.13 m above the part [E]. Collisions and cable routing are not checked. With the present construction, the longer links would deflect by about 9 mm with 2 kg; with straight plates and an aluminium tube, 0.9 mm was calculated (@sec:cad). These links are 0.25 kg heavier than lengthened links of the present type, which reduces the payload at full reach by about 0.09 kg. This is not included in the results below.

@sec:demand to @sec:pairs analyse the strength of the arm with a simplified task: a load of 2 kg, no additional gripper, and a base at table height. From @sec:back onward, the cases of @tab:cases are used.

== Joint demand [S] <sec:demand>

#figure(
  image("../figures/v7_demand.svg", width: 100%),
  caption: [Demand of the six joints. Left: a _single_ outer target pose (0.64 m from the axis, 0.26 m above the table, tool forward) with a load of 3 kg; the contributions add up to the value above the bar. Right: a typical pick-and-place cycle of 5 s with 2 kg. Runs `20261223-162623_study-byhand`, `-145538_study-demand`.],
) <fig:demand>

Three findings follow from @fig:demand.

- *Payload is limited by the shoulder (J2)* in 66 % of the outer target poses and by wrist joint J4 in the remaining 34 %. In the pose shown, the shoulder requires 36.4 N m, whereas 30.6 N m are available.
- *Thermal load is the more restrictive limit.* The arm lifts 2.4 kg, but in the typical cycle it can handle only 1.4 kg continuously. Shoulder and elbow require 111 and 106 % of their rated torque, of which more than half is caused by the weight of the arm itself.
- *J1, J5 and J6 are oversized* for this task and use at most 13 % of their rated torque. This holds only for loads on the tool axis, without pressing or screwing.

Relief is therefore required first at J2 and then at J3 and J4, whereas cost can be reduced at J1.

== Effect of individual changes [S] <sec:single>

#figure(
  image("../figures/v7_ranking.svg", width: 100%),
  caption: [Effect of individual changes relative to the baseline arm. Markers: median of 60 draws with random parameter errors. Bars: 90 % range of the draws. The continuous payload refers to the typical cycle of 5 s. Run `20261223-152013_study-ranking`.],
) <fig:rank>

#figure(placement: auto,
  table(
    columns: (1.35fr, 2.9fr, 2fr),
    table.header(table.hline(), [*Variable*], [*Result*], [*Explanation*], table.hline(stroke: .5pt)),
    [Motor, shoulder], [only 2 of 16 alternative motor types increase the payload. The larger DM-J8009P (+\$156): payload +20 %, stopping distance −13 %], [most alternatives are weaker; otherwise J4 becomes limiting],
    [Motor, elbow or wrist], [every heavier motor reduces the payload], [its weight is carried by the shoulder],
    [Motor, base], [a smaller motor (−\$114) has no adverse effect here; a still smaller type increases the stopping distance by 46 %], [J1 rotates the arm, but does not lift],
    [Gear ratio], [shoulder 9 → 11 to 14: payload +21 %. Above 14, only friction increases and speed decreases. No benefit at J1, J3, J5 and J6], [only the shoulder lacks torque],
    [Peak torque +20 %], [shoulder: payload +21 %, continuous payload unchanged], [peak torque determines the payload],
    [Rated torque +20 %], [all motors: payload unchanged, typical continuous payload +53 %], [rated torque determines the continuous payload; improved cooling is more effective than any individual change],
    [Elbow motor on the base side], [linkage: payload +22 %, stopping distance −15 %. Belt: +12 %, −4 %, and in unfavourable draws a _longer_ stopping distance], [the shoulder no longer carries the reaction torque of the elbow motor, but losses reduce the benefit (@sec:elbow)],
    [Wrist motors at the elbow], [payload +11 %, continuous payload +37 %], [0.9 kg are relocated towards the base],
    [Spring at the shoulder], [payload +22 %, continuous payload +19 %, stopping distance −16 %; the contact threshold increases by 27 %], [weight is carried without current; the guide adds friction],
    [Link lengths], [longer links increase reachability (@sec:repair); the payload at the same target pose hardly changes], [the lever arm is determined by the target pose, not by the link],
    [Walls 30 % thinner], [moving mass −0.19 kg, payload +2 %, deflection according to beam theory 1.2 → 1.7 mm, in reality higher (@sec:cad)], [the link plates account for a small part of the mass],
    table.hline(),
  ),
  caption: [Results of the individual changes, simplified task. Runs `20261223-145813` to `-152107`, listed in @sec:data. Values without a range refer to nominal assumptions.],
) <tab:single>
// src: notes_v4_technical.md S2 (a)-(g); wrist motors: 3 x 0.31 kg; J1 weaker motor DM-J4310, AK45-10


Four changes, namely the spring, the larger motor, the higher gear ratio and the base-side elbow motor, relieve the shoulder, and each increases the payload by about 20 %. None exceeds this value, because J4 then becomes the limiting joint.

== Interaction of changes [S] <sec:pairs>

#figure(
  table(
    columns: (2.5fr, 1.2fr, 1.3fr, 1.9fr),
    table.header(table.hline(), [*Combination*], [*Sum of individual effects*], [*Combined effect*], [*Interpretation*], table.hline(stroke: .5pt)),
    [spring + higher shoulder ratio], [+41 %], [+21 %], [same joint: interchangeable],
    [spring + elbow motor on base side (belt)], [+41 %], [+20 %], [same joint: interchangeable],
    [spring + more torque at J4 (ratio 12.5)], [+20 %], [*+39 %*], [next limiting joint: mutually reinforcing],
    [spring + J4 as DM-J4340P (commercial motor)], [+19 %], [*+50 %*], [as above],
    table.hline(),
  ),
  caption: [Change in payload for combinations of two changes. Runs `20261223-151420_study-pairs-pairs` and `20261223-154149_study-changes-final`.],
) <tab:pairs>
// src: J4 J4340P alone -2 % (S2a), spring +21 %

A stronger motor at wrist joint J4 alone does not increase the payload (−2 %), because the shoulder is limiting. Once the shoulder is relieved, the same motor adds a further 29 percentage points. *A change without individual benefit can thus be effective as a second step.* This interaction is the principal reason for considering all joints together.

Based on these interactions, two configurations with commercially available motors were defined:

#block(stroke: .8pt + rgb("#444"), inset: 9pt, width: 100%, breakable: false)[
  *Set A*: a spring at the shoulder (J2), a DAMIAO DM-J4340P at J4 (rated 9, peak 27 N m, gear ratio 40:1), and the smaller RS00 at the base (J1). The cost of motors and spring increases by *\$15 to \$151* (see below). Moving mass +0.07 kg; the spring is mounted on the base (about 0.2 kg of steel, plus guide). \
  *Set B*: set A with the three wrist motors relocated to the elbow and driven by belts. Cost *+\$105 to +\$241*. Moving mass +0.21 kg.
]
// src: run 20261224-032251_study-prices; earlier basis (RS06 239, 24 V motor 175): 40+50-114 = -24; +90 = 66

*Supply voltage and price.* The reBot operates at 48 V. The 48 V version of the DM-J4340P costs \$185 in a shop and \$240 to \$279 on AliExpress (@tab:motorprices). The price of set A follows from three amounts: the spring (\$40, assumed), plus the new motor at J4, minus one RS06; the RS00 removed from J4 is used at J1. With shop prices this gives 40 + 185 − 210 = *+\$15*. If each motor is purchased where it is cheapest, the original arm benefits more, and the difference is +\$57; with all motors from AliExpress it is +\$112 to +\$151. *Set A therefore costs \$15 to \$151 more than the original motors, and set B \$105 to \$241 more.* For set A this corresponds to 1 to 8 % of the price of the arm of \$1,799. At shop prices the difference is smaller than the uncertainty of the assumed spring price; cost neutrality is therefore possible but not demonstrated. The 24 V version would require a voltage converter that can also absorb the energy recovered during braking.

Both sets were defined after the first results for case 1 were known. To reduce the influence of this post-hoc selection, the final evaluation is repeated on new target poses (@sec:new).

== Payload and thermal load in case 1 [S] <sec:back>

In the following, the gripper of 1 kg is always included, the items are drawn from the published distribution, and the base is located 0.2 m above the table.

#hand([one station with the baseline arm and set A])[
  _Target pose:_ 0.64 m from the axis, 0.26 m above the table, tool forward. The item has a mass of 2 kg and the gripper of 1 kg. The shoulder provides 30.6 N m for a short time and 11 N m continuously.

  _Lifting, baseline:_ weight of the arm 11.8 + item and gripper 3 × 9.81 × 0.62 = 18.2 + acceleration 6.3 = *36.4 N m* (rounded contributions). This exceeds 30.6 N m; the requirement is not met. \
  _Lifting, set A:_ weight of the arm 12.0 − spring 14.5 + 18.2 + 6.3 + spring friction 0.5 = *22.5 N m*. The requirement is met.

  _Thermal load, baseline:_ one item with the RMS mass of 0.8 kg every 15 s. During 5 s of motion, the effective shoulder torque is 20.5 N m, followed by 10 s of idle time. If the arm remains in its last pose, it holds 17.9 N m: √((5 × 20.5² + 10 × 17.9²) / 15) = *18.8 N m*, which exceeds the rated torque. In a low-torque pose, the holding torque is nearly zero: √((5 × 20.5² + 0) / 15) = *11.8 N m*, which still exceeds 11 N m. \
  _Thermal load, set A:_ motion 6.5 N m, low-torque pose 0.6 N m: √((5 × 6.5² + 10 × 0.6²) / 15) = *3.8 N m*, well below the rated torque. \
  The complete program, which includes the motion and all six motors, yields for the most heavily loaded motor of this station 119 % of its rated torque for the baseline and 66 % for set A. With set A, the limiting joint is no longer the shoulder but the *elbow*. // run 162623
]

#figure(
  image("../figures/v7_heat.svg", width: 98%),
  caption: [Case 1: share of 200 stations in which no motor exceeds its rated torque. A station is one robot that repeats the same motion throughout the shift. Run `20261223-161432_study-case-bench`.],
) <fig:heat>

*Effect of the idle pose.* If the baseline arm remains in its last pose during idle time, it stays within the rated torque in 9 % of the stations at one item every 15 s. If it moves to a folded _low-torque pose_, this share increases to 69 %. The magnitude of the effect depends on the folding motion, the base height, the mount and the sample of stations; over all calculations, the baseline arm reaches *about 55 to 90 %*. This improvement requires a change of the program only, not of the arm. It is therefore attributed to the program, and only the remaining improvement is attributed to the hardware. // 161432 9->69; samples 162828 62-79; base 0 155019 78-91; draws median 58; turned 54; independent 76 (coordinator)

*Short cycle times.* At one item every 6 s, hardly any idle time remains. The baseline arm satisfies the criterion in 4 % of the stations, set A in 36 %, and set B in 92 %. Set B is effective because it also relieves the elbow and J4.

*Influence of the gripper mass.* If the additional mass at the tool is 0.42 kg instead of 1 kg, the baseline arm satisfies the criterion in 94 % instead of 69 % of the stations at 15 s. A lighter gripper can thus be more effective than a stronger motor. (The integrated gripper of the arm, 0.58 kg, is always included; an additional 0.42 kg corresponds to a total of 1 kg.)

#figure(placement: auto,
  table(
    columns: (2.6fr, .85fr, .9fr, 1.2fr, 1.1fr, 1.1fr, .8fr),
    table.header(table.hline(), [*Configuration (base 0.2 m)*], [*Price, \$*], [*Payload, kg*], [*3 kg, share of outer poses*], [*Stations at 6 s*], [*Stations at 15 s*], [*Contact thresh., N*], table.hline(stroke: .5pt)),
    [Baseline], [0], [2.21], [7 %], [4 %], [69 %], [5.8],
    [Spring], [+40], [2.85], [53 %], [36 %], [100 %], [7.1],
    [Wrist motors at the elbow], [+90], [2.46], [25 %], [26 %], [84 %], [6.3],
    [Base-side elbow, linkage], [+80], [2.85], [51 %], [28 %], [100 %], [4.7],
    [Base-side elbow, belt], [+60], [2.83], [51 %], [16 %], [100 %], [4.7],
    [Larger shoulder motor (DM-J8009P)], [+156], [2.68], [29 %], [35 %], [100 %], [7.0],
    [J4 as DM-J4340P#super[1]], [+50], [2.17], [17 %], [3 %], [65 %], [6.9],
    [Walls 30 % thinner], [0], [2.27], [7 %], [5 %], [73 %], [5.8],
    [Larger shoulder motor + J4 as DM-J4340P#super[1] + small J1], [+92], [2.64], [63 %], [35 %], [100 %], [8.3],
    [Wrist motors at the elbow + spring + small J1], [+16], [2.90], [63 %], [82 %], [100 %], [7.4],
    [*Set A*], [*−24*#super[1]], [*3.56*], [*100 %*], [*36 %*], [*100 %*], [*8.5*],
    [*Set B*], [*+66*#super[1]], [*4.03*], [*100 %*], [*92 %*], [*100 %*], [*8.6*],
    table.hline(),
  ),
  caption: [Case 1 with nominal assumptions and idling in a low-torque pose. None of these changes affects reachability, except the linkage, which reduces it slightly. All prices in this table use the shop prices of 22 December, including \$239 for the RS06. #super[1] Price of the 24 V motor. With the 48 V version and the prices of 24 December, the price of set A is +15 to +151 and that of set B +105 to +241 (@tab:motorprices). Run `20261223-161432_study-case-bench`.],
) <tab:case1>
// src: 161432 cases.csv; wrist+spring+J1 ok_6 81.5; walls 72.5, 4.5

*No individual change satisfies the payload requirement.* The spring, the linkage and the belt each enable a load of 3 kg in about half of the outer target poses. Only the sets with a stronger J4 enable it in all of them.

== Results by tool orientation [S] <sec:dirs>

Since averaging can conceal a weakness in one orientation, @tab:dirs reports the results separately.

#figure(placement: auto,
  [#show table: set text(size: 8.6pt)
  #table(
    columns: (1.5fr, 1.15fr, .95fr, .9fr, 1.1fr, 1.1fr, 1.1fr),
    table.header(table.hline(), [*Configuration*], [*Tool orientation*], [*Poses evaluated*], [*Payload, kg*], [*3 kg, share*], [*Stations at 6 s*], [*Stations at 15 s*], table.hline(stroke: .5pt)),
    [*Baseline*], [down (0.40–0.50 m)], [91], [2.84], [79 %], [4 %], [64 %],
    [R6: 38 %], [45° down (outer)], [177], [2.08], [8 %], [12 %], [74 %],
    [], [forward (outer)], [213], [2.33], [5 %], [0 %], [82 %],
    table.hline(stroke: .3pt),
    [*Set A*], [down (0.40–0.50 m)], [91], [5.22], [100 %], [100 %], [100 %],
    [R6: 38 %], [45° down (outer)], [177], [3.89], [100 %], [50 %], [100 %],
    [], [forward (outer)], [213], [3.52], [100 %], [10 %], [100 %],
    table.hline(stroke: .3pt),
    [*Set B*], [down (0.40–0.50 m)], [91], [5.54], [100 %], [100 %], [100 %],
    [R6: 38 %], [45° down (outer)], [177], [4.17], [100 %], [100 %], [100 %],
    [], [forward (outer)], [213], [4.02], [100 %], [72 %], [100 %],
    table.hline(stroke: .3pt),
    [*Original motors, long mount*], [down (0.40–0.50 m)], [269], [2.73], [78 %], [0 %], [28 %],
    [R6b: 92 %], [45° down (outer)], [251], [1.74], [4 %], [4 %], [39 %],
    [], [forward (outer)], [265], [1.88], [5 %], [5 %], [32 %],
    table.hline(stroke: .3pt),
    [*Set A, long mount*], [down (0.40–0.50 m)], [269], [4.01], [100 %], [53 %], [100 %],
    [R6b: 92 %], [45° down (outer)], [251], [3.31], [100 %], [54 %], [100 %],
    [], [forward (outer)], [265], [3.39], [99 %], [60 %], [96 %],
    table.hline(stroke: .3pt),
    [*Set A, seventh motor*], [down (0.40–0.50 m)], [256], [4.58], [98 %], [52 %], [100 %],
    [R6b: 92 %], [45° down (outer)], [233], [3.60], [100 %], [44 %], [100 %],
    [], [forward (outer)], [236], [3.45], [100 %], [65 %], [98 %],
    table.hline(),
  )],
  caption: [Case 1 by tool orientation. Both target poses of a station have the same orientation. On the long mount, each target pose has a randomly drawn jaw angle. Runs `20261223-163214_study-dir-heat`, `-170858_study-mounts-heat`.],
) <tab:dirs>

- *With the tool pointing down, the baseline arm is limited by reachability rather than by strength.* The target poses reached are close to the base, so that 3 kg are feasible in 79 % of them.
- *The modified mounts increase the demand on the motors.* Over all outer target poses, the payload with the original motors decreases from 2.21 kg to 1.65 kg with the long mount and to 1.84 kg with the seventh motor. The share of stations at 15 s decreases from 69 to 28 and 45 %. The motors must therefore be reconsidered after the mount has been defined: *the mount is determined first, and the motors second.*
- *Set A compensates for this increase.* Its payload is 3.39 kg on the long mount and 3.51 kg with the seventh motor (3.56 kg with the original gripper), and 3 kg are feasible in 100 % of the outer target poses. At 6 s it is insufficient (60 and 52 % of the stations); set B reaches 93 and 90 %.
- *For round parts*, the rotated mount without new links is sufficient: set A has a payload of 3.89 kg and satisfies the criterion at 15 s in 100 % of the stations. // 170858 mixed; 163214 A turned

== Independent sample and parameter uncertainty [S] <sec:new>

*Independent sample.* The sets were selected on one sample of target poses. The final configurations were therefore evaluated on 3,000 new poses with new stations. Set A on the long mount: payload 3.35 kg, 3 kg in 99 % of the outer target poses, 100 % of the stations at 15 s; original motors on the same mount: 1.65 kg, 4 %, 32 %. Set A with the seventh motor: 3.52 kg, 100 %, 100 %. The results do not differ materially from the first sample. // 170937

*Uncertainty of the motor data.* The calculation was repeated with random deviations of the motor torques from their data sheets. The share of draws in which set A satisfies the requirements depends on the assumed magnitude of these deviations, which is not known from measurements (@tab:wide).

#figure(
  table(
    columns: (2.6fr, 1.1fr, 1.1fr, 1.1fr, 1.1fr),
    table.header(table.hline(), [*Maximum shortfall of the motor torque relative to the data sheet*], [*Set A, original gripper*], [*Set A, long mount*], [*Set A, seventh motor*], [*Set B, long mount*], table.hline(stroke: .5pt)),
    [peak torque 10 %, rated torque 20 %], [99 %], [71 %], [92 %], [100 %],
    [peak torque 20 %, rated torque 30 %], [53 %], [35 %], [46 %], [96 %],
    [peak torque 20 %, rated torque 40 %], [42 %], [27 %], [36 %], [80 %],
    [peak torque 30 %, rated torque 40 %], [31 %], [20 %], [26 %], [61 %],
    table.hline(),
  ),
  caption: [Share of 1,000 draws in which the arm carries 3 kg in at least 90 % of the outer target poses _and_ keeps at least 90 % of the stations within the rated torque at 15 s. The motor torque may also exceed the data sheet by up to 10 %. Baseline arm: 0 % in every row. Runs `20261223-163402_study-sure`, `-171216_study-mounts-sure`.],
) <tab:wide>

For example, if the peak torque may be up to 20 % and the rated torque up to 40 % below the data sheet, set A on the long mount satisfies both criteria in 27 % of the draws. *The first row must not be interpreted as a confirmation either,* because the range of deviations was chosen by the authors. The table shows that the suitability of set A depends critically on the actual motor torque, and that the modified mounts reduce its margin. Only a measurement can resolve this uncertainty (@sec:refute). For short cycle times, the result is not robust: at 6 s, set B on the long mount satisfies the criterion in 32 % of the draws in the first row and in 15 % in the last.

== Stopping distance [S] <sec:stop>

The stopping distance is compared for a load of 2 kg, because the baseline arm cannot hold 3 kg in most outer target poses. With the sets, joint 4 has a low maximum speed: for a tool speed of 1 m/s, 26 % of the initial states exceed its rated speed, and with the 24 V version 3.7 % exceed even its maximum speed and are not feasible. As the braking torque of a motor decreases at high speed, a linear reduction to zero at maximum speed is assumed. The comparison is restricted to motions that are feasible for both arms.

#figure(placement: auto,
  table(
    columns: (2.8fr, 1fr, 1fr, 1fr),
    table.header(table.hline(), [*Stop with 2 kg from 1 m/s, 1,534 target poses, 48 V motor*], [*Baseline*], [*Set A*], [*Set B*], table.hline(stroke: .5pt)),
    [$d_90$, torque decreasing with speed], [183 mm], [115 mm], [102 mm],
    [– tool down / 45° / forward], [130 / 182 / 189], [106 / 118 / 114], [91 / 104 / 103],
    [$d_90$, full torque at every speed], [160 mm], [111 mm], [98 mm],
    [median, torque decreasing with speed], [119 mm], [91 mm], [77 mm],
    [median, only initial states with joint 4 below its rated speed], [51 mm], [89 mm], [77 mm],
    table.hline(),
  ),
  caption: [Stopping distance. Run `20261223-161836_study-dir-stop`, base height 0.2 m, original gripper orientation.],
) <tab:stop>

In unfavourable cases, the sets stop within a shorter distance than the baseline arm. From initial states with low joint speed, however, their stopping distance is _longer_, probably because of the high reflected rotor inertia of the 40:1 gear at joint 4. With the 24 V motor and decreasing torque, set A does not stop within 1 m in 4 % of the target poses. *The shorter stopping distance is therefore a conditional result and is not part of the main claim.* The stronger motor at joint 4 is justified by the payload and not by the stopping distance.

The modified mounts show the same tendency. $d_90$ is 310 mm (original motors), 129 mm (set A) and 124 mm (set B) on the long mount, and 246, 129 and 123 mm with the seventh motor. The contact threshold is 5.0, 6.6 and 6.8 N on the long mount, and 5.7, 7.6 and 8.1 N with the seventh motor (run `20261223-171016_study-mounts-stop`). The longer lever arms reduce the contact threshold, but increase the stopping distance with the original motors.

== Limits of applicability: heavy parts and sanding [S] <sec:border>

@tab:border shows the results of the same configurations in the more demanding cases.

#figure(placement: auto,
  table(
    columns: (2.9fr, 1fr, 1fr, 1fr),
    table.header(table.hline(), [], [*Baseline*], [*Set A*], [*Set B*], table.hline(stroke: .5pt)),
    [*Case 2, lifting cell, 3.5 kg part:* outer poses in which 4.5 kg are carried], [0 %], [100 %], [100 %],
    [stations within the rated torque, one part every 32 s], [0 %], [8 %], [40 %],
    [as above, one part every 60 s], [0 %], [86 %], [98 %],
    [*Small lathe, 0.5 kg part:* outer poses in which 1.5 kg are carried], [100 %], [100 %], [100 %],
    [stations within the rated torque, one part every 32 s], [0 %], [100 %], [100 %],
    [as above, one part every 60 s], [17 %], [100 %], [100 %],
    [*Case 3, sanding:* poses in which 48 N can be exerted for a short time], [100 %], [100 %], [100 %],
    [48 N continuously, share of poses], [17 %], [7 %], [21 %],
    [15 N continuously, share of poses], [22 %], [54 %], [94 %],
    table.hline(),
  ),
  caption: [Border cases, base height 0.2 m, original gripper orientation. Case 2 and the lathe include only the downward and forward orientations and heights up to 0.30 m; 20 % of these target poses are reached. Runs `20261223-162358_study-case-lift`, `-162456_study-case-turning`, `-162553_study-case-sanding`.],
) <tab:border>

*Lifting cell.* The sets can lift the part of 3.5 kg. The documented cell performs 600 to 700 lifts per day (F16), which corresponds to one lift every 41 to 48 s over 8 hours and lies between the two cycle times examined. At 32 s both sets exceed the thermal limit in most stations; at 60 s set B satisfies the criterion. The case is therefore at the limit of feasibility.

*Lathe.* With the part of 0.5 kg, the baseline arm has sufficient payload but exceeds its thermal limit, because it holds its position near the chuck for a long time. Set A satisfies both criteria.

*Sanding.* The ranking of the configurations is reversed. A process force of 48 N is feasible for a short time with every arm, but continuously with none. When the tool presses downward, the weight of the arm contributes to the process force; a balancing spring removes this contribution. The spring, one of the most effective changes for lifting, is thus among the least suitable for pressing downward: with the tool down, set A cannot sustain 48 N in any target pose. The most suitable configuration examined has the wrist motors at the elbow and a larger shoulder motor instead of a spring; it sustains 48 N in 68 % of the target poses.

These results show that *the optimal selection of motors depends on the task; no configuration is optimal for all tasks.*

== Verification of the requirements <sec:check>

@tab:check compares the configurations with the requirements of @sec:case.

#figure(placement: auto,
  [#show table: set text(size: 8pt)
  #table(
    columns: (1.85fr, 1.25fr, 1fr, 1fr, 1.1fr, 1.1fr, 1.15fr),
    inset: (x: 3.5pt, y: 3.5pt),
    table.header(table.hline(), [*Requirement*], [*Needed*], [*Baseline*], [*Set A, original gripper*], [*Set A, long mount*], [*Set A, seventh motor*], [*Set B, long mount*], table.hline(stroke: .5pt)),
    [*R6a reachability, tool down, arbitrary jaw angle*], [90 % of the target poses, 0.30–0.50 m], [38 %: *fail*], [38 %: *fail*], [100 %: *pass*], [92 %: *pass*], [100 %: *pass*],
    [*R6b as above, specified jaw angle*], [90 %, mean of six angles], [38 %: *fail*], [38 %: *fail*], [92 %: *pass*; worst angle 70 %], [92 %: *pass*; every angle], [92 %: *pass*; worst angle 70 %],
    [R1 item 2 kg + gripper (W02, F01)], [3 kg in 90 % of the outer poses], [7 %: *fail*], [100 %: *pass*], [100 %: *pass*], [100 %: *pass*], [100 %: *pass*],
    [R1b part 1 kg + gripper (F01)], [2 kg], [2.21 kg: *pass*], [3.56 kg: *pass*], [3.39 kg: *pass*], [3.51 kg: *pass*], [3.92 kg: *pass*],
    [R2 item every 20 s (F02 median)], [90 % of the stations], [88 %: *fail* (narrowly)], [100 %: *pass*], [100 %: *pass*], [100 %: *pass*], [100 %: *pass*],
    [R2 item every 15 s (W16)], [90 %], [69 %: *fail*], [100 %: *pass*], [100 %: *pass*], [100 %: *pass*], [100 %: *pass*],
    [R2 item every 6 s (F02 minimum)], [90 %], [4 %: *fail*], [36 %: *fail*], [60 %: *fail*], [52 %: *fail*], [93 %: *pass*, not robust],
    [R3 stopping distance with 2 kg, 48 V], [≤ 183 mm], [183 mm], [115 mm: *pass*], [129 mm: *pass*], [129 mm: *pass*], [124 mm: *pass*],
    [R4 contact threshold], [≤ 5.8 N], [5.8 N], [8.5 N: *fail*], [6.6 N: *fail*], [7.6 N: *fail*], [6.8 N: *fail*],
    [R5 price of motors and spring], [≤ baseline], [0], [*fail*, +\$15 to +\$151], [*fail*, as left; links extra], [*fail*, +\$140 to +\$267], [*fail*, +\$105 to +\$241; links extra],
    [Item up to 5 kg (W03)], [6 kg], [*fail*], [*fail*], [*fail*], [*fail*], [*fail*],
    table.hline(),
  )],
  caption: [Verification of the requirements with nominal assumptions; all values calculated, idling in a low-torque pose. The lifting cell and sanding were calculated only for the original gripper orientation (@tab:border). Prices with the 48 V motor at joint 4, run `20261224-032251_study-prices`. Clip insertion with 70 N (F13) is omitted, because its direction and pose are not known. Runs `20261223-161432`, `-161836`, `-165947`, `-170858`, `-171016`.],
) <tab:check>

*Contact sensitivity.* The contact threshold of set A is 8.5 N, or 6.6 N on the long mount, compared with 5.8 N for the baseline. The increase is caused by the assumed friction of the spring guide and by the 40:1 gear of the new motor. It is accepted for pick-and-place tasks. For tasks that require high contact sensitivity, set A is unsuitable, and the base-side elbow motor is preferable (4.7 N).

*Aspects not covered.* This study does not address protection against water and dust (J11), changeover time (J27), repeatability (J21), service life and faults, noise, safety-rated stopping, contact force limits (S14, S15) or gripper design. An arm that satisfies all rows of @tab:check may still be unsuitable for a workshop, for example because it is not resistant to coolant.

#endbox[The mount must be determined before the motors. The baseline arm does not reach most target poses with the tool pointing down. A rotated gripper and a higher base remove this deficiency for round parts and suction grippers; boxes additionally require longer links or a seventh motor. Payload is then limited by the shoulder and subsequently by joint 4. Set A carries a 2 kg item with a gripper in the outer zone, also on the modified mounts. A low-torque idle pose removes a large part of the thermal load; short cycle times require the wrist motors at the elbow (set B). Continuous sanding is not feasible with any configuration.][The runs named in the captions, with the commands in @sec:register. All values are calculated from data-sheet torques and assumed losses.][One claim that can be refuted by measurement.]
