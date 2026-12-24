#import "lib.typ": *
= Experimental validation plan <sec:plan>

#startbox[Which measurements contribute most to the decision at low cost and effort?][The limits of refutation in @tab:margin and the missing data in @tab:holes.]

== Bench and system tests [P]

The tests are listed in @tab:tests. Inexpensive tests that could terminate the investigation are carried out first.

#figure(
  [#show table: set text(size: 8.3pt)
  #table(
    columns: (.35fr, 1.7fr, 2.5fr, 2.4fr, .9fr),
    table.header(table.hline(), [], [*Question*], [*Test*], [*Decision criterion*], [*Cost#super[E]*], table.hline(stroke: .5pt)),
    [T0], [Are the target poses reached with the long mount without collision?], [design of bracket and longer links; collision check with arm, table and a real crate; construction with a stand of 0.3 m; 30 marked positions with the tool down, *each with a fixed jaw angle*; repetition inside crates with walls of 0.1, 0.2 and 0.3 m], [27 of 30 open positions; otherwise seventh motor. The crate result is reported but is not part of the claim], [\$300, and the arm],
    [T0b], [Stiffness of the links], [upper arm and forearm of the unmodified reBot clamped at one joint; weights of 1, 2 and 3 kg; dial gauge at the other joint, with and without the printed box], [prediction per 100 N at the next joint without the box: 1.15 mm (upper arm) and 1.17 mm (forearm); with the box: 0.87 and 0.91 mm. If the value without the box differs by more than 30 %, the model of @sec:cad is refuted. Closed links: 0.08 and 0.18 mm], [dial gauge \$50],
    [T0c], [Screw joints and base bearing], [a fine line scribed across elbow bracket and forearm plate; elbow loaded with 10, 20, 30 and 36 N m in both directions; dial gauge between both parts. Second gauge between base and rotating shoulder part while the extended arm is loaded], [prediction: the elbow joint slides at about 20 N m with stainless screws and at about 28 N m with class 8.8 (friction 0.15), by about 0.1 mm; with two pins it does not slide. No published value was found for the base; the gauge shows whether the needle bearing opens], [dial gauge of T0b],
    [T1], [Does a low-torque idle pose limit the temperature of the baseline arm?], [unmodified reBot; one item every 15 s, published item distribution, 4 h; idle at the pick position and idle in the folded pose; temperature of J2, J3 and J4], [clearly lower temperature with the low-torque pose; otherwise the thermal model is refuted and the investigation is stopped], [arm \$1,800],
    [T2], [Rated torque in the actual housing], [RS06, then RS00 and DM-J4340P, in the housing of the arm, at 22 °C and at 30 °C (W34); torque increased in steps until the temperature limit of the manufacturer is reached], [RS06 ≥ 9.4 N m: continue. Below: claim refuted. (Seventh motor: 9.0)], [\$540 motors, sensor \$500],
    [T3], [Peak torque, friction, torque at speed], [the same motors against a brake, both directions, 10 repetitions], [RS06 ≥ 33 N m (seventh motor: 32). Measured friction for contact sensitivity. Braking torque of the DM-J4340P above 36 rpm], [same bench],
    [T4], [Spring and guide], [spring on a dummy upper arm; torque in both directions; 10,000 cycles], [friction ≤ 0.25 N m, half of the assumed value; otherwise reduced contact sensitivity must be accepted], [\$150],
    [T5], [Loss of a wrist transmission], [belts from the elbow to J4; loss, compliance, backlash. Only if short cycle times (5 to 6 s) are required], [additional loss ≤ 10 %, otherwise set B is discarded], [\$400],
    [T6], [Original motors compared with set A on the same long mount], [original motors first, then set A: 3 kg in the same 12 positions at 85 % current, and the same three stations for 4 h each; predictions recorded with a checksum _before_ the test], [decision rule of @sec:claim], [\$700 parts],
    table.hline(),
  )],
  caption: [Tests in order of their value for the decision. #super[E] Rough estimates by the authors without quotations, except motor prices (210 + 125 + 185 dollars in shops, @tab:motorprices; rounded up). They are to be replaced by quotations.],
) <tab:tests>

T0, T0b, T0c and T1 are carried out first, because they require no new arm motor and examine the two largest effects found in this study. T6 examines _differences_ between configurations, for which a model may be valid even if its absolute values are not; this cannot be presumed and must be tested. At least three of the twelve positions must be ones for which the model predicts little or no gain. New tasks with a new random seed are used, not those on which set A was selected.

*Safety.* The model assumes an arm without brakes, which falls in the event of a power failure. All tests are performed behind a barrier, without persons within reach, and with a mechanical stop below the arm. The spring stores energy and must not lift the unloaded arm.

== Workplace visits [P] <sec:field>

Several parameters of case 1 are assumed because no published values were found. They can be measured with simple instruments. Six visits are planned: two packing or picking sites, two assembly lines and two small workshops (@tab:visit).

#figure(placement: auto,
  table(
    columns: (1.6fr, 2.6fr, 1.7fr),
    table.header(table.hline(), [*Quantity*], [*Method*], [*Replaces*], table.hline(stroke: .5pt)),
    [Mass of 50 consecutively handled parts], [scale, 10 g resolution; also dimensions and type of grasp], [item distribution from Brazil],
    [Mass of gripper, tool and sander], [weighing of each tool in use], [1 kg gripper],
    [Reach and height], [tape measure: from a possible base position to pick and place points, 20 pairs], [0.30–0.65 m, 0–0.70 m; requirement R6],
    [Tool orientation], [count of downward, inclined, forward and upward orientation for 50 motions], [equal shares],
    [Cycle time], [stopwatch: 30 cycles, active and idle time separately], [5 to 20 s],
    [Process force], [force gauge for pushing, pressing and closing], [48 and 70 N],
    [Environment], [temperature, dust, liquids; presence of persons within reach], [no data],
    [Downtime and changeover], [stops of one shift and their causes; changeover time], [no data],
    [Open questions], [What prevents the use of a robot? What must it never do? What is the acceptable total cost? Is a low mass of the arm of value?], [published surveys],
    table.hline(),
  ),
  caption: [Visit protocol, about three hours for each site. No names, faces or confidential product information are recorded; the company reviews the notes before use.],
) <tab:visit>

*Decision rule.* If the measured gripper mass exceeds 1.5 kg, or if more than a quarter of the pairs lie beyond 0.65 m, case 1 is refuted. If fewer than a fifth of the motions have the tool pointing down, requirement R6 is refuted. In either case, the task file is corrected and the calculations of @sec:results are repeated before any part is purchased.

== Schedule, budget and risks

#let bar(a, b, c) = grid(columns: (1fr,) * 12, column-gutter: 0pt, ..range(1, 13).map(i => box(width: 100%, height: 8pt, fill: if i >= a and i <= b { c } else { rgb("#F1F2F4") })))
#figure(placement: auto,
  table(
    columns: (1.8fr, 3.4fr, 2.7fr),
    table.header(table.hline(), [*Work package*], [#grid(columns: (1fr,) * 12, ..range(1, 13).map(i => align(center, text(size: 7.5pt)[#i])))], [*Decision gate*], table.hline(stroke: .5pt)),
    [Workplace visits], bar(1, 3, rgb("#0072B2")), [G1: is case 1 representative?],
    [T0 mount, T1 idle pose], bar(1, 2, rgb("#D55E00")), [G2: reachability; direction of the thermal prediction],
    [T2, T3 motors], bar(2, 5, rgb("#D55E00")), [*G3: elbow motor within limits; otherwise stop*],
    [Recalculation with measured values], bar(5, 6, rgb("#0072B2")), [G4: is set A still preferred?],
    [T4 spring, T5 belts], bar(5, 8, rgb("#D55E00")), [G5: friction and loss],
    [T6 modified arm], bar(8, 11, rgb("#D55E00")), [claim upheld, refuted or undecided],
    [Documentation, open data], bar(10, 12, rgb("#009E73")), [report and data],
    table.hline(),
  ),
  caption: [Schedule in months. Blue: field work and calculation; orange: hardware; green: documentation. Durations are estimates by the authors.],
) <tab:time>

@tab:time shows the schedule and @tab:risks the principal risks with the planned responses.

*Budget.* The hardware listed in @tab:tests amounts to about \$4,400 (arm, mount with longer links, motors, sensor, spring, belts, parts), plus travel for the visits. Up to gate G3, only the arm, the mount, three motors and one sensor are required, about \$3,150.
// 1800+300+540+500+150+400+700 = 4390; 1800+300+540+500 = 3140

#figure(placement: auto,
  table(
    columns: (2.2fr, 2fr, 2.4fr),
    table.header(table.hline(), [*Risk*], [*First indication*], [*Response*], table.hline(stroke: .5pt)),
    [Collision of the rotated gripper with the arm or the crate], [T0, design], [gripper at 60°; for deep crates original gripper orientation, base 0.4 m and longer links],
    [Rated torque in the housing much lower than specified], [T2], [improved cooling first, which benefits every joint],
    [Excessive friction or failure of the spring], [T4], [larger shoulder motor instead of the spring (entire set +\$92; 3 kg in 63 % of the outer target poses)],
    [Insufficient speed of J4 for stopping], [T3, T6], [48 V version, or lower tool speed],
    [Wrist belts cannot be integrated], [design before T5], [set B discarded; the arm is limited to cycle times of 15 s and longer],
    [Publication of a comparable arm by others], [repeated search before publication], [use as reference for comparison],
    table.hline(),
  ),
  caption: [Principal risks and responses.],
) <tab:risks>

#endbox[The mount and the idle pose are tested first, followed by the elbow motor in its housing, the spring, and finally the complete arm. Workplace visits are carried out in parallel.][The decision limits are fixed in this report before the tests.][Measured values for the task file and the motor list, with which the investigation is repeated from @sec:needs.]
