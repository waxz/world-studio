#import "lib.typ": *
= Plan: measure what matters first <sec:plan>

#startbox[Which measurements decide most, for little money and time?][The breaking points of @tab:margin and the holes of @tab:holes.]

== Bench and arm tests, in order of value [P]

@tab:tests lists the tests. A test that is cheap and can stop the work comes early.

#figure(
  [#show table: set text(size: 8.3pt)
  #table(
    columns: (.35fr, 1.7fr, 2.5fr, 2.4fr, .9fr),
    table.header(table.hline(), [], [*Question*], [*Test*], [*Result that decides*], [*Cost#super[E]*], table.hline(stroke: .5pt)),
    [T0], [Does the long mount reach the places, without collision?], [draw bracket and longer links, check collisions with arm, table and a real crate; build them, stand of 0.3 m; 30 marked places with the tool down, *each with a fixed jaw angle*; again inside crates with walls of 0.1, 0.2 and 0.3 m], [27 of 30 open places. If not: 7th motor. The crate result is reported, it is not in the claim], [\$300, and the arm],
    [T1], [Does a cool pose keep the arm as sold cool?], [unchanged reBot; one item every 15 s, real list, 4 h; once waiting at the pick place, once folded; temperature of J2, J3, J4], [clearly lower temperature with the cool pose. If not, our heat model is wrong and we stop here], [arm \$1,800],
    [T2], [Rated torque in the real housing], [RS06, then RS00 and DM-J4340P, in the arm's housing, at 22 °C and at 30 °C (W34); torque raised in steps until the maker's temperature limit is reached], [RS06 ≥ 9.4 N m: go on. Below: the claim has failed. (7th motor: 9.0)], [\$540 motors, sensor \$500],
    [T3], [Peak torque, friction, torque at speed], [the same motors against a brake, both directions, repeated 10 times], [RS06 ≥ 33 N m (7th motor: 32). Real friction for touch. Braking torque of the DM-J4340P above 36 rpm], [same bench],
    [T4], [Spring and its guide], [spring on a dummy upper arm; torque up and down; 10,000 cycles], [friction ≤ 0.25 N m, half of the assumed value; else touch is the price], [\$150],
    [T5], [Loss of a wrist transmission], [belts from the elbow to J4; loss, stretch, play. Only if fast work (5 to 6 s) is wanted], [extra loss ≤ 10 %, else no set B], [\$400],
    [T6], [Old motors against set A, on the same long mount], [first the old motors, then set A: 3 kg in the same 12 positions at 85 % current, and the same three heat stations for 4 h each; predictions written down with a checksum _before_ the test], [decision rule of @sec:claim], [\$700 parts],
    table.hline(),
  )],
  caption: [Tests in order of value. #super[E] Our own rough estimates without quotes, except motor prices (239 + 125 + 175 dollars, the last for the 24 V version). They are to be replaced by quotes.],
) <tab:tests>

T0 and T1 come first, because they need no new motor for the arm and test the two largest effects of this report. T6 tests _changes_: a model can be wrong in absolute values and still be right about a change, or not. At least three of the twelve positions must be ones where the model predicts little or no gain. New tasks with a new random start are used, not those on which set A was found.

*Safety of the tests.* The arm has no brakes in our model. It falls when the power fails. All tests are made behind a barrier, without a person in reach, with a mechanical stop under the arm. A spring stores energy and must not lift the empty arm.

== Visits to real workplaces [P] <sec:field>

Several numbers of case 1 are assumed because nobody publishes them. They can be measured with a scale, a tape and a watch. We plan six visits: two packing or picking places, two assembly lines, two small workshops (@tab:visit).

#figure(placement: auto,
  table(
    columns: (1.6fr, 2.6fr, 1.7fr),
    table.header(table.hline(), [*What*], [*How*], [*Replaces*], table.hline(stroke: .5pt)),
    [Mass of 50 handled parts in a row], [scale, 10 g steps; also size, and how the part is gripped], [item list from Brazil],
    [Gripper, tool, sander], [weigh each tool in use], [1 kg gripper],
    [Reach and height], [tape: from a possible place of the base to pick and place points, 20 pairs], [0.30–0.65 m, 0–0.70 m; requirement R6],
    [Direction of the tool], [count down, tilted, forward, up for 50 moves], [equal parts],
    [Time], [watch: 30 cycles, busy and waiting time apart], [5 to 20 s],
    [Force], [force gauge for pushing, pressing, closing], [48 and 70 N],
    [Surroundings], [temperature, dust, liquids; is a person in reach?], [no data],
    [Stops and changes], [list of stops of one shift and their reasons; time to change the job], [no data],
    [Three open questions], [What stops you from using a robot? What must it never do? What may it cost, all together? Does a low mass of the arm have a value for you?], [surveys of others],
    table.hline(),
  ),
  caption: [Visit protocol, about three hours for each place. No names, faces or product secrets are recorded; the firm sees the notes before use.],
) <tab:visit>

*Rule:* if the measured gripper is heavier than 1.5 kg, or more than a quarter of the pairs lie outside 0.65 m, case 1 is wrong. If fewer than a fifth of the moves have the tool down, requirement R6 is wrong. Then the job file is changed and @sec:results is calculated again before any part is bought.

== Time and gates

#let bar(a, b, c) = grid(columns: (1fr,) * 12, column-gutter: 0pt, ..range(1, 13).map(i => box(width: 100%, height: 8pt, fill: if i >= a and i <= b { c } else { rgb("#F1F2F4") })))
#figure(placement: auto,
  table(
    columns: (1.8fr, 3.4fr, 2.7fr),
    table.header(table.hline(), [*Step*], [#grid(columns: (1fr,) * 12, ..range(1, 13).map(i => align(center, text(size: 7.5pt)[#i])))], [*Gate at the end*], table.hline(stroke: .5pt)),
    [Visits], bar(1, 3, rgb("#0072B2")), [G1: is case 1 a real job?],
    [T0 mount, T1 cool pose], bar(1, 2, rgb("#D55E00")), [G2: does it reach? is the heat model right in direction?],
    [T2, T3 motors], bar(2, 5, rgb("#D55E00")), [*G3: does the elbow motor pass? If not, stop*],
    [New calculation with measured values], bar(5, 6, rgb("#0072B2")), [G4: is set A still the choice?],
    [T4 spring, T5 belts], bar(5, 8, rgb("#D55E00")), [G5: friction and loss],
    [T6 changed arm], bar(8, 11, rgb("#D55E00")), [claim kept, dropped or open],
    [Writing, open data], bar(10, 12, rgb("#009E73")), [report and data],
    table.hline(),
  ),
  caption: [Plan in months. Blue: field and calculation; orange: hardware; green: writing. Durations are our estimates.],
) <tab:time>

@tab:time gives the order of the steps and @tab:risks what we do if one fails.

*Budget:* about \$4,400 for hardware from the table (arm, mount with longer links, motors, sensor, spring, belts, parts), plus travel for the visits. Until gate G3 only the arm, the mount, three motors and one sensor are needed, about \$3,150.
// 1800+300+540+500+150+400+700 = 4390; 1800+300+540+500 = 3140

#figure(placement: auto,
  table(
    columns: (2.2fr, 2fr, 2.4fr),
    table.header(table.hline(), [*Risk*], [*First sign*], [*What we do then*], table.hline(stroke: .5pt)),
    [The turned gripper hits the arm or the crate], [T0, drawing], [gripper at 60°; for deep crates the gripper as sold, base 0.4 m and longer links],
    [Rated torque in the housing is much lower], [T2], [cooling first; it helps every joint],
    [The spring rubs or breaks], [T4], [larger shoulder motor in place of the spring (whole set +\$92; 3 kg in 63 % of the far places)],
    [J4 is too slow for a good stop], [T3, T6], [48 V version, or lower tool speed],
    [The wrist belts do not fit], [drawing before T5], [no set B; the arm is offered for 15 s and slower],
    [Somebody publishes such an arm first], [new search before writing], [use it as the comparison],
    table.hline(),
  ),
  caption: [Risks and answers.],
) <tab:risks>

#endbox[First the mount and the cool pose, then the elbow motor in its housing, then the spring, then one arm. Visits run beside this.][The limits are fixed in this report, before the tests.][Measured values for the job file and the motor list. The chain then starts again at @sec:needs.]
