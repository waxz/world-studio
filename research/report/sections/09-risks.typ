= Resources, plan and risks <sec:risks>

== Resources and time

Needed are one workstation (available), our programs, MuJoCo and Isaac Sim (available; closed loop and collisions must be added), the bench of E4 (not bought), and one reBot B601-RS (\$1,712.80 with power supply and clamp @seeed2026) with milled parts for E7. The plan assumes one doctoral student and help with machining.

#let bar(a, b, c) = grid(columns: (1fr,) * 12, column-gutter: 0pt, ..range(1, 13).map(i => box(width: 100%, height: 8pt, fill: if i >= a and i <= b { c } else { rgb("#F1F2F4") })))
#figure(
  table(
    columns: (2.1fr, 3.6fr, 2.3fr),
    table.header(table.hline(), [*Step*], [#grid(columns: (1fr,) * 12, ..range(1, 13).map(i => align(center, text(size: 7.5pt)[#i])))], [*Decision at the end*], table.hline(stroke: .5pt)),
    [E4a friction and peak torque of two motors], bar(1, 2, rgb("#D55E00")), [values for touch and load],
    [E1 closed loop, collisions], bar(1, 3, rgb("#0072B2")), [first answer, assumed losses],
    [E4b belt and parallelogram], bar(2, 6, rgb("#D55E00")), [real losses; belt or bar],
    [E1 again, measured losses], bar(7, 7, rgb("#0072B2")), [*build or stop*],
    [E7 parts, change of the arm], bar(7, 9, rgb("#D55E00")), [arm works safely],
    [E7 measurement], bar(10, 11, rgb("#D55E00")), [are changes predicted?],
    [Writing, open data], bar(11, 12, rgb("#009E73")), [paper],
    table.hline(),
  ),
  caption: [Time plan in months. Blue: calculation; orange: hardware; green: writing. The durations are our estimates. Ordering parts is the largest uncertainty; if E4b slips by more than two months, E7 falls outside the year.],
) <tab:time>

== Risks and fallbacks

#figure(
  table(
    columns: (1.9fr, .7fr, 1.7fr, 2.2fr),
    table.header(table.hline(), [*Risk*], [*Chance*], [*Sign*], [*Fallback*], table.hline(stroke: .5pt)),
    [A parallelogram takes away important tasks: 6.4 % are lost by its range alone], [high], [collision check in E1: more than 10 % lost], [the belt, our main version, keeps 180°],
    [The belt stretches too much: about 8 mm at the tool at peak torque], [high], [E4: stiffness], [wider belt, larger pulleys; parallelogram],
    [The transmission loses more than 14.5 %], [medium], [E4], [the main claim has failed; report the size that remains],
    [Real play makes the arm inaccurate], [medium], [E4: more than 1 mm at the tool], [preloaded bearings; belt; lower the claim],
    [The model is wrong for changes, too], [medium], [E7: slope below 0.5], [identify the motors; report the negative result],
    [Real friction hides touch], [high], [E4a, E4b], [report the limit (N2); no spring],
    [The stop is dominated by the controller], [certain with soft gains], [floor beside every stop], [load is the main claim; tune each arm],
    [Somebody has already done this], [medium], [full text of @park1994; new search before writing], [concentrate on measured losses and E7],
    table.hline(),
  ),
  caption: [Risks. "Chance" is our own judgement, not a calculated value.],
) <tab:risks>

== Safety of the mechanism and of the tests

A mechanism that improves a calculated stop can add new dangers:

- *A bar or belt breaks.* The forearm then falls, and the elbow motor cannot hold it. In case B the shoulder motor also loses the relief. The bar force reaches 1,850 N, so bar, pins and belt need a safety factor and a mechanical end stop.
- *Power fails.* QDD arms are easy to turn back, and the arm has no brakes in our model. It falls, with or without the linkage. A real use needs brakes or a balance, and neither is in this study.
- *Pinching.* An open parallelogram beside the upper arm closes like scissors. It needs a cover, or a belt inside the arm. Mohammad et al. use clamping as a design goal @mohammad2024; we have no metric for it.
- *A strong spring* stores energy and can lift an empty arm without power. This is one more reason to leave it out for now.

All bench and arm tests are done without a person in the reach of the arm. A shorter calculated stop is _not_ a proof of safety. A real use near people needs a safety-rated stop and a risk assessment according to the standards.
