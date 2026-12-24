#import "lib.typ": *
= Assessment of existing robot arms <sec:robots>

#startbox[Which commercially available or openly published arms satisfy the requirements according to their published data, and which requirements remain uncovered?][Required payload and reach derived from @tab:needs.]

== Data and method of comparison

The data set `robots.csv` contains 69 arms in six groups: 18 industrial cobots, 17 low-cost cobots, 4 small conventional robots, 16 research arms, 9 open-source arms and 5 arms of humanoid robots. Both payload and reach are published for 61 of them. These two values are compared with the requirements of seven tasks, where the required payload is the sum of object and gripper mass. Tasks dominated by process forces (clip insertion and sanding) are excluded, because a rated payload does not describe the ability to exert a process force.

A positive result means only that _the published values do not exclude the arm_. It does not demonstrate suitability. Three limitations apply:

- *Payload is not defined uniformly.* At least four definitions are in use: valid in the entire workspace; valid only with the load close to the flange; valid only in a part of the reach (70 % for the reBot B601-DM); or valid only for a limited time (one minute for the OpenArm 2.0).
- *Reach is measured to different reference points.* Values for the same arm differ by up to 0.1 m, and in one case by 0.18 m. The reach of the reBot B601-RS is 754.7 mm with its gripper and 587.5 mm without.
- *No price was found for 24 of the 69 arms.* Statements on cost are therefore restricted to arms _with a published price_.

== Results of the comparison

@fig:robots shows the published values together with the requirements, and @tab:match gives the number of arms that are not excluded for each task.

#figure(
  image("../figures/v7_robots.svg", width: 96%),
  caption: [Published payload and reach of 61 arms, and requirements of the seven tasks (stars) with a gripper mass of 1 kg. An arm satisfies a requirement if it lies above and to the right of the star. The reach of 0.65 m is an assumption.],
) <fig:robots>
// src: run 20261223-162730_study-robot-match; research/requirements/robots.csv

#figure(placement: auto,
  table(
    columns: (1.75fr, .8fr, .7fr, 1.3fr, 2.1fr, .95fr),
    table.header(table.hline(), [*Task*], [*Payload, kg*], [*Reach, m*], [*Arms (gripper 0.5 / 1 / 1.5 kg)*], [*Price below 5,000 (gripper 1 kg)*], [*Own mass ≤ 10 kg*], table.hline(stroke: .5pt)),
    [Small parts up to 1 kg], [2.0], [0.65], [39 / *37* / 32], [reBot RS, YAM, Fairino FR5, BIG YAM], [7],
    [*Items up to 2 kg*], [3.0], [0.65], [32 / *31* / 28], [Fairino FR5, BIG YAM], [1],
    [Items up to 5 kg], [6.0], [0.65], [15 / *15* / 12], [none; none below 10,000], [0],
    [Small lathe, 0.5 kg], [1.5], [0.65], [39 / *39* / 37], [6 arms, including both reBot models], [9],
    [Lifting cell, 3.5 kg], [4.5], [0.65], [28 / *26* / 26], [Fairino FR5], [0],
    [Tending of two machines, 3.5 kg], [4.5], [1.0], [7 / *6* / 6], [none; none below 10,000], [0],
    [Grocery cases], [11.6], [1.44], [1 / *1* / 1], [none], [0],
    table.hline(),
  ),
  caption: [Number of arms, of 61, that are not excluded by their published values. Price classes combine euros and US dollars. Run `20261223-162730_study-robot-match`.],
) <tab:match>

== Market gaps

*Low-cost arms for light parts: no gap.* For small parts, 37 of 61 arms satisfy the requirements, four of them at a price below 5,000. For items of up to 2 kg, two arms below 5,000 remain, the Fairino FR5 and the BIG YAM. The class with a payload of more than 5 and up to 10 kg and a reach of 0.5 to 1 m is the largest group of commercial cobots, with 91 of 176 models @taesi2023. A further low-cost arm for light parts would not address an uncovered requirement.

*Low-cost cobots with documented stopping behaviour: no gap.* Stopping data were found for 10 of the 69 arms, including one with a price of 4,900 euros. According to the manual of the Fairino FR5, after an emergency stop at maximum speed, reach and load, joint 1 rotates by a further 0.51 rad within 0.42 s and joint 2 by 0.63 rad within 0.50 s @fairinomanual. At a reach of 0.92 m this corresponds to path lengths of about 0.47 m and 0.58 m. For comparison, 0.29 rad within 0.17 s is stated for the Doosan A0509 @doosanstop.

*Lightweight arms with documented continuous payload and stopping distance: possible gap.* An arm is classified here as lightweight if its own mass is 10 kg or less. Among these arms, stopping data were found only for the Meca500, which has a payload of 0.5 kg. The continuous payload, that is, the load that can be handled over hours, is published for few of them. The manufacturer specifies 2 kg for the Kinova Gen3 @kinovagen3, and a distributor specifies 3 kg at 0.6 m for the Galaxea A1X. The authors of RAIPAL report 5 kg for 25 minutes @raipal2026, and the authors of Blue estimate about 2 minutes for 2 kg at full reach @gealy2019. No lightweight arm with both values was found.

*Low-cost arms with higher payload: possible gap.* For a required payload of 6 kg, no arm with a published price below 10,000 was found.

These statements refer to _published values that were found_ in the present search. The missing prices of 24 arms, or a manual that was not located, could close either gap.

== Justification of the arm under study <sec:why-arm>

Given that a cobot with a payload of 5 kg is available for 4,900 euros, the investigation of a lighter arm requires justification. @tab:rivals compares the arm under study with the two low-cost arms that satisfy the requirement for items of up to 2 kg.

#figure(placement: auto,
  table(
    columns: (1.5fr, 1.4fr, 1.4fr, 1.4fr),
    table.header(table.hline(), [], [*Fairino FR5*], [*BIG YAM*], [*reBot B601-RS*], table.hline(stroke: .5pt)),
    [Price], [4,900 EUR (distributor)], [4,999 USD], [1,799 USD],
    [Payload; own mass], [5 kg; 22 kg], [4 kg; 5.3 kg], [2.5 kg; 6.7 kg],
    [Reach], [0.92 m], [1.06 m], [0.75 m with gripper],
    [Stopping data], [published], [not found], [not found],
    [Open design files], [no], [no], [yes],
    table.hline(),
  ),
  caption: [Two low-cost arms that satisfy the requirement for items of up to 2 kg, compared with the arm under study. Published values @fr5price @seeed2026; `robots.csv`.],
) <tab:rivals>

If the only objective is to handle 2 kg close to a person, the FR5 is at present the more suitable choice. Three arguments support the study of a lightweight arm, although none of them is conclusive on its own:

- *Mass.* A lightweight arm can be relocated easily and has a lower moving mass in the event of a collision. The value of this property to users is not documented and will be examined in the planned workplace visits (@sec:field).
- *Price.* The price difference is about 3,000. However, the arm accounts for only about one third of the system cost.
- *Open design.* All lengths, motors and gear ratios are accessible and can be modified. The arm is therefore suitable as an _object of study_, and the findings are intended to be transferable to other lightweight arms.

High contact sensitivity, a further common argument for lightweight arms, does not apply here, because the modifications examined in this report reduce it. The motivation of this work is therefore primarily scientific: *which properties must a lightweight arm have so that continuous operation and a known stopping distance can be demonstrated?*

#endbox[Many arms are available for light work, and at least one low-cost cobot has published stopping data. No _lightweight_ arm with documented continuous payload and stopping distance was found, and no low-cost arm with a payload of 6 kg.][Run `20261223-162730_study-robot-match`, reproducible with `python tools/study_match.py`. A single arm of 10 kg or less with both published values would close the first gap.][The motivation for a lightweight arm, and an arm with openly available design data.]
