#import "lib.typ": *
= Do existing robots meet these needs? <sec:robots>

#startbox[Which arms on sale, or published as open designs, can do this work already? Where is a blank place in the market?][Needed mass and reach of @tab:needs.]

== How the comparison is made

`robots.csv` lists 69 arms of six groups: 18 industrial cobots, 17 low-cost cobots, 4 small classic robots, 16 research arms, 9 open-source arms and 5 arms of humanoids. 61 of them publish both a payload and a reach. A program compares these two numbers with the needs of seven tasks. The needed payload is the object plus the gripper. Pushing work (clip, sanding) is left out: a payload says nothing about a push.

A pass means only: _the published numbers do not exclude this arm_. It does not mean that the arm works. Three weaknesses are important:

- *"Payload" has at least four meanings*: in the whole workspace; only with the load near the flange; only in a part of the reach (reBot B601-DM: 70 % of it); or only for a limited time (OpenArm 2.0: one minute).
- *"Reach" is measured to different points.* The same arm can have two values that differ by 0.1 m, and in one case by 0.18 m. The reBot RS reaches 754.7 mm with its gripper and 587.5 mm without.
- *Prices are missing for 24 of the 69 arms.* So we can only say "we found no arm _with a published price_ below …".

== Result

#figure(
  image("../figures/v6_robots.svg", width: 96%),
  caption: [Published payload and reach of 61 arms, and the needs of the seven tasks (stars) with a gripper of 1 kg. An arm must lie above and to the right of a star. The reach of 0.65 m is our assumption.],
) <fig:robots>
// src: run 20261223-162730_study-robot-match; research/requirements/robots.csv

#figure(placement: auto,
  table(
    columns: (1.75fr, .65fr, .7fr, 1.3fr, 2.1fr, .95fr),
    table.header(table.hline(), [*Task*], [*Need, kg*], [*Reach, m*], [*Arms (gripper 0.5 / 1 / 1.5 kg)*], [*With a price below 5,000 (gripper 1 kg)*], [*Own mass ≤ 10 kg*], table.hline(stroke: .5pt)),
    [Small parts up to 1 kg], [2.0], [0.65], [39 / *37* / 32], [reBot RS, YAM, Fairino FR5, BIG YAM], [7],
    [*Items up to 2 kg*], [3.0], [0.65], [32 / *31* / 28], [Fairino FR5, BIG YAM], [1],
    [Items up to 5 kg], [6.0], [0.65], [15 / *15* / 12], [none; none below 10,000], [0],
    [Load a small lathe, 0.5 kg], [1.5], [0.65], [39 / *39* / 37], [6 arms, both reBots among them], [9],
    [Lifting cell, 3.5 kg], [4.5], [0.65], [28 / *26* / 26], [Fairino FR5], [0],
    [Serve two machines, 3.5 kg], [4.5], [1.0], [7 / *6* / 6], [none; none below 10,000], [0],
    [Grocery cases], [11.6], [1.44], [1 / *1* / 1], [none], [0],
    table.hline(),
  ),
  caption: [Arms that the published numbers do not exclude, of 61. The price classes mix euros and dollars. Run `20261223-162730_study-robot-match`.],
) <tab:match>

== Where is the market blank?

*Not blank: "cheap and good for light parts".* 37 of 61 arms pass for small parts, four of them with a price below 5,000. For items up to 2 kg two arms below 5,000 pass: the Fairino FR5 and the BIG YAM. The class of more than 5 and up to 10 kg payload with a reach of 0.5 to 1 m is even the largest group of cobots on sale, with 91 of 176 models @taesi2023. Another cheap arm for light parts is not a new offer.

*Not blank either: a cheap cobot with a known stop.* In the pages that we read, 10 of 69 arms have stopping data. One of them costs 4,900 euros: the manual of the Fairino FR5 states that after an emergency stop at full speed, reach and load joint 1 turns another 0.51 rad in 0.42 s, and joint 2 another 0.63 rad in 0.50 s @fairinomanual. At its reach of 0.92 m this is a way of about 0.47 m and 0.58 m. (For the Doosan A0509: 0.29 rad in 0.17 s @doosanstop.) An earlier version of this report said that no arm below 5,000 has such data. That was wrong; we had not found the manual.

*Perhaps blank: a light arm with proven endurance and stopping.* We call an arm light if its own mass is 10 kg or less. Among the light arms, only the small Meca500, with 0.5 kg payload, has stopping data in the pages that we read. Continuous payload, the load that an arm can carry for hours, is published for few of them. Kinova gives 2 kg for the Gen3 @kinovagen3. A reseller gives 3 kg at 0.6 m for the Galaxea A1X. The authors of RAIPAL report 5 kg for 25 minutes in the text of their paper @raipal2026. The authors of Blue estimate about 2 minutes for 2 kg at full reach @gealy2019. We found no light arm with both numbers.

*Perhaps blank, too: a strong arm at a low price.* For a need of 6 kg we found no arm with a published price below 10,000.

These are statements about _published numbers that we found_. A price is missing for 24 arms, and a manual that we did not open can close a gap, as the Fairino manual did.

== Why improve this arm, if a 5 kg cobot costs 4,900? <sec:why-arm>

This is a fair question, and a client may well answer it with "do not" (@tab:rivals).

#figure(placement: auto,
  table(
    columns: (1.5fr, 1.4fr, 1.4fr, 1.4fr),
    table.header(table.hline(), [], [*Fairino FR5*], [*BIG YAM*], [*reBot B601-RS*], table.hline(stroke: .5pt)),
    [Price], [4,900 EUR (reseller)], [4,999 USD], [1,799 USD],
    [Payload; own mass], [5 kg; 22 kg], [4 kg; 5.3 kg], [2.5 kg; 6.7 kg],
    [Reach], [0.92 m], [1.06 m], [0.75 m with gripper],
    [Stopping data], [yes], [not found], [not found],
    [Design files open], [no], [no], [yes],
    table.hline(),
  ),
  caption: [Two arms that already pass for items up to 2 kg, beside the arm of this study. Published values @fr5price @seeed2026; `robots.csv`.],
) <tab:rivals>

If the only need is to move 2 kg beside a person, the FR5 is the better choice today. Three reasons to study a light arm remain, and none of them is strong alone:

- *Mass.* A light arm can be carried to another table, and has less mass to hit somebody. How much this is worth to a client, nobody has told us; our visits ask (@sec:field).
- *Price.* About 3,000 less for the arm. But the arm is only about a third of the bill.
- *Open design.* Every length, motor and gear can be read and changed. This makes the arm a good _object of study_. What we learn about it is meant for other light arms, too.

The fourth usual reason, a fine sense of touch, does not help us here, because the changes of this report make touch worse. So the reason for this research is knowledge first: *what must a light arm have, so that it can be shown that it works for hours and stops in a known distance?*

#endbox[For light work many arms exist, and at least one cheap cobot also has a published stop. We did not find a _light_ arm with proven load for hours and a known stop, and no strong arm at a low price.][Run `20261223-162730_study-robot-match`; repeat with `python tools/study_match.py`. One arm of 10 kg or less with both published numbers would close the first gap.][A case for a light arm, and an arm whose data are open.]
