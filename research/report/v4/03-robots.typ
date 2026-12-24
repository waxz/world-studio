#import "lib.typ": *
= Do existing robots meet these needs? <sec:robots>

#startbox[Which arms on sale, or published as open designs, can do this work already? Where is a blank place in the market?][Needed mass, reach and push of @tab:needs.]

== How the comparison is made

`robots.csv` lists 69 arms of six groups: 18 industrial cobots, 17 low-cost cobots, 4 small classic robots, 16 research arms, 9 open-source arms and 5 arms of humanoids. 61 of them publish both a payload and a reach. A program compares these two numbers with the needs of eight tasks. The needed payload is the object, or the push divided by 9.81 m/s², plus the gripper.

A pass means only: _the published numbers do not exclude this arm_. It does not mean that the arm works. Three weaknesses are important:

- *"Payload" has at least four meanings*: in the whole workspace; only with the load near the flange; only in a part of the reach (reBot B601-DM: 70 % of it); or only for a limited time (OpenArm 2.0: one minute).
- *"Reach" is measured to different points.* The same arm can have two values that differ by 0.1 m, and in one case by 0.18 m.
- *Prices are missing for 24 of the 69 arms.* So we can only say "we found no arm _with a published price_ below …".

== Result

#figure(
  image("../figures/v4_robots.svg", width: 96%),
  caption: [Published payload and reach of 61 arms, and the needs of seven tasks (stars) with a gripper of 1 kg. An arm must lie above and to the right of a star. The reach of 0.65 m is our assumption.],
) <fig:robots>
// src: run 20261223-153425_study-robot-match; research/requirements/robots.csv

#figure(
  table(
    columns: (1.75fr, .7fr, .6fr, .95fr, 2.3fr, 1.1fr),
    table.header(table.hline(), [*Task*], [*Need, kg*], [*Reach, m*], [*Arms (gripper 0.5 / 1 / 1.5 kg)*], [*With a price below 5,000 (gripper 1 kg)*], [*Own mass ≤ 10 kg*], table.hline(stroke: .5pt)),
    [Small parts up to 1 kg], [2.0], [0.65], [39 / *37* / 32], [reBot RS, YAM, Fairino FR5, BIG YAM], [7],
    [*Items up to 2 kg*], [3.0], [0.65], [32 / *31* / 28], [Fairino FR5, BIG YAM], [1],
    [Items up to 5 kg], [6.0], [0.65], [15 / *15* / 12], [none; none below 10,000], [0],
    [Load a small lathe], [4.5], [0.65], [28 / *26* / 26], [Fairino FR5], [0],
    [Serve two lathes], [4.5], [1.0], [7 / *6* / 6], [none; none below 10,000], [0],
    [Push in a clip, 70 N], [8.1], [0.65], [7 / *7* / 7], [none; none below 10,000], [0],
    [Sand, 48 N], [5.9], [0.65], [15 / *15* / 12], [none; none below 10,000], [0],
    [Grocery cases], [11.6], [1.44], [1 / *1* / 1], [none], [0],
    table.hline(),
  ),
  caption: [Arms that the published numbers do not exclude, of 61. The price classes mix euros and dollars. Run `20261223-153425_study-robot-match`.],
) <tab:match>

== Where is the market blank?

*Not blank: "cheap and good for light parts".* 37 of 61 arms pass for small parts, four of them with a price below 5,000. The class of more than 5 and up to 10 kg payload with a reach of 0.5 to 1 m is even the largest group of cobots on sale, with 91 of 176 models @taesi2023. Another cheap arm for light parts is not a new offer.

*Perhaps blank, 1: a light arm with proven endurance and stopping.* Continuous payload, the load that an arm can carry for hours, is published for almost no arm. Kinova gives 2 kg for the Gen3 @kinovagen3. A reseller gives 3 kg at 0.6 m for the Galaxea A1X. The authors of RAIPAL report 5 kg for 25 minutes @raipal2026. The authors of Blue estimate about 2 minutes for 2 kg at full reach @gealy2019. Stopping data exist for 6 of 69 arms, and for none of the low-cost and light arms. Below about 5,000 we found no arm that publishes both numbers.

*Perhaps blank, 2: a strong arm at a low price.* For needs of 6 kg and more we found no arm with a published price below 10,000.

Both statements are about _published numbers that we found_. An unpublished price can close the second gap. A maker who measures his arm next week closes the first. The first gap is interesting for research, because it asks for knowledge and not only for a lower price: What must a light arm have, so that it can be _shown_ that it works for hours and stops in a known distance?

#endbox[For light work many arms exist. Missing are light, low-cost arms with proven continuous load and stopping distance, and strong arms at a low price.][Run `20261223-153425_study-robot-match`; repeat with `python tools/study_match.py`. One arm with both published numbers and a price below 5,000 would disprove the first gap.][A case in the first gap, and an arm whose data are open.]
