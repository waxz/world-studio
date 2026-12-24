#import "lib.typ": *
= Results <sec:results>

#startbox[Which joint limits the arm? Which change helps it? Do the best changes meet the requirements R1 to R6?][The measures of @tab:measures, all calculated.]

The first three sections use a simple job, 2 kg in the hand and no extra gripper. They explain the arm. From @sec:back on, the real cases of @tab:cases are used.

== What does each joint need? [S] <sec:demand>

#figure(
  image("../figures/v4_demand.svg", width: 100%),
  caption: [Demand of the six joints. Left: hardest moments (90 % of the outer tasks). The parts do not add up, because each has its own hardest task. Right: a pick-and-place cycle of 5 s with 2 kg. Run `20261223-145538_study-demand`.],
) <fig:demand>

@fig:demand shows three things.

- *The shoulder (J2) limits the lift* in 66 % of the outer tasks, and wrist joint J4 in the other 34 %.
- *Heat comes first.* The arm lifts 2.4 kg, but in the typical cycle it can carry only 1.4 kg for hours. Shoulder and elbow need 111 and 106 % of their rated torque. More than half of this is used for the arm's own weight.
- *J1, J5 and J6 are too large* for this job. They use at most 13 % of their rated torque. This holds only for loads on the tool axis, without pressing or screwing.

So we look for help for J2 first, then for J3 and J4, and for savings at J1.

== What does one change do? [S] <sec:single>

#figure(
  image("../figures/v4_ranking.svg", width: 100%),
  caption: [One change at a time against the arm as sold. Dot: middle of 60 draws with random errors. Bar: 90 % of the draws. "Load for hours" is the typical cycle of 5 s. Run `20261223-152013_study-ranking`.],
) <fig:rank>

#figure(
  table(
    columns: (1.35fr, 2.9fr, 2fr),
    table.header(table.hline(), [*Choice*], [*What we found*], [*Why*], table.hline(stroke: .5pt)),
    [Motor, shoulder], [only 2 of 16 other motor types improve the load. The larger DM-J8009P (+\$156): load +20 %, stop −13 %], [most are weaker; then J4 becomes the limit],
    [Motor, elbow or wrist], [every heavier motor there lowers the load], [the shoulder must carry it],
    [Motor, base], [a small one (−\$114) changes nothing here; a still smaller one makes the stop 46 % longer], [J1 turns the arm, but does not lift],
    [Gear ratio], [shoulder 9 → 11 to 14: load +21 %. Above 14 only friction and slowness grow. At J1, J3, J5, J6 no gain], [only the shoulder lacks torque],
    [Peak torque +20 %], [shoulder: load +21 %, load for hours 0], [peak torque buys lifting],
    [Rated torque +20 %], [all motors: load 0, typical load for hours +53 %], [rated torque buys hours. Better cooling is worth more than any single change],
    [Elbow motor on the base side], [linkage: load +22 %, stop −15 %. Belt: +12 %, −4 %, and in bad cases a _longer_ stop], [the shoulder no longer carries the reaction of the elbow motor; but losses eat the gain (@sec:elbow)],
    [Wrist motors at the elbow], [load +11 %, load for hours +37 %], [0.9 kg moves nearer to the base],
    [Spring at the shoulder], [load +22 %, load for hours +19 %, stop −16 %; but the arm feels a push 27 % later], [it carries weight without current; its guide adds friction],
    [Lengths], [longer links reach more tasks (up to 46 %, now 40 %); the load at the same place hardly changes], [the place decides the lever, not the link],
    [Walls 30 % thinner], [mass −0.19 kg, load +2 %, bending 1.2 → 1.7 mm. Stress is far below the limit], [the tubes are only a small part of the mass],
    table.hline(),
  ),
  caption: [Results of all single choices. Runs `20261223-145813` to `-152107`, names in @sec:data. Values without a range are for the middle assumptions.],
) <tab:single>
// src: notes_v4_technical.md S2 (a)-(g); wrist motors: 3 x 0.31 kg; J1 weaker motor DM-J4310, AK45-10

An earlier text of ours said that 30 % thinner walls give 5 % more load. This was too high: it made the whole structure lighter, not only the tubes. The correct value is about *2 %*.

*Four ways, one effect.* Spring, larger motor, larger ratio and base-side elbow all help the shoulder, and all give about +20 % load. None gives more, because then J4 stops the arm.

== Which changes add up? [S] <sec:pairs>

#figure(
  table(
    columns: (2.5fr, 1.2fr, 1.3fr, 1.9fr),
    table.header(table.hline(), [*Two changes*], [*Sum of both alone*], [*Together*], [*Rule*], table.hline(stroke: .5pt)),
    [spring + larger shoulder ratio], [+41 %], [+21 %], [same joint: choose *one*],
    [spring + elbow motor on base side (belt)], [+41 %], [+20 %], [same joint: choose *one*],
    [spring + more torque at J4 (ratio 12.5)], [+20 %], [*+39 %*], [the _next_ joint: they *multiply*],
    [spring + J4 as DM-J4340P (a motor on sale)], [+19 %], [*+50 %*], [the same],
    table.hline(),
  ),
  caption: [Change of the load for pairs. Runs `20261223-151420_study-pairs-pairs` and `20261223-154149_study-changes-final`.],
) <tab:pairs>
// src: J4 J4340P alone -2 % (S2a), spring +21 %

A stronger motor in the wrist joint J4 alone does nothing for the load (−2 %), because the shoulder is the limit. After the shoulder is relieved, the same motor gives another +29 points. *A choice that looks useless alone can be the right second step.* This is the main reason to look at all joints together.

From these rules we built two sets of changes with motors that are on sale:

#block(stroke: .7pt + rgb("#0072B2"), inset: 9pt, radius: 3pt, width: 100%, breakable: false)[
  *Set A*: a spring at the shoulder (J2), a DAMIAO DM-J4340P at J4 (rated 9, peak 27 N m, gear 40:1), and the small RS00 at the base (J1). Price *−\$24*, mass +0.07 kg. \
  *Set B*: set A, and the three wrist motors move to the elbow, with belts. Price *+\$66*, mass +0.21 kg.
]
// src: 40+50-114 = -24; +90 = 66

A third set, with a J4 gear ratio of 12.5 that nobody sells, was our best before we looked at the real cases. It gives less load (3.3 kg against 3.5 kg of set A). We found sets A and B only after the first results for case 1. This is a choice after the fact, and @sec:plan therefore tests it with new tasks.

== Back to the real work: heat and waiting [S] <sec:back>

Now the hand holds the 1 kg gripper all the time, and items come from the real list.

#figure(
  image("../figures/v4_heat.svg", width: 98%),
  caption: [Case 1: share of 200 stations in which no motor passes its rated torque. Set A and B: see text. Run `20261223-155137_study-case-light`.],
) <fig:heat>

*The best first step costs nothing.* If the arm as sold waits where it stopped, it stays within the rated torque in 12 % of the stations at one item every 15 s. If it folds itself into a _cool pose_ while it waits, this rises to 86 %; at 20 s from 16 to 98 %. In the cool pose the motors need only 4 % of their rated torque. This is a change of the program, not of the arm. We give the credit to the program first, and to hardware only for what is left.

*Hardware is needed for fast work.* At one item every 5 s there is no time to fold. The arm as sold passes in 1 % of the stations, set A in 8 %, and set B in 85 %. At this speed only set B helps, because it takes weight from the elbow and from J4 as well.

*The gripper decides, too.* With 0.42 kg more in the hand in place of 1 kg, the arm as sold passes 55 % of the stations at 5 s; with nothing more, 82 %. A light gripper can be worth more than a new motor. (The arm has its own small hand of 0.58 kg, which is always included. So 0.42 kg more means 1 kg in all.)

#figure(
  table(
    columns: (2.5fr, .8fr, .95fr, 1.15fr, 1.15fr, 1.1fr, 1.1fr, .8fr),
    table.header(table.hline(), [*Arm*], [*Price, \$*], [*Load, kg*], [*3 kg in … of the outer tasks*], [*Stop with 3 kg, mm*], [*Stations at 5 s*], [*Stations at 15 s*], [*Push, N*], table.hline(stroke: .5pt)),
    [As sold], [0], [2.36], [7 %], [462], [1 %], [86 %], [5.4],
    [Spring], [+40], [2.84], [39 %], [394], [9 %], [100 %], [6.9],
    [Wrist motors at the elbow], [+90], [2.62], [33 %], [367], [32 %], [98 %], [6.0],
    [Base-side elbow, linkage], [+80], [2.84], [36 %], [398], [4 %], [100 %], [4.7],
    [Base-side elbow, belt], [+60], [2.83], [35 %], [407], [1 %], [98 %], [4.6],
    [J4 as DM-J4340P], [+50], [2.32], [29 %], [453], [1 %], [85 %], [6.8],
    [Larger shoulder motor + J4 as DM-J4340P + small J1], [+92], [2.79], [73 %], [225], [8 %], [100 %], [8.2],
    [Wrist motors at the elbow + spring + small J1], [+16], [2.89], [54 %], [344], [65 %], [100 %], [7.2],
    [*Set A*], [*−24*], [*3.53*], [*100 %*], [*162*], [*8 %*], [*100 %*], [*8.4*],
    [*Set B*], [*+66*], [*4.05*], [*100 %*], [*116*], [*85 %*], [*100 %*], [*8.6*],
    table.hline(),
  ),
  caption: [Case 1 with middle assumptions. Stations: with waiting in a cool pose. All arms reach the same tasks, except the linkage, which loses some. Run `20261223-155137_study-case-light`.],
) <tab:case1>

*Does the order change against the simple job?* For load, no. For hours of work, the wrist motors at the elbow are again the best single change and the belt to the elbow the worst. What changes is the value of J4: with 3 kg in the hand it is no longer an extra but a condition.

*With wrong data.* We repeated the calculation 60 times with random errors: peak torque ±10 %, rated torque −20 to +10 %, inertia, friction and losses. Set A carries 3 kg in at least 90 % of the outer tasks in all 60 draws (load 3.1 to 4.0 kg). At 15 s at least 90 % of its stations stay within the rated torque in 97 % of the draws. The arm as sold carries 3 kg in no draw. For 5 s nothing is sure: set B passes in 60 % of the stations in the middle draw, but between 2 and 100 % in 90 % of the draws. The rated torque in the real housing decides this, and nobody has measured it. // src: run 20261223-154914_study-case-summary

*The stop needs care.* The calculated stop of set A is much shorter than that of the arm as sold (162 against 462 mm with 3 kg). A part of this is not a wonder of set A but a weakness of the arm as sold: 3 kg is more than it can hold well, so it slides. Moreover, the DM-J4340P turns slowly, 36 turns per minute at rated torque. In the work cycles this is enough. But from a tool speed of 1 m/s, joint 4 would often start the stop above this speed, and our model does not reduce the torque there. We therefore claim only "not longer". // src: notes S2a: 16 % of starts within rated speed

== Where the arm ends: lathe and sanding [S] <sec:border>

#figure(
  table(
    columns: (2.7fr, 1fr, 1fr, 1fr),
    table.header(table.hline(), [], [*As sold*], [*Set A*], [*Set B*], table.hline(stroke: .5pt)),
    [*Case 2, lathe:* 4.5 kg carried in … of the outer tasks], [0 %], [72 %], [99 %],
    [one part every 32 s: hottest motor, % of rated torque (all stations mixed)], [191 %], [145 %], [131 %],
    [one part every 60 s: the same], [138 %], [106 %], [95 %],
    [*Case 3, sanding:* 48 N for a short time, tasks], [100 %], [100 %], [100 %],
    [48 N for hours, tasks], [19 %], [2 %], [14 %],
    [15 N for hours, tasks], [27 %], [42 %], [94 %],
    table.hline(),
  ),
  caption: [Border cases. Runs `20261223-154255_study-case-lathe`, `20261223-154351_study-case-sanding`.],
) <tab:border>

*The lathe.* Set B can lift the part, but at one part every 32 s its hottest motor needs 131 % of its rated torque. It fails. Even at one part a minute only 67 % of the stations pass. A 5 kg cobot is the right tool here.

*Sanding* turns the order around. When the tool presses down, the weight of the arm helps to press. A spring takes this weight away. So the spring, one of the best choices for lifting, is one of the worst for pressing down: set A keeps 48 N for hours in only 2 % of the tasks. The best arm for sanding in our list has the wrist motors at the elbow and a larger shoulder motor instead of a spring. It reaches 68 %. No arm in our list passes.

This is the clearest result of the study for a designer: *there is no best set of motors, only a best set for a job.*

== The requirement check <sec:check>

#figure(
  [#show table: set text(size: 8.4pt)
  #table(
    columns: (2.2fr, 1.15fr, 1.15fr, 1.3fr, 1.3fr, 1.3fr),
    table.header(table.hline(), [*Requirement*], [*Source*], [*Needed*], [*As sold*], [*Set A*], [*Set B*], table.hline(stroke: .5pt)),
    [R1 item 2 kg + gripper], [W02, F01; gripper assumed], [3 kg in 90 % of outer tasks], [7 %: *fail*], [100 %: *pass*], [100 %: *pass*],
    [R1b part 1 kg + gripper], [F01], [2 kg], [2.36 kg: *pass*], [3.53 kg: *pass*], [4.05 kg: *pass*],
    [R2 item every 20 s], [F02 middle], [90 % of the stations], [98 %: *pass* if it folds], [100 %: *pass*], [100 %: *pass*],
    [R2 item every 15 s], [W16], [90 %], [86 %: *fail*, just], [100 %: *pass*], [100 %: *pass*],
    [R2 item every 6 s], [F02 shortest], [90 %], [6 %: *fail*], [14 %: *fail*], [91 %: *pass*, not sure],
    [R3 stop with 3 kg], [no number found], [≤ 462 mm], [462 mm], [162 mm: *pass*], [116 mm: *pass*],
    [R4 feel a push], [F09, no number found], [≤ 5.4 N], [5.4 N], [8.4 N: *fail*], [8.6 N: *fail*],
    [R5 motor price], [–], [≤ today], [0], [−\$24: *pass*, parts assumed], [+\$66: *fail*],
    [R6 reach], [reach assumed], [≥ 40 % of the tasks], [40 %], [40 %: *pass*], [40 %: *pass*],
    [Lathe part 3.5 kg], [F15, J16], [4.5 kg; 32 s], [*fail*], [*fail* (heat)], [*fail* (heat)],
    [Sanding 48 N], [S07], [for hours], [*fail*], [*fail*], [*fail*],
    [Clip 70 N; full bin 80 N], [F13, W19], [short push], [101 N#super[1]], [73 N#super[1]: clip only, just], [72 N#super[1]: clip only, just],
    [Item up to 5 kg], [W03], [6 kg], [*fail*], [*fail*], [*fail*],
    table.hline(),
  )],
  caption: [Requirements against the arm as sold and the two sets. Middle assumptions, all calculated. #super[1] Push that is possible for a short time in 90 % of the reached tasks of case 3, with a 1 kg tool.],
) <tab:check>
// src: runs 155137, 154255, 154351

*Not answered by this research:* protection against water and dust (J11), time to change the job (J27), repeatability (J21), life and faults, noise, a safety-rated stop, contact force limits (S14, S15), grippers. An arm that passes all lines of @tab:check can still be useless in a workshop, because it does not stand coolant.

Two results deserve attention. First, *set A is not better in everything*: it feels a touch less well, 8.4 instead of 5.4 N. The spring guide, with an assumed friction, and the 40:1 gear of the new motor cause this. The value stays far below the contact limits for people, but contact-rich work would suffer. Second, *only about 40 % of the drawn tasks are reached by any of the arms*. A base 0.2 m higher helps more than any motor (@fig:mount).

#endbox[Shoulder first, then J4. A spring, one stronger wrist motor and a smaller base motor (set A) carry items up to 2 kg with a gripper at no higher motor price. Fast work needs the wrist motors at the elbow (set B). Lathe loading and sanding stay out of reach.][Runs named in each caption, commands in @sec:register. All values are calculated with data-sheet torque and assumed losses.][One claim that a measurement can destroy.]
