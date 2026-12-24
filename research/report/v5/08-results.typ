#import "lib.typ": *
= Results <sec:results>

#startbox[What repairs the reach? Which joint limits the arm, and which change helps it? Do the best changes meet the requirements R1 to R6?][The measures of @tab:measures, all calculated.]

We go in the order in which the arm fails: first it does not get there, then it cannot lift, then it gets too hot.

== What repairs the reach with the tool down? [S] <sec:repair>

The arm as sold, on a base 0.2 m high, reaches only 38 % of the places of requirement R6: tool down, 0.30 to 0.50 m away. *No motor, spring or gear can change this number.* It is a question of geometry. The upper arm and the forearm are 0.24 m long each. The part from joint 4 to the tip of the tool is 0.29 m long and must point straight down, so joint 4 must stand 0.29 m above the part. For a part on a shelf this is too high and too far for the two links.

#figure(
  image("../figures/v5_repair.svg", width: 88%),
  caption: [What each change does for R6, and for all places of the job in all directions. Runs `20261223-163034_study-reach-single`, `-163124_study-reach-sets`.],
) <fig:repair>

#figure(
  image("../figures/v5_sketch.svg", width: 88%),
  caption: [Why a turned gripper helps, seen from the side. The place is 0.45 m away and 0.35 m above the table; the tool must point straight down. Blue: links. Green: gripper. Run `20261223-163806_study-sketch`.],
) <fig:sketch>

- *A higher base* helps the direction down and hurts the direction forward. Alone it never passes: at best 57 %, with a base 0.5 m high.
- *A shorter wrist* and *a wider range of joint 4* give 5 to 6 points.
- *Longer links* help more: both 20 % longer give 53 %, both 40 % longer 62 %.
- *A gripper mounted at 90°* is the best single change: 85 %, and all places of the job rise from 51 to 79 %. The arm can then keep its last links level while the gripper points down (@fig:sketch).
- *Gripper at 90° and base 0.3 m high:* 95 % for R6, and 78 % of all places. This is the only one of our combinations with the present links that passes. With links 10 % longer and the gripper at 60°, R6 is also 95 % and all places 88 %, but two links must be made new.

The rule that we set for the choice: _the smallest change that passes R6 without new links_. It gives the *turned mount*: gripper at 90°, base 0.3 m above the table. It costs a bracket and a stand; we have no price for them.

If only parts near the table are needed (up to 0.30 m high), the arm as sold reaches 84 %. So the hole is mainly above the table, at crates and shelves.

Not checked: collisions of the turned gripper with the arm, with a crate or with the table, and the cable. This must be done with a drawing and a printed bracket before anything else is built (@sec:plan).

The next three sections explain the strength of the arm with a simple job: 2 kg in the hand, no extra gripper, base at the table. From @sec:back on, the real cases of @tab:cases are used.

== What does each joint need? [S] <sec:demand>

#figure(
  image("../figures/v5_demand.svg", width: 100%),
  caption: [Demand of the six joints. Left: *one* far place (0.64 m away, 0.26 m above the table, tool forward) with 3 kg in the hand; the parts add up to the number on the bar. Right: a typical pick-and-place cycle of 5 s with 2 kg. Runs `20261223-162623_study-byhand`, `-145538_study-demand`.],
) <fig:demand>

@fig:demand shows three things.

- *The shoulder (J2) limits the lift* in 66 % of the far places, and wrist joint J4 in the other 34 %. In the example place the shoulder needs 36.4 N m and may give 30.6.
- *Heat comes first.* The arm lifts 2.4 kg, but in the typical cycle it can carry only 1.4 kg for hours. Shoulder and elbow need 111 and 106 % of their rated torque. More than half of this is used for the arm's own weight.
- *J1, J5 and J6 are too large* for this job. They use at most 13 % of their rated torque. This holds only for loads on the tool axis, without pressing or screwing.

So we look for help for J2 first, then for J3 and J4, and for savings at J1.

== What does one change do? [S] <sec:single>

#figure(
  image("../figures/v5_ranking.svg", width: 100%),
  caption: [One change at a time against the arm as sold. Dot: middle of 60 draws with random errors. Bar: 90 % of the draws. "Load for hours" is the typical cycle of 5 s. Run `20261223-152013_study-ranking`.],
) <fig:rank>

#figure(placement: auto,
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
    [Lengths], [longer links reach more places (@sec:repair); the load at the same place hardly changes], [the place decides the lever, not the link],
    [Walls 30 % thinner], [moving mass −0.19 kg, load +2 %, bending 1.2 → 1.7 mm. Stress is far below the limit], [the tubes are only a small part of the mass],
    table.hline(),
  ),
  caption: [Results of all single choices, simple job. Runs `20261223-145813` to `-152107`, names in @sec:data. Values without a range are for the middle assumptions.],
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
  *Set A*: a spring at the shoulder (J2), a DAMIAO DM-J4340P at J4 (rated 9, peak 27 N m, gear 40:1), and the small RS00 at the base (J1). Motor and spring price *−\$24, if* the motor for J4 costs \$175 (see below). Moving mass +0.07 kg; the spring stands on the base (about 0.2 kg of steel and its guide). \
  *Set B*: set A, and the three wrist motors move to the elbow, with belts. Price *+\$66* under the same condition. Moving mass +0.21 kg.
]
// src: 40+50-114 = -24; +90 = 66

*Voltage.* The reBot works with 48 V. The \$175 for the DM-J4340P are the price of the 24 V version @seeed2026. The maker sells a 48 V version with the same torque, but on the pages that we could open no price was shown for it. (Search results show about 214 to 226 euros for the motor, without saying which version.) So *the price of set A is open*: −\$24 if the 48 V motor costs the same, and above the price of today if it costs more than about \$199. With the 24 V version a voltage converter would be needed, which also has to take the energy that comes back in braking.

The two sets were found after the first results for case 1 were known. This is a choice after the fact. We therefore repeat the final result with new places (@sec:new).

== Back to the real work: load and heat [S] <sec:back>

Now the hand holds the 1 kg gripper all the time, items come from the real list, and the base stands 0.2 m above the table.

#hand([one item and one station through set A])[
  _The place:_ 0.64 m away, 0.26 m above the table, tool forward. The item weighs 2 kg, the gripper 1 kg. The shoulder may give 30.6 N m for a short time and 11 N m for hours.

  _Lifting, as sold:_ own weight 11.8 + item and gripper 3 × 9.81 × 0.62 = 18.2 + speeding up 6.3 = *36.4 N m* (the parts are rounded). This is more than 30.6. The arm fails. \
  _Lifting, set A:_ own weight 12.0 − spring 14.5 + 18.2 + 6.3 + friction of the spring 0.5 = *22.5 N m*. The arm lifts it.

  _Heat, as sold:_ every 15 s one item with the "heat mass" 0.8 kg. For 5 s the arm works; the shoulder feels 20.5 N m (effective). Then 10 s of waiting. If it waits where it stopped, it holds 17.9 N m: √((5 × 20.5² + 10 × 17.9²) / 15) = *18.8 N m*, too much. In a cool pose it holds almost nothing: √((5 × 20.5² + 0) / 15) = *11.8 N m*. Better, but still above 11. \
  _Heat, set A:_ working 6.5 N m, cool pose 0.6 N m: √((5 × 6.5² + 10 × 0.6²) / 15) = *3.8 N m*. Cool. \
  The complete program, with movement and all six motors, gives for the hottest motor of this station 119 % of its rated torque as sold and 66 % with set A. In set A this is no longer the shoulder but the *elbow*. // run 162623
]

#figure(
  image("../figures/v5_heat.svg", width: 98%),
  caption: [Case 1: share of 200 stations in which no motor passes its rated torque. A station is one robot that repeats the same move all day. Run `20261223-161432_study-case-bench`.],
) <fig:heat>

*The best first step costs nothing.* If the arm as sold waits where it stopped, it stays within the rated torque in 9 % of the stations at one item every 15 s. If it folds itself into a _cool pose_ while it waits, this rises to 69 %. How much folding gives depends on the way of folding, on the height of the base, on the mount and on the sample of stations. Over all our calculations the arm as sold gets to *about 55 to 90 %*. This is a change of the program, not of the arm. We give the credit to the program first, and to hardware only for what is left. // 161432 9->69; samples 162828 62-79; base 0 155019 78-91; draws median 58; turned 54; independent 76 (coordinator)

*Hardware is needed for fast work.* At one item every 6 s there is almost no time to fold. The arm as sold passes in 4 % of the stations, set A in 36 %, and set B in 92 %. Set B helps because it takes weight from the elbow and from J4 as well.

*The gripper decides, too.* With 0.42 kg more in the hand in place of 1 kg, the arm as sold passes 94 % of the stations at 15 s instead of 69 %. A light gripper can be worth more than a new motor. (The arm has its own small hand of 0.58 kg, which is always included. So 0.42 kg more means 1 kg in all.)

#figure(placement: auto,
  table(
    columns: (2.6fr, .85fr, .9fr, 1.2fr, 1.1fr, 1.1fr, .8fr),
    table.header(table.hline(), [*Arm (base 0.2 m)*], [*Price, \$*], [*Load, kg*], [*3 kg in … of the far places*], [*Stations at 6 s*], [*Stations at 15 s*], [*Push, N*], table.hline(stroke: .5pt)),
    [As sold], [0], [2.21], [7 %], [4 %], [69 %], [5.8],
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
  caption: [Case 1 with middle assumptions. Stations: waiting in a cool pose. None of these changes alters the places that are reached, except the linkage, which loses some. #super[1] With the price of the 24 V motor; the price of the 48 V version is open. Run `20261223-161432_study-case-bench`.],
) <tab:case1>
// src: 161432 cases.csv; wrist+spring+J1 ok_6 81.5; walls 72.5, 4.5

*No single change is enough for the load.* The spring, the linkage and the belt each bring the 3 kg to about half of the far places. Only the sets with a stronger J4 bring them to all.

== The same result for each direction [S] <sec:dirs>

A mean over all directions can hide a weak one. @tab:dirs therefore shows each direction for itself.

#figure(placement: auto,
  [#show table: set text(size: 8.6pt)
  #table(
    columns: (1.5fr, 1.15fr, .95fr, .9fr, 1.1fr, 1.1fr, 1.1fr),
    table.header(table.hline(), [*Arm*], [*Tool points*], [*Places counted*], [*Load, kg*], [*3 kg in …*], [*Stations at 6 s*], [*Stations at 15 s*], table.hline(stroke: .5pt)),
    [*As sold*], [down (0.40–0.50 m)], [91], [2.84], [79 %], [4 %], [64 %],
    [R6: 38 %], [45° down (far)], [177], [2.08], [8 %], [12 %], [74 %],
    [], [forward (far)], [213], [2.33], [5 %], [0 %], [82 %],
    table.hline(stroke: .3pt),
    [*Set A*], [down (0.40–0.50 m)], [91], [5.22], [100 %], [100 %], [100 %],
    [R6: 38 %], [45° down (far)], [177], [3.89], [100 %], [50 %], [100 %],
    [], [forward (far)], [213], [3.52], [100 %], [10 %], [100 %],
    table.hline(stroke: .3pt),
    [*Set B*], [down (0.40–0.50 m)], [91], [5.54], [100 %], [100 %], [100 %],
    [R6: 38 %], [45° down (far)], [177], [4.17], [100 %], [100 %], [100 %],
    [], [forward (far)], [213], [4.02], [100 %], [72 %], [100 %],
    table.hline(stroke: .3pt),
    [*As sold, turned mount*], [down (0.40–0.50 m)], [269], [2.98], [89 %], [10 %], [62 %],
    [R6: 95 %], [45° down (far)], [208], [2.05], [4 %], [7 %], [55 %],
    [], [forward (far)], [217], [2.05], [6 %], [14 %], [54 %],
    table.hline(stroke: .3pt),
    [*Set A, turned mount*], [down (0.40–0.50 m)], [269], [5.04], [99 %], [79 %], [100 %],
    [R6: 95 %], [45° down (far)], [208], [3.99], [99 %], [68 %], [100 %],
    [], [forward (far)], [217], [3.89], [99 %], [75 %], [100 %],
    table.hline(stroke: .3pt),
    [*Set B, turned mount*], [down, 45°, forward], [694], [4.2 to 5.6], [98–99 %], [100 %], [100 %],
    table.hline(),
  )],
  caption: [Case 1 for each direction. In a station of this table both places have the same direction. Run `20261223-163214_study-dir-heat`.],
) <tab:dirs>

Three things can be read from the table.

- *Tool down, the arm as sold is weak in reach and nearly strong enough in load.* The places that it reaches are near, so 3 kg are possible in 79 % of them.
- *Turning the gripper repairs the reach but not the strength.* The arm as sold with the turned mount carries 3 kg in only 4 to 6 % of the far places. So the motors are needed after all: *first the mount, then the motors.*
- *Set A and the turned mount fit together.* All three directions pass in load and at 15 s. The mount even helps at 6 s (68 to 79 % of the stations), but not enough.

== New places, and wrong motor data [S] <sec:new>

*New places.* The sets were chosen on one sample of places. We repeated the final arms on 3,000 new ones, with new stations. As sold: 2.19 kg, 3 kg in 3 % of the far places, 72 % of the stations at 15 s, R6 39 %. Set A: 3.57 kg, 100 %, 100 %, R6 39 %. Set A with the turned mount: 3.93 kg, 100 %, 100 %, R6 94 %. Nothing important changed. // src: run 20261223-163312_study-dir-final

*Wrong motor data.* We repeated the calculation, each time with other possible motor errors. How often set A passes depends on how large we allow the errors to be, and nobody has measured them:

#figure(
  table(
    columns: (2.3fr, 1fr, 1fr, 1.5fr, 1.5fr),
    table.header(table.hline(), [*True value, as part of the maker's value*], [*As sold*], [*Set A*], [*Set A, turned mount*], [*Set B, turned mount*], table.hline(stroke: .5pt)),
    [peak 0.9–1.1, rated 0.8–1.1], [0 %], [99 %], [100 %], [100 %],
    [peak 0.8–1.1, rated 0.7–1.1], [0 %], [53 %], [88 %], [100 %],
    [peak 0.8–1.1, rated 0.6–1.1], [0 %], [42 %], [67 %], [100 %],
    [peak 0.7–1.1, rated 0.6–1.1], [0 %], [31 %], [52 %], [91 %],
    table.hline(),
  ),
  caption: [Share of 1,000 calculations in which the arm carries 3 kg in at least 90 % of the far places _and_ keeps at least 90 % of the stations within the rated torque at 15 s. Run `20261223-163402_study-sure`.],
) <tab:wide>

*The first line must not be read as a proof.* It is high because its error range ends where set A begins to fail. The other lines show that set A stands or falls with the true torque of its motors. Only a measurement can decide (@sec:refute). For fast work nothing is sure: at 6 s, set B with the turned mount passes in 74 % of the calculations of the first line and in 38 % of the last.

== The stop [S] <sec:stop>

We compare the stop with 2 kg, because the arm as sold cannot hold 3 kg well. Joint 4 of the sets turns slowly: from a tool speed of 1 m/s, 26 % of the starts are above its rated speed. With the 24 V version 3.7 % are even above its highest possible speed, so the arm cannot make them. We count only starts that both arms can make, and let the torque fall in a straight line to zero at the highest speed of the motor. This is a cautious assumption.

#figure(placement: auto,
  table(
    columns: (2.8fr, 1fr, 1fr, 1fr),
    table.header(table.hline(), [*Stop with 2 kg from 1 m/s, 1,534 places, 48 V motor*], [*As sold*], [*Set A*], [*Set B*], table.hline(stroke: .5pt)),
    [not exceeded in nine of ten places, torque falls with speed], [183 mm], [115 mm], [102 mm],
    [– tool down / 45° / forward], [130 / 182 / 189], [106 / 118 / 114], [91 / 104 / 103],
    [the same with full torque at every speed], [160 mm], [111 mm], [98 mm],
    [middle value, torque falls with speed], [119 mm], [91 mm], [77 mm],
    [middle value, only starts with joint 4 below its rated speed], [51 mm], [89 mm], [77 mm],
    table.hline(),
  ),
  caption: [Stopping distance. Run `20261223-161836_study-dir-stop`, base 0.2 m, gripper straight.],
) <tab:stop>

In the hard cases the sets stop earlier. But from slow starts they stop _later_ than the arm as sold, probably because the heavy rotor behind the 40:1 gear of joint 4 must be stopped, too. With the 24 V motor and falling torque, set A does not stop within 1 m in 4 % of the places. *So "shorter stop" is a result with conditions, and no longer a part of our claim.* The stronger motor at joint 4 is justified by the load, not by the stop.

== Where the arm ends: heavy parts and sanding [S] <sec:border>

The same arms, in the harder jobs (@tab:border):

#figure(placement: auto,
  table(
    columns: (2.9fr, 1fr, 1fr, 1fr),
    table.header(table.hline(), [], [*As sold*], [*Set A*], [*Set B*], table.hline(stroke: .5pt)),
    [*Case 2, lifting cell, 3.5 kg part:* 4.5 kg carried in … of the far places], [0 %], [100 %], [100 %],
    [stations within the rated torque, one part every 32 s], [0 %], [8 %], [40 %],
    [the same, one part every 60 s], [0 %], [86 %], [98 %],
    [*Small lathe, 0.5 kg part:* 1.5 kg carried in … of the far places], [100 %], [100 %], [100 %],
    [stations within the rated torque, one part every 32 s], [0 %], [100 %], [100 %],
    [the same, one part every 60 s], [17 %], [100 %], [100 %],
    [*Case 3, sanding:* 48 N for a short time, places], [100 %], [100 %], [100 %],
    [48 N for hours, places], [17 %], [7 %], [21 %],
    [15 N for hours, places], [22 %], [54 %], [94 %],
    table.hline(),
  ),
  caption: [Border cases, base 0.2 m, gripper straight. Case 2 and the lathe use only the directions down and forward, and heights up to 0.30 m; 20 % of these places are reached. Runs `20261223-162358_study-case-lift`, `-162456_study-case-turning`, `-162553_study-case-sanding`.],
) <tab:border>

*The lifting cell.* The sets can lift the part of 3.5 kg. The real cell makes 600 to 700 lifts a day (F16), which is one every 41 to 48 s if they are spread over 8 hours. This lies between our two lines. At 32 s both sets get too hot; at 60 s set B passes. So the case is on the border and not clearly lost.

*The lathe.* With the real part of 0.5 kg the arm as sold is strong enough but gets too hot, because it holds its position near the chuck for a long time. Set A passes. (An earlier version of this report used 3.5 kg here. This was a reading error: that part belongs to the lifting cell.)

*Sanding* turns the order around. A short push of 48 N is possible for every arm, and for hours for none. When the tool presses down, the weight of the arm helps to press. A spring takes this weight away. So the spring, one of the best choices for lifting, is one of the worst for pressing down: with the tool down, set A keeps 48 N for hours in none of its places. The best arm for sanding in our list has the wrist motors at the elbow and a larger shoulder motor instead of a spring. It reaches 68 %.

This is the clearest result of the study for a designer: *there is no best set of motors, only a best set for a job.*

== The requirement check <sec:check>

@tab:check puts the arms against the requirements of @sec:case.

#figure(placement: auto,
  [#show table: set text(size: 8.4pt)
  #table(
    columns: (2.1fr, 1.45fr, 1.2fr, 1.2fr, 1.2fr, 1.4fr),
    table.header(table.hline(), [*Requirement*], [*Needed*], [*As sold*], [*Set A*], [*Set B*], [*Set A, turned mount*], table.hline(stroke: .5pt)),
    [*R6 reach, tool down*], [90 % of the places 0.30–0.50 m], [38 %: *fail*], [38 %: *fail*], [38 %: *fail*], [95 %: *pass*],
    [R1 item 2 kg + gripper (W02, F01)], [3 kg in 90 % of the far places], [7 %: *fail*], [100 %: *pass*], [100 %: *pass*], [99 %: *pass*],
    [R1b part 1 kg + gripper (F01)], [2 kg], [2.21 kg: *pass*], [3.56 kg: *pass*], [4.03 kg: *pass*], [3.89 kg: *pass*],
    [R2 item every 20 s (F02 middle)], [90 % of the stations], [88 %: *fail*, just], [100 %: *pass*], [100 %: *pass*], [100 %: *pass*],
    [R2 item every 15 s (W16)], [90 %], [69 %: *fail*], [100 %: *pass*], [100 %: *pass*], [100 %: *pass*],
    [R2 item every 6 s (F02 shortest)], [90 %], [4 %: *fail*], [36 %: *fail*], [92 %: *pass*, not sure], [72 %: *fail*],
    [R3 stop with 2 kg], [≤ 183 mm], [183 mm], [115 mm: *pass*, 48 V], [102 mm: *pass*, 48 V], [not calculated],
    [R4 feel a push], [≤ 5.8 N], [5.8 N], [8.5 N: *fail*], [8.6 N: *fail*], [not calculated],
    [R5 motor price], [≤ today], [0], [*open* (48 V)], [*open*, higher], [*open*],
    [Lifting cell 3.5 kg (F15, F16)], [4.5 kg; every 41–48 s], [*fail*], [*border*], [*border*], [not calculated],
    [Sanding 48 N (S07)], [for hours], [*fail*], [*fail*], [*fail*], [not calculated],
    [Item up to 5 kg (W03)], [6 kg], [*fail*], [*fail*], [*fail*], [*fail*],
    table.hline(),
  )],
  caption: [Requirements against the arm as sold, the two sets, and set A with the turned mount. Middle assumptions, all calculated; stations with waiting in a cool pose. The clip of 70 N (F13) is left out: a short push of 76 N in nine of ten places is calculated for set A, but not in the direction and pose of the real station.],
) <tab:check>
// src: runs 161432, 163214, 161836, 162358, 162553

*Touch is given up on purpose.* Set A feels a push less well than the arm as sold, 8.5 instead of 5.8 N. The spring guide, with an assumed friction, and the 40:1 gear of the new motor cause this. For lifting and placing we accept it. For work that needs a fine touch, set A is the wrong arm; there the base-side elbow is better (4.7 N).

*Not answered by this research:* protection against water and dust (J11), time to change the job (J27), repeatability (J21), life and faults, noise, a safety-rated stop, contact force limits (S14, S15), grippers. An arm that passes all lines of @tab:check can still be useless in a workshop, because it does not stand coolant.

#endbox[First the mount, then the motors. The arm as sold does not get to most places with the tool down; a turned gripper and a higher base repair this. Then the shoulder limits the load, and after it joint 4: set A carries a 2 kg item with a gripper in the far zone. Folding while waiting solves much of the heat; fast work needs the wrist motors at the elbow (set B). Continuous sanding stays out of reach.][Runs named in each caption, commands in @sec:register. All values are calculated with data-sheet torque and assumed losses.][One claim that a measurement can destroy.]
