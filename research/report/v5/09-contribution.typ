#import "lib.typ": *
= Contribution, and one claim that can fail <sec:claim>

#startbox[What is new here, what is not, and how could we be wrong?][The results of @sec:results and the open points of @tab:choices.]

== What is not new

Larger motors, gear ratios, belts, linkages, springs, motors near the base, thinner walls, the choice of motors from a catalogue, and the design of an arm together with its controller are all known (@sec:related). The equations are standard. Folding an arm to rest is common sense.

== What we offer

+ *A traced path from real work to each motor.* Every requirement has a source or the mark "assumed", and it is a line in a job file. If the line changes, everything can be calculated again.
+ *One table for all choices of one arm, with the same job.* It shows which choices replace each other (all that help the same joint) and which multiply (those that help the next joint).
+ *Reach by direction before strength.* The order "mount first, then motors" comes out of the job, not out of the arm.
+ *Heat for hours as a design goal with a real item list*, separated from what a better waiting pose gives for free.
+ *Border cases that fail.* The same changes are shown for a lifting cell and for sanding, where they are not enough or even wrong.
+ *Numbers that a bench test can refute* (below).

We did not find such a comparison for a light low-cost arm. This is a statement about our short search, not about the world. The closest work that we know, by Park and Asada, we have read only as an abstract. It must be read in full before any claim of novelty is made in a thesis or a paper.

== The main claim

A claim about hardware must test hardware. So both arms get the same free or cheap improvements first: the turned mount (gripper at 90°, base 0.3 m above the table) and the same cool pose. Only then we compare the motors and the spring.

#block(stroke: 1pt + rgb("#0072B2"), inset: 10pt, radius: 3pt, width: 100%, breakable: false)[
  *Claim.* On new, random tasks of case 1:
  + *Reach.* With the turned mount, the arm reaches at least *90 %* of the places with the *tool down*, 0.30 to 0.50 m away and up to 0.70 m above the table.
  + *Load.* With set A (spring at the shoulder, DM-J4340P at joint 4, RS00 at joint 1) it carries *3 kg* (a 2 kg item and a 1 kg gripper) in at least *90 %* of the far places that it reaches. The arm with its old motors, on the same mount, does this in *fewer than half* of its far places.
  + *Heat.* With one item every *15 s*, set A keeps every motor within its rated torque in at least *90 %* of the stations. This is at least *20 points more* than the arm with its old motors, which waits in the same cool pose.
]

The calculation gives: (1) 95 %; (2) 99 % against 4 %; (3) 100 % against 54 %. Of the 505 far places, 425 have the tool forward or at 45° and only 80 have it down. Nearer to the base, at 0.40 to 0.50 m with the tool down, the old motors already carry 3 kg in 89 % of the places. So the gain in load is mainly a gain for the directions forward and 45°. // run 163214

*We set these limits after we knew the results*, and the sets were also found after the first results. A calculation can therefore not confirm the claim, only a test can. New places (@sec:new) show that it does not depend on the sample.

*Not in the claim:* the price (the 48 V motor has no public price that we could read), the shorter stop (it holds only under conditions, @sec:stop), and work at 6 s. For work at 6 s, set B is a hope: 100 % in the calculation with middle values, but only 38 to 74 % of the calculations with possible errors pass.

== What would destroy the claim <sec:refute>

We made one value at a time worse until load or heat fell below 90 %.

#figure(
  table(
    columns: (2.3fr, 1.45fr, 1.45fr, 2fr),
    table.header(table.hline(), [*Value to be measured*], [*Set A, turned mount: falls below*], [*Set A, gripper as sold: falls below*], [*Meaning*], table.hline(stroke: .5pt)),
    [Peak torque of the *elbow motor* RS06 (data sheet 36 N m)], [*79 %: 28 N m*], [88 %: 32 N m], [the most critical number],
    [Rated torque of the *elbow motor* in the arm's housing (11 N m)], [*73 %: 8.0 N m*], [80 %: 8.8 N m], [makers measure on a test plate; a closed housing can be worse],
    [Peak torque of the shoulder motor], [79 %: 28 N m], [75 %: 27 N m], [some reserve],
    [Peak torque of the DM-J4340P], [42 %], [53 %], [large reserve],
    [Torque of the spring; rated torque of the other motors], [not even at 40 %], [not even at 40 %], [not critical for load and heat],
    table.hline(),
  ),
  caption: [Breaking points for set A, one value changed at a time. Run `20261223-163402_study-sure`.],
) <tab:margin>

The table surprised us. We had looked at the shoulder all the time. But after the shoulder is relieved, the *elbow motor* is the weak point. A bench test of one motor that costs \$239 can refute the claim.

*Three more values that are not motors.*

- *The gripper.* With the turned mount, set A still carries a 2 kg item in 99 % of the far places with a gripper of 1.5 kg, and in 85 % with one of 2 kg. Without the turned mount, 2 kg give 60 %.
- *The share of the peak torque* that the driver allows, 85 %. With 75 % set A still carries 3 kg in 98 % of the places on the turned mount (87 % without it).
- *The acceleration.* With 4 instead of 2 m/s² it is 90 % (74 %).

== Decision rule, fixed now

- *Kept:* both critical values of the elbow motor are above the limits for the turned mount, with the lower end of the 95 % interval, _and_ the changed arm reaches at least 27 of 30 marked places with the tool down, _and_ it carries 3 kg in at least 11 of 12 test positions, _and_ it does not pass its temperature limit in 4 hours of case 1.
- *Dropped:* one critical value is below its limit with the upper end of the interval, or the arm reaches fewer than 24 of 30 places, or fewer than 9 of 12 positions work.
- *Open:* everything between. Then the number that was found is reported, and the claim is not repeated.

#endbox[New is the traced comparison of all choices for one job, not a single choice. The claim is about the turned mount and set A; the elbow motor can refute it.][Runs `-163214`, `-163312` and `-163402`; anyone with an RS06 motor and a torque sensor can test the first two lines of @tab:margin.][A list of tests in order of their value.]
