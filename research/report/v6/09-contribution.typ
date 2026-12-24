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

#block(breakable: false)[
== The main claim

A claim about hardware must test hardware. So both arms get the same *long mount* first (gripper at 75°, base 0.3 m above the table, both links 30 % longer) and the same cool pose. Only then we compare the motors and the spring.

#block(stroke: 1pt + rgb("#0072B2"), inset: 10pt, radius: 3pt, width: 100%, breakable: false)[
  *Claim.* On new, random tasks of case 1:
  + *Reach.* With the long mount, the arm reaches at least *90 %* of the places with the *tool down*, 0.30 to 0.50 m away and up to 0.70 m above the table, when the *jaws must stand at a given angle*. This is the mean over all angles; for the worst angle it is less.
  + *Load.* With set A (spring at the shoulder, DM-J4340P at joint 4, RS00 at joint 1) it carries *3 kg* (a 2 kg item and a 1 kg gripper) in at least *90 %* of the far places that it reaches. The arm with its old motors, on the same mount, does this in *fewer than half* of its far places.
  + *Heat.* One item every *15 s*: of 100 workplaces, set A stays within its rated torque in at least *90*, and in at least *20 more workplaces* than the arm with its old motors, which waits in the same cool pose.
]
]

The calculation gives: (1) 92 %, and 70 % for the worst angle; (2) 100 % against 3 %; (3) 100 % against 28 %. The claim is about open places. A deep crate is not part of it. Nearer to the base, at 0.40 to 0.50 m with the tool down, the old motors already carry 3 kg in 78 % of the places; the gain in load is mainly for the far places. // run 165947, 170858

*Two other mounts.* With the _7th motor_ part 1 holds for every jaw angle, and parts 2 and 3 are also reached in the calculation (100 against 1 %; 100 against 45 %). With the short _turned mount_ part 1 holds *only for round parts or a suction cup*.

*We set these limits after we knew the results*, and the sets were also found after the first results. The rule for the mount was fixed before its run. A calculation can therefore not confirm the claim, only a test can.

*Not in the claim:* the price (the 48 V motor has no public price that we could read, the longer links have no quote), the shorter stop (@sec:stop), and work at 6 s. For work at 6 s, set B is a hope only (@sec:new).

== What would destroy the claim <sec:refute>

We made one value at a time worse until load or heat fell below 90 %.

#figure(
  table(
    columns: (2.3fr, 1.2fr, 1.2fr, 1.2fr, 1.5fr),
    table.header(table.hline(), [*Value to be measured: set A falls below*], [*Long mount*], [*7th motor*], [*Gripper as sold*], [*Meaning*], table.hline(stroke: .5pt)),
    [Peak torque of the *elbow motor* RS06 (data sheet 36 N m)], [*92 %: 33 N m*], [89 %: 32 N m], [88 %: 32 N m], [the most critical number],
    [Rated torque of the *elbow motor* in the arm's housing (11 N m)], [*85 %: 9.4 N m*], [82 %: 9.0 N m], [80 %: 8.8 N m], [a closed housing can be worse than the maker's test plate],
    [Peak torque of the shoulder motor], [80 %: 29 N m], [81 %: 29 N m], [75 %: 27 N m], [some reserve],
    [Peak torque of the DM-J4340P], [42 %], [53 %], [53 %], [large reserve],
    [Torque of the spring; rated torque of the other motors], [not above 40 %], [not above 41 %], [not even at 40 %], [not critical],
    table.hline(),
  ),
  caption: [Breaking points for set A, one value changed at a time. Runs `20261223-171216_study-mounts-sure`, `-163402_study-sure`.],
) <tab:margin>

The table surprised us. We had looked at the shoulder all the time. But after the shoulder is relieved, the *elbow motor* is the weak point. A bench test of one motor that costs \$239 can refute the claim.

*Three more values that are not motors.*

- *The gripper.* On the long mount, set A carries a 2 kg item in 85 % of the far places with a gripper of 1.5 kg, and in 55 % with one of 2 kg. A light gripper is a condition, not a detail.
- *The share of the peak torque* that the driver allows, 85 %. With 80 % set A still carries 3 kg in 95 % of the far places, with 75 % in 81 %.
- *The acceleration.* With 3 instead of 2 m/s² it is 88 %, with 4 m/s² 64 %.

== Decision rule, fixed now

The old motors are measured on the long mount first. Then the motors and the spring are changed, and the same arm is measured again: the same 12 far positions and the same three heat stations. We choose the stations so that, by calculation, both arms pass one of them and only set A passes the other two.

- *Kept:* the elbow motor is above both limits for the long mount, with the lower end of the 95 % interval; _and_ the arm reaches at least 27 of 30 marked places, each with its own drawn jaw angle; _and_ set A carries 3 kg in at least 11 of the 12 positions, and the old motors in at most 5; _and_ set A stays below its temperature limit at all three stations for 4 hours, and the old motors do not at two of them.
- *Dropped:* one motor value is below its limit with the upper end of the interval; or the arm reaches fewer than 24 of 30 places; or set A carries 3 kg in fewer than 9 positions; or the old motors do as well as set A in load _or_ in heat.
- *Open:* everything between. Then the numbers that were found are reported, and the claim is not repeated.

Three stations cannot prove "90 of 100". They test whether the heat calculation is right in both directions, at places where it says yes and where it says no.

#endbox[New is the traced comparison of all choices for one job, not a single choice. The claim is about the long mount and set A, with a given jaw angle; the elbow motor can refute it.][Runs `-165947`, `-170858` and `-171216`; anyone with an RS06 motor and a torque sensor can test the first two lines of @tab:margin.][A list of tests in order of their value.]
