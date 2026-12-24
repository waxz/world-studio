#import "lib.typ": *
= Contribution, and one claim that can fail <sec:claim>

#startbox[What is new here, what is not, and how could we be wrong?][The results of @sec:results and the open points of @tab:choices.]

== What is not new

Larger motors, gear ratios, belts, linkages, springs, motors near the base, thinner walls, the choice of motors from a catalogue, and the design of an arm together with its controller are all known (@sec:related). The equations are standard. Folding an arm to rest is common sense.

== What we offer

+ *A traced path from real work to each motor.* Every requirement has a source or the mark "assumed", and it is a line in a job file. If the line changes, everything can be calculated again.
+ *One table for all choices of one arm, with the same job.* It shows which choices replace each other (all that help the same joint) and which multiply (those that help the next joint).
+ *Heat for hours as a design goal with a real item list*, separated from what a better waiting pose gives for free.
+ *Border cases that fail.* The same changes are shown for a lathe and for sanding, where they are not enough or even wrong.
+ *Numbers that a bench test can refute* (below).

We did not find such a comparison for a light low-cost arm. This is a statement about our short search, not about the world.

== The main claim

#block(stroke: 1pt + rgb("#0072B2"), inset: 10pt, radius: 3pt, width: 100%, breakable: false)[
  *Claim.* On the tasks of case 1, set A (spring at the shoulder, DM-J4340P at joint 4, RS00 at joint 1), at no higher motor price than the arm as sold,
  + carries *3 kg* (a 2 kg item and a 1 kg gripper) in at least *90 %* of the outer tasks that it reaches, and
  + with one item every *15 s*, and waiting in a cool pose, keeps every motor within its rated torque in at least *90 %* of the stations, and
  + has a stopping distance with 3 kg that is *not longer* than that of the arm as sold.
]

In our calculation with random errors all three parts hold in 97 % of the draws. This is not a proof. The ranges of the errors are our own assumption, and an error that we did not think of is in no draw. // src: run 20261223-154914_study-case-summary raw/draws.csv: 58 of 60

== What would destroy the claim <sec:refute>

We made one value at a time worse until the claim failed.

#figure(
  table(
    columns: (2.2fr, 1.5fr, 2.4fr),
    table.header(table.hline(), [*Value to be measured*], [*Claim falls below*], [*Meaning*], table.hline(stroke: .5pt)),
    [Peak torque of the *elbow motor* RS06], [*89 % of 36 N m = 32 N m*], [small reserve: the most critical number],
    [Rated torque of the *elbow motor* in the arm's housing], [*80 % of 11 N m = 8.8 N m*], [makers measure on a test plate; a closed housing can be worse],
    [Peak torque of the shoulder motor], [69 %: 25 N m], [some reserve],
    [Peak torque of the DM-J4340P], [53 %: 14 N m], [large reserve],
    [Torque of the spring], [not even at 40 %], [a weak spring is enough],
    [Rated torque of shoulder motor and J4], [not even at 40 %], [the elbow gets hot first],
    table.hline(),
  ),
  caption: [Breaking points of the claim for set A, one value changed at a time. Run `20261223-155259_study-margin`.],
) <tab:margin>

The table surprised us. We had looked at the shoulder all the time. But after the shoulder is relieved, the *elbow motor* is the weak point. A bench test of one motor that costs \$239 can refute the claim.

== Decision rule, fixed now

- *Kept:* both critical values of the elbow motor are above their limits, with the lower end of the 95 % interval, _and_ the changed arm carries 3 kg in at least 11 of 12 test positions and does not pass its temperature limit in 4 hours of case 1.
- *Dropped:* one critical value is below its limit with the upper end of the interval, or fewer than 9 of 12 positions work.
- *Open:* everything between. Then the number that was found is reported, and the claim is not repeated.

#endbox[New is the traced comparison of all choices for one job, not a single choice. The claim is about set A; the elbow motor can refute it.][Runs `-154914` and `-155259`; anyone with an RS06 motor and a torque sensor can test the first two lines of @tab:margin.][A list of tests in order of their value.]
