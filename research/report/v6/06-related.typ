#import "lib.typ": *
= What existing research has done <sec:related>

#startbox[For every design choice: how did others define the problem, how did they solve it, what did they learn, and what is still open?][The choices of @tab:tradeoffs.]

Works marked (a) are known to us only from the abstract or from descriptions by others. The search was short: English queries of one general search engine, plus the papers of the project. @sec:protocol describes it. _Open_ means: not found in this search. It is not a proof that nobody has done it.

== One table for all choices

@tab:choices orders the known work by the design choice.

#figure(placement: auto,
  [#show table: set text(size: 8.2pt)
  #table(
    columns: (.95fr, 1.65fr, 2fr, 1.75fr, 1.55fr),
    table.header(table.hline(), [*Choice*], [*How the problem was defined*], [*How it was solved*], [*What was learned*], [*Open for us*], table.hline(stroke: .5pt)),
    [*Motors*], [Zhou, Bai, Hansen: lowest mass, limits for rated and peak torque and speed @zhou2012], [motors and gearboxes from a catalogue, search without gradients], [mass of a five-joint arm −41 %], [heat with a real mixture of items; stopping],
    [*Gear ratio*], [Gingras et al.: mass that a person feels in a hit @gingras2025; Kumar et al.: cost of a motion @kumar2025], [sweep of ratios; search of belt ratios with limits at the motors], [the ratio decides felt mass; 3 kg were possible only with new ratios], [which joint gains, for hours of work],
    [*Place of the motors*], [Asada, Youcef-Toumi (a): inertia of direct-drive arms @asada1984; LIMS: light forearm @lims2015], [closed linkage; motors at the shoulder with cables], [less moving mass; inertia can be decoupled], [size of the effect alone, with losses],
    [*Belt, linkage*], [ARMADA, MEVION, AthenaZero: strong low-cost arms @armada2025 @mevion2026 @athena2026], [parallel bars or belt to the elbow, designed by hand], [such arms work], [loss, play and stiffness of small transmissions],
    [*Spring*], [Vermeulen, Wisse (a): arm that cannot hurt @vermeulen2010; Lee, Yoo: lower joint torque @leeyoo2026], [adjustable balance; spring with guide], [peak torque −73 % without friction in the data, only −21 % at the motor], [friction limit for an arm that must feel],
    [*Lengths, walls*], [Zhou, Bai: mass with a stress limit @zhou2015; Gulec, Ertugrul (a): mass and bending @gulec2023], [search with finite elements; evolutionary search (NSGA-II)], [motors and walls can be searched together], [effect on stop and heat for a light arm],
    [*Structure and controller*], [Park, Asada (a): shortest settling time @park1993 @park1994], [geometry, actuator places and gains optimized together], [prototype built and tested in the 1990s], [load in the hand, catalogue motors, torque limits not named in the abstracts],
    [*Validation*], [RoboBuilder: do designs that pass in simulation work? @robobuilder2026], [test, correct the simulator, search again], [0 of 15 designs worked before, 66 % after the correction], [everything on our arm],
    table.hline(),
  )],
  caption: [Existing research, ordered by design choice. @tab:related in the appendix compares the design studies in more detail.],
) <tab:choices>

== Four works that shape this report

*Park and Asada (a)* are the closest work that we found, and it is more than thirty years old. They optimized the shape of a two-link arm, the places of its actuators and the gains of its controller together, for a short settling time after a fast motion, and tested a prototype @park1993 @park1994. So neither "where should the motor be?" nor "judge the arm together with its controller" is a new idea. *We know these papers only from their abstracts.* They must be read in full before our statement about novelty (@sec:claim) can stand.

*Bicchi and Tonietti* ask how fast an arm can move if a hit must stay harmless at any moment @bicchi2004. *Zinn et al. (a)* divide each joint between a large motor at the base and a small fast one at the joint @zinn2004. Both reduce the danger of a hit. We found no stopping distance in what we could read.

*Bowling and Khatib (a)* describe the worst acceleration of a tool under limited motor torque @bowling2005, and choose motors with it @bowling2003. Our measures of load and stop follow this idea and the older dynamic load capacity @wang1988.

*Lee and Yoo* measured what theory leaves out: friction took away most of the calculated gain of a spring @leeyoo2026. Other work gives the theory of springs @deepak2012, optimized springs with motions (a) @marchal2024, and shows that the best balance changes by more than 40 % with the set of tasks @abbadi2026.

== What we learn from this

+ *Every single solution is known.* None of the changes in this report is an invention.
+ *The goal is mostly mass, energy or the danger of a hit.* Work for hours with a real mixture of items, together with stopping, is a combination that we did not find for a light low-cost arm.
+ *Each study fixes most choices and changes one or two.* So it is hard to see which choice helps which joint, and which choices replace each other.
+ *Losses decide.* Calculated gains of springs and transmissions can disappear in friction. A calculation must include a loss, and a test must measure it.

Search programs exist that change many things at once @bahari2026 @kulz2026 @kawaharazuka2025 @l2d2026. We use a slower way: one change at a time, then a few combinations. It gives a reason for each result, and it shows where a search would be worth it.

#endbox[For each choice a good solution exists, but the goals differ, and losses are often unknown. Not found: a comparison of all choices for one light arm with the same real job, including heat for hours and stopping.][The papers cited in the table; the search protocol in @sec:protocol. One paper with such a comparison would disprove the last sentence.][The list of changes to calculate, and the duty to include losses.]
