= Related research: advances, limits and what we can use <sec:related>

Papers that we know only from the abstract or from descriptions by others are marked with (a). @sec:protocol gives the search protocol, and @tab:related in the appendix compares the design studies with the same questions.

== Existing advances

=== Structure and control designed together

The closest work that we found is more than thirty years old. *Park and Asada* (a) optimized link geometry, the places of the actuators and the feedback gains of a two-link arm _together_. The goal was the settling time after a fast motion. They derived the best gains as functions of the structure, optimized the structure by nonlinear programming, and built and tested a prototype @park1993 @park1994. We could read only the abstracts; no open full text was found. Three things follow for this report:

- "Where should the actuator be?" is not a new question.
- A goal for the _controlled_ arm, such as settling time or stopping distance, is not a new kind of goal in mechanical design.
- Park and Asada adapt the gains to each structure. We use the same joint gains for all arms (@sec:metrics). Theirs is the stronger way to find a good arm; ours isolates the mechanical effect.

The abstracts do not name motors from a catalogue, a load in the hand, torque saturation or the direction of the reaction torque. We do not know if the papers treat them.

Ravichandran, Wang and Heppler (a) also designed a planar two-link arm and its controller together @ravichandran2006. Buondonno et al. choose actuation and transmission parameters of walking robots with optimal control @buondonno2017.

=== Safety as a design goal

Bicchi and Tonietti ask how fast an arm can move between two points if a collision must stay below an injury limit at any moment. They call the answer the _safe brachistochrone_. They compare mechanisms by the best possible controller, with bounded torque, and choose the stiffness of the transmission in this way @bicchi2004. Zinn et al. (a) divide the torque of a joint between a large actuator, which is moved to the base of the arm, and a small fast one at the joint @zinn2004. Vermeulen and Wisse (a) balance an arm with adjustable springs, so that motors of only 4.5 W can move it. The aim is that the arm cannot hurt, even if the control fails @vermeulen2010. These works reduce the danger of a _hit_. They do not report a stopping distance in what we could read.

Mohammad et al. optimized parallel robots with the felt mass, a measure of back-drivability and clamping as goals @mohammad2024. Gingras et al. studied how gear ratios and the place of the wrist motors change the mass that a person feels in a collision @gingras2025.

=== Motors and geometry from a catalogue

Zhou, Bai and Hansen chose motors and gearboxes from a catalogue together with a length ratio, and lowered the mass of a five-joint arm by 41 % @zhou2012. Later, Zhou and Bai added the link section with a stress limit, and built two prototypes @zhou2015. Gulec and Ertugrul (a) searched motors, gearboxes and link thickness with NSGA-II, an evolutionary method for several goals @gulec2023. Bahari et al. searched geometry, mechanism type and 68 catalogue motors for an arm with 100 kg payload @bahari2026. So the search of motors with lengths or walls is not new, and NSGA-II is standard for it.

=== Torque limits seen at the tool

Bowling and Khatib (a) describe the worst-case acceleration and force of a tool under limited motor torque @bowling2005, and used it to select actuators @bowling2003. An arm that can brake with acceleration $a$ from speed $v$ needs at least the way $v^2\/(2a)$. So this is the root of our stopping measure. Our load metric follows the older dynamic load capacity @wang1988. Hamad et al. calculate predictable braking motions for a given arm @hamad2023; this is control, not design.

=== Motors moved to the shoulder or the base

Asada and Youcef-Toumi (a) moved the motors of a direct-drive arm away from the joints with a closed five-bar linkage, and derived when the inertia becomes decoupled @asada1984. Kazerooni balanced a direct-drive arm with a four-bar linkage, so that the motors carry no weight and could be smaller @kazerooni1989. Recent low-cost and light arms use the same idea. LIMS has all motors for elbow and wrist at the shoulder @lims2015. ARMADA drives the elbow with a 1:1 parallelogram from motors on the body @armada2025. MEVION also has its elbow motor near the base and a parallel link @mevion2026. AthenaZero uses a belt at the elbow @athena2026. These arms work. They are designed by hand, and the papers do not show how much this one choice contributes.

With coupled joints, limits and gains must be handled at the motors. In a study by Kumar et al., a 3 kg load was possible only with new belt ratios and with limits checked at the motors @kumar2025. Lutz et al. show that controller gains must be converted, too; without this their robot fell @lutz2025.

=== Springs

Exact balancing with springs is well understood in theory @deepak2012. Kim, Min and Song (a) built a six-joint arm with springs @kimsong2016. Marchal et al. (a) optimized springs together with movements and tested them on a three-joint arm @marchal2024. Lee and Yoo measured what theory leaves out: their spring mechanism lowered the peak torque by 73 % after friction was removed from the data, but by only 21 % at the motor @leeyoo2026. Abbadi shows that the best balance changes by more than 40 % with the set of tasks @abbadi2026.

=== Automatic design with tests on hardware

RoboBuilder lets a language model propose designs and a simulator judge them. With public part data, _none_ of 15 designs that passed in simulation passed on the real course. With a simulator corrected by measurements, 66 % did @robobuilder2026. So "predict, measure, correct, search again" is known good practice. L2D improves existing robots but tested motor, link and joint changes only in simulation @l2d2026. Other studies search joint order @kawaharazuka2025 or generate arms for given tasks @kulz2026.

#figure(
  image("../figures/positioning.svg", width: 94%),
  caption: [What each study changes or judges. Filled: changed in a search, or used as a goal, limit or test. Open: some cases only, or a prototype without a test of the predicted gain. Small dot: not found in what we read. (a): from the abstract or descriptions by others only. "Planned" is a promise, not a result.],
) <fig:positioning>

== Limitations, and how others solved parts of them <sec:gaps>

"Limitation" here means: _not found in our search_, which was short and cannot prove absence. @fig:positioning shows that most columns are covered by somebody. @tab:gaps lists what remains, analyses what is needed, and names the partial solutions that we use.

#figure(
  table(
    columns: (auto, 1.75fr, 2.2fr, 1.8fr),
    table.header(table.hline(), [], [*What we did not find*], [*Who solved a part, and how*], [*What we take*], table.hline(stroke: .5pt)),
    [G1], [How much load, stop and heat change when _only_ the reaction torque of the elbow motor goes to the base, for a QDD arm with a load], [Park and Asada: actuator place as a variable @park1994; Asada and Youcef-Toumi, Kazerooni: motors away from the joints @asada1984 @kazerooni1989; ARMADA, MEVION: built arms @armada2025 @mevion2026], [the mechanism is known; we isolate its effect],
    [], [Equal controller stiffness in the joints for such a comparison], [Lutz et al.: gains converted between motors and joints @lutz2025; Kumar et al.: limits at the motors @kumar2025], [coupling matrix $G$ for limits, inertia _and_ gains],
    [G2], [One search over catalogue motors, motor place with base-side reaction, and spring, for a QDD arm], [Bahari et al.: motors and mechanism @bahari2026; Marchal et al.: springs @marchal2024; Deb et al.: NSGA-II @deb2002], [the search method; only after G1 is tested],
    [G3], [How much friction an added mechanism may have if the arm feels contact through its motors], [Lee and Yoo: torque with and without friction @leeyoo2026; Mohammad et al.: back-drivability as a goal @mohammad2024], [friction at each motor; a limit relative to the motor's own friction],
    [M], [Measured loss, play and stiffness of small belts and parallelograms at 30 to 40 N m (a missing measurement, not a research gap)], [Rothenhöfer et al.: errors from bar lengths @rothenhofer2010; LIMS: 2,420 N m/rad calculated, 1,440 measured @lims2015; Clochiatti et al.: identified friction @clochiatti2024], [measure early, correct the model],
    table.hline(),
  ),
  caption: [Limitations of the state of the art, analysis, and partial solutions of others.],
) <tab:gaps>

*Withdrawn claims.* Earlier notes of ours said that nobody searches walls and motors together. This is wrong @zhou2015 @gulec2023. A first version of this report also called the closed-loop stop a new design goal. After Park and Asada we no longer say this.
