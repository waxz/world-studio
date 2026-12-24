#import "lib.typ": *
= Related work <sec:related>

#startbox[For each design variable: how has the problem been defined and solved, what was learned, and which questions remain open?][The design variables of @tab:tradeoffs.]

Works marked (a) are known only from their abstracts or from descriptions by others. The search was limited to English queries in one general search engine and to the literature collected earlier in the project; it is documented in @sec:protocol. The term _open_ therefore means that no solution was found in this search, not that none exists.

== Overview by design variable

@tab:choices classifies the literature by design variable.

#figure(placement: auto,
  [#show table: set text(size: 8.2pt)
  #table(
    columns: (.95fr, 1.65fr, 2fr, 1.75fr, 1.55fr),
    table.header(table.hline(), [*Variable*], [*Problem definition*], [*Method*], [*Result*], [*Open question*], table.hline(stroke: .5pt)),
    [*Motors*], [Zhou, Bai, Hansen: lowest mass, limits for rated and peak torque and speed @zhou2012], [motors and gearboxes from a catalogue, search without gradients], [mass of a five-joint arm −41 %], [thermal load with a realistic item distribution; stopping distance],
    [*Gear ratio*], [Gingras et al.: effective mass in a collision @gingras2025; Kumar et al.: cost of a motion @kumar2025], [sweep of ratios; search of belt ratios with limits at the motors], [the ratio determines the effective mass; 3 kg were feasible only with new ratios], [benefit for each joint in continuous operation],
    [*Motor location*], [Asada, Youcef-Toumi (a): inertia of direct-drive arms @asada1984; LIMS: light forearm @lims2015], [closed linkage; motors at the shoulder with cables], [less moving mass; inertia can be decoupled], [magnitude of the isolated effect, including losses],
    [*Belt, linkage*], [ARMADA, MEVION, AthenaZero: low-cost arms with high payload @armada2025 @mevion2026 @athena2026], [parallel bars or belt to the elbow, designed manually], [feasibility demonstrated], [loss, backlash and stiffness of small transmissions],
    [*Spring*], [Vermeulen, Wisse (a): intrinsically safe arm @vermeulen2010; Lee, Yoo: lower joint torque @leeyoo2026], [adjustable balance; spring with guide], [peak torque −73 % without friction in the data, only −21 % at the motor], [friction limit for an arm with contact sensitivity],
    [*Lengths, walls*], [Zhou, Bai: mass with a stress limit @zhou2015; Gulec, Ertugrul (a): mass and bending @gulec2023], [search with finite elements; evolutionary search (NSGA-II)], [motors and walls can be optimized together], [effect on stopping distance and thermal load of a lightweight arm],
    [*Structure and controller*], [Park, Asada (a): shortest settling time @park1993 @park1994], [geometry, actuator locations and gains optimized together], [prototype built and tested in the 1990s], [load in the hand, catalogue motors, torque limits not mentioned in the abstracts],
    [*Validation*], [RoboBuilder: transfer of designs from simulation to hardware @robobuilder2026], [test, correction of the simulator, new search], [0 of 15 designs functional before, 66 % after the correction], [all aspects for the arm under study],
    table.hline(),
  )],
  caption: [Related work classified by design variable. @tab:related in the appendix compares the design studies in more detail.],
) <tab:choices>

== Works of particular relevance

*Concurrent design of structure and control.* The work of Park and Asada (a), published more than thirty years ago, is the closest to the present study. The shape of a two-link arm, the locations of its actuators and the gains of its controller were optimized together for a short settling time after a fast motion, and a prototype was tested @park1993 @park1994. Neither the question of motor location nor the joint evaluation of mechanics and control is therefore new. *These papers are known to us only from their abstracts.* They must be read in full before the statement on novelty in @sec:claim can be upheld.

*Safety in collisions.* Bicchi and Tonietti determine the maximum speed of an arm under the condition that a collision remains harmless at any time @bicchi2004. Zinn et al. (a) distribute the actuation of each joint between a large motor at the base and a small, fast motor at the joint @zinn2004. Both approaches reduce the risk of injury. No stopping distance was found in the accessible parts of these works.

*Dynamic capability.* Bowling and Khatib (a) describe the worst-case acceleration of a tool under limited motor torque @bowling2005 and use it for actuator selection @bowling2003. The measures of payload and stopping distance used here follow this approach and the earlier concept of dynamic load capacity @wang1988.

*Spring balancing.* Lee and Yoo show experimentally that friction removed most of the calculated benefit of a spring @leeyoo2026. Further work covers the theory of spring balancing @deepak2012 and the joint optimization of springs and motions (a) @marchal2024, and shows that the optimal balance changes by more than 40 % with the set of tasks @abbadi2026.

== Implications for this study

+ *The individual solutions are known.* None of the design changes examined in this report is an invention.
+ *Most studies minimize mass, energy or the risk of injury.* The combination of continuous operation with a realistic distribution of items and stopping behaviour was not found for a lightweight low-cost arm.
+ *Most studies vary one or two design variables and fix the others.* It is therefore difficult to determine which variable benefits which joint, and which variables are interchangeable.
+ *Design for a set of tasks is known.* Stein et al. optimize motors and motions of a six-joint arm for several tasks (a) @stein2023. Item masses, cycle times and a stopping distance are not mentioned in the abstract.
+ *Losses are decisive.* The calculated benefit of springs and transmissions can be cancelled by friction. Losses must therefore be included in the calculation and determined by measurement.

Automated search methods that vary many parameters simultaneously are available @bahari2026 @kulz2026 @kawaharazuka2025 @l2d2026. In this study, individual changes are analysed first and selected combinations afterwards. This approach is slower, but it provides an explanation for each result and indicates where an automated search would be worthwhile.

#endbox[Suitable solutions exist for each design variable, but the objectives differ and losses are often unknown. A comparison of all variables for one lightweight arm on the same realistic task, including thermal load and stopping distance, was not found.][The works cited in @tab:choices and the search protocol in @sec:protocol. A single publication with such a comparison would refute the last statement.][The list of design changes to be calculated, and the requirement to include losses.]
