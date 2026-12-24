#import "lib.typ": *
= Methodology <sec:method>

#startbox[How can the effect of each design change be determined and independently verified?][The limits formulated in @sec:problem and the known solutions with their losses from @sec:related.]

== Procedure

The investigation follows eight steps. Each step uses the result of the preceding one.

+ *Reachability.* Determination of the target poses reached in each tool orientation, and of the modifications that remove deficiencies.
+ *Joint demand.* Comparison of required and available torque for each joint, which identifies the limiting joints.
+ *Individual changes.* Variation of one motor, gear ratio, motor location, spring, length or wall thickness, and comparison with the baseline arm on identical tasks.
+ *Parameter uncertainty.* Repetition of the calculation in 60 random draws with varied motor data, losses and prices.
+ *Combinations.* Evaluation of selected combinations to distinguish additive from interchangeable changes.
+ *Application cases.* Evaluation of the combinations in the defined cases with realistic item masses, idle times and process forces, reported for each tool orientation.
+ *Independent sample.* Repetition of the final evaluation on target poses that were not used previously.
+ *Experimental validation.* Construction and testing of the remaining design only (@sec:plan).

The procedure is not an optimization over the entire design space. The combinations were selected after the results of the individual changes were known, and a better combination may exist.

== Performance measures

The performance measures are defined in @tab:measures.

#figure(placement: auto,
  table(
    columns: (1.25fr, 3.6fr, 1.15fr),
    table.header(table.hline(), [*Measure*], [*Definition*], [*Preferred*], table.hline(stroke: .5pt)),
    [Reachability, %], [share of the sampled target poses for which at least one configuration within the joint ranges exists], [higher],
    [Payload, kg], [largest load that can be accelerated with 2 m/s² in 90 % of the outer target poses at 85 % of the peak torque (@eq:load)], [higher],
    [Continuous payload, kg], [largest load for a cycle of about 5 s with all effective torques within the rated torque (@eq:heat); median of 200 cycles], [higher],
    [Stations within rated torque, %], [a _station_ is one robot that repeats the same motion throughout the shift, with items drawn from the published distribution; share of 200 stations in which no motor exceeds its rated torque], [higher],
    [Stopping distance $d_90$, mm], [distance after a stop signal at 1 m/s that is not exceeded in 90 % of the target poses; least favourable direction], [lower],
    [Contact threshold, N], [smallest force at the unpowered arm that moves a motor; least favourable direction, median], [lower],
    [Price, \$], [change in motor price, including _assumed_ prices of added parts], [lower],
    table.hline(),
  ),
  caption: [Performance measures. All measures are calculated on the same tasks for all arms.],
) <tab:measures>

== Modelling of the design changes

- *Motors* are selected from a list of 17 types with price, mass, torque, speed and inertia according to their data sheets.
- *Gear ratios* that are not commercially available are scaled: the torque is multiplied by 0.9 for each additional gear stage, the inertia scales with $N^2$, friction is increased, and 0.0023 kg is added per N m. The rule was compared with a pair of commercial motors, DM-J4310 and DM-J4340, and agreed within about 20 % for rated torque and friction. Results for commercially available motors are therefore more reliable than those for scaled ratios.
- *Belts and linkages* are assigned a torque loss of 5 % and a friction of 0.1 N m. The belt to the elbow has an additional loss of 10 %. Mass (0.25 to 0.35 kg) and price (\$40 to \$90) of added parts are assumed.
- *Springs* are described by $tau_"spring" = K sin(q_2 + c)$, fitted to the gravitational torque of the arm with a load of 1 kg, where $K$ = 15 N m. Friction (0.5 N m) and price (\$40) are assumed. The spring is mounted on the base and does not contribute to the moving mass. The spring steel alone requires about 0.2 kg [E]; guide and housing add to this value.
- *A rotated gripper* retains its length of 166 mm; the last link is rotated at its flange. A seventh motor (RS00) adds 0.31 kg, \$125 and 0.05 m of length (assumed). For longer links, the tubes are extended and the distal motors are displaced accordingly. No bracket or link has been designed in detail, and collisions are not checked.
- *Wall thickness* affects only the machined link plates, with a total mass of 0.63 kg, and not motors, bearings and screws. Stress and deflection are calculated with beam theory for a straight beam with the section of both plates. The design files show that this assumption is not valid for the deflection of the actual plates (@sec:cad); the results for wall thickness are therefore valid for mass and payload only.

== Verification of the calculations

The principal quantities were calculated by a second method (@tab:checks).

#figure(placement: auto,
  table(
    columns: (1.6fr, 2.1fr, 1.9fr),
    table.header(table.hline(), [*Quantity*], [*Second method*], [*Deviation*], table.hline(stroke: .5pt)),
    [joint torques], [MuJoCo, a physics simulator, 200 random motions for each arm], [below $10^(-7)$ N m],
    [payload], [load applied to the tool in MuJoCo; the most heavily loaded motor must be exactly at its limit], [0.00 %],
    [effective torque with one load], [MuJoCo with smaller time steps], [maximum 0.06 %],
    [thermal load with sampled items, including idle time], [40 items drawn for each of 16 stations and simulated individually in MuJoCo], [median 0.4 to 0.8 %, maximum 5.2 %; identical verdict in 94 of 96 cases],
    [reachability], [search algorithm of an earlier program, 200 target poses], [identical result in 200 of 200],
    [tool pose with modified mounts], [independent kinematics library], [below $10^(-5)$],
    [gravitational torque with rotated gripper], [derivative of the potential energy], [below $10^(-9)$ N m],
    [stopping distance], [complete simulation in MuJoCo], [median 0.5 %; mostly within ±10 %, maximum 13 %],
    [MuJoCo itself], [Isaac Sim, a second simulator, 1,030 stops], [maximum 4.2 %],
    table.hline(),
  ),
  caption: [Verification of the programs. Runs `20261223-151303`, `-152427`, `-154222`, `-163640`, `-163806`, `20261224-014050`. The reachability checks are performed by `study_reach.py check` and `study_jaw.py check` and are not recorded as runs.],
) <tab:checks>
// src: 163640: verdicts reBot 16+15, BEST 16+16, STOCK 15+16 = 94/96

*Scope of the verification.* Both methods use the same masses, motor data and friction values. An error in a data sheet affects both. The checks therefore verify the _programs_ and do not validate the _model_ against a physical robot. In an earlier comparison with published robots, only 2 of 8 payloads were predicted within 25 % from data-sheet values (@sec:validation). Comparisons between two arms are consequently considered more reliable than absolute values, and measurements more reliable than both.

*Traceability.* Each calculation is stored with its input, settings, program code and raw data in `research/experiments`. The program `tools/exprec.py verify` detects later changes to these files. Corrections of earlier versions are documented in @sec:data.

== Evidence labels

The label [S] denotes calculated or simulated values, [E] estimated values and [P] planned work. *All values in @sec:results are of type [S] and depend on assumed parameters. No value in this report was measured on our own hardware.*

#endbox[A fixed sequence of steps, identical tasks for all arms, a second method for the principal calculated quantities, and random variation of uncertain parameters.][@tab:checks; every recorded run can be repeated with the command given in @sec:register.][Verified programs and performance measures.]
