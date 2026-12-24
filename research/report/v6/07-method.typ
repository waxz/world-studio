#import "lib.typ": *
= Method: a roadmap with a check at every step <sec:method>

#startbox[How do we find out which change helps, and how can a reader check it?][The five limits of @sec:problem, and the known solutions with their losses from @sec:related.]

== The roadmap

+ *Reach.* See which places the arm reaches in each direction, and what repairs a hole.
+ *Demand.* Calculate for each joint what the job needs and what the motor has. This names the joints that limit the arm.
+ *One change at a time.* Change one motor, one ratio, one place, one spring, one length or one wall. Compare with the arm as sold, on the same tasks.
+ *Wrong data.* Repeat the calculation 60 times, each time with other possible errors in the motor data, the losses and the prices.
+ *Combinations.* Join a few changes and see which add up and which replace each other.
+ *Back to the job.* Put the combinations into the real cases with real item masses, waiting times and pushes. Show every direction of the tool.
+ *New places.* Repeat the final arms on tasks that were never used before.
+ *Measure.* Build and test only what survived (@sec:plan).

This is not an optimization over all designs. We chose the combinations after we had seen the single results. A better one may exist.

== What we report

@tab:measures explains the measures in simple words.

#figure(placement: auto,
  table(
    columns: (1.25fr, 3.6fr, 1.15fr),
    table.header(table.hline(), [*Measure*], [*Meaning*], [*Better*], table.hline(stroke: .5pt)),
    [Places reached, %], [share of the drawn places with at least one position of the arm inside the joint ranges], [more],
    [Load, kg], [largest load that can be moved with 2 m/s² in nine of ten far places, at 85 % of the peak torque (@eq:load)], [more],
    [Load for hours, kg], [largest load for a cycle of about 5 s with all effective torques within the rated torque (@eq:heat); median of 200 cycles], [more],
    [Stations within rated torque, %], [a _station_ is one robot that repeats the same move all day, with items from the real list. Share of 200 stations in which no motor passes its rated torque], [more],
    [Stop $d_90$, mm], [way after a stop signal at 1 m/s, not exceeded in 90 % of the tasks; worst direction], [less],
    [Push, N], [smallest push at the unpowered arm that a motor can feel, hardest direction, median], [less],
    [Price, \$], [change of the motor prices, and _assumed_ prices of added parts], [less],
    table.hline(),
  ),
  caption: [Measures. All of them are calculated on the same tasks for all arms.],
) <tab:measures>

== What a change contains

- *Motors* come from a list of 17 types with price, mass, torque, speed and inertia, from data sheets.
- *Gear ratios* that nobody sells are calculated: torque × 0.9 for each further gear stage, inertia with $N^2$, more friction, and 0.0023 kg for each N m. The rule was tested on a real pair of motors, DM-J4310 and DM-J4340. It was right within about 20 %, for the rated torque and the friction. A set of motors for sale is therefore worth more than a calculated ratio.
- *Belts and linkages* cost 5 % of the torque and 0.1 N m of friction. The belt to the elbow loses another 10 %. Added parts have an assumed mass (0.25 to 0.35 kg) and price (\$40 to \$90).
- *Springs* follow $tau_"spring" = K sin(q_2 + c)$, fitted to the weight of the arm with 1 kg; $K$ is 15 N m. Friction 0.5 N m, price \$40, both assumed. The spring stands on the base, so it is not in the moving mass. The steel alone needs about 0.2 kg [E]; with a guide and a housing it will be more.
- *A turned gripper* keeps its length of 166 mm; the last link is turned at its flange. A 7th motor (RS00) adds 0.31 kg, \$125 and 0.05 m of length (assumed). Longer links get longer tubes, and the motors at their ends move out. No bracket or link has been drawn, and collisions are not checked.
- *Walls* change only the machined tubes, 0.63 kg together, and not motors, bearings and screws. Stress and bending are calculated with beam formulas.

== How the numbers are checked

#figure(placement: auto,
  table(
    columns: (1.6fr, 2.1fr, 1.9fr),
    table.header(table.hline(), [*Quantity*], [*Second way*], [*Difference*], table.hline(stroke: .5pt)),
    [joint torques], [MuJoCo, a physics simulator, 200 random motions for each arm], [below $10^(-7)$ N m],
    [largest load], [load put on the tool in MuJoCo: the worst motor must be exactly at its limit], [0.00 %],
    [effective torque with one load], [MuJoCo with smaller time steps], [0.06 % at most],
    [heat with real items, waiting included], [40 items drawn for each of 16 stations and simulated one by one in MuJoCo], [median 0.4 to 0.8 %, largest 5.2 %; same verdict in 94 of 96],
    [places reached], [the search of an earlier program, on 200 places], [same answer in 200 of 200],
    [place and direction with new mounts], [kinematics library], [below $10^(-5)$],
    [weight torque with the turned gripper], [slope of the energy of the weights], [below $10^(-9)$ N m],
    [stopping way], [complete simulation in MuJoCo], [median 0.5 %; most within ±10 %, largest 13 %],
    [MuJoCo itself], [Isaac Sim, a second simulator, 1,030 stops], [4.2 % at most],
    table.hline(),
  ),
  caption: [Checks of the programs. Runs `20261223-151303`, `-152427`, `-154222`, `-163640`, `-163806`, `20261224-014050`. The checks of places are the calls `study_reach.py check` and `study_jaw.py check`, which are not recorded.],
) <tab:checks>
// src: 163640: verdicts reBot 16+15, BEST 16+16, STOCK 15+16 = 94/96

@tab:checks lists a second way for each number. *What these checks prove, and what not.* Both ways use the same masses, motor data and friction. If the data sheet is wrong, both are wrong. So the checks prove the _programs_, not the _robot_. In an earlier comparison with published robots, only 2 of 8 payloads were predicted within 25 % from data sheets alone (@sec:validation). Therefore we trust a _comparison_ of two arms more than a single value, and a measurement more than both.

*Records.* Each calculation is stored with its input, settings, program code and raw data in `research/experiments`. A program (`tools/exprec.py verify`) tells whether a file was changed later. Errors that we made and corrected are named in @sec:data.

== Labels

[S] means calculated or simulated, [E] estimated, [P] planned. *Everything in @sec:results is [S] with assumed values. Nothing in this report was measured on our own hardware.*

#endbox[A fixed order of steps, the same tasks for all arms, a second way for each number, and random errors for the data.][@tab:checks; any run can be repeated with the command in @sec:register.][The programs and measures for the results.]
