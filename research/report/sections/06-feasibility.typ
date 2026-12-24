= Feasibility: proof of concept <sec:feasibility>

This section shows what works today. All results are calculated.

== Is the calculation right? [S] <sec:validation>

*Simulator against simulator.* We ran 1,030 stops with four arms and five load cases in MuJoCo, in Isaac Sim, and with @eq:stopode to @eq:stop. The two simulators differ by 4.2 % at most (@fig:simulators). Our equation, which keeps inertia and weight constant during the stop, differs from Isaac Sim by 9.8 % at most, and 95 % of the stops are within 3.8 %. All three methods get the same motor data and the same controller. If the peak torque is wrong, all three are wrong in the same way.
// src: research/experiments/20261224-014050_isaac-mujoco-equation/raw/stops.csv, tools/report_figures.py

#figure(
  image("../figures/simulators.svg", width: 92%),
  caption: [1,030 simulated stops of four arms. Left: both simulators agree. Right: error of the short equation. Joint end stops were switched off. Status [S].],
) <fig:simulators>

*Prediction against published robots.* @tab:validation separates measured values, ratings, and models of other authors. "Right" means within 25 %.

#figure(
  table(
    columns: (1.6fr, 1.7fr, .8fr, 2.6fr),
    table.header(table.hline(), [*Quantity*], [*Compared with*], [*Right*], [*Remark*], table.hline(stroke: .5pt)),
    [Payload], [maker's rating or a measurement], [2 of 8], [Franka FR3 (−2 %) and reBot DM (−18 %), the sister of the arm on which the rule was set; the others from −100 % to +87 %],
    [Felt mass], [measurement], [0 of 1], [Franka FR3: 4.36 kg against 3.3 kg (+32 %)],
    [Felt mass], [other authors' models], [3 of 4], [this compares models, not robots],
    [Stopping time, UR5e], [maker's curves, datasheet values only], [5 of 15], [median error 40 %],
    [the same], [holding joints also limited], [8 of 15], [rule added _after_ the first comparison],
    [the same], [and friction measured by others @clochiatti2024], [11 of 15], [median error 22 %; shoulder (joint 1) only 1 of 5, predicted too long],
    [Back-drive torque], [measurement], [0 of 1], [0.50 N m against 0.33 N m],
    [Hit force], [measurements], [9 of 10; 76 of 151], [Franka; UR10e, whose motors keep pushing during the hit],
    table.hline(),
  ),
  caption: [Our predictions against published values of other robots. The rule for the payload was set on the reBot RS, which is therefore not counted.],
) <tab:validation>
// src: docs/design-validation/report.md sections 2 to 6 (Forte: 1.18 kg against 0.63 kg measured = +87 %); docs/design-metrics.md section 2

Two conclusions follow. *Absolute numbers in this report are not predictions for a real arm.* And the usual argument, that a _change_ is predicted better because errors cancel, is plausible for arms with the same motors, but *we have no evidence for it*. The joint that matters most here, the shoulder, is predicted worst. Test E7 is made for this question.

== What the searches gave [S] <sec:search-results>

There were four searches before this report (@tab:searches). All of them ran on one day, and each changed the goals or the stop after the results of the one before had been seen. None was recorded with our recording system.

#figure(
  [#show table: set text(size: 8.3pt)
  #table(
    columns: (.5fr, .75fr, 1.75fr, 1.35fr, 1.75fr, 1.75fr),
    table.header(table.hline(), [], [*Arms*], [*Variables*], [*Stop model*], [*Result against the baseline*], [*Why replaced*], table.hline(stroke: .5pt)),
    [S1], [3,840 (and 3,840 without weight limit)], [motors in 3 groups, 2 lengths, walls, elbow and wrist motor place], [one pose, empty, one joint brakes], [load +17 %, stop −21 %; elbow motor at the shoulder], [no price; needs motors for \$1,534],
    [S2], [17,280], [as S1; price as a goal], [as S1], [2.36 → 3.04 kg, 25.9 → 19.6 mm at \$1,092], [three motor groups only],
    [S3], [34,560], [as S1, six single motors], [as S1], [3.13 kg, 18.3 mm at \$1,142; elbow motor at the shoulder], [assumed belt; strength of thin walls not checked; stop without load],
    [S4], [23,040], [six motors, four lengths; motors in their joints, walls as today], [many poses, 2 kg, six directions, controller], [see text], [–],
    table.hline(),
  )],
  caption: [All searches, 22 December 2026. S1 to S3 may place the elbow motor on the _upper arm_ (case A) with an assumed belt: 0.05 kg, 0.1 N m friction, 5 % torque loss. The stops of S1 to S3 and S4 must not be compared with each other.],
) <tab:searches>
// src: docs/design-validation/report.md section 9; docs/design-metrics.md (sections on the searches); design_optimize.py, design_task.py/.json, design_six.py, design_six_checked.json, design_direct.py/.json

Three lessons come from S1 to S3. First, the arms chosen from these searches have the elbow motor at the shoulder, although its reaction stays on the upper arm. So motor place _has_ been searched by us; the base side has not. Second, reach was sold: the best arms of S2 and S3 reach 0.757 and 0.750 m, so their gains have the problem that is discussed below. Third, walls are not harmless. In the best arm of S3, a forearm wall of half the thickness gives about a quarter of the extra load, and its strength was never checked. Changed alone on the baseline, walls 30 % thinner give only +5 % load. // src: docs/design-metrics.md "Is design B still the choice"; run 20261223-113248_arm-extensions

=== Motors and lengths only, at equal reach

S4 is the cleanest search, because it uses only parts that can be changed today (@fig:rounds). Its best arm at the baseline's price ("arm 1") was reported with +5 % load and −6 % stop. But its level reach is 0.760 m instead of 0.786 m, and a shorter arm is always stronger. We therefore calculated a control: the baseline with its upper arm cut to 89 %, which has the same reach as arm 1, the same motors and the same price.
// src: upper_arm_factor_equal_reach in settings.json of run 20261223-131612_report-equal-reach

#figure(
  image("../figures/rounds.svg", width: 90%),
  caption: [Search S4, one of three random starts. Each point is an allowed arm; left and up is better. After 20 rounds the limits are met; later rounds spread the arms over load, stop and price. Status [S], not a recorded run.],
) <fig:rounds>

#figure(
  table(
    columns: (1.7fr, .7fr, .7fr, .8fr, .8fr, .9fr, .9fr, .9fr),
    table.header(table.hline(), [], [*Motors*], [*Reach (m)*], [*$P$ 100 % (kg)*], [*$P$ 85 % (kg)*], [*$d_90$ 100 % (mm)*], [*$d_90$ 85 % (mm)*], [*Typical, 100 %*], table.hline(stroke: .5pt)),
    [Baseline], [\$1,092], [0.786], [2.94], [2.16], [89.6], [133.5], [56.0],
    [Baseline, upper arm cut], [\$1,092], [0.760], [2.97], [2.19], [86.1], [128.2], [55.2],
    [Arm 1 of S4], [\$1,092], [0.760], [2.99], [2.22], [81.3], [120.8], [52.6],
    table.hline(stroke: .5pt),
    [Baseline], [\$1,092], [0.786], [2.93], [2.16], [90.1], [135.3], [56.0],
    [Arm 2 of S4], [\$1,633], [0.753], [3.62], [2.77], [69.4], [96.2], [50.3],
    table.hline(),
  ),
  caption: [Arms of S4 on the same random poses. The two blocks use different poses, namely those that all arms of the block reach: 211 and 207 for the load, 1,350 and 1,314 for the stop. So their baselines differ. The floor of the gains is 59 to 63 mm for $d_90$. Run `20261223-131612_report-equal-reach`. Status [S].],
) <tab:reach>

Against the control, arm 1 has *no clear gain in load* (+1.0 % [−0.1, 2.5]) and a *5.7 % shorter stop* [3.9, 7.2]. At 85 % torque the numbers are +1.7 % and −5.8 %. So 23,040 calculated arms gave a small gain in the stop, from other link lengths and another motor in joint 6. The +5 % load reported earlier was therefore an effect of the shorter arm and of different sets of poses. The baseline is already a good arm for its price. More load costs money: arm 2 carries 23 % more and stops 23 % shorter, for 50 % more. Arm 1 and 2 were chosen by a rule that we wrote after we saw the results.

A limit of this comparison: the tool must have the same direction in each task. With the changed lengths, the joint ranges allow this for only 1,464 (arm 1) and 1,575 (control) of the 2,846 tasks.

== Moving the reaction torque of the elbow motor [E] <sec:estimates>

=== The result on the job tasks

@tab:main is the central result. All arms have the reBot's lengths and its six motors, if nothing else is said, and the same stiffness in the joints. Cases A and B contain the small losses of the searches (5 % torque, 0.1 N m friction, 0.05 kg). "With losses" takes another 10 % of the elbow torque, 14.5 % together, and adds 0.3 kg. Friction is left out of the stop, because it would only help to brake.

#figure(
  [#show table: set text(size: 8.4pt)
  #table(
    columns: (1.35fr, 1.1fr, 1.05fr, 1.1fr, 1.1fr, .75fr, .65fr),
    table.header(table.hline(), [*Arm*], [*$P$ at 85 %*], [*$P$ at 100 %*], [*$d_90$ at 85 %*], [*$d_90$ at 100 %*], [*Typical stop, 85 %*], [*Floor of $d_90$*], table.hline(stroke: .5pt)),
    [Baseline], [2.31 kg], [3.06 kg], [144.5 mm], [98.4 mm], [100.8 mm], [69.3 mm],
    [A: motor on the upper arm], [2.46 \ +7 % [6, 7]], [3.21 \ +5 % [4, 6]], [132.1 \ −9 % [8, 9]], [91.0 \ −8 % [7, 8]], [100.0 \ −1 %], [69.0],
    [*B: motor on the base side*], [2.84 \ +23 % [21, 25]], [3.46 \ +13 % [12, 15]], [118.5 \ −18 % [17, 19]], [82.0 \ −17 % [15, 18]], [84.0 \ −17 %], [69.5],
    [*B with losses*], [2.83 \ *+23 %* [21, 24]], [3.46 \ +13 % [12, 15]], [124.4 \ *−14 %* [13, 15]], [85.1 \ −14 % [12, 15]], [97.0 \ −4 %], [69.6],
    [B with losses, stronger motor 4 (\$1,142)], [2.82 \ +22 % [20, 24]], [3.58 \ +17 % [16, 19]], [125.2 \ −13 % [12, 15]], [84.1 \ −15 % [13, 16]], [82.2 \ −18 %], [64.9],
    table.hline(),
  )],
  caption: [Effect of the place where the elbow reaction torque goes, *on the job tasks*. Load: 822 outer tasks; stop with 2 kg: 3,534 tasks. In brackets: size of the sampling error only (95 %). Run `20261223-134224_report-job-tasks`. Status [E].],
) <tab:main>
// src: raw/changes.csv of that run

*What the arm cannot reach.* The baseline reaches only 3,535 of the 9,000 job tasks (39 %). With the tool down it reaches 250 of 2,996, and none beyond 0.55 m. Cases A and B have the same lengths and joints, so with a belt they lose exactly the same tasks. All percentages hold only for the tasks that are reached. For picking from above over the whole zone, another geometry would help more than another motor place.

#figure(
  image("../figures/distributions.svg", width: 92%),
  caption: [Share of the job tasks below a value, for the baseline and case B with losses. Left: further right is better. Right: further left is better. Status [E].],
) <fig:distributions>

#block(sticky: true)[*Main observations.*]
- *The reaction path matters more than the place.* In A and B the motor mass sits at the same place. At 85 % torque the load gain is 7 % in A and 23 % in B.
- *The gain is in the difficult tasks.* The typical load grows by only 7 %. With losses the stop is _longer_ in 55 % of the tasks, and the load is lower in 13 %. It also depends on the tool: 45° down gives +45 % load and −29 % stop, forward gives +18 % and −14 %. // src: log.txt of that run
- *The next motors are close behind.* In the baseline the shoulder motor limits 66 % of the outer tasks. In case B with losses the elbow motor limits 48 % and motor 4 limits 52 %. This is why the relief of the shoulder gives only 23 %. // src: run 20261223-134550_report-job-limits log.txt
- *A stronger motor 4 is not a simple cure.* The DAMIAO J4340P (\$50 more) does not change $P$ at 85 % torque (−0.2 % [−0.6, 0.3]) and lowers the load in 51 % of the tasks, because it is heavier for the elbow motor. It helps the typical task: +12 % load and −15 % stop. On random poses it adds 6 % to $P$, but the load is lower in 75 % of the tasks and the stop longer in 69 %. Its low speed limit, 5.4 rad/s at 24 V, is not in the stop. // src: docs/design-metrics.md, reBot DM speed limit
- *Heat moves, but does not disappear.* For holding 2 kg, the RMS torque of the shoulder motor falls from 15.5 to 5.0 N m, so its heat falls to 10 %. But the elbow motor and motor 4 still need 1.6 and 1.3 times their rated torque. So neither arm can hold 2 kg without a time limit in more than about 1 % of the tasks. // src: run 20261223-134550_report-job-limits log.txt

=== Why random poses gave much larger numbers <sec:sets>

#figure(
  table(
    columns: (2.5fr, 1fr, 1fr, 1fr, 1fr),
    table.header(table.hline(), [*Case B with losses against the baseline*], [*$P$, 85 %*], [*$P$, 100 %*], [*$d_90$, 85 %*], [*$d_90$, 100 %*], table.hline(stroke: .5pt)),
    [*Job tasks (822 / 3,534)*], [*+23 %*], [*+13 %*], [*−14 %*], [*−14 %*],
    [Random poses (704 / 2,441)], [+78 %], [+53 %], [−41 %], [−27 %],
    [Random poses that arms with other lengths also reach (195 / 1,286)], [+36 %], [+22 %], [−19 %], [−15 %],
    table.hline(),
  ),
  caption: [The same change on three sets of tasks. In brackets: number of tasks for the load and for the stop. Runs `20261223-134224`, `131612` and `131113`. Status [E].],
) <tab:sets>

The earlier limits of the main claim came from the second row. Two further calculations show why it was too good (run `20261223-134333_report-task-sets`). First, random joint angles fall often on poses with an almost straight elbow, near the edge of the reach. There a small motion of the tool needs a large motion of the joints, and the baseline can carry almost nothing. By our measure, 24 % of the random poses are of this kind, but only 0.3 % of the job tasks. Without them the load gain is +57 % instead of +78 %. Second, if only the random poses with a tool direction and height of the job are counted, the gain is +45 % load and −13 % stop, but with only 61 tasks for the load. The rest is the posture of the arm. An independent program (run `20261223-135411_report-posture`) drew 7,189 random poses with the places and tool directions of the outer job tasks: the load gain is +61 %. If only the shoulder and elbow angles that occur on the job tasks are kept (4,259 poses), it is +21 %, close to the job tasks. In the other 2,930 poses the arm reaches backwards over its own base, or it is almost straight. There the baseline is very weak, and nobody would choose such a pose for this job. // src: log.txt of that run: smallest singular value of the Jacobian below 0.02

The lesson is general: _a percentage of this kind means little without its set of tasks._

=== How much is mechanics, and how much is the controller? <sec:confounds>

A first estimate, on random poses, used the same gains at the _motors_. This made the shoulder joint of case B stiffer and mixed two effects. A recorded run compared both rules (`20261223-125317_base-side-controller`). Our own program repeats its result, −29.6 % and −26.7 % for equal joint stiffness.

#figure(
  table(
    columns: (2.5fr, 1.1fr, 1.1fr, 1.1fr),
    table.header(table.hline(), [*Case B against the baseline, $d_90$*], [*Random poses, ideal, 100 %*], [*Random poses, losses, 100 %*], [*Job tasks, losses, 85 %*], table.hline(stroke: .5pt)),
    [Same gains at the motors], [−38.5 %], [−32.7 %], [–],
    [*Same stiffness in the joints*], [*−29.6 %*], [*−26.7 %*], [*−13.9 %*],
    [the same, both arms with half the stiffness], [−13.9 %], [−12.9 %], [−14.8 %],
    [the same, both arms with double stiffness], [−33.7 %], [−28.6 %], [−13.0 %],
    table.hline(),
  ),
  caption: [Mechanics and controller separated. Damping is scaled with the root of the stiffness. "Ideal": only the small losses of case B. Runs `20261223-125317` and `20261223-134224`. Status [E].],
) <tab:fair>

On random poses about three quarters of the gain is mechanical. On the job tasks at 85 % torque the result hardly depends on the gains, because the torque and not the controller limits the stop there. At 100 % torque and half the stiffness, the gain on the job tasks is only 4 %.

=== The floor of the gains

#figure(
  image("../figures/floor.svg", width: 94%),
  caption: [Stop on the job tasks at two torque limits beside the floor, which would remain with unlimited torque. Run `20261223-134224_report-job-tasks`. Status [E].],
) <fig:floor>

@fig:floor separates the two parts of a stop. At full torque, 58 of the 72 mm of a typical stop are the floor, which comes from gains and inertia. More torque cannot remove it. At 85 % torque the typical stop is 101 mm and $d_90$ is 144 mm, far above the floors of 58 and 69 mm. Case B with losses removes about a quarter of this distance in $d_90$. So at the real driver limit there is still room for better mechanics. // src: (144.5-69.3)=75.2, (124.4-69.6)=54.8: -27 %

=== Does the result survive wrong motor data? <sec:wrongdata>

We drew 300 sets of random errors on 2,000 new job tasks at fixed 85 % torque (run `20261223-134356_report-job-draws`): peak torque ±10 % for each motor type, inertia, mass, and for case B a total torque loss of 10 to 24 % and 0.1 to 0.6 kg of parts.

- The load of case B was higher in 98 % of the draws, and the stop was not longer in 70 %.
- The median gain was only +11 % load and −6 % stop, less than in @tab:main, because the drawn losses are on average higher than 14.5 %, and because most errors of the peak torques make the gain smaller (@tab:oneatatime).
- *Both limits of the main claim* (load +15 %, stop not longer) were met in *39 %* of all draws. In the 103 draws with a loss of at most 14.5 % they were met in *71 %*.

By the rule of @sec:experiments, the claim has failed if the loss can be anywhere in this range, and it is undecided if the loss is at most 14.5 %. This holds even before collisions. The limits of the earlier claim (+50 % and −25 %) were met in none of the draws. // src: raw/draws.csv of that run: 39.3 %, 70.9 %; 11.5 %, -5.6 %

Changing one value at a time shows what must be measured (run `20261223-134550_report-job-limits`, 3,000 job tasks, nominal +20 % and −13 %):

#figure(
  table(
    columns: (2.6fr, 1fr, 1fr),
    table.header(table.hline(), [*Changed value*], [*Load*], [*Stop $d_90$*], table.hline(stroke: .5pt)),
    [Total torque loss 5 % / 10 %], [+21 % / +21 %], [−17 % / −16 %],
    [*Total torque loss 19 % / 24 %*], [*+10 % / +0 %*], [*+1 % / +24 %*],
    [Peak torque of the RS06 (joints 1 to 3) 10 % lower / higher], [+25 % / +2 %], [−13 % / −6 %],
    [Peak torque of the RS00 (joints 4 to 6) 10 % lower / higher], [+6 % / +20 %], [−4 % / −10 %],
    [Inertia, mass of the motors, mass of the parts], [+20 %], [−10 % to −14 %],
    table.hline(),
  ),
  caption: [Change of case B against the baseline on job tasks at 85 % torque when one assumed value is wrong. Status [E].],
) <tab:oneatatime>

The loss of the transmission and the real peak torque of the two motors decide the result. Both can be measured on a small bench, so E4 comes first.

=== What if the controller does not know the load?

@eq:control lets the controller know the load exactly. @tab:wrong shows the stop with 2 kg in the hand when it assumes something else, on random poses.

#figure(
  table(
    columns: (2fr, 1fr, 1fr, 1fr, 1fr),
    table.header(table.hline(), [*Load assumed by the controller*], [*0 kg*], [*1 kg*], [*2 kg (true)*], [*3 kg*], table.hline(stroke: .5pt)),
    [Baseline, $d_90$], [111.9 mm], [101.8 mm], [97.1 mm], [93.9 mm],
    [Case B with losses, $d_90$], [100.7 mm], [84.1 mm], [74.2 mm], [79.6 mm],
    [Change], [−10 %], [−17 %], [−24 %], [−15 %],
    table.hline(),
  ),
  caption: [Stop with 2 kg in the hand and a wrong load in the controller, 100 % torque, 1,188 random poses. The way that the arm sags is included. Run `20261223-131452_report-wrong-load`. Status [E].],
) <tab:wrong>

If the controller believes that the hand is empty, less than half of the advantage remains. The unknown load is the normal case in practice, so E1 and E7 must include it. (This other draw of poses gives −27.8 % without and −23.5 % with the added losses for the true load, near the values of @tab:fair.)

== Does the brake model matter for choosing a design? [S] <sec:brakes>

The best arm of S3 was only number 22 of 153 when its stop was calculated again as in S4. We first explained this with the controller. But the two stop rules differ in _four_ things: many poses, a load, six directions and a controller. So we changed one thing at a time, for two sets of designs. "Random" are 300 designs drawn without selection, of which 62 can stop 2 kg in 90 % of their poses. "Good" are the 214 allowed final arms of S4.

#figure(
  image("../figures/ranking.svg", width: 94%),
  caption: [Each point is a design. Left: only the brake model changes, and the order stays. Right: only the load changes, and the order breaks. Run `20261223-131505_report-brake-ranking`. Status [S].],
) <fig:ranking>

#figure(
  table(
    columns: (3fr, 1.3fr, 1.3fr),
    table.header(table.hline(), [*What changes in the stop rule*], [*Random (62)*], [*Good (214)*], table.hline(stroke: .5pt)),
    [Proportional brake → controller, with 2 kg], [0.99 [0.98, 1.00]], [0.90 [0.87, 0.93]],
    [Proportional brake → controller, empty hand], [0.98 [0.95, 0.99]], [0.86 [0.81, 0.89]],
    [Controller → the same with four times the stiffness, 2 kg], [1.00 [1.00, 1.00]], [0.97 [0.96, 0.98]],
    [One pose → many poses, empty hand, brakes without controller], [0.93 [0.88, 0.96]], [0.88 [0.82, 0.91]],
    [*Empty hand → 2 kg, proportional brake*], [*0.41 [0.15, 0.64]*], [*0.43 [0.30, 0.55]*],
    [Everything together: old stop → new stop], [0.43 [0.19, 0.63]], [0.24 [0.11, 0.37]],
    table.hline(),
  ),
  caption: [Rank correlation between two stop rules, on the same poses and directions. In brackets: 95 % range when the designs are drawn again.],
) <tab:ranking>
// src: raw/orders.csv of that run

With 2 kg, both brake models choose the same best arm in both sets. So *the controller is not needed to rank arms with 2 kg in the hand*, and it cannot be a contribution of this work. It is needed for the size of the stop. What must be in the metric is the *load in the hand*. One exception: with an empty hand the choice does depend on the brake model. Only 1 of the 10 best "good" arms is shared, and the best arm of the brake stops 19 % later than the best arm of the controller.

== What an added mechanism costs in touch [E] <sec:touch>

A belt, a bar or a spring adds friction. @tab:touch shows how much of a push it hides.

#figure(
  table(
    columns: (2.1fr, .8fr, .8fr, .8fr, .8fr, .8fr, .8fr),
    table.header(table.hline(), [], table.cell(colspan: 3)[*Friction estimated (0.55 / 0.25 N m)*], table.cell(colspan: 3)[*Measured by others (0.16 / 0.10 N m)*],
      [*Arm*], [least push], [shoulder], [force error], [least push], [shoulder], [force error], table.hline(stroke: .5pt)),
    [Baseline], [6.0], [1.7], [18.7], [3.2], [0.8], [9.9],
    [Case B, 0.1 N m added at motor 3], [5.3], [3.4], [17.6], [2.7], [1.6], [9.6],
    [Case B, 0.3 N m added], [5.5], [3.4], [18.7], [3.0], [1.6], [10.8],
    [Spring, 0.25 N m friction], [6.4], [2.3], [20.1], [3.7], [1.4], [11.3],
    [Spring, 0.5 N m], [6.7], [2.9], [21.5], [4.0], [1.9], [12.8],
    [Spring, 1 N m], [7.1], [4.0], [24.4], [4.2], [3.1], [15.6],
    [Spring, 2 N m], [7.2], [6.3], [30.1], [4.2], [5.4], [21.2],
    table.hline(),
  ),
  caption: [Touch in newtons, less is better: least push in the hardest direction (@eq:push), push that the shoulder motor needs, and force error (@eq:blind). Medians of 951 random poses away from singular poses, which are poses where the arm cannot move in some direction. Run `20261223-131443_report-touch`. Status [E].],
) <tab:touch>

- *The least push hides a blind joint.* With 2 N m of spring friction it grows by 20 %, while the shoulder motor needs almost four times the push. The least push cannot rise further, because the other motors still feel.
- *Case B does not make the whole arm less sensitive.* The least push and the force error stay about the same. But the shoulder motor alone needs twice the push, because it now feels only the upper arm.
- *The result depends on a friction that nobody has measured on our motors.* At 0.5 N m of spring friction the least push grows by 11 % with the estimated values and by 26 % with the measured ones. So 0.5 N m, our first limit for a spring, is too much in both cases.

The table gives a rule in its place. The push at the shoulder grows by the factor $1 + f_s \/ (f_2 + N_2 tau_d)$ with the spring friction $f_s$. For a force error that grows by at most 10 %, $f_s$ may be only about 0.33 N m (estimated friction) or 0.17 N m (measured by others). // src: linear between 0 and 0.5 N m: 1.868/5.72 = 0.33; 0.989/5.74 = 0.17
The spring torque is about 10 N m. In the mechanism of Lee and Yoo, friction was 27 % of the weight torque @leeyoo2026. Such a guide would be about ten times too much. *A spring is therefore not in the plan* before its friction is measured, although it gives +44 % load without friction on random poses at full torque. With base side _and_ spring the load is no higher there than with the base side alone (3.78 against 3.76 kg). // src: runs 20261223-113248_arm-extensions, 20261223-113140_shoulder-spring; 0.5 N m = 5 % of the spring torque

Arm 1 of S4 feels about the same as the baseline (6.2 against 6.3 N; with the friction measured by others 3.3 against 3.2 N).

== Is the simple linkage model good enough? [S]

We compared @eq:coupled with a closed four-bar loop in MuJoCo in 200 poses. Without bar mass, the holding torques agree within $10^(-8)$ N m. With crank and bar of 70 g each, which the simple model ignores, the error is at most 0.09 N m. The acceleration is wrong by 0.3 to 0.5 % in the median and 7 % at most. // src: run 20261223-113228_elbow-linkage, research/arm-codesign/4a-linkage.md
This compares rest and the start of a motion. A complete stop with a closed loop has not been simulated.

== Summary: what is feasible, and what is open

#figure(
  table(
    columns: (1.6fr, auto, 2.6fr),
    table.header(table.hline(), [*Building block*], [*Status*], [*Open*], table.hline(stroke: .5pt)),
    [Metrics for load, stop, touch], [[S]], [real motor data; reaction delay; bending],
    [Search over motors, lengths, place (A), walls], [[S]], [recorded repetition; choice rule before the search; strength],
    [Base side motor on job tasks, at equal stiffness and both torque limits], [[E]], [real losses first; then collisions, closed loop, mass of belt or bar],
    [Spring], [[E]], [real friction],
    [Bench test, changed arm], [[P]], [everything],
    table.hline(),
  ),
  caption: [State of the building blocks.],
) <tab:status>
