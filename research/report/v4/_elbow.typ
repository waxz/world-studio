= The case "elbow motor on the base side" in detail <sec:elbow>

Version 3 of this report (`report_v3.pdf`) studied only one choice: where the reaction torque of the elbow motor goes. It is one line of @tab:single here. This appendix keeps its main results.

*The mechanism.* A motor pushes with the same torque on its two sides. If the elbow motor sits in the elbow or on the upper arm, the shoulder must carry this reaction. If the elbow motor is fixed on the base side of the shoulder and drives the forearm by a belt or by parallel bars, the reaction goes into the base. In the matrix $G$ the elbow motor then sees the sum of two joint angles.

*Case A:* motor on the upper arm at the shoulder. *Case B:* motor on the base side. "With losses" means 14.5 % torque loss together and 0.3 kg of parts. These results use 9,000 tasks and slightly different rules from @sec:results, so the values differ by some points.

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
  caption: [Effect of the place where the elbow reaction torque goes, *on the job tasks*. Load: 822 outer tasks; stop with 2 kg: 3,534 tasks. In brackets: size of the sampling error only (95 %). Run `20261223-134224_report-job-tasks`. [S].],
) <tab:main>

*The lesson about test tasks.* The same change looks three times better on random positions of the arm, because these often lie at the edge of the reach, where nobody would work.

#figure(
  table(
    columns: (2.5fr, 1fr, 1fr, 1fr, 1fr),
    table.header(table.hline(), [*Case B with losses against the baseline*], [*$P$, 85 %*], [*$P$, 100 %*], [*$d_90$, 85 %*], [*$d_90$, 100 %*], table.hline(stroke: .5pt)),
    [*Job tasks (822 / 3,534)*], [*+23 %*], [*+13 %*], [*−14 %*], [*−14 %*],
    [Random poses (704 / 2,441)], [+78 %], [+53 %], [−41 %], [−27 %],
    [Random poses that arms with other lengths also reach (195 / 1,286)], [+36 %], [+22 %], [−19 %], [−15 %],
    table.hline(),
  ),
  caption: [The same change on three sets of tasks. In brackets: number of tasks for the load and for the stop. Runs `20261223-134224`, `131612` and `131113`. [S].],
) <tab:sets>

*The lesson about the controller.* If the gains are equal at the motors and not at the joints, a part of the gain comes from a stiffer controller.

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
  caption: [Mechanics and controller separated. Damping is scaled with the root of the stiffness. "Ideal": only the small losses of case B. Runs `20261223-125317` and `20261223-134224`. [S].],
) <tab:fair>

*The lesson about losses.*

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
  caption: [Change of case B against the baseline on job tasks at 85 % torque when one assumed value is wrong. [S].],
) <tab:oneatatime>

With 300 random draws the earlier claim (at least 15 % more load, stop not longer) held in 71 % of the draws if the total loss is at most 14.5 %, and in 39 % if it can reach 24 %. So the base-side elbow stays an option, above all with a linkage and for arms that must feel a touch, because the push that the arm can feel in the hardest direction gets 14 % smaller. (The shoulder motor alone, however, then needs twice the push.) In this report the spring is preferred for the shoulder, because it has no moving transmission with an unknown loss. The runs are `20261223-134224`, `-134333`, `-131612`, `-125317`, `-134356` and `-134550`.

= Comparison with published robots <sec:validation>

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

Two simulators agree within 4.2 % on 1,030 stops (`20261224-014050_isaac-mujoco-equation`). But against real robots the predictions are weak. This is why this report compares arms with each other, and why it asks for measurements.

