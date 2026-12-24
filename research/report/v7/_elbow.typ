= The elbow motor on the base side <sec:elbow>

Version 3 of this report (`report_v3.pdf`) examined a single design variable: the location at which the reaction torque of the elbow motor is supported. A motor exerts the same torque on both of its sides. If it is located at the elbow or on the upper arm, the shoulder must carry this reaction. If it is fixed on the base side of the shoulder and drives the forearm by a belt or parallel bars, the reaction is transmitted to the base. In the present report this variant is one row of @tab:single. Version 3 used other tasks and slightly different rules, so that its values differ by a few percentage points. Its principal results are:

- With the motor on the base side and losses of 14.5 %, the payload increased by 23 %, and the stopping distance with 2 kg decreased by 14 %.
- *Influence of the task.* For random arm poses, the same change appeared three times more effective (+78 %), because such poses are often located at the boundary of the workspace, which is not used in practice.
- *Influence of losses.* With a loss of 24 %, the payload did not increase and the stopping distance became longer.
- *Influence of the controller.* If the two arms were not given the same joint stiffness, a part of the reduction in stopping distance was caused by a stiffer controller and not by the mechanics.

The base-side elbow motor therefore remains an option for arms that require contact sensitivity. In this report the spring is preferred for the shoulder, because it does not involve a moving transmission with an unknown loss. Runs: `20261223-134224`, `-131612`, `-125317`, `-134550`; tables in `report_v3.pdf`.

= Comparison with published robots <sec:validation>

#figure(
  table(
    columns: (1.6fr, 1.7fr, .8fr, 2.6fr),
    table.header(table.hline(), [*Quantity*], [*Compared with*], [*Agreement*], [*Remark*], table.hline(stroke: .5pt)),
    [Payload], [maker's rating or a measurement], [2 of 8], [Franka FR3 (−2 %) and reBot DM (−18 %), the sister of the arm on which the rule was set; the others from −100 % to +87 %],
    [Effective mass], [measurement], [0 of 1], [Franka FR3: 4.36 kg against 3.3 kg (+32 %)],
    [Effective mass], [other authors' models], [3 of 4], [this compares models, not robots],
    [Stopping time, UR5e], [maker's curves, datasheet values only], [5 of 15], [median error 40 %],
    [the same], [holding joints also limited], [8 of 15], [rule added _after_ the first comparison],
    [the same], [and friction measured by others @clochiatti2024], [11 of 15], [median error 22 %; shoulder (joint 1) only 1 of 5, predicted too long],
    [Back-drive torque], [measurement], [0 of 1], [0.50 N m against 0.33 N m],
    [Collision force], [measurements], [9 of 10; 76 of 151], [Franka; UR10e, whose motors remain active during the collision],
    table.hline(),
  ),
  caption: [Predictions of the model compared with published values of other robots. The rule for the payload was set on the reBot RS, which is therefore not counted.],
) <tab:validation>

Two simulators agree within 4.2 % for 1,030 stops (`20261224-014050_isaac-mujoco-equation`). The agreement with physical robots, however, is limited. For this reason, the report compares arms with each other and calls for measurements.

