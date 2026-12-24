= The elbow motor on the base side <sec:elbow>

Version 3 of this report (`report_v3.pdf`) studied only one choice: where the reaction torque of the elbow motor goes. A motor pushes with the same torque on its two sides. If it sits at the elbow or on the upper arm, the shoulder must carry this reaction. If it is fixed on the base side of the shoulder and drives the forearm by a belt or by parallel bars, the reaction goes into the base. Here this is one line of @tab:single. Version 3 used other tasks and slightly different rules, so its values differ by some points. Its results in short:

- With the motor on the base side and losses of 14.5 %, the arm lifted 23 % more, and the stop with 2 kg was 14 % shorter.
- *Tasks matter.* On random positions of the arm the same change looked three times better (+78 %), because these often lie at the edge of the reach, where nobody would work.
- *Losses matter.* With a loss of 24 % the gain in load was zero, and the stop became longer.
- *The controller matters.* Part of the shorter stop came from a stiffer controller and not from the mechanics, if the two arms were not given the same stiffness at the joints.

So the base-side elbow stays an option for arms that must feel a touch. In this report the spring is preferred for the shoulder, because it has no moving transmission with an unknown loss. Runs: `20261223-134224`, `-131612`, `-125317`, `-134550`; tables in `report_v3.pdf`.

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

