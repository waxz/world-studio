= Symbols and words <sec:symbols>

#figure(
  table(
    columns: (auto, 1fr, auto, 1fr),
    table.header(table.hline(), [*Symbol*], [*Meaning*], [*Symbol*], [*Meaning*], table.hline(stroke: .5pt)),
    [$q$, $theta_m$], [angles of the joints; of the motors], [$P$], [load, kg],
    [$G$], [matrix from joints to motors], [$d_90$], [stopping distance not exceeded in 90 % of the tasks, mm],
    [$tau$, $u$], [torque at the joints; at the motors, N m], [$m$], [mass in the hand, kg],
    [$tau_g$], [torque of the arm's own weight], [$E[...]$], [mean over the items],
    [$M$, $I$], [inertia], [$K_p$, $K_d$], [stiffness and damping of the controller],
    [$J$], [Jacobian: levers between tool and joints], [$N$], [gear ratio],
    [$F$], [force at the tool, N], [$K$], [strength of the spring, N m],
    table.hline(),
  ),
  caption: [Main symbols.],
) <tab:symbols>

*Rated torque:* can be given for hours. *Peak torque:* only for a short time. *Effective torque:* root of the mean of the squares; it decides the heat. *Outer zone:* 0.55 to 0.65 m from the base axis. *Station:* one pick-and-place cycle, repeated all day. *Cool pose:* folded position for waiting. *Draw:* one calculation with random errors in the data. *QDD:* strong motor with a small gear.
