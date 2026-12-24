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

*The controller of the stop calculation:*

$ u_c = G^(-top) [K_p (q_s - q) - K_d dot(q) + tau_g + m J^top g], quad |u_i| <= 0.85 thin tau_("peak", i). $ <eq:control>

$q_s$ is the position at the stop signal. $K_p$ and $K_d$ are equal for all arms.

*Rated torque:* can be given for hours. *Peak torque:* only for a short time. *Effective torque:* root of the mean of the squares; it decides the heat. *Far zone* (in tables and files also "outer"): 0.55 to 0.65 m from the base axis. *Station:* one robot that repeats the same move all day. *Turned mount:* gripper mounted at 90°, base 0.3 m above the table. *Long mount:* gripper at 75°, base 0.3 m, both links 30 % longer. *Jaw angle:* angle of the two jaws about the axis of the tool. *R6a, R6b:* reach with any and with a given jaw angle. *Cool pose:* folded position for waiting. *Draw:* one repetition of the calculation with other possible errors in the motor data. *QDD:* strong motor with a small gear.
