= Symbols and terms <sec:symbols>

#figure(
  table(
    columns: (auto, 1fr, auto, 1fr),
    table.header(table.hline(), [*Symbol*], [*Meaning*], [*Symbol*], [*Meaning*], table.hline(stroke: .5pt)),
    [$q$, $theta_m$], [angles of the joints; of the motors], [$P$], [payload, kg],
    [$G$], [matrix from joints to motors], [$d_90$], [stopping distance not exceeded in 90 % of the target poses, mm],
    [$tau$, $u$], [torque at the joints; at the motors, N m], [$m$], [mass at the tool, kg],
    [$tau_g$], [gravitational torque of the arm], [$E[...]$], [expected value over the items],
    [$M$, $I$], [inertia], [$K_p$, $K_d$], [stiffness and damping of the controller],
    [$J$], [Jacobian: mapping between tool and joints], [$N$], [gear ratio],
    [$F$], [force at the tool, N], [$K$], [torque constant of the spring, N m],
    table.hline(),
  ),
  caption: [Main symbols.],
) <tab:symbols>

*Controller used in the calculation of the stopping distance:*

$ u_c = G^(-top) [K_p (q_s - q) - K_d dot(q) + tau_g + m J^top g], quad |u_i| <= 0.85 thin tau_("peak", i). $ <eq:control>

Here $q_s$ is the joint position at the stop signal. $K_p$ and $K_d$ are identical for all arms.

*Baseline:* the reBot B601-RS as supplied by its manufacturer, with its original motors and gripper; the base height is stated in each case. *Contact threshold:* smallest force at the tool that moves an unpowered motor. *Continuous payload:* largest load for which all effective torques remain within the rated torque. *Draw:* one repetition of the calculation with randomly varied parameters. *Effective torque:* root mean square of the torque over the cycle; it describes the thermal load. *Jaw angle:* angle of the gripper jaws about the tool axis. *Long mount:* gripper at 75°, base height 0.3 m, both links 30 % longer. *Low-torque pose:* folded arm pose for idle time (in run files "cool pose"). *Outer zone, outer poses:* target poses at 0.55 to 0.65 m from the base axis (in run files also "far"). *Peak torque:* available only for a short time. *QDD:* quasi-direct drive, a high-torque motor with a low gear ratio. *R6a, R6b:* reachability with an arbitrary and with a specified jaw angle. *Rated torque:* can be sustained for hours. *Rotated mount:* gripper mounted at 90°, base height 0.3 m, original links (in run files "turned mount"). *Station:* one robot that repeats the same motion throughout the shift. *Target pose:* position and orientation of the tool.
