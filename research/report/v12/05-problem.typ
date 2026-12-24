#import "lib.typ": *
= Problem formulation <sec:problem>

#startbox[How do the task requirements translate into requirements for each motor?][The cases of @tab:cases and the motors of @tab:motors.]

Each relation is stated in general form and illustrated by a worked example for a single arm pose. The examples use simplified arithmetic, so that they can be reproduced without software.

== Reference pose <sec:pose>

In the reference pose (@fig:pose), the tool points forward at 0.62 m from the base axis and 0.03 m above the lowest target position. The pose is one of the sampled target poses with the base at table height. It was selected because the shoulder limits its payload to 2.36 kg, which is the value attained in 90 % of the outer target poses.

#figure(
  image("../figures/v7_pose.svg", width: 82%),
  caption: [Reference pose, side view. Blue: masses of the arm distal to the shoulder, 4.9 kg in total. Orange: load. Arrows indicate weight. Run `20261223-152311_study-example`.],
) <fig:pose>

== Joint torque

The torque of a joint is the product of force and lever arm. For a weight, the lever arm is the horizontal distance between the centre of mass and the joint axis. In general, the joint torques consist of an inertial term, a gravitational term and the contribution of the load:

$ tau = M(q) dot.double(q) + tau_g (q) + J(q)^top F. $ <eq:motion>

Here $q$ is the vector of the six joint angles, $dot.double(q)$ the joint accelerations, $M$ the inertia matrix, and $tau_g$ the gravitational torque of the arm. The Jacobian $J$ maps a force $F$ at the tool to joint torques. A load of mass $m$ with acceleration $a$ contributes $F = m (g + a)$. *A process force is included in the same way*: pressing with 48 N corresponds to $F$ = 48 N against the surface. This represents a steady force; vibration of a sanding tool and tangential friction are not included.

#hand([gravitational torque at the shoulder])[
  _Arm._ The contribution of each part is mass × 9.81 m/s² × horizontal distance. For the elbow assembly: 1.027 × 9.81 × 0.265 = 2.67 N m. The sum over all eight parts is *11.35 N m*. \
  _Load._ 2 kg × 9.81 × 0.600 m = *11.77 N m*. \
  In this pose, the weight of the arm itself thus accounts for about half of the static shoulder torque.
]
// 1.027*9.81*.265 = 2.670

#hand([inertial torque at the shoulder])[
  The moment of inertia $I$ is the sum of mass × distance² over all parts: arm 0.435, load 0.745, motor rotor 0.012, in total 1.19 kg m². A tool acceleration of 2 m/s² requires a joint acceleration of 2 / 0.6 = 3.33 rad/s² and a torque of 1.19 × 3.33 = *3.97 N m*. \
  _Total torque:_ 11.35 + 11.77 + 3.97 = *27.1 N m*.
]
// src: run 20261223-152311 example.csv step 3

If a motor drives its joint through a belt or linkage from another link, the motor torques differ from the joint torques. With the transmission matrix $G$, which relates motor angles to joint angles by $theta_m = G q$, the motor torques are

$ u = G^(-top) tau. $ <eq:motors>

All limits are evaluated at the motors and not at the joints @kumar2025 @lutz2025.

== Peak torque and payload

The motor driver of the reBot limits the current to 85 % of its peak value; the influence of this share is examined in @sec:refute. The available shoulder torque is therefore 0.85 × 36 = 30.6 N m. The payload $P$ of a pose is defined as the largest mass for which no motor exceeds this limit while the tool accelerates by 2 m/s² upward or downward:

$ P(q) = max { m : thin |u_i (q, m)| <= 0.85 thin tau_("peak", i) "for all motors" i }. $ <eq:load>

#hand([payload in the reference pose])[
  Without a load, the shoulder requires 12.84 N m (weight and acceleration of the arm). Each kilogram of load adds 7.13 N m. \
  (30.6 − 12.84) / 7.126 = *2.49 kg*. The complete program yields 2.47 kg for the shoulder.
]

The value of 2.36 kg given in @sec:pose results from the complete calculation with the motion of all joints. // the example's 2.36 is the load metric with all joints moving; the hand sum turns the shoulder only

== Rated torque and thermal load

The resistive losses of a motor increase with the *square* of its torque. The _rated_ torque is the torque that a motor can sustain for hours according to its manufacturer. For a time-varying torque, the thermal load is described by the *effective torque*, the root mean square (RMS) over the cycle. For a cycle of duration $T$ and items of varying mass, the condition for each motor is

$ tau_("eff", i) = sqrt(1/T integral_0^T E[u_i (t)^2] thin d t) <= tau_("rated", i), $ <eq:heat>

where $E[...]$ denotes the expected value over the items.

#hand([effective torque in the reference pose])[
  A load of 2 kg is held for half of the time (23.12 N m); for the other half the arm is unloaded (11.35 N m): \
  √((23.12² + 11.35²) / 2) = *18.2 N m*, compared with a rated torque of 11 N m. \
  The arm can thus lift 2 kg in this pose, but cannot sustain this operation. Even the unloaded arm requires 11.35 N m, which exceeds the rated torque.
]

The motor torque is an affine function of the item mass, $u = a + b thin m$, where $a$ is the contribution of arm and gripper and $b m$ that of the item. Hence

$ E[u^2] = a^2 + 2 a b thin E[m] + b^2 thin E[m^2]. $ <eq:items>

The mean item mass is therefore not sufficient to describe the thermal load; the second moment is also required.

#hand([items of different mass])[
  For three items of 0.2, 0.5 and 1.8 kg, the mean mass is 0.83 kg, whereas the RMS mass is √((0.2² + 0.5² + 1.8²) / 3) = *1.08 kg*. In the term of @eq:items that is quadratic in $m$, the three items are equivalent to items of 1.08 kg each.
]

For the items of up to 2 kg, $E[m]$ = 0.64 kg and $sqrt(E[m^2])$ = 0.82 kg.

*Limitations of the thermal criterion.* Iron and friction losses at high speed are neglected. At standstill under load, the losses are distributed unevenly over the three motor phases. Heat dissipation is reduced at elevated ambient temperature (30 °C, W34). The thermal time constant of a motor is long, often more than one hour, so that short periods of high load are less critical than the criterion suggests. The criterion is suitable for comparing arms, whereas the actual temperature must be determined by measurement.

*Idle time.* Idle time is part of the cycle. If the motion takes 5 s and the next item arrives after 15 s, the arm is idle for 10 s in a pose that can be chosen freely. In a folded pose with the masses above the joint axes, the required torque is nearly zero (@sec:back).

== Speed and gear ratio

For a gear ratio $N$, the output torque is proportional to $N$, the output speed to $1\/N$, and the rotor inertia reflected to the joint to $N^2$.

#hand([increased gear ratio at the shoulder])[
  The ratio is increased from 9:1 to 13.5:1, with a loss of 10 % for one additional gear stage. Peak torque: 36 × 1.5 × 0.9 = *48.6 N m*. \
  Joint speed for a tool speed of 1 m/s: 1 / 0.6 rad/s = 15.9 rpm; available: 66.7 rpm. \
  Reflected rotor inertia: 0.012 × 1.5² = 0.027 kg m², which is small compared with 1.19 kg m².
]

== Stopping distance

After a stop signal, the tool continues to move until its kinetic energy is dissipated. Only the torque that remains after gravity compensation is available for braking. For a downward motion, gravity acts against the braking torque.

#hand([minimum stopping distance in the reference pose])[
  Torque available for braking: 30.6 − 23.12 = 7.5 N m. Joint speed for a tool speed of 1 m/s: 1 / 0.6 = 1.67 rad/s. \
  Distance = ω² $I$ / (2 × torque) × distance to the tool = 1.67² × 1.19 / (2 × 7.48) × 0.61 m = *0.135 m*.
]
// src: example.csv step 10a: 135 mm by hand, 141 program, 132 MuJoCo (with exact inputs)

In the complete calculation, the stop is performed by a position controller with stiffness, damping and torque saturation (equation in @sec:symbols). The motion is simulated for six directions from a tool speed of 1 m/s, and the longest distance is retained. The *stopping distance* $d_90$ is the value that is not exceeded in 90 % of the target poses. Joint stiffness and damping are identical for all arms, so that differences are caused by the mechanical design and not by the controller. The reaction time of the electronics is not included; each 10 ms adds 10 mm for every arm. The calculation describes a position hold and _not_ a safety-rated stop.

The stopping distance is relevant for _speed and separation monitoring_, in which the robot must come to rest before contact with a person. The required protective distance includes the stopping distance of the robot and the distance covered by the person during the stopping time @marvel2017.

== Contact sensitivity

An external force is detectable at an unpowered motor when the resulting torque exceeds its friction. The measure used here is the smallest force at the tool that moves at least one motor, in the least favourable direction; the force required for the shoulder alone is calculated in addition. Additional belts or springs increase friction and thus reduce sensitivity. For the friction of the reBot motors, only estimates and measurements by third parties are available, which differ by a factor of three.

== Formal problem statement <sec:formal>

The design variables are, for all six joints, the *motors*, the *gear ratios*, the *motor locations* with the associated belts or linkages, a *spring*, the *link lengths*, the *wall thicknesses*, and the *mounting* of base and gripper. The objective is to satisfy the reachability requirement with high payload, short stopping distance and low price, subject to limits on thermal load, speed, contact sensitivity and structural strength. @tab:tradeoffs summarizes the principal conflicts between these objectives.

#figure(
  table(
    columns: (1.5fr, 2.4fr, 2.3fr),
    table.header(table.hline(), [*Design variable*], [*Benefit*], [*Cost*], table.hline(stroke: .5pt)),
    [Stronger motor], [torque of the respective joint], [additional load on all proximal joints; price],
    [Higher gear ratio], [torque of the respective joint], [speed, reflected inertia, friction (contact sensitivity)],
    [Motor closer to the base], [lower moving mass], [belt or linkage: losses, compliance, additional parts],
    [Spring], [static load partly carried without current], [friction, additional component subject to failure],
    [Shorter links], [shorter lever arms], [reach],
    [Mounting of base and gripper], [reachability with the tool down], [reachability in other orientations; longer lever arm at the last joint],
    [Thinner walls], [lower moving mass], [deflection, strength],
    table.hline(),
  ),
  caption: [Benefits and costs of the design variables. Because every variable affects several objectives, the variables cannot be assessed in isolation.],
) <tab:tradeoffs>

#endbox[A task is expressed as one reachability condition and five limits for each motor: peak torque, effective torque, speed, braking torque and friction. In the reference pose, the shoulder can lift 2.5 kg but cannot sustain this load over hours.][Run `20261223-152311_study-example` compares each worked example with the program and with the simulator MuJoCo. The simplified values deviate by up to 5 %, because the inertia of the individual parts about their own centres of mass is neglected.][The design variables of @tab:tradeoffs, to be compared with solutions in the literature.]
