= Problem definition <sec:problem>

== The job, the baseline and its real torque limit

The job is: move 2 kg between 0.30 m and 0.65 m from the base axis, press with 20 N, and reach 0.75 m at level height. The baseline is the reBot B601-RS, an open six-joint arm with three larger motors (RobStride RS06, joints 1 to 3) and three smaller ones (RS00, joints 4 to 6). Its maker gives a reach of 754.7 mm, a mass of 6.7 kg, a rated payload of 2.5 kg and a maximum payload of 5 kg @seeed2026. Our model has a level reach of 786 mm. We measure from the base axis to the gripper point of the model; the maker does not describe the points, so we cannot remove the difference.

@fig:stopmap shows why one number for one pose is not enough.

#figure(
  image("../figures/stop_map.svg", width: 100%),
  caption: [Stopping distance of the baseline arm from a tool speed of 1 m/s, seen from the side; the base axis is at the left. Load and distance make the stop longer. Status [S].],
) <fig:stopmap>
// src: tools/report_figures.py stop_map(); docs/design-validation/stop_map.json

*The driver's limit counts.* A data sheet gives the peak torque of the motor. The drive files of this project limit the current to 85 % of the peak. On the job tasks of @sec:tasks the baseline then moves 2.31 kg in 90 % of the outer tasks that it reaches, instead of 3.06 kg at the full peak. This is just enough for the job. On random poses it moves only 1.72 kg. // src: examples/rebot_b601_rs/rebot_b601_rs_actuator.yaml; runs 20261223-134224_report-job-tasks, 20261223-131612_report-equal-reach metrics.csv
All relative gains depend on this limit. We give the main results for 85 % and 100 %; 85 % decides, because it is the value of the real drive.

== Formal statement <sec:formal>

A design $x$ has discrete and continuous parts:

$ x = (underbrace(m_1\, dots\, m_6, "motor types"), underbrace(L_u\, L_f\, L_4\, L_5, "lengths"), underbrace(p\, b, "elbow motor place, crank"), underbrace(K\, s_0, "spring"), underbrace(w_u\, w_f, "walls")). $ <eq:design>

The general problem is

$ min_(x in cal(X)) quad (-P(x, theta), quad d_90 (x, theta), quad C(x)) quad "subject to" quad g_i (x, theta) <= 0. $ <eq:problem>

$P$ is the load that the arm can move (kg), $d_90$ the stopping distance (mm) and $C$ the price of the motors (US dollars). $theta$ are the physical parameters that we do not know exactly, and $cal(X)$ is the set of allowed designs. Touch is a limit and not a goal: the arm must not feel worse than the baseline. @sec:metrics defines $P$, $d_90$ and touch.

Design $x$ _dominates_ design $y$ if $x$ is not worse in any goal and better in at least one. The answer of @eq:problem is the set of designs that are not dominated, called the _Pareto front_.

The main question of this report is one part of this problem: how much $P$, $d_90$ and touch change with $p$ alone, when everything else is equal. This part must be understood before a larger search makes sense.

#figure(
  table(
    columns: (1.5fr, 2.3fr, 2.3fr),
    table.header(table.hline(), [*Variable*], [*Range*], [*State*], table.hline(stroke: .5pt)),
    [Motor types $m_1 dots m_6$], [17 types from 4 makers], [searched],
    [Lengths $L_u$, $L_f$], [0.7 to 1.4 of 236 mm and 239 mm], [searched],
    [Wrist links $L_4$, $L_5$], [0.6 to 1.4 of 104 mm; 0.8 to 1.4 of 60 mm], [searched],
    [Elbow motor place $p$], [in the elbow; at the shoulder, on the upper arm; on the base side], [the first two searched, with an assumed belt; base side: calculated by hand, never searched],
    [Walls $w_u$, $w_f$], [0.5 to 2 of today], [searched, without a strength check],
    [Spring $K$, $s_0$; crank $b$], [torque, free length; 30 to 60 mm], [single cases],
    table.hline(),
  ),
  caption: [Design variables and what was done with them. @tab:searches lists the searches.],
) <tab:variables>
// src: tools/design_optimize.py, design_task.py, design_six.py, design_direct.py

#figure(
  table(
    columns: (1fr, 3.4fr),
    table.header(table.hline(), [*Limit*], [*Condition*], table.hline(stroke: .5pt)),
    [Job], [load at least 2 kg, press force at least 20 N, level reach at least 0.75 m],
    [Body], [mass and bending not larger than the baseline],
    [Touch], [felt push not larger than the baseline],
    [Own weight], [held continuously in at least as many poses as the baseline],
    [Room], [motors must not touch: 5 mm between neighbours in the wrist],
    [Linkage], [angle between bar and crank from 25° to 155°, so that it does not jam],
    [Spring], [the empty arm must not rise without power; friction limit relative to the motor (@sec:touch)],
    table.hline(),
  ),
  caption: [Limits $g_i$. The last two are planned.],
) <tab:constraints>

== Uncertainty in the problem <sec:uncertainty>

The unknown parameters $theta$ are peak torque, friction, rotor inertia, mass, delay, and the losses, play and stiffness of a transmission. For 9 of the 17 motors, also for both motors of the baseline, the friction is an estimate (5 % of the rated torque: 0.55 N m for the RS06 and 0.25 N m for the RS00). Others measured 0.16 and 0.10 N m on motors of these types. // src: docs/design-metrics.md, motor list (measurements by others: github.com/MotomindKR/bello-stack pull request 157)
Neither value was measured on our motors, so we calculate touch with both.

We compare two arms with the _same_ random error in each motor type, and count how often one arm stays better:

$ hat(pi)(x, y) = 1/N sum_(k=1)^N bb(1)[P(x, theta_k) > P(y, theta_k)], quad theta_k tilde p(theta). $ <eq:robust>

$bb(1)$ is 1 if the condition is true and 0 otherwise. The ranges in $p(theta)$ are our assumptions.

== Research questions <sec:questions>

#block(inset: (left: 1em))[
  *Q1.* Are load, stop and touch calculated well enough to compare arms, and how wrong are the absolute values? \
  *Q2.* What do motors and lengths alone give, at equal price _and equal reach_? \
  *Q3.* How much of load, stop and heat is decided by where the elbow reaction torque goes, at equal motors and equal joint stiffness, on the tasks of the job? \
  *Q4.* How much of this remains with real losses, collisions and a closed linkage? \
  *Q5.* What does an added mechanism cost in touch?
]

Q1 to Q3 and Q5 have a first answer in @sec:feasibility, by calculation. Q4 needs the tests of @sec:experiments.
