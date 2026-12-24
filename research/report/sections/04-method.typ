= Proposed method <sec:method>

== The proposed step forward, and what would prove it wrong <sec:claim>

Most low-cost arms are improved by the question: _which motor should sit in which joint?_ We ask: _against what does the motor push?_ If the elbow motor pushes against the upper arm, the shoulder motor must hold the full torque of the elbow. If it pushes against the base, the shoulder motor is relieved, with the same motors at nearly the same place.

The proposed contribution is narrow: *to quantify how much of an arm's load, stop and heat is decided by where the elbow reaction torque goes, and to test this on hardware.* In place of a "breakthrough" in words we state a claim that can fail:

#block(fill: rgb("#EEF4FA"), inset: 9pt, radius: 3pt, width: 100%, breakable: false)[
  *Main claim (to be tested).* With the same six motors, lengths and joint stiffness, at 85 % torque and on the job tasks (@sec:tasks), an elbow motor with its reaction on the base side moves at least *15 % more load $P$*, and the stop $d_90$ does *not become longer*. The transmission may lose at most 14.5 % of the elbow torque.

  *The claim has failed if* test E4 measures a larger loss for every transmission, if fewer than half of the parameter draws of E1 meet both limits, or if the changes measured on the real arm do not follow the predictions (test E7). The rules are in @sec:experiments.
]

Today's estimate on the job tasks is +23 % load and −14 % stop, with an assumed loss of 14.5 %. The limit of 15 % is about two thirds of the load estimate. *It was chosen after we saw the estimate*, so a new calculation with the same model would prove nothing. An earlier version of this claim asked for +50 % load and a 25 % shorter stop. It came from random poses, and the job tasks refute it. The size of the stop gain is now reported without a limit, because it depends strongly on the tasks: −41 % on random poses, −14 % on job tasks.

What can still break the claim is what the model does not contain: collisions, the mass of belts or bars, bending and play, and above all higher losses (@sec:wrongdata).

A second question is kept separate: *is a computer search needed at all?* The base-side arm was found by thinking, not by search. @sec:experiments fixes how a later search must beat this hand design.

== Overview

#figure(
  image("../figures/pipeline.svg", width: 100%),
  caption: [The method. Blue: search loop, which exists; "+" marks variables that are not in it yet. Green: calculated checks. Orange: hardware steps, all planned.],
) <fig:pipeline>

This project concentrates on boxes 2, 3, 5, 7 and 8 of @fig:pipeline. The search loop comes afterwards.

== One model for all places of a motor <sec:coupling>

Let $q$ be the joint angles and $theta_m$ the output angles of the motors. For a constant ratio they are connected by a matrix $G$:

$ dot(theta)_m = G dot(q), quad tau = G^top u, quad (M(q) + G^top J_m G) dot.double(q) + h(q, dot(q)) + tau_g (q) = G^top u + tau_s (q) - tau_"fr". $ <eq:coupled>

$M$ is the inertia matrix of the links with the motor bodies, $J_m$ the diagonal matrix of rotor inertias at the motor outputs, $u$ the motor torques, $tau$ the joint torques, $tau_g$ the torque for the arm's own weight, $h$ the speed-dependent terms, $tau_s$ the spring torque and $tau_"fr"$ the friction. If every motor sits in its joint, $G$ is the identity matrix.

#figure(
  image("../figures/linkage_mounts.png", width: 84%),
  caption: [Two ways to move the elbow motor to the shoulder. A: the motor turns with the upper arm. B: the motor is fixed on the base side.],
) <fig:mounts>

If the elbow motor sits in the elbow, or at the shoulder but fixed on the upper arm (*case A*), its reaction torque goes into the upper arm. If it is fixed on the base side (*case B*, @fig:mounts), the reaction goes into the base. For shoulder angle $q_2$ and elbow angle $q_3$, case B gives

$ G_B = mat(1, 0; s, 1\/R), quad u_2 = tau_2 - s R tau_3, quad u_3 = R tau_3, quad R = (a sin(alpha - gamma)) / (b sin mu). $ <eq:linkage>

$s = +1$ if the two joint axes point in the same direction and $s = -1$ if they are opposite, as in the reBot model. $a$ and $b$ are the crank lengths, $alpha$ the angle of the driving crank against the upper arm, $gamma$ the direction of the bar and $mu$ the angle between bar and output crank. In a parallelogram $R = 1$ at every angle. Another constant ratio is not possible with four bars @rothenhofer2010.

*Why case B can help.* The torque limits hold for the motors, $u = G^(-top) tau$. For an arm that carries a weight, the elbow torque is a part of the shoulder torque, so $u_2$ becomes smaller. In words: the shoulder motor carries only the weight that hangs at the elbow point, with the length of the upper arm as lever. *Where it cannot help:* when the forearm points back, shoulder and elbow torque have opposite signs, and $|u_2|$ becomes larger. 

*Belt or parallelogram?* The *belt* around the shoulder axis is our main version of case B, because it keeps the whole elbow range of 180°. Its price is elasticity: at the peak torque we estimate a stretch that moves the tool by about 8 mm (steel cords, pulley radius 30 mm, 1,140 N). The *parallelogram* is the variant. It is stiffer, but its elbow range is about 125°. With the best window it keeps 93.6 % of the job tasks that the arm reaches. Its bar carries up to 1,850 N at 34 N m with 40 mm cranks, and it needs space beside the arm. // src: docs/design-validation/elbow_range.json (stretch of a belt, upper arm 213 mm; not a recorded run); run 20261223-134224_report-job-tasks log.txt (window 125 deg); research/arm-codesign/4a-linkage.md section 4

*Controller gains.* If the same gains are applied to the motor angles, case B gets a stiffer shoulder joint: $G_B^top K_p G_B$ has 750 instead of 450 N m/rad there, and the damping rises from 22 to 37 N m s/rad. That would mix mechanics and control. We therefore give the motors the gain matrices

$ K_p^m = G^(-top) K_p G^(-1), quad K_d^m = G^(-top) K_d G^(-1), $ <eq:gains>

so that every arm has the same stiffness and damping in its _joints_. For joints 1 to 6 we use $K_p$ = (300, 450, 300, 60, 60, 30) N m/rad and $K_d$ = (15, 22, 15, 3, 3, 1.5) N m s/rad. // src: tools/metric_agreement.py KP, KD


== Springs

A spring between a point at height $a_s$ above the shoulder axis and a point at distance $r_s$ on the upper arm gives, at the angle $phi$ from the vertical,

$ tau_s (phi) = k (1 - s_0/ell) a_s r_s sin phi, quad ell = sqrt(a_s^2 + r_s^2 - 2 a_s r_s cos phi), $ <eq:spring>

with the spring rate $k$, the free length $s_0$ and the present length $ell$. With $s_0 = 0$ the torque is a pure sine and can balance one link at every angle. In today's arm the forearm changes the shoulder torque with the elbow angle. Therefore one spring cannot balance it: in the worst pose up to 9.0 of 15.2 N m remain. // src: research/arm-codesign/4b-spring.md
With case B the shoulder motor feels only the upper arm, and one spring is enough in theory. Friction in the guide of the spring lowers the torque that is left, and it hides small pushes (@sec:touch).

== Search procedure, for later

The search uses NSGA-II @deb2002. In each round it mixes and changes the designs, calculates goals and limits, and keeps the best. It needs no gradient, so it can handle a list of motors. Four rules come from our earlier mistakes (@sec:search-results): losses are in the model from the start; finalists are measured on new poses; the choice rule is written before the search; and a control arm of the same reach is always calculated.
