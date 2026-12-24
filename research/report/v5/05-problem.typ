#import "lib.typ": *
= The problem: from a task to torque, heat, speed, stop and touch <sec:problem>

#startbox[What must each motor give, so that the arm does the job?][The jobs of @tab:cases and the motors of @tab:motors.]

We explain each idea first with one position of the arm and small numbers, *by hand*. The general equation follows. School physics is enough for the hand calculations.

== One position of the arm <sec:pose>

The arm holds the tool forward, 0.62 m from the base axis and 0.03 m above the lowest place. This is one of the drawn places (base at the table). We chose it because the shoulder limits it at 2.36 kg, a value that nine of ten far places reach.

#figure(
  image("../figures/v5_pose.svg", width: 82%),
  caption: [The example position, seen from the side. Blue: the masses of the arm behind the shoulder, together 4.9 kg. Orange: the load. The arrows show the weight. Run `20261223-152311_study-example`.],
) <fig:pose>

== Torque: weight, load and acceleration

*Torque* is force times lever. The lever is the level distance between the weight and the joint. A motor feels a heavy part near the joint less than a light part far away.

#hand([weight at the shoulder])[
  _The arm itself._ For each part: mass × 9.81 m/s² × level distance. For example the elbow part: 1.027 × 9.81 × 0.265 = 2.67 N m. All eight parts together: *11.35 N m*. \
  _The load._ 2 kg × 9.81 × 0.600 m = *11.77 N m*. \
  So before the arm lifts anything, half of the work of the shoulder is used for the arm itself.
]
// 1.027*9.81*.265 = 2.670

#hand([acceleration])[
  To start a movement, the motor must also speed up the masses. The _moment of inertia_ $I$ says how hard it is to turn a mass: mass × distance². Arm 0.435, load 0.745, motor rotor 0.012, together 1.19 kg m². For 2 m/s² at the tool the joint needs 2 / 0.6 = 3.33 rad/s². Torque: 1.19 × 3.33 = *3.97 N m*. \
  _Together:_ 11.35 + 11.77 + 3.97 = *27.1 N m*.
]
// src: run 20261223-152311 example.csv step 3

The same holds for all six joints and any movement. In words: *motor torque = speeding up the arm + holding its weight + the load or the push at the tool.* As an equation:

$ tau = M(q) dot.double(q) + tau_g (q) + J(q)^top F. $ <eq:motion>

$q$ are the six joint angles, $dot.double(q)$ their accelerations, $M$ the inertia of the arm, and $tau_g$ the torque of its weight. $J$, the _Jacobian_, contains the levers: it turns a force $F$ at the tool into joint torques. A load of mass $m$ gives $F = m (g + a)$. *A pushing force enters in the same way*: to press with 48 N, $F$ is 48 N against the surface. This describes a steady push. The vibration of a sander and the friction sideways are not included.

If the elbow motor sits on the shoulder and drives a belt, two motors share the work differently. A small table, $G$, says who carries what. It connects joint angles and motor angles, $theta_m = G q$, and the motor torques are

$ u = G^(-top) tau. $ <eq:motors>

All limits are checked at the motors, not at the joints @kumar2025 @lutz2025.

== Limit 1: peak torque decides how much the arm can lift

The driver of the reBot limits the current to 85 % of the peak value. (We vary this share in @sec:refute.) The shoulder can give 0.85 × 36 = 30.6 N m.

#hand([largest load])[
  Without a load the shoulder needs 12.84 N m (weight and acceleration of the arm). Each kilogram adds 7.13 N m. \
  (30.6 − 12.84) / 7.126 = *2.49 kg*. The full program gives 2.47 kg for the shoulder.
]

In general the load $P$ of a position is the largest mass for which no motor passes its limit, when the tool accelerates by 2 m/s² up or down:

$ P(q) = max { m : thin |u_i (q, m)| <= 0.85 thin tau_("peak", i) "for all motors" i }. $ <eq:load>

(The value 2.36 kg above comes from a more exact calculation with the movement of all joints.) // the example's 2.36 is the load metric with all joints moving; the hand sum turns the shoulder only

== Limit 2: rated torque decides how long the arm can work

A motor that gives torque becomes warm. The heat grows with the *square* of the torque: twice the torque makes four times the heat. The maker states the _rated_ torque, which the motor can give for hours. For work with changing torque, one uses the *effective torque*: square all values, take the mean over time, take the root (root mean square, RMS).

#hand([heat])[
  Half of the time the arm holds 2 kg (23.12 N m), half of the time nothing (11.35 N m): \
  √((23.12² + 11.35²) / 2) = *18.2 N m*. The rated torque of the shoulder motor is 11 N m. \
  So the arm can lift 2 kg in this position, but it cannot work there all day. Even the empty arm needs 11.35 N m here, which is more than 11.
]

For a whole cycle of duration $T$ and items of different mass, the condition for every motor is

$ tau_("eff", i) = sqrt(1/T integral_0^T E[u_i (t)^2] thin d t) <= tau_("rated", i). $ <eq:heat>

#hand([items of different mass])[
  Three items: 0.2, 0.5 and 1.8 kg. The average is 0.83 kg. But heat goes with the square: √((0.2² + 0.5² + 1.8²) / 3) = *1.08 kg*. The motor gets as warm as if every item weighed 1.08 kg.
]

$E[...]$ is the mean over the items. The torque is a sum, $u = a + b thin m$, with a part $a$ of the arm with its gripper and a part $b m$ of the item. So

$ E[u^2] = a^2 + 2 a b thin E[m] + b^2 thin E[m^2]. $ <eq:items>

The mean mass alone is not enough. Heavy items heat more than light items save. For the items up to 2 kg, $E[m]$ = 0.64 kg, and the root of $E[m^2]$ is 0.82 kg.

*What this rule leaves out.* Iron and friction losses at high speed add heat. A motor that stands still under load heats one of its three phases more than the others. In a warm hall (30 °C, W34) less heat can leave. And a motor needs a long time, often more than an hour, to become hot, so short hard work is less bad than the rule says. The rule compares arms; only a test shows the temperature.

*Waiting is a part of the cycle.* If the arm needs 5 s for its movements and the next item comes after 15 s, it waits for 10 s. Where it waits is free to choose. An arm that waits folded, with its masses above its joints, needs almost no torque (@sec:back).

== Limit 3: speed

A larger gear ratio $N$ gives more torque but less speed. The torque grows with $N$, the speed falls with $1\/N$, and the inertia of the rotor, seen from the arm, grows with $N^2$.

#hand([a larger gear for the shoulder])[
  Gear 9:1 changed to 13.5:1, with 10 % loss in one more gear stage: 36 × 1.5 × 0.9 = *48.6 N m* peak. \
  Speed needed for 1 m/s at the tool: 1 / 0.6 rad/s = 15.9 turns per minute. The motor could give 66.7. Enough. \
  Rotor inertia at the joint: 0.012 × 1.5² = 0.027 kg m². Still small beside 1.19 kg m².
]

== Limit 4: stopping

After a stop signal the tool moves on. The motor can use for braking only the torque that is left after holding the weight. If the arm moves down, weight works against the brake.

#hand([shortest stop])[
  Left for braking: 30.6 − 23.12 = 7.5 N m. Speed of the joint for 1 m/s at the tool: 1 / 0.6 = 1.67 rad/s. \
  Way = ω² $I$ / (2 × torque) × distance to the tool = 1.67² × 1.19 / (2 × 7.48) × 0.61 m = *0.135 m*.
]
// src: example.csv step 10a: 135 mm by hand, 141 program, 132 MuJoCo (with exact inputs)

A real arm is stopped by its controller. The motor pulls back like a spring and brakes like a damper, but never harder than its limit (equation in @sec:symbols). We calculate this movement for six directions from a tool speed of 1 m/s and take the longest way. The *stopping distance* $d_90$ is not exceeded in nine of ten places. The spring and damper values at the joints are the same for all arms, so a difference comes from the arm and not from a better controller. The reaction time of the electronics is not included; each 10 ms adds 10 mm for every arm. This is a position hold, _not_ a safety-rated stop.

Why does the way matter? In _speed and separation monitoring_ a sensor watches the person, and the robot must stop before contact. The protective distance contains the stopping way and the time of the stop, multiplied by the speed of the person @marvel2017.

== Limit 5: touch

A person or an object pushes the arm away. A motor feels this when the push passes its friction. We calculate the smallest push at the tool that turns at least one motor, in the hardest direction, and also the push needed for the shoulder alone. An added belt or spring adds friction and hides small pushes. For the friction of the reBot motors we have only estimates and measurements by others that differ by a factor of three.

== The problem in one sentence <sec:formal>

Choose, for the six joints, the *motors*, the *gear ratios*, the *places* of the motors with their belts or linkages, a *spring*, the *lengths*, the *walls* and the *mount* of base and gripper, so that the arm reaches its places, load is high, stop is short and price is low, while heat, speed, touch and strength stay within their limits.

#figure(
  table(
    columns: (1.5fr, 2.4fr, 2.3fr),
    table.header(table.hline(), [*Choice*], [*What it helps*], [*What it costs*], table.hline(stroke: .5pt)),
    [Stronger motor], [torque of this joint], [its mass loads all joints before it; price],
    [Larger gear ratio], [torque of this joint], [speed, rotor inertia, friction (touch)],
    [Motor nearer to the base], [less moving mass], [belt or linkage: loss, stretch, parts],
    [Spring], [holds a part of the weight without current], [friction, one more part that can break],
    [Shorter links], [smaller levers], [reach],
    [Mount of base and gripper], [reach with the tool down], [places in other directions; a longer lever at the last joint],
    [Thinner walls], [less moving mass], [bending, strength],
    table.hline(),
  ),
  caption: [Every choice gives something and takes something. This is why no choice can be judged alone.],
) <tab:tradeoffs>

#endbox[A job becomes a question of reach and then five limits for each motor: peak torque, effective torque, speed, braking torque and friction. In the example position the shoulder can lift 2.5 kg, but cannot work there for hours.][Run `20261223-152311_study-example`: each hand value beside the program and the simulator MuJoCo. The hand values differ by up to 5 % because they leave out the inertia of each single part.][Which choices of @tab:tradeoffs have others tried, and what did they learn?]
