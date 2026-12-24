= Evaluation metrics <sec:metrics>

This section comes before the results, because every result uses these definitions.

== Common rules <sec:tasks>

*Job tasks decide.* A _task_ is a place and a direction of the tool. The deciding tasks come from the job, not from an arm. The place is 0.30 to 0.65 m in front of the base axis (the *work zone*) and 0 to 0.7 m high. The tool points down, 45° down or forward, each with an even spread of ±15° up and down and sideways. Places and directions are drawn evenly: 9,000 tasks. The number, the random start and all rules were fixed before any arm was compared. The *outer zone* is 0.55 to 0.65 m. A task that an arm cannot reach is counted as lost and reported.

*Random poses are the second, wider set.* We draw 6,000 joint positions of the baseline, spread evenly over its reach, and keep the 2,846 tool poses in the work zone. This set also contains tools that point up or back, and many poses near the edge of the reach. Results on it are marked.

Every arm gets the _same tasks_, and its joint angles are calculated for each. Two arms are compared only on tasks that both reach, and in directions in which both can move.

*One number per arm.* We report the value that holds in 90 % of the tasks: the 10th percentile $Q_10$ if more is better, the 90th percentile $Q_90$ if less is better. The median is given as the _typical_ value.

*Sampling error.* Numbers in square brackets, such as [21, 24], show how much a change moves when the tasks are drawn again 2,000 times, the same for both arms (95 % range). This is only a numerical error. It shrinks with more tasks and says _nothing_ about wrong motor data or a wrong model. Verdicts are therefore not based on it, but on random draws of the parameters (@eq:robust) and on hardware.

== Load

$P$ (kg, more is better) is the largest mass in the hand that every motor can still move up and down with $a = 2$ m/s²:

$ P(q) = max m_L : thin abs(G^(-top) [(M + G^top J_m G) dot.double(q) + tau_g + m_L J^top (a + g) - tau_s])_i <= lambda tau_("peak", i) - tau_("loss", i) $ <eq:load>

for all motors $i$. $J$ is the Jacobian, the matrix that maps joint speed to tool speed. $g$ is the vector of size 9.81 m/s² that points _up_, because the arm must push the load up; $a$ points up or down, the worse counts. $lambda$ is the torque limit of the driver, 1 or 0.85. $tau_"loss"$ is the loss of added parts. The value of an arm is $Q_10$ over the outer zone. $P$ is a short-time value. It is closer to the maker's _maximum_ of 5 kg than to the rated 2.5 kg.

== Stopping distance <sec:stopmetric>

At the stop signal the controller holds the joint position $q_s$ of that moment. The motor torque is limited:

$ (M + G^top J_m G + m_L J^top J) dot.double(q) + tau_g + m_L J^top g = G^top "sat"(u_c), $ <eq:stopode>
$ u_c = G^(-top) [K_p (q_s - q) - K_d dot(q) + tau_g + hat(m)_L J^top g], quad dot(q)(0) = J^+ v e, $ <eq:control>
$ d(q_s) = max_(e in E) thin max_t thin norm(J (q(t) - q_s)). $ <eq:stop>

"sat" limits each motor to $lambda tau_"peak"$. $E$ are six directions, $v = 1$ m/s, $J^+$ is the pseudo-inverse of $J$, and $J^+ v e$ is the joint speed that moves the tool in direction $e$ without turning it. $M$, $J$ and $tau_g$ keep their value at $q_s$. $hat(m)_L$ is the load that the controller _assumes_; if nothing else is said, it is the true load. A direction that needs more than 10 rad/s at a motor is left out. The value of an arm is $d_90 = Q_90$ over the work zone with $m_L = 2$ kg.

This is a position hold by a normal controller. It is _not_ a safety-rated stop as in a standard. The reaction time is not in it: each 10 ms adds about 10 mm for every arm.

*Floor of the gains.* $K_p$ and $K_d$ are the same for every arm. If the torque were unlimited, the arm would still need a way to stop, which depends only on gains and inertia. We call this the _floor_ and print it beside the stop. Only the part above the floor can be improved by torque, motor place or springs.

*Why equal gains in the joints?* Better gains for each arm would give shorter stops, and Park and Asada did this @park1994. But then a change of the controller and a change of the arm are mixed. A common rule isolates the arm. We also check that the result does not hang on the chosen value: both arms are calculated with half and double stiffness.

*A reference without a controller* is the _proportional brake_: all joints slow down in the same proportion, as hard as the first motor allows. The tool then moves in a straight line, and its way is $v\/(2 a_b)$, where $a_b$ is the largest relative deceleration (1/s) for which $|G^(-top)(tau_g + m_L J^top g - a_b (M + G^top J_m G + m_L J^top J) dot(q)(0))|_i <= lambda tau_("peak", i)$.

== Touch <sec:touchmetric>

A push from outside moves motor $i$ when it passes the back-drive torque

$ tau_(f, i) = (f_i + N_i tau_d) / eta_i, $ <eq:backdrive>

with the friction $f_i$ at the output, the gear ratio $N_i$, the drag of the rotor $tau_d = 0.02$ N m (assumed) and the efficiency $eta_i = 0.9$ (assumed). With the estimated friction this is 0.81 N m for the RS06 and 0.50 N m for the RS00; with the friction measured by others 0.38 and 0.33 N m. // src: robotnode/src/robotnode/drive_arch.py backdrive_torque; run 20261223-131443_report-touch log.txt

*Least felt push* (N, less is better) in direction $e$, with the push converted to the motors:

$ F_s (q, e) = min_i tau_(f, i) / abs((G^(-top) J_v^top e)_i), $ <eq:push>

where $J_v$ is the part of $J$ for the position. We report the hardest of 200 directions. This metric takes the _best_ joint, so it cannot see that another joint has become blind. Two more metrics can:

$ F_(i) (q) = tau_(f, i) / norm((G^(-top) J_v^top)_i), quad quad E_F (q) = sum_i norm(c_i) tau_(f, i), quad [c_1 dots c_6] = "force part of" thin J^(-top) G^top. $ <eq:blind>

$F_i$ is the push that motor $i$ needs in its best direction. $E_F$ is the *force error*: how wrong a tool force can be when it is calculated from all six motor currents and the friction is unknown. We use $E_F$ as the limit. The medians over the tasks are reported.

== Heat, price and comparisons

- *Heat* of a motor: $(tau_"RMS" \/ tau_"RMS"^"base")^2$ while the arm holds 2 kg; RMS is the root of the mean square over the poses.
- *Price* $C$ (US dollars): the sum of the lowest shop prices of the motors on 22 December 2026. Belts, bearings and bars are not in it yet.
- *Order of designs*: Spearman's rank correlation. It is 1 if two rules put all designs in the same order, and near 0 if the orders have nothing in common.

*What the metrics do not see:* joint end stops, self-collision, the speed limit of the motors under load, warming, bending, play, and the delay of the control loop.
