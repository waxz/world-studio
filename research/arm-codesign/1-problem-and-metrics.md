# 1 Problem and metrics

## 1.1 The design problem

A design $x$ is a list of choices: motor types, lengths, and later motor places, link sections, springs and joints. The controller $u$ is fixed today: one normal position controller for all arms.

$$\min_x \; \big[-P(x),\; d(x),\; C(x)\big]$$

| Symbol | Meaning |
|---|---|
| $P$ | load the arm can move in its work zone (kg), more is better |
| $d$ | distance the tool still moves after a stop signal (m) |
| $C$ | price of the motors |

**Limits.** The job: move 2 kg between 0.3 and 0.65 m from the base, press with 20 N, reach 0.75 m. The body: not heavier, not bending more and not less sensitive than the reBot RS. Room: two motors must not touch.

There is no single best arm, because the goals fight each other. The answer is a group of arms that no other arm beats in all goals (the Pareto front).

## 1.2 The metrics

**Payload.** The largest load $m_L$ that every joint can still move:

$$P(q)=\max m_L \quad\text{with}\quad \big|M(q)\ddot q+\tau_g(q)+J(q)^T m_L(a+g)\big|\le \tau_{peak}$$

$M$: inertia of the arm with the rotors; $\tau_g$: torque for its own weight; $J$: Jacobian (joint speed to tool speed); $a$ = 2 m/s². With the continuous torque $\tau_{rated}$ and $a=0$ this is the load for hours.

**Active stop.** The controller holds the position $q_s$ where the stop signal came:

$$\tau = K_p(q_s-q)-K_d\dot q+\tau_g+m_L J^T g,\quad |\tau|\le\tau_{peak},\qquad d(q,m_L,v)=\max_{e}\max_t\big\|J(q)\,(q(t)-q_s)\big\|$$

$e$: the worst of six directions; $v$: speed of the tool. The stop depends on place, load **and** speed, so one number for one pose is not enough:

![Stop distance over the work space for an empty hand, 1 kg and 2 kg](media/stop_map.png)

*reBot RS from the side, stop from 1 m/s. Dark: a long stop.*

**Back-drivability.** The smallest push that is larger than the friction of one joint, so that the motor can feel it:

$$F_s=\min_i \frac{\tau_{f,i}}{|(J^Te)_i|}$$

**Passive stop.** The first force peak against a hand that cannot move away: $F_h\approx v\sqrt{k\,m_e}$, with $k$ the stiffness of the hand and $m_e$ the mass felt at the tool (model of ISO/TS 15066).

**One number per arm.** We test thousands of poses and take the value that is true in 90 % of the work zone.

## 1.3 Are the numbers right?

| Check | Result |
|---|---|
| Load and press force against MuJoCo, 4 arms | exact: the weakest joint is at 1.0000 of its limit |
| Inertia and weight in Isaac Sim against the equations | within 0.1 % |
| Stop: Isaac Sim against MuJoCo, about 1,000 stops | median 0 to 0.1 %, worst 4 % |
| Stop: equation against Isaac Sim | median −0.2 to −0.9 %, worst about 10 % |
| Load against published robots | right (within 25 %) in 3 of 8 cases |

The first four rows say that the *calculation* is right. The last row says that the *inputs* (friction, usable peak torque, how a maker defines payload) are the weak point.

**Sampling noise.** One set of 3,000 poses moves the stop value by about 2 mm (2 %). Small differences need many poses, and the same poses for every arm.

## 1.4 What the metrics do not see yet

- Joint end stops: near one, the arm hits the stop instead of braking.
- Collisions of the arm with itself, the speed limit of the motors, heat over time.
- Bending of links, belts and bearings during the stop.
- For seven joints: the free movement of the elbow (part 4.3).
