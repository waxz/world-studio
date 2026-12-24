# Automatic design of a QDD robot arm: first step to co-design

Deck: `group_meeting_10min_v15.pptx`: 17 slides for the talk, a list, and 25 backup slides. (Older decks have moved motors and thinner walls in the search.)

## 1. Automatic Design of a QDD Robot Arm: First Step to Co-Design

- The 2nd group meeting
- 12/22/2026
- ZHANG WEI

*Notes:* Good morning, everyone. The topic is the automatic design of a robot arm. Our goal is co-design: the computer chooses the body and the controller together. Today I show the first step: the computer chooses only the body. I use QDD motors. QDD means a strong motor with a small gear.

## 2. Can a simulator help us choose a robot?

- We compare many robot arms in the computer, before we build one.
- Before: control
- The robot is fixed. We tune the controller.
- Now: design
- The robot can change: motor type, link length.

*Notes:* Until now, I used the simulator only for control. The robot was fixed, and I tuned the controller. Now I ask a new question: can the computer also help us choose the robot itself? Which motors should we use? How long should each link be? The search uses fast equations. The simulator checks them.

## 3. Our baseline: the reBot arm

- An open arm from Seeed Studio with two versions: a similar shape, but different motors.

| Maker's data | reBot RS (our arm) | reBot DM |
|---|---|---|
| Motors 1 to 3 | RS06, 36 N m, 9:1 | J4340P, 27 N m, 40:1 |
| Motors 4 to 6 | RS00, 14 N m, 10:1 | J4310, 7 N m, 10:1 |
| Payload | 2.5 kg | 1.5 kg |
| Longest reach | 754 mm | 767 mm |
| Weight with gripper | 6.7 kg | 4.5 kg |
| Repeatability | below ± 0.1 mm | below ± 0.2 mm |
| Voltage | 48 V | 24 V |
| Upper arm, forearm | 236, 239 mm | 264, 248 mm |

- Why this arm? 1  Open source: 3D model, parts list, weights 2  QDD motors: small gear, they can feel a force 3  Two versions: a second real arm to compare 4  Normal parts: we can build a new version
- Be careful with the payload The maker gives no distance for 2.5 kg and recommends only 70 % of the reach. So we measure all arms with our own rules.
- github.com/Seeed-Projects/reBot-DevArm (Dec 2026). Torque: motor makers, short time. Lengths: 3D model, joint to joint. Pictures: same scale. Other open arms: slide 19.

*Notes:* This is our baseline, the reBot arm from Seeed Studio. The reBot RS is our current arm. The maker says that it carries 2.5 kilograms and reaches 75 centimetres. We chose this arm because it is open source, so we can change its model in the computer. And its QDD motors can feel a force. Other open arms, like PAROL6, have stepper motors, which do not show us a force.

## 4. Three metrics that matter in real use

- An arm works on a table next to a person. What must it be able to do?
- Payload and reach
- How heavy, and how far? Example: Take a full bottle from the back of a shelf Connected: over 4 kg near the base, only 2 to 3 kg far out Too weak or too short: it cannot do the job
- 2–3 kg
- 3–4 kg
- over 4 kg
- Map: the reBot RS, side view
- Back-drivability
- Can the motor feel it?
- Example: Teach by hand, notice a touch High friction: the motor does not feel a person
- Stop
- Two kinds of stop
- Active: error or emergency. How far does it move? Passive: it hits something. How much force?
- For the work
- For people
- Back-drivability: an outside force passes the gear and changes the motor current. Pictures and map: our simulation. Map: typical value (median) at each place.

*Notes:* What is a good arm? I use three metrics. The first is payload and reach. The map shows the reBot from the side. Near the base, it moves more than four kilograms, but far out only two or three. The second is back-drivability. Can the motor feel an outside force? Then it works as a force sensor. The third is the stop. In an emergency, how far does the arm still move? And if it hits something, how large is the force?

## 5. The three metrics as equations

- Payload depends on the position. The stop depends on position, load and speed.
- Payload
- $P(q)=\max\;m_{L}\quad\mathrm{with}\quad\left|\,M(q)\,\ddot{q}+\tau_{g}(q)+J(q)^{T}m_{L}(a+g)\,\right|\leq\tau_{\mathrm{peak}}$
- Largest load mL that no joint is too weak for. Torque for: acceleration + arm weight + load.
- Back-drivability
- $F_{s}=\min_{i}\;\dfrac{\tau_{f,i}}{\left|(J^{T}e)_{i}\right|}$
- Smallest push that is larger than the friction τf,i of one joint. (JTe)i: lever arm of the push
- Active stop
- $d(q,m_{L},v)=\max_{e}\;\max_{t}\;\left\Vert\,J(q)\,\left(q(t)-q_{s}\right)\,\right\Vert$
- $\tau=K_{p}\,(q_{s}-q)-K_{d}\,\dot{q}+\tau_{g}(q)+m_{L}J^{T}g,\quad |\tau|\leq\tau_{\mathrm{peak}}$
- Largest distance of the tool from the stop position qs, over the time t. v: speed, e: worst direction. Controller: hold qs, speed 0, carry the weight of the arm τg and of the load mL
- Passive stop
- $F_{h}\approx v\,\sqrt{k\,m_{e}}$
- First peak of the hit: speed v, stiffness k of the hand, felt mass me of the arm
- In the space
- $P(q)\geq P_{90}\quad\mathrm{and}\quad d(q,m_{L},v)\leq d_{90}\quad\mathrm{for\;90\,\%\;of\;all}\;\;q\in Z$
- Z: work zone, 0.3 to 0.65 m
- Payload: Wang and Ravani 1988. Stop: standard position control with gravity compensation. Hit: mass on a spring, basic mechanics. All symbols: slide 42.

*Notes:* These are the metrics as equations. Payload: the largest load that every motor can still move. Back-drivability: the smallest push that is larger than the friction of one joint. Active stop: the controller holds the stop position, and we measure how far the tool still moves. Passive stop: the force of the first hit. One position of the arm is not enough. So we test many, and take the value that is true in 90 percent of them.

## 6. Active stop depends on place and load

- Colour: how far the tool moves after the stop signal, at 1 m/s. reBot RS, normal controller.
- under 30 mm
- 30–50 mm
- 50–100 mm
- over 100 mm
- 16 → 182 mm 0.2 m, empty → 0.7 m, 2 kg

| Load | Typical | 90 % |
|---|---|---|
| empty | 28 mm | 42 mm |
| 1 kg | 42 mm | 62 mm |
| 2 kg | 55 mm | 97 mm |

- Equation: how the arm moves with a load
- $\left(M+m_{L}J^{T}J\right)\ddot{q}+\tau_{g}+m_{L}J^{T}g=\tau$
- mLJTJ: the load makes the arm heavier.  mLJTg: more torque for the weight. τ: motor torque from the controller (slide 5), not more than τpeak.
- What does it mean? Far out with a load, the arm must move slower to stop in the same distance.
- 3,000 positions, worst of 6 directions; table: 0.3 to 0.65 m. The controller knows the load. Inertia, weight: fixed at the stop position. MuJoCo, 150 samples: mostly −1 to +3 %.

*Notes:* The maps show the reBot from the side. Dark means a long stop. Near the base with an empty hand, the tool needs 16 millimetres. Far out with two kilograms, it needs 182. This is eleven times more.

## 7. Active stop also depends on speed

- Turn the question around: how fast may the arm move, if it must stop within 50 mm?
- m/s:
- over 1
- 0.75–1
- 0.5–0.75
- under 0.5
- 1.3 → 0.5 m/s with 2 kg: near → far (0.7 m)

| Load | Typical | 90 % |
|---|---|---|
| empty | 1.5 m/s | 1.1 m/s |
| 1 kg | 1.1 m/s | 0.9 m/s |
| 2 kg | 0.9 m/s | 0.7 m/s |

- Equation: the highest speed with a short enough stop
- $v_{\mathrm{max}}(q,m_{L})=\max\;v\quad\mathrm{with}\quad d(q,m_{L},v)\leq d_{\mathrm{max}}$
- dmax: how far the tool may move after the stop signal, here 50 mm (example). v: speed of the tool when the stop signal comes.
- Double speed means slow: 2 × the distance fast (0.75 → 1.5 m/s): 2.6 to 3.7 ×, the motors are at their torque limit
- reBot RS, normal controller, worst of 6 directions, 0.1 to 1.5 m/s. Table: 0.3 to 0.65 m. RS06: full torque up to 280 rpm (maker). MuJoCo, 240 samples: typically 1 to 3 % different.

*Notes:* The stop also depends on the speed. So I turn the question around. The arm must stop within 50 millimetres, for example. How fast may it move? The map shows this as a speed limit. Dark means: the arm must move slowly. With two kilograms, it is 1.3 metres per second near the base, but only half a metre per second far out.

## 8. Related work: what is already studied?

- Most parts are studied. We did not find an automatic search that puts them together.

| Work | Robot | Search | Payload, reach | Back-drivability | Active stop | Passive stop | Real test |
|---|---|---|---|---|---|---|---|
| Berkeley Blue 2019 | QDD arm | no | fixed | measured | – | – | built |
| AthenaZero 2026 | QDD arm | no | fixed | felt mass | – | measured | built |
| Bhatia et al. 2022 | QDD motor, hand | no | – | – | – | measured | yes |
| Zhou, Bai 2015 | light arm | yes | fixed | – | – | – | built |
| Mohammad et al. 2024 | parallel robot | yes | fixed | goal | – | goal | no |
| Gingras et al. 2025 | cobot arm | yes | fixed | – | – | goal | hit test |
| Nouhi et al. 2026 | flexible cobot link | yes | fixed | – | – | limit | yes |
| Bahari et al. 2026 | heavy-duty arm | yes | fixed | – | – | – | no |
| This work | QDD arm | yes | load: goal | limit | goal | after search | not yet |

- Red = what our search uses. Goal: make it better.  Limit: it must not get worse than the reBot RS.  Fixed: given.  –: not found.
- Already studied Felt mass, force of a hit, and how the controller changes it.
- Our difference Stop distance as a goal, together with payload, reach and back-drivability.
- Our weak point Many of them measured real robots. We did not yet.
- Felt mass: how heavy it feels. arXiv 1904.03815, 2609.19194, 2212.03469, 2408.15831; 2610.36996; doi 10.1115/1.4028292, 10.3389/frobt.2025.1581651; IEEE 11346934.

*Notes:* Many parts are already studied. Berkeley Blue and AthenaZero are real QDD arms, but people designed them by hand. Other groups use an automatic search, but with a fixed load. I did not find a search that uses the stop distance together with payload and back-drivability. Our weak point is that we have no real arm yet.

## 9. How do other papers design a robot?

- They all define a problem first: what can change, the goal, the limits. Then an optimizer searches.

| Paper and robot | What can change? | Goal | Limits | Optimizer |
|---|---|---|---|---|
| Zhou et al. 2011, light arm | motors and gearboxes from a list | lightest motors and gears | torque and speed of each motor | Complex method: replace the worst of 140 designs |
| Dinev et al. 2021, legged robot | link lengths, body shape, motor mass, gear | least energy for a jump or walk | parts must not collide; motor limits | gradient: follow the slope |
| Fadini et al. 2022, arm and leg | link size, motor mass, gear | best average with disturbances | must follow the path in simulation | evolution (CMA-ES) |
| Mohammad et al. 2024, parallel robot | 11 to 17 geometry values | safe contact, small motors | space, joint range, no collision | particle swarm: designs follow the best ones |
| Bahari et al. 2026, heavy arm | link lengths, joint type, 68 motors | weight, cost, energy | 12 tool positions, stress, motor limits | evolution (NSGA-II), two levels |
| Wang et al. 2026, soft robots | shape, built from small blocks | score of the task | shape must be possible | AI agent proposes, simulator tests |
| This work, QDD arm | 6 motors (17 types), 4 link lengths | load, stop, price | job, weight, bending, sensitivity, room | evolution (NSGA-II), 96 arms in 80 rounds |

- Gradient Fast, but needs smooth numbers. A motor list has no slope.
- Evolution, swarm, Complex A group of designs. Needs only the score of each one.
- AI agent Learns from earlier designs. Needs many trials, too.
- Mechatronics 2011; arXiv 2103.04660; RA-L 2022 (abstract, poster); arXiv 2408.15831, 2610.36996, 2605.25832. General form: minimize the goals F(x), with all limits G(x) ≤ 0.

*Notes:* How do they search automatically? Every paper first defines a problem: what can change, what is the goal, and what is not allowed. Then an optimizer searches. Gradient methods follow the slope, but a list of motors has no slope. Evolution uses a group of designs, and needs only the score of each one. The newest papers use an AI agent. We use evolution, the last row.

## 10. Design as an optimization problem

- First the arm must do the job. Then we make it better.
- We can change
- Six motors: 17 types each Four link lengths: arm links: 0.7 to 1.4 × reBot wrist links: 0.6 (0.8) to 1.4 ×
- We want
- More load at 0.6 m Shorter stop with 2 kg Lower price
- Constraints
- Job: move a 2 kg workpiece, 0.3 to 0.65 m Job: apply a force of 20 N Job: reach at least 0.75 m Arm: not heavier, not bending more, not less back-drivable than the reBot RS Room: the motors must not touch
- Future plan Motor positions: need a belt or a linkage Wall thickness: needs a strength analysis (FEA) Controller: search it together with the body
- No single best arm More load, a shorter stop and a lower price fight each other. So we get a group of good arms, called the Pareto front.
- 2 kg and 20 N are example values. Prices: lowest shop price found on 22 Dec 2026, one piece; shops differ a lot. Stop: from 1 m/s, normal controller, 90 % of the positions.

*Notes:* This is our problem. The computer can change six motors and four link lengths. Each length has a limit.  The goals are more load, a shorter stop, and a lower price. On the right are the constraints. Three things are a future plan: the motor positions need a belt or a linkage, the wall thickness needs a strength analysis, and the controller should be searched together with the body.

## 11. How evolution finds a better arm

- The child gets a mix of the lengths and the motors of one parent. Then we calculate it.
- Parent 1
- Upper arm 212 mm Wrist motors RS00
- Parent 2
- Upper arm 236 mm Wrist motors AKE60-8
- Child
- Upper arm 215 mm Wrist motors AKE60-8
- +
- mix
- Length:  z = λ p1 + (1 − λ) p2 + ε  =  0.7 · 212 + 0.3 · 236 − 4  =  215 mm      (λ = 0.7 and ε = −4 mm are random) Motors:  taken from one parent, here parent 2.  You cannot mix two motor types.

|  | reBot RS | Parent 1 | Parent 2 | Child |
|---|---|---|---|---|
| Load at 0.6 m | 2.45 kg | 2.56 kg | 2.57 kg | 2.67 kg |
| Stop with 2 kg | 98.6 mm | 96.9 mm | 96.4 mm | 95.4 mm |
| Price of six motors | $1,092 | $1,092 | $1,374 | $1,374 |
| Is it beaten? | yes, by parent 1 | no: it is cheaper | yes, by the child | no: best load, stop |

- We chose the parents, λ and ε. No limit is broken. Beaten: another arm is not worse in load, stop and price, and better in one. Beaten arms leave the group of 96 first.

*Notes:* This is one step of the evolution. Parent one has a shorter upper arm. Parent two has lighter wrist motors. The child gets a mix of the two lengths, and the motors of parent two. It carries more and stops earlier than both parents, so we keep it. The program repeats this for 80 rounds, with 96 arms in each round.

## 12. Result: three choices

- With a small budget, the gain is small. With more money, it is large. The job decides.

|  | reBot RS | 1  Same price | 2  Strong | 3  Cheap |
|---|---|---|---|---|
| Price of six motors | $1,092 | $1,092 | $1,633 | $914 |
| Load at 0.6 m | 2.45 kg | 2.58 kg | 3.25 kg | 2.67 kg |
| Stop with 2 kg | 99 mm | 93 mm | 74 mm | 98 mm |
| Stop, empty hand | 43 mm | 39 mm | 36 mm | 50 mm |
| Highest speed with 2 kg | 0.68 m/s | 0.71 m/s | 0.77 m/s | 0.70 m/s |
| Force it can press with | 41 N | 42 N | 36 N | 23 N |
| Feels a push: easy to hard | 1.5 to 6.4 N | 1.6 to 6.1 N | 1.8 to 6.1 N | 1.3 to 5.8 N |
| Longest reach | 0.79 m | 0.76 m | 0.75 m | 0.76 m |

- 1  Small gain, same price +5 % load, −6 % stop. So the reBot is already a good arm.
- 2  Large gain, costs more +33 % load, −25 % stop, for $541 more.
- 3  Cheaper, but weaker $178 less. It stops later when empty and presses with less force.
- Calculated. Stop: from 1 m/s, normal controller, 90 % of 96,000 positions, ± 1 mm (typical position, 2 kg: reBot 56, arm 2 53 mm). Highest speed: stops within 50 mm.

*Notes:* This is the result. There is no single best arm, so I show three choices. The first one has the same price. It carries 5 percent more, and stops 6 percent earlier. This is a small gain. So the reBot is already a good arm. The second one is strong. It carries 33 percent more, and stops 25 percent earlier, but it costs 541 dollars more. The third one is cheap. It does the same job, but with an empty hand it stops later. All of this is calculated.

## 13. What did the computer change?

- Pale blue: the reBot RS. In front: arm 2, the strong one. Orange: a new motor type.
- Wrist link 1 is shorter: less lever arm for joint 4. Stronger at the shoulder, smaller motors at the hand.

|  | reBot RS | 1 Same price | 2 Strong | 3 Cheap |
|---|---|---|---|---|
| Base motor | RS06 | RS06 | AK80-9 | RS00 |
| Shoulder motor | RS06 | RS06 | J8009P | RS06 |
| Elbow motor | RS06 | RS06 | RS06 | J4340P |
| Wrist motor 4 | RS00 | RS00 | RS00 | RS00 |
| Wrist motor 5 | RS00 | RS00 | AKE60-8 | RS00 |
| Wrist motor 6 | RS00 | J4310 | AK45-10 | J4310 |
| Upper arm | 236 mm | 213 mm | 218 mm | 243 mm |
| Forearm | 239 mm | 247 mm | 231 mm | 214 mm |
| Wrist link 1 | 104 mm | 80 mm | 82 mm | 78 mm |
| Wrist link 2 | 60 mm | 77 mm | 76 mm | 79 mm |

- Same scale, same pose. New motors are drawn with the old shape. Lengths from joint to joint. Motor positions and walls: as on the reBot RS.

*Notes:* What did the computer change to get this? The pale blue shadow is the reBot. In front is arm two, the strong one. Orange means a new motor type. There are two clear rules. The first wrist link is shorter in all three new arms. The next slide explains why. And the last motor is lighter, because it sits far out. The strong arm also gets a stronger shoulder motor.

## 14. Why is a longer wrist worse?

- Joint 4 has a small motor (14 N m). A longer wrist link 1 gives it a longer lever arm.
- Lever arm of joint 4
- $r_{4}=L_{4}+L_{5}+L_{\mathrm{hand}}$
- Load that joint 4 can hold
- $m_{L}=\dfrac{\tau_{\mathrm{peak}}-\tau_{g4}}{r_{4}\,(g+a)}$
- Slow-down and distance to stop
- $a_{b}=r_{4}\,\dfrac{\tau_{\mathrm{peak}}-\tau_{g4}-m_{L}\,g\,r_{4}}{I_{4}+m_{L}\,r_{4}^{2}},\quad d=\dfrac{v^{2}}{2\,a_{b}}$
- longer wrist = larger r4
- r4 is below the line: less load. τg4: torque for the wrist itself, also larger.

| Joint 4 alone | 0.8 × | reBot | 1.4 × |
|---|---|---|---|
| Lever arm r₄ | 265 mm | 290 mm | 339 mm |
| Load it can hold | 4.0 kg | 3.5 kg | 2.9 kg |
| Stop with 2 kg | 43 mm | 54 mm | 87 mm |


| The whole arm | Load | Stop |
|---|---|---|
| Link 1 shorter, 0.8 × | +4 % | −4 % |
| Link 1 longer, 1.2 × | −5 % | +5 % |
| Link 2 longer, 1.2 × | 0 % | −1 % |
| Both longer, 1.4 × | −12 % | +11 % |

- L4, L5: wrist links.  mL: load.  g = 9.81, a = 2 m/s².  I4: inertia of the wrist about joint 4.  ab: slow-down of the tool.  v = 1 m/s.
- So link 1 should be short, but not shorter than the motors allow. Link 2 has almost no effect: it stands across the arm.
- One good effect of a long wrist: heavy parts stay near the base, so the shoulder has less work. But this is the smaller effect.
- Table 1: joint 4 alone, arm stretched out; only the parts along the arm count: 87 + 37 + 166 = 290 mm. Its load: 3 to 5 % above the full model. Table 2: 2,400 equal tasks.

*Notes:* Why is a long wrist bad? Look at joint four. Its motor is small, only 14 newton metres. It holds everything in front of it. The distance to the load is the lever arm, r four. If the wrist is longer, the lever arm is longer. So the motor can hold less, and it brakes later. With a wrist that is 1.4 times longer, the whole arm carries 12 percent less. But the wrist cannot be as short as we want, because two motors must not touch.

## 15. Can we trust the numbers?

- Simple simulation: is the calculation right? Detailed simulation: are the assumptions right?

| reBot RS, typical value | Equation | Simple | Detailed | Difference | Agree? |
|---|---|---|---|---|---|
| Load, hold for hours | 1.1 kg | 1.1 kg | 1.3 kg | +19 % | partly: friction helps |
| Load, hold for seconds | 5.8 kg | 5.8 kg | 6.0 kg | +4 % | yes |
| Load, move with 2 m/s² | 5.3 kg | 5.4 kg | 5.4 kg | +3 % | yes |
| Force it can press with | 54 N | 54 N | 57 N | +4 % | yes |
| Smallest force it feels | 2.5 N | 2.5 N | 3.2 N | +30 % | partly: needs a clear signal |
| Force of a hit, first peak | 47 N | 47 N | 51 N | +10 % | partly: motors push |
| Stop, normal controller | 38 mm | 39 mm | 38 mm | +1 % | yes |

- The calculation is right Equations and simple simulation differ by less than 2 %.
- The stop agrees, too With the normal controller, calculation and detailed simulation give the same stop.
- Torque limit of the driver Many drivers allow only 85 % of the peak torque. Then the load is about one third lower.
- MuJoCo, only 40 positions, so other values than on other slides. Detailed: friction, delays, backlash (assumed). Stop: arm stretched out, one joint moves, empty.

*Notes:* Can we trust these numbers? I checked the reBot in the simulator MuJoCo. In a simple simulation, the difference is less than two percent. Then I added friction, delay and a real type of controller. The loads change by three to four percent, and the stop by one percent. The weak points are the smallest force, and the load for hours.

## 16. Do we still need system identification?

- Yes. The strong arm stays better than the reBot, but the numbers are not exact.

| Motor value | Error we assumed | What changes (reBot RS) | How we measure it |
|---|---|---|---|
| Peak torque | ± 10 % | load: 2.1 to 3.1 kg | lever and force gauge |
| Friction | 0.3 to 1.5 × | force it feels: 3 to 8 N | turn slowly, read the current |
| Inertia | 0.5 to 2 × | stop with 2 kg: 98 to 101 mm | speed up and slow down |
| Delay | not in the datasheet | stop, stable control | send a step, measure the time |

- Enough to compare two arms 300 tests, random errors in torque, mass, inertia, friction: The strong arm carries more in 96 % of the tests. It stops earlier in 99 % of the tests. Typical gain: +28 % load, −25 % stop.
- Not enough to control the arm 1  Choose the motors with the datasheet. 2  Buy a few motors and measure them. 3  Correct the simulator, search again. 4  Tune the controller with the measured values.
- Fewer positions than on the other slides. Stop: 1 m/s, 90 % of positions. Force: hard direction. RS00 inertia: up to 20 ×, measured by another team (bello-stack).

*Notes:* Do we still need system identification? That means: we measure the real motor. Yes, we do. I changed the motor values randomly, 300 times. The strong arm still carried more in 96 percent of the tests, and stopped earlier in 99 percent. But the exact numbers change a lot. Ten percent less torque means half a kilogram less load. And the friction decides what the arm can feel.

## 17. Limits and next step

- The computer found better arms in calculation. Now we need real measurements and more freedom.
- Limits now Motor torque, friction and delay are not measured. Real drivers may allow less torque. No new arm is built. No part is designed yet. We compared our numbers with published robots. Payload was right in 3 of 8 cases, stopping time in 5 of 15 (11 with a better model and measured friction).
- Measure our QDD motor peak torque, friction, delay, inertia
- Move motors, change walls belt or linkage; strength analysis (FEA)
- Search body and controller together this is real co-design
- Build and test the real arm load, smallest force it feels, distance to stop
- Right means: less than 25 % different from the published value. UR5e stops: with friction measured by Clochiatti et al. 2024.

*Notes:* To finish: no new arm is built yet. When I compared my method with published robots, the payload was right in only three of eight cases. So first, we measure our own motor. Then we give the computer more freedom: motor positions, walls, and the controller. Then we build and test the arm. My message is: the computer can find better arms, and it shows us what each improvement costs. Thank you. I am happy to take questions.

## 18. Backup slides

- For questions. The slide number is on the left.

|  | The robot and the metrics |
|---|---|
| 19 | Other open-source arms |
| 20 | What is a QDD arm? |
| 21 | Benchmark 1: torque and payload |
| 22 | Benchmark 1: static hold and dynamic move |
| 23 | Benchmark 1: payload over the workspace |
| 24 | Benchmark 1: payload and reach together |
| 25 | Benchmark 2: back-drivability |
| 26 | Benchmark 3: passive stop |
|  | The problem |
| 27 | The problem in mathematics |
| 28 | From the reBot to a new design |
| 29 | Which lengths can change, and how far? |
| 30 | Which motors can we choose? |
| 31 | How we use the makers' data |


|  | The search |
|---|---|
| 32 | How can a computer find a better arm? |
| 33 | How the search works |
| 34 | The four rules of the algorithm |
| 35 | Example 1: change the length of one link |
| 36 | Example 2: change the type of a motor |
| 37 | The search, round by round |
|  | The future: co-design |
| 38 | Future plan: two more changes |
| 39 | Co-design with a simulator in the loop |
| 40 | What depends on the controller? |
| 41 | Automatic research: who has the next idea? |
|  | Tables |
| 42 | all symbols |
| 43 | all 17 motors |


*Notes:* These slides are only for questions.

## 19. Other open-source arms

- We need a motor that can feel a force. This leaves the reBot arms and OpenArm.
- reBot RS
- reBot DM
- OpenArm 2.0
- PAROL6
- AR4
- SO-101

| Arm | Joints | Motors and gear | Payload (maker) | Reach | Weight | Repeatability | Feels a push? |
|---|---|---|---|---|---|---|---|
| reBot RS | 6 | QDD, 9 and 10:1 | 2.5 kg | 754 mm | 6.7 kg | 0.1 mm | yes |
| reBot DM | 6 | brushless, 10 and 40:1 | 1.5 kg | 767 mm | 4.5 kg | 0.2 mm | yes |
| OpenArm 2.0 | 7 | brushless, 9 to 40:1 | 4.1 kg (1 minute) | 606 mm* | 5.5 kg* | – | yes |
| PAROL6 | 6 | stepper, 4 to 20:1 | 0.5 to 1 kg | 408 mm | 5.5 kg | 0.1 mm | no (stepper) |
| AR4 | 6 | stepper | 1.9 kg* | 629 mm* | 12.3 kg* | 0.2 mm* | no (stepper) |
| SO-101 | 5 | small servo, 345:1 | – | – | – | – | hardly (gear) |

- Why the reBot RS? The right motors, a long reach, only six joints.
- Why not PAROL6? Good and small. But steppers show us no force.
- The best alternative OpenArm: the right motors, stronger, 7 joints.
- Pictures: our simulation, same scale; models: Seeed, Enactic, Source Robotics (CC BY 4.0), ar4_ros_driver, SO-ARM100. Makers' data; –: not found; *: other web pages.

*Notes:* The reBot is not the only open arm. This table compares it with four other open-source projects. The pictures show all six arms at the same scale, so you can also see the real size. OpenArm hangs on a stand, like a human arm, and the stand is not shown. All values come from the makers or from other web pages, and we did not measure them. Each maker has its own rule for the payload. The first group has brushless motors with a small gear. The reBot RS and the reBot DM you know already. OpenArm 2.0 is a human-like arm with seven joints. It uses the same family of Damiao motors as the reBot DM, but its shoulder motors are much stronger. It holds 4.1 kilograms for one minute with the arm stretched out. The second group has stepper motors. PAROL6 is a printed desktop arm from Source Robotics. It is small, light and very well documented. It carries one kilogram near the base, and half a kilogram everywhere. AR4 is larger and is made of aluminium. The last one, SO-101, is a very cheap arm with small servo motors. The parts cost only about 120 dollars. Many people use it for robot learning. Now, why did we choose the reBot? Our second metric is back-drivability: the motor must feel an outside force. A normal stepper motor without a sensor does not measure its torque. So with PAROL6 or AR4, we cannot study this metric. The servo of SO-101 has a gear of 345 to 1, so a small force does not reach the motor. OpenArm is the best alternative. It has the right motors and it is stronger. But with seven joints, there are more motors to choose, and the first search is more difficult. So I think that OpenArm is a good second test for our method. Be careful with the payload numbers: each maker uses another rule.

## 20. What is a QDD arm?

- QDD: a strong motor with a small gear. The UR5e has large gears; it is only a comparison.

|  | Our arm (QDD) | Geared (UR5e) |
|---|---|---|
| Gear ratio | 9:1 | about 100:1 |
| How heavy it feels to a hand | 0.45 kg | 11 kg |
| Smallest force it feels | 2.4 N | 22 N |

- The trade-off: a small gear lets the motor feel outside forces, but it gives less torque to lift a load.
- Calculated, typical value (median) of many arm positions and directions. UR5e: published friction of the first three joints (Clochiatti et al. 2024).

*Notes:* This is our robot, the reBot arm. The motors are red. QDD means quasi-direct drive: a strong motor with a small gear ratio, here nine to one. A normal collaborative robot, like the UR5e, has about one hundred to one. The UR5e is not a QDD arm; I show it here only for contrast. Later I compare with other QDD arms. The difference is large. If you move the tool with your hand, our arm feels like half a kilogram. The UR5e feels like eleven kilograms, because its fast motors are multiplied by the gear. And a force of about two newtons at the tool already reaches our motors. In the UR5e, it needs about 22 newtons, because the friction in the gear hides smaller forces. So QDD motors can feel the outside world, and a normal robot needs extra force sensors. But the gear gives less torque, so the payload is the problem. This is the trade-off in this talk.

## 21. Benchmark 1: torque and payload

- How much can the arm carry, and can the motors hold it for a long time?
- Orange: too much torque for a long time.
- Black ball: the heaviest load it can move.
- Equation: the heaviest load that no joint is too weak for
- $P(q)=\max\;m_{L}\quad\mathrm{with}\quad\left|\,M(q)\,\ddot{q}+\tau_{g}(q)+J(q)^{T}m_{L}(a+g)\,\right|\leq\tau_{\mathrm{peak}}$
- First part: torque to accelerate the arm (M: mass matrix).  τg: torque to hold its own weight. Last part: torque from the load mL. The Jacobian J connects the tool and the joints. q: joint angles (two dots: acceleration).  a = ±2 m/s².  g = 9.81 m/s².  τpeak: short-time torque.
- 2.5 kg The reBot RS can move this in 90 % of its positions.
- Load at the torque limit: Wang and Ravani 1988, J. Dyn. Syst. Meas. Control 110(1). Simulation with vendor data. Animation: 300 positions (2.7 kg); result: 20,000.

*Notes:* The first benchmark is payload and reach. I start with the torque and the payload. On the left, the arm stretches out. The bars show how much torque each joint needs only to carry its own weight. Orange means it is above the rated torque. The motor can do this only for a short time, because it gets hot. On the right, the black ball is the load that the motors can move. When the arm is far out, the load becomes small. For the reBot RS, the payload is about two and a half kilograms. This is the load that it can move in 90 percent of the positions. The equation at the bottom has three parts. The first part is the torque to accelerate the arm. The second part is the torque to hold the weight of the arm. The third part comes from the load: J transpose changes the force at the tool into torque at the joints. The sum must stay below the peak torque in every joint. We look for the largest load, m L, where this is still true.

## 22. Benchmark 1: static hold and dynamic move

- Holding for hours, holding for seconds, and moving are three different numbers.

| reBot RS, 0.3 to 0.65 m | Typical load | In 90 % of positions |
|---|---|---|
| Static hold, for hours | 0.5 kg | 0 kg |
| Static hold, for seconds | 5.6 kg | 4.1 kg |
| Dynamic move, 2 m/s² | 4.4 kg | 2.9 kg |

- Why 0 kg for hours? Heat. The shoulder motor can give 11 N m all day, but the stretched arm needs 15 N m only for its own weight.
- Checked in MuJoCo: static hold 0.02 % different from the equation, dynamic move 2 %.
- Same equation as on the last slide; static: no acceleration. Hours: long-time torque, seconds: short-time torque. MuJoCo: 60 positions; 23 dynamic paths not possible, left out.

*Notes:* Payload and reach have two cases. The first case is static. The arm holds a load and does not move. For some seconds, the motors can give their short-time torque. For hours, they can only give the long-time torque, because they get hot. The second case is dynamic. The arm moves the load. Now the motors must also accelerate the arm and the load, so less torque is left. Look at the chart. The top line is static, for seconds. The middle line is dynamic. The load is about 22 percent smaller. The bottom line is static for hours. This is a big difference. Near the base, the arm can hold about one kilogram for hours. Farther than about 55 centimetres, it typically cannot hold any load for hours. It cannot even hold its own weight there. The reason is heat, not the controller. When the arm is stretched out, the shoulder needs 15 newton metres only for the weight of the arm. But the motor can give only 11 all day. So for a job that holds a workpiece for a long time, the motors are too weak, or they need cooling, or a spring that carries the weight. We measured these cases also in MuJoCo, step by step. We put a load on the tool, and look for the heaviest load that the arm can hold for two seconds, or lift by six centimetres. The static case agrees with the equation. In the dynamic case, the difference is two percent. For 23 of 60 positions, the straight path was not possible for the joints, with or without a load, so we left them out.

## 23. Benchmark 1: payload over the workspace

- Colour: the load that the arm can carry at this place. Same motors, only the links change.
- Short links, 0.7 ×
- 40 % less space to work in
- reBot RS
- 0.79 m reach
- Long links, 1.4 ×
- 77 % more space, but weak far out
- 1–2 kg
- 2–3 kg
- 3–4 kg
- over 4 kg
- Short is strong, long reaches far, but with less load. The job decides which arm is better.
- Simulation: 12,000 positions for each arm, peak torque. Colour: typical value (median) at each place. The next slide is stricter: 90 % of positions.

*Notes:* Now we add the reach. You know this map already. These maps show the space from the side: left is near the base, right is far. The colour shows the load that the arm can carry there. Dark red is more than four kilograms. In the middle is our current arm. If I make the links shorter, the arm is strong everywhere, but the space is 40 percent smaller. If I make the links longer, the space is 77 percent larger with an empty hand, but at the far end it can carry only one or two kilograms. So we cannot simply make the links short. The task tells us how far we must reach.

## 24. Benchmark 1: payload and reach together

- The farther the arm reaches, the less it can carry: torque = weight × distance.
- reBot RS 4 kg near the base, 2 kg far out

| Links | Reach with 2 kg |
|---|---|
| Short, 0.7 × | 0.65 m |
| reBot RS | 0.72 m |
| Long, 1.4 × | 0.57 m |

- With a load, longer links can reach less. So we should ask: how far can it reach with the load of the job?
- Simulation, 4,000 positions for each arm. The curve shows the load that the arm can move in 90 % of the positions at this distance.

*Notes:* Payload and reach are not two separate numbers. They are one curve. The reason is simple: the load pulls down, and the joint feels the weight times the distance. If the distance is larger, the same motor can carry less. And a stretched arm must also carry more of its own weight. Look at the dark line, our current arm. Near the base, at 33 centimetres, it can move 4 kilograms. At the end, it is only 2 kilograms. The number in our benchmark, 2.5 kilograms, is only one point of this curve. The red line is the arm with longer links. With an empty hand, it reaches much farther. But with two kilograms, it reaches only 57 centimetres, and our current arm reaches 72. So with a load, the longer arm has a shorter reach. This is why reach without a load is not a good goal. A better goal is the reach with the load of the task. Our search does not use this yet. It uses the payload over all positions, and the empty reach.

## 25. Benchmark 2: back-drivability

- Can the motor feel an outside force through the gear? Then the motor works as a force sensor.
- 1.5 to 6 N smallest force, easy to hard direction

| Typical value | Force |
|---|---|
| Our arm (QDD) | 2.4 N |
| UR5e (geared) | 22 N |

- Equation: smallest force it feels
- $F_{s}=\min_{i}\;\dfrac{\tau_{f,i}}{\left|(J^{T}e)_{i}\right|}$
- τf,i: friction torque of joint i e: direction of the push (JTe)i: lever arm at joint i
- Force at the tool
- Gear friction hides a part of it
- The motor feels the rest
- Motor as force sensor: Gealy et al. 2019; rated by motor current: Mohammad et al. 2024. MuJoCo, no sensor noise. Friction: datasheets, estimates; UR5e: Clochiatti et al. 2024.

*Notes:* The second benchmark is back-drivability. The question is: can the motor feel an outside force? In this simulation, the motors are on and hold the arm still. A hand pushes the tool, slowly harder and harder. The plot shows the torque that arrives at the motor. First it is zero, because the friction in the gear and in the motor hides the push. In this position, at 1.3 newtons, the force passes the friction. From here, the motor feels more torque when the hand pushes more. The motor current shows it, so we don't need an extra force sensor. The equation says: the friction torque of a joint, divided by the lever arm of the push. The joint with the smallest value feels it first. Over many positions, the smallest force is about 1.5 newtons in the easiest direction, and 6 newtons in the hardest direction. The middle value is 2.4 newtons. For the geared UR5e, it is about 22 newtons. This is why such robots often use extra torque or force sensors. The same friction also decides how hard a person must push to move the arm by hand. And it is also a control problem: if the controller knows the friction, it can subtract it, and the motor feels smaller forces. Real motors also have noise and torque ripple, which I did not measure yet.

## 26. Benchmark 3: passive stop

- The arm hits a hand that cannot move away. How much force does it put on the hand?

| Same arm, three controllers | Active stop: distance | Passive stop: arm does not react | Passive stop: arm reacts in 10 ms |
|---|---|---|---|
| Soft | 120 mm | 48 N | 48 N |
| Normal, used now | 39 mm | 62 N | 50 N |
| Stiff, tuned for a short stop | 29 mm | 87 N | 56 N |

- One controller is not best for both A stiff controller stops early, but pushes hard. A soft one pushes less, but stops late.
- After 10 ms: the controller The motor current shows the touch. If the arm does not react, it keeps pushing.
- First 10 ms: the body
- $F_{h}\approx v\,\sqrt{k\,m_{e}}$
- v: speed.  k: stiffness of the hand. me: felt mass at the tool, about 0.5 kg. 0.25 · √(75,000 · 0.5) = 48 N
- Simple controller simulation, reBot RS, median. In the detailed one, the stiff controller vibrates. Hit: 0.25 m/s, 75 N/mm. 10 ms: assumed. Equation: ISO/TS 15066.

*Notes:* Now the second case, the passive stop. The arm does not know that something is there. It moves down slowly and hits a hand that lies on the table. The question is not the distance, but the force. We tested the same three controllers in both cases. The soft controller is like a soft spring. When it hits the hand, the force is only 48 newton. But in an emergency it needs 120 millimetres to stop, because it cannot brake strongly. The stiff controller, which we tuned for a short stop, needs only 29 millimetres. But if it does not notice the hit, it pushes with 87 newton. So the two cases want different controllers. This is a conflict, and one stop number cannot show it. What can we do? Look at the last column. If the robot notices the touch in ten milliseconds and then stops, the force is almost the same for all controllers, about 50 newton. This first peak follows a simple equation: the speed, times the square root of stiffness times mass. The hand is like a spring, and the moving mass runs into it. So it depends on the body. After the first peak, it is the control algorithm that decides. Bhatia and colleagues measured the same on real motors: the hit depends on structure, sensing and control. So a good arm has a light body, a strong brake for the active stop, and a fast touch detection for the passive stop. A back-drivable motor helps here, because it is also the touch sensor: in the simulation, the force passes the friction in less than one millisecond. The filter and the control loop need the rest. The ten milliseconds are my assumption. And this force is not inside the search yet.

## 27. The problem in mathematics

- What we want, what is not allowed, and how we choose one arm.
- Goals
- $\min_{x}\;\;\left[\,-P(x),\;\;d(x,u^{*}),\;\;C(x)\,\right]$
- Job
- $P(x)\geq 2\,\mathrm{kg},\quad F(x)\geq 20\,\mathrm{N},\quad R(x)\geq 0.75\,\mathrm{m}$
- Arm
- $m_{A}(x)\leq m_{A}(x_{0}),\quad \delta(x)\leq\delta(x_{0}),\quad F_{s}(x)\leq F_{s}(x_{0})$
- Price
- $C(x)=c_{1}+c_{2}+c_{3}+c_{4}+c_{5}+c_{6}$
- Controller
- $u^{*}(x)=\mathrm{arg}\,\min_{u}\;d(x,u)$
- and the controller is stable
- Weights choose one arm from the group of good arms
- $x^{*}=\mathrm{arg}\,\min_{x}\;\sum_{i=1}^{3}\;w_{i}\,\dfrac{f_{i}(x)}{|f_{i}(x_{0})|}\,,\qquad \sum_{i=1}^{3}\;w_{i}=1$
- f1 = −P,  f2 = d,  f3 = C. Dividing by the reBot RS x0 removes the units. Is safety important? Larger w2.  Is price important? Larger w3.

| Symbol | Meaning |
|---|---|
| x, x0 | body (6 motors, links); now |
| u, u* | controller; best controller |
| P | load it can move, work zone (kg) |
| F | force it can press with (N) |
| R | longest reach (m) |
| d | distance to stop (m) |
| C, cj | price; of motor j |
| mA | mass of the arm (kg) |
| δ | how much the arm bends |
| Fs | smallest force it feels (N) |
| fi, wi | goal number i; its weight |

- Weighted goals: Marler and Arora 2004. The best controller u* is the goal for later. Today u is one fixed controller for all arms. Not shown: room for the motors (slide 29), own weight.

*Notes:* This is the same problem in mathematics. x is the body: the six motors and the four link lengths. x zero is the reBot RS. u is the controller. The first line is what we want. We minimize three functions together. P is the load at the work distance. We want the maximum, so there is a minus. d is the stopping distance. C is the price: the sum of the six motors, c one to c six. Then come the constraints. The job: the load must be at least two kilograms, the pressing force F at least 20 newtons, and the reach R at least 75 centimetres. The arm: its mass, how much it bends, and the smallest force that it feels must not be larger than in the reBot RS. The price is a goal and not a limit, so we can check any budget after the search. The last line is the controller. It is a second problem inside the first one: for each body x, u star is the controller with the shortest stop that is still stable. At the end, we need one arm and not a group. For this we use weights. We divide each goal by the value of the reBot RS, so kilograms, millimetres and dollars can be added. Then we multiply with a weight and add them. If the stop is important, we give it a larger weight. Today, we do not search the controller. All arms have the same normal position controller.

## 28. From the reBot to a new design

- The first arms are random, but only inside a range. This range is built around the reBot.

| Parameter | reBot RS (base values) | Range of the search |
|---|---|---|
| Motors 1 to 3 | RS06 | one of 17, for each joint |
| Motors 4 to 6 | RS00 | one of 17, for each joint |
| Upper arm | 236 mm | 165 to 330 mm |
| Forearm | 239 mm | 168 to 335 mm |
| Wrist link 1 | 104 mm | 62 to 146 mm |
| Wrist link 2 | 60 mm | 48 to 84 mm |
| Motor positions | at each joint | no change (future) |
| Walls, base, gripper | as the reBot | no change (future) |

- 1  The model We change its 3D model and its weights.
- 2  The limits Not heavier, not bending more, not less sensitive than the reBot.
- 3  The ruler Each goal is divided by the reBot's value: 2.5 kg, 99 mm, $1,092.
- Round 1: 96 random arms inside this range. The motors alone give about 24 million combinations, so we cannot try all of them. All later arms also stay inside the range. The next slide explains the limits.
- Search: tools/design_direct.py. Goals of the reBot RS: load at 0.6 m, stop with 2 kg, price of six motors. Lengths: from joint to joint.

*Notes:* This slide shows how we use the reBot for the search. In the middle are the values of the reBot RS. In the mathematics, this is x zero. On the right is the range of the search. The computer can only choose values inside this range. Each of the six motors can be one of 17 types. Four lengths can change: the upper arm, the forearm, and the two links of the wrist. All other things stay as on the reBot: the motor positions, the walls of the links, the order of the joints, the base and the gripper. So the new arm is always a changed reBot. The reBot has three jobs. First, it is the model. We take its 3D model and its weights, and we change them. Second, it gives the limits. The new arm must not be heavier, must not bend more, and must not be less sensitive. Third, it is the ruler. We divide each goal by the value of the reBot, and then we can add kilograms, millimetres and dollars. And how does the search start? The first round has 96 random arms. But random does not mean that everything is possible. Each value is random inside the range, and the range is built around the reBot.

## 29. Which lengths can change, and how far?

- Too short: two motors touch. Too long: the arm is heavier and bends more.

| Length (joint to joint) | reBot | Range | Factor |
|---|---|---|---|
| Upper arm (2 to 3) | 236 mm | 165 to 330 mm | 0.7 to 1.4 |
| Forearm (3 to 4) | 239 mm | 168 to 335 mm | 0.7 to 1.4 |
| Wrist link 1 (4 to 5) | 104 mm | 62 to 146 mm | 0.6 to 1.4 |
| Wrist link 2 (5 to 6) | 60 mm | 48 to 84 mm | 0.8 to 1.4 |
| Base height, hand | 145 / 166 | no change | – |

- Two motors must not touch
- motor 4
- motor 5
- length L
- gap
- Shortest length
- $L_{4}\;\geq\;\dfrac{D_{4}+D_{5}}{2}+s,\qquad L_{5}\;\geq\;\dfrac{D_{5}+H_{6}}{2}+s$
- D: diameter of a motor.  H: its height.  s: gap, 5 mm. RS00: D = 57, H = 51 mm. Link 1 ≥ 62 mm, link 2 ≥ 59 mm. The reBot has 104 and 60 mm: link 2 is already at its limit.
- Larger motor = longer wrist A strong motor with 98 mm diameter needs a longer link. So it is not free.
- Why not longer than 1.4 ×? More weight and more bending (with the third power of the length).
- Why not the base and the hand? The base changes the load by 1 to 3 % only. The hand belongs to the gripper.
- Motor sizes: makers' pages. The size rule is simplified (round motors, no brackets, no cables). The factors 0.6 to 1.4 are our choice.

*Notes:* The arm has four lengths that we can change: the upper arm, the forearm, and two short links in the wrist. Each length has a shortest and a longest value. Why? The shortest value comes from the size of the motors. Two motors in a row must not touch each other. So the distance between two joints must be at least half of the first motor, plus half of the second motor, plus a small gap of five millimetres. This is the equation. D is the diameter of a motor, and H is its height. With the small RS00 motors, the first wrist link needs at least 62 millimetres. The reBot has 104, so it can become shorter. The second wrist link needs 59, and the reBot has 60. So it is already almost at the limit. If the computer chooses a larger motor, the link must become longer. For example, a motor with 98 millimetres diameter needs a much longer wrist. The longest value comes from the weight and the bending. A longer link is heavier, and it bends more, with the third power of the length. Our limits do not allow this: the arm must not be heavier and must not bend more than the reBot. So we stop the range at 1.4 times. We chose this number ourselves. Two lengths do not change. The base height changes the load only by one to three percent, and the reach not at all. And the length of the hand belongs to the gripper.

## 30. Which motors can we choose?

- 17 real motors from four vendors. A stronger motor is not always better value.

| Vendor | Model | Gear | Long-time torque (N m) | Short-time torque (N m) | Weight (kg) | Price ($) | N m per $100 | Used in arm |
|---|---|---|---|---|---|---|---|---|
| DAMIAO | DM-J4310 | 10:1 | 3 | 7 | 0.30 | 125 | 6 | 1, 3 |
| CubeMars | AK45-10 V3.0 KV75 | 10:1 | 2.5 | 7 | 0.26 | 175 | 4 | 2 |
| CubeMars | AKE60-8 KV80 | 8:1 | 5 | 12.5 | 0.26 | 219 | 6 | 2 |
| RobStride | RS00 | 10:1 | 5 | 14 | 0.31 | 125 | 11 | all |
| CubeMars | AK80-9 V3.0 KV100 | 9:1 | 9 | 22 | 0.49 | 480 | 5 | 2 |
| DAMIAO | DM-J4340P | 40:1 | 9 | 27 | 0.38 | 175 | 15 | 3 |
| CubeMars | AKE80-8 KV30 | 8:1 | 12 | 30 | 0.57 | 340 | 9 | – |
| RobStride | RS06 | 9:1 | 11 | 36 | 0.62 | 239 | 15 | all |
| DAMIAO | DM-J8009P | 9:1 | 20 | 40 | 0.93 | 395 | 10 | 2 |
| CubeMars | AK10-9 V3.0 KV60 | 9:1 | 18 | 53 | 0.94 | 895 | 6 | – |

- Torque, gear, weight: checked with the makers' documents, 22 Dec 2026. Long-time torque: with a metal plate for cooling. Price: lowest shop price, one piece. All 17: last slide.

*Notes:* The search chooses from a list of real motors. This table shows the most important ones. I explain the columns. Vendor and model are the names. Gear is the gear ratio. Long-time torque is what the motor can give all day, without getting too hot. Short-time torque is the maximum for some seconds. Then the weight and the price. The last number is simple: how much torque do I get for 100 dollars? Here you see a big difference. The RS06 gives 15 newton metres for 100 dollars. The AK10-9 is the strongest motor in the list, but it gives only 6, and it costs almost 900 dollars. The last column shows which arm uses this motor: the reBot, or one of our three new arms. I checked the torque, the gear and the weight with the documents of the makers. One detail is important: the long-time torque needs good cooling, for example a metal plate behind the motor. In a real arm, it can be smaller. The complete list with all 17 motors is at the end. The prices are the lowest shop prices that I found on one day. Other shops can ask two times more.

## 31. How we use the makers' data

- Every number has one job in the model. Example: the RobStride RS06 at the shoulder.

| Maker's value | RS06 | In our model | What it decides |
|---|---|---|---|
| Short-time torque | 36 N m | limit of the joint for some seconds | load, active stop |
| Long-time torque | 11 N m | limit of the joint for hours | hold for hours |
| Weight | 0.62 kg | added where the motor sits | load, stop |
| Inertia at the output | 0.012 kg m² | added to the inertia of the arm | stop |
| No-load speed | 480 rpm | can the joint be fast enough? | speed of the tool |
| Friction | not given | our estimate: 5 % of long-time torque | smallest force it feels |

- The gear makes the inertia larger Inertia at the joint = rotor inertia × gear² AK45-10: 157 g cm² × 10² = 0.0016 kg m²
- Friction is often missing For 9 of 17 motors, the makers do not give it. For these, our back-drivability is only an estimate.
- RobStride RS series specification, Dec 2026, and RS06 manual, July 2026 (11 N m: measured with an aluminium plate for cooling). CubeMars AK45-10 product page.

*Notes:* This slide shows how a number from the datasheet goes into our model. I use the RS06 as an example. The short-time torque is 36 newton metres. In the model, it is the limit of the joint. It decides the load and the active stop. The long-time torque is 11. It is the limit when the arm holds for hours. The weight of the motor is added to the arm, at the place where the motor sits. So the same motor is worse at the elbow than at the shoulder. The inertia of the rotor becomes much larger at the joint, because of the gear: we multiply it with the gear ratio squared. The no-load speed tells us if the joint can reach the speed that we need. The last line is a problem. RobStride does not give the friction. So I use an estimate: five percent of the long-time torque. For 9 of our 17 motors, the friction is only an estimate. The makers give the friction for the other 8.

## 32. How can a computer find a better arm?

- There are two kinds of methods. We use evolution, because our motors come from a list.
- Gradient-based
- $x_{n+1}=x_{n}-\eta\,\nabla f(x_{n})$
- One solution x moves downhill, step by step Fast, if the function is smooth Needs the slope ∇f, and only one goal Can stop at a solution that is only locally good
- Evolution-based: ours
- $G_{n+1}=\mathrm{select}\left(\,G_{n}\cup\mathrm{vary}(G_{n})\,\right)$
- A group G of arms gets better in each round Needs only the score of each arm, no slope Works with lists and with several goals Needs many simulations

| Our problem | Gradient | Evolution |
|---|---|---|
| Six motors, each from a list of 17 | no slope between two motors | can swap motors |
| The weakest joint decides, so the score has sharp corners | difficult | no problem |

- n: round. η: step size. ∇f: slope of the goal f. ∪: both groups together. vary: mix two arms, change a little. select: keep the best. Sources: Nocedal and Wright 2006; Deb et al. 2002.

*Notes:* There are two large families of optimizers. The first one uses gradients. It starts at one point, calculates the slope, and makes a step downhill. This is very fast when the function is smooth. Neural networks are trained in this way. The second one is evolution. It has a group of solutions, keeps the good ones, mixes them, and changes them a little by chance. It needs only the score, not the slope. Which one is right for us? Our motors come from a list. There is no motor between two motors, so there is no slope. And we cannot simply try everything: six motors, each from a list of 17, make 24 million combinations. Our scores have corners, because they use the worst joint. And we have three goals, so we want a set of arms, not one. For this reason we use evolution. The price is that it needs many simulations. This is fine for us, because one arm needs only about 20 milliseconds when all processor cores work. For the inner loop, the controller, we have only two numbers, so we simply try a grid. For later, a mix is possible: evolution chooses the motors, and a gradient method makes the lengths exact.

## 33. How the search works

- The method is called NSGA-II. It works like breeding: good arms have children, and the best survive.
- 1  Start 96 random arms
- 2  Score Measure every arm
- 3  Keep Keep the best 96 arms
- 4  Mix Combine two good arms, change a little
- 80 rounds: 7,680 arms, three times
- Why this algorithm? It can choose motors from a list and change lengths. It can improve three goals at the same time. With the same number of arms, it finds much better arms than random trying.
- NSGA-II: Deb et al. 2002. Chart: our first test, 40 rounds, one run of each method. Quality: hypervolume of the three goals, higher is better.

*Notes:* How do we find these arms? We use a genetic algorithm with the name NSGA-II. It is a standard method for problems with several goals. It works like breeding. Step one: we start with 96 arms, random inside the range. Step two: the benchmark gives each arm its score. Step three: we keep the best 96. First, an arm must respect the limits. Then we prefer arms that no other arm beats in all goals, and we keep them different from each other. Step four: we mix two good arms, and change something a little, for example the next bigger motor. Then we repeat this 80 times. Why this algorithm? Because our problem has a list of real motors and also continuous numbers, it has three goals, and there is no gradient for a motor list. The chart shows that it works: with the same number of arms, it finds much better arms than random trying. The number is the quality of all arms together: how much of the possible range of load, reach and stop they cover.

## 34. The four rules of the algorithm

- Which arms may stay, and how do we make new ones?
- 1  Is the arm allowed?
- $V(x)=\sum_{j}\;\max\left(0,\;h_{j}(x)\right)$
- hj: how far limit j is broken (0.1 = 10 % too much). V = 0: allowed. It always wins against V > 0.
- 2  Which arm is better?
- $f_{i}(x)\leq f_{i}(y)\;\;\mathrm{for\;all}\;i,\quad f_{i}(x)<f_{i}(y)\;\;\mathrm{for\;one}\;i$
- fi: the goals, small is good. x, y: two arms. If this is true, x beats y. Arms that nobody beats are the Pareto front.
- 3  Keep different arms
- $D(x)=\sum_{i}\;\dfrac{f_{i}^{\,\mathrm{next}}-f_{i}^{\,\mathrm{prev}}}{f_{i}^{\,\mathrm{max}}-f_{i}^{\,\mathrm{min}}}$
- next, prev: the neighbours of x in goal i. max, min: the range. D is large: few similar arms. Keep this arm.
- 4  Make a new arm
- $z=\lambda\,p_{1}+(1-\lambda)\,p_{2}+\varepsilon,\qquad \varepsilon\sim\mathcal{N}(0,\sigma^{2})$
- p1, p2: lengths of two parents.  λ: random, 0 to 1. ε: small random change.  z: the child. Motors: from one parent, or a similar one.
- Rules 1 to 3: Deb et al. 2002, IEEE Trans. Evol. Comput. 6(2). Rule 4: our own simple version. 96 arms; σ = 12 % of the range; each change happens only with some chance.

*Notes:* These are the four rules inside the algorithm. First, the constraints. We add up how much each limit is broken. This is V. An arm with V equal to zero is allowed. An allowed arm always wins against an arm that is not allowed. Second, domination. Arm x beats arm y if it is not worse in any goal, and better in at least one. The arms that nobody beats are the best group. This is the Pareto front. Third, the distance D. For each goal, we look at the next arm on both sides. If they are far away, there is no similar arm, so we keep this one. So the arms stay different, and we do not lose good trade-offs. Fourth, new arms. For a length, we take a mix of the two parents, with a random number lambda. Then sometimes we add a small random change, epsilon. For a motor, we take the motor of one parent, and sometimes we move up to two places in the list, which is sorted by torque. Then the next round begins.

## 35. Example 1: change the length of one link

- One small change starts a chain. All other parts stay the same.
- Link length
- Link mass
- Inertia and weight
- Load and stop
- Keep or throw away
- Good: shorter upper arm
- Bad: longer upper arm

|  | reBot RS | Good: shorter | Bad: longer |
|---|---|---|---|
| Upper arm length | 236 mm | 212 mm (−24) | 283 mm (+47) |
| Mass of this link | 0.72 kg | 0.65 kg | 0.87 kg |
| Link inertia (kg m²) | 0.0063 | 0.0050 | 0.0095 |
| Arm inertia at shoulder | 0.82 kg m² | 0.75 kg m² | 0.98 kg m² |
| Load at 0.6 m | 2.45 kg | 2.56 kg (+5 %) | 2.24 kg (−9 %) |
| Stop with 2 kg | 99 mm | 97 mm (−2 %) | 103 mm (+4 %) |
| Longest reach | 0.79 m | 0.76 m | 0.83 m |
| Broken limits | none | none | weight, bending |
| What happens? | – | keeps it | throws it away |

- Pale blue: reBot RS. Only the upper arm length changes. Link inertia: about the shoulder joint. Third broken limit of the long arm: it holds its own weight less often.

*Notes:* Let me show the algorithm with a simple example. We take the reBot RS and change only one thing: the length of the upper arm. This one change starts a chain. A shorter link has less mass. Its inertia is also smaller. So the whole arm has less inertia at the shoulder, and the shoulder motor must hold less weight. And then the metrics change. The green column is a good change. The upper arm is 24 millimetres shorter. The link is 10 percent lighter, and the inertia at the shoulder goes down by 9 percent. The arm carries 5 percent more, and it stops 2 percent earlier. No limit is broken, and no goal is worse. So the algorithm keeps this arm. We only lose two centimetres of reach. The red column is a bad change. The upper arm is 47 millimetres longer. It reaches five centimetres farther. But it is heavier, it bends more, and it needs 4 percent more distance to stop. Three limits are broken. So the algorithm throws this arm away.

## 36. Example 2: change the type of a motor

- A motor also brings its mass, its inertia and its price. A stronger motor can make the arm worse.
- Motor type
- Mass, torque, price
- Inertia and weight
- Load and stop
- Keep or throw away
- Good: lighter wrist motors
- Bad: stronger elbow motor

|  | Good: wrist motors | Bad: elbow motor |
|---|---|---|
| Motor | 3 × RS00 → 3 × AKE60-8 | RS06 → AK10-9 |
| Short-time torque | 14 → 12.5 N m | 36 → 53 N m |
| Mass of these motors | 0.93 → 0.78 kg | 0.62 → 0.94 kg |
| Motor inertia (kg m²) | 0.0010 → 0.0041 | 0.0120 → 0.0081 |
| Arm inertia, shoulder | 0.82 → 0.78 kg m² (−6 %) | 0.82 → 0.84 kg m² (+2 %) |
| Load at 0.6 m | 2.45 → 2.57 kg (+5 %) | 2.45 → 2.29 kg (−7 %) |
| Stop with 2 kg | 99 → 96 mm (−2 %) | 99 → 104 mm (+6 %) |
| Price, six motors ($) | 1,092 → 1,374 (+26 %) | 1,092 → 1,748 (+60 %) |
| Broken limits | none | weight, smallest force |
| What happens? | keeps it: a trade-off | throws it away |

- Only the motor type changes; new motors are drawn with the old shape. Motor inertia: at the joint, partly estimated. Third broken limit (bad change): holds its own weight less often.

*Notes:* The second example is a motor. A motor is not only torque. Each type also has its own mass, its own rotor inertia, and its own price. The green column is a good change. We replace the three wrist motors, RS00, with the type AKE60-8. The new motors are a little weaker, but together they are 150 grams lighter. They sit far from the shoulder, so the shoulder feels this very much. The arm carries a little more and stops a little earlier. The price is 280 dollars higher. So it is not better in every goal. It is a trade-off. No limit is broken, and the algorithm keeps it for now. The red column is a bad change, and it is a surprise. We replace the elbow motor with the strongest motor in the list. It has almost 50 percent more torque. But the arm gets worse! The new motor is 320 grams heavier, and it sits at the elbow. The shoulder must carry it. So the arm carries less, stops later, is too heavy, and costs 650 dollars more. A stronger motor in the wrong place makes the arm worse. The algorithm throws this arm away.

## 37. The search, round by round

- Three goals in one picture: left = shorter stop, up = more load, light blue = cheaper.
- Round 1: random The 96 arms are random inside the range. No arm respects all limits.
- Round 5 to 20: learning First the group learns the limits. Then load and stop become better.
- Round 80: three choices 1 same price, 2 strong, 3 cheap. Black square: the reBot RS.
- One of three runs. Values of the search (fewer positions than in the result table, so the circles are not exactly on a point). 80 rounds with 96 arms.

*Notes:* This picture shows how the search works over time. We have three goals, but the picture has only two directions. So the colour is the third goal. To the left is a shorter stop with two kilograms. Up is more load. Light blue is cheap, dark blue is expensive. The black square is the reBot RS. In round one, all 96 arms are random, inside the range around the reBot. No arm respects all limits. After a few rounds, the group has learned the limits. Then it becomes better: the points move up and to the left. In the last round, we have a group of good arms. They are different: some are cheap, some are strong. The red circles are the three arms that I show as the result. We ran this search three times with different random starts.

## 38. Future plan: two more changes

- Not in the search today. Each one needs more work first.
- 1  Move the elbow motor
- 2  Change the wall of the links
- idea, not built
- wall today
- thinner wall
- Why: less weight to lift for the shoulder Needs: a belt or a linkage to turn the elbow Question: does the belt slip? Is there space for the bar? First estimate: about +0.3 kg load
- Why: a lighter forearm Needs: a strength analysis (FEA) Question: does the link break or bend too much? First estimate: about +0.2 kg load
- First estimates: calculated for an older design (Dec 2026), not checked in detail. Belts can slip at high load: arXiv 2503.14255.

*Notes:* Two changes are not in our search today. They are a plan for the future, because each of them needs more work first. The first one is the motor position. On the reBot, each motor sits directly at its joint. The elbow motor weighs 0.62 kilograms, and the shoulder must always lift it. If this motor sits at the shoulder, the arm is lighter to move. But then we need a belt or a linkage to turn the elbow. A belt can stretch or slip. A linkage is stiffer, but it has less range, and it needs space. In a first calculation, this change gave about 0.3 kilograms more load. The second one is the wall thickness of the links. A thinner wall makes the forearm lighter. In a first calculation, this gave about 0.2 kilograms more load. But a thinner wall is also weaker. So we need a strength analysis with finite elements, FEA, before we allow it. Both numbers come from an older design, so they are only a first estimate. If we have time, we add these two changes to the search.

## 39. Co-design with a simulator in the loop

- This is the goal. Today we search only the body, with equations; the simulator checks the result.
- Outer loop: body slow, new robot each time
- Motor type
- Link length
- Position, wall (later)
- Inner loop: control fast, for each body
- Controller settings
- Friction compensation
- AI controller (later)
- Simulator
- new body
- score
- commands
- motion
- Motor data
- Now: vendor datasheet. Next: measure it (SysID)
- Two-loop co-design in papers: Dinev et al. (arXiv 2103.04660), Fadini et al. (RA-L 2022), Bahari et al. (arXiv 2610.36996).

*Notes:* This is the main idea. Co-design means that we choose the body and the controller together, because they depend on each other. A light arm needs other controller settings than a heavy arm. There are two loops. The outer loop, on the left, changes the body. Today these are the motor types and the link lengths. The motor positions and the walls of the links come later. The inner loop, on the right, tunes the controller for this body. The simulator is in the middle. It moves the arm and gives a score back to both loops. We don't need to build each arm. Other groups use the same two-loop idea, for legged robots and for large arms. Today I show the search in the outer loop, and then the controller for the best arms. The simulator needs motor data. Today I use the datasheet. The next step is system identification, to bring the simulator closer to the real motor.

## 40. What depends on the controller?

- The load depends on the motor torque. The stop and the sensing depend on the controller.

| reBot RS | Normal controller | Perfect controller | What decides it? |
|---|---|---|---|
| Load, hold for seconds | about 4 kg | 4.1 kg | motor torque and arm weight |
| Load, move with 2 m/s² | about 3 kg | 2.9 kg | motor torque and arm weight |
| Distance to stop | 39 mm | 26 mm | motor torque and controller |
| Smallest force it feels | 1.5 to 6 N | 0 N, only sensor noise | friction and controller |

- Why can it hold 0 kg for hours? Heat.
- Not the controller, but the motor: it gets hot. The shoulder motor can give 11 N m all day. The stretched arm needs 15 N m for its own weight. So nothing is left for a load.
- What can we improve? Load: better motors in the right place, or a shorter wrist. Stop and sensing: also with better software.
- Load: in 90 % of the positions, 0.3 to 0.65 m from the base (slide 22). Normal controller: detailed simulation, 3 to 4 % more load, because friction helps.

*Notes:* Which numbers depend on the controller, and which do not? I compare two controllers on the same arm: the normal position controller that we use now, and a perfect controller. First, the load. Both controllers give almost the same load. The difference is only three to four percent, and this comes from friction, which helps to hold. So the load does not depend on the quality of the controller. It depends on the torque of the motors and on the weight of the arm. The other two rows are different. The stop is 39 millimetres with the normal controller, and 26 with a perfect one. And the smallest force: the normal controller does not know the friction. So it feels only forces that are larger than the friction, 1.5 to 6 newtons. A perfect controller knows the friction and subtracts it. Then only the sensor noise is left. If we know 70 percent of the friction, we get 0.4 to 1.9 newtons. So for the load, we need better motors in the right place, or a shorter wrist. For the stop and for sensing, we can also improve the software. One more question: on an earlier slide, the arm holds zero kilograms for hours. This is not because of the controller. It is because of heat. The shoulder motor can give 11 newton metres all day. But when the arm is stretched out, its own weight already needs 15. So nothing is left for a load. For some seconds, the motor can give 36, and then the arm can hold a load.

## 41. Automatic research: who has the next idea?

- Always the same steps: try a change, measure it, keep it only if it is better.
- 1  A person
- 2  An algorithm (our work)
- 3  An AI agent (next level)

| Work (2026) | Who has the idea? | For what? | Real robot? | What can we learn? |
|---|---|---|---|---|
| autoresearch (Karpathy) | AI agent | training code | – | keep only better changes |
| Auto-Robotist | AI agent + evolution | soft robots | no | write down what worked |
| Debate2Create | two AI agents | walking robots | no | one AI for body, one for control |
| RoboBuilder | AI agents | small vehicles | 135 built | public data: 0 of 15 worked |
| L2D | AI + physics | arms, hands, legs | 2 tasks | motor changes only in simulation |
| This work | evolution | QDD arm | not yet | fixed rules to measure |

- If the measurement is wrong, the best idea does not help. So first we make it right.
- github.com/karpathy/autoresearch; arXiv 2605.25832, 2510.25850, 2611.23855, 2612.06259. Read in part.

*Notes:* This idea is part of a new trend, automatic research. The loop is always the same: propose a change, measure a score, and keep it only if it is better. The question is who makes the proposal. At the first level, it is a person. At the second level, it is an algorithm. This is where we are now. At the third level, it is an AI agent, a language model, that reads the results and thinks about the next change. I list some papers of this third level. Autoresearch from Karpathy does it for training code. Auto-Robotist writes down what it learned as rules. Debate2Create uses two agents that argue about body and control. RoboBuilder is important for us: with a simulator from public data, zero of 15 robots worked in reality. Later, with a corrected simulator, 66 percent of the designs that passed in simulation also worked in reality. So it does not help if the proposal is clever but the score is wrong. This is why I work on the benchmark and on system identification first.

## 42. Backup: all symbols


| Symbol | Meaning | Slide |
|---|---|---|
| x, x0 | body of the arm; the reBot RS | 27 |
| u, u* | controller; best controller | 27 |
| P | load it can move at position q (kg) | 5, 21, 27 |
| F, R | press force (N); longest reach (m) | 27 |
| Z | work zone: 0.3 to 0.65 m from the base | 5 |
| d, dmax | distance to stop; allowed distance | 5, 7, 27 |
| C, cj | price; of motor j (USD) | 27 |
| mA | mass of the arm (kg) | 27 |
| δ | how much the arm bends | 27 |
| Fs | smallest force it feels (N) | 5, 25, 27 |
| fi, wi | goal number i; its weight | 27, 34 |
| q | joint angles; dots: speed, acceleration | 5, 21 |
| M | inertia of the arm | 21 |
| τg, τpeak | torque from weight; short-time torque | 5, 21 |
| J | Jacobian: joint speed to tool speed | 21, 25 |
| mL | mass of the load (kg) | 5, 6, 21 |
| a, g | acceleration of the load; 9.81 m/s² | 21 |
| τf,i | friction torque of joint i (N m) | 25 |


| Symbol | Meaning | Slide |
|---|---|---|
| e, t | direction of push or motion; time | 5, 25 |
| ab | slow-down of the tool (m/s²) | 14 |
| v, vmax | tool speed; highest speed | 5, 7, 14, 26 |
| Fh | highest force of a hit (N) | 26 |
| k | stiffness of the hand (N/m) | 26 |
| me | felt mass at the tool (kg) | 26 |
| n, η | round; step size | 32 |
| ∇f | slope of the goal | 32 |
| G | group of arms | 32 |
| V, hj | all broken limits; limit j | 34 |
| D | distance to similar arms | 34 |
| p1, p2, z | two parents; their child | 34 |
| λ, ε, σ | random mix; random change; its size | 34 |
| qs, Kp, Kd | stop position; position, damping gain | 5 |
| r4, L4, L5 | lever arm of joint 4; wrist links | 14, 29 |
| D, H, s | motor diameter, height; gap | 29 |
| I4, τg4 | inertia, own torque at joint 4 | 14 |

- i, j: number of a joint, goal or limit. We checked the equations on slides 21, 25 and 26 with our simulation code: difference below 0.001 %.

*Notes:* This is the list of all symbols. Each symbol has only one meaning in the whole talk.

## 43. Backup: all 17 motors


| Vendor | Model | Gear | Long-time (N m) | Short-time (N m) | Weight (kg) | Price ($) | N m per $100 | Price from |
|---|---|---|---|---|---|---|---|---|
| DAMIAO | DM-J4310 | 10:1 | 3 | 7 | 0.30 | 125 | 6 | aifitlab.com |
| CubeMars | AK45-10 V3.0 KV75 | 10:1 | 2.5 | 7 | 0.26 | 175 | 4 | Picasso Intelligence |
| MyActuator | RMD-X6 1:6 V2 | 6:1 | 3.5 | 7 | 0.35 | 236 | 3 | robotshop.com |
| CubeMars | AK60-6 V3.0 KV80 | 6:1 | 3 | 9 | 0.38 | 299 | 3 | cubemars.com |
| CubeMars | AKE60-8 KV80 | 8:1 | 5 | 12.5 | 0.26 | 219 | 6 | store.cubemars.com |
| RobStride | RS00 | 10:1 | 5 | 14 | 0.31 | 125 | 11 | Seeed Studio |
| CubeMars | AK80-9 V3.0 KV100 | 9:1 | 9 | 22 | 0.49 | 480 | 5 | cubemars.com |
| CubeMars | AK70-10 KV100 | 10:1 | 8.3 | 24.8 | 0.62 | 399 | 6 | cubemars.com |
| CubeMars | AK80-8 KV60 | 8:1 | 10 | 25 | 0.57 | 470 | 5 | cubemars.com |
| MyActuator | RMD-X8 Pro V2 | 9:1 | 10 | 25 | 0.71 | 377 | 7 | robotshop.com |
| DAMIAO | DM-J4340P | 40:1 | 9 | 27 | 0.38 | 175 | 15 | aifitlab.com |
| DAMIAO | DM-J4340 | 40:1 | 9 | 27 | 0.36 | 315 | 9 | roboticscenter.ai |
| CubeMars | AK70-9 V3.0 KV60 | 9:1 | 8.5 | 29.2 | 0.54 | 399 | 7 | store.cubemars.com |
| CubeMars | AKE80-8 KV30 | 8:1 | 12 | 30 | 0.57 | 340 | 9 | store.cubemars.com |
| RobStride | RS06 | 9:1 | 11 | 36 | 0.62 | 239 | 15 | rcdrone.top |
| DAMIAO | DM-J8009P | 9:1 | 20 | 40 | 0.93 | 395 | 10 | aifitlab.com |
| CubeMars | AK10-9 V3.0 KV60 | 9:1 | 18 | 53 | 0.94 | 895 | 6 | Picasso Intelligence |

- Torque, gear, weight: checked with the makers' documents, 22 Dec 2026. Prices: web search, same day, lowest found, one piece. MyActuator motors are discontinued.

*Notes:* This is the complete list, sorted by the short-time torque. The last column shows where I found the price. One motor of the catalogue, the CubeMars AK40-10, is not in the list, because I did not find a price.

