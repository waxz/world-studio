# 4a Linkage and belt: moving the elbow motor

**In short.** What matters is not only *where* the elbow motor sits, but *what it is fixed to*. Fixed to the base side, with a parallelogram, it takes most of the load off the shoulder motor. Our estimate for the reBot, with losses: **+53 % load, −27 % stop distance** on random poses (with the same stiffness in the joints), but only **+13 % load and −14 % stop on poses of the job** (+23 % and −14 % at the 85 % torque limit of the real driver, run `20261223-134224_report-job-tasks`). The simple model for this agrees with an exactly closed loop. Open: play, stiffness and space. No paper we read measures them.

## 1 Two ways to mount the motor

![Motor on the upper arm, and motor on the base side](media/linkage_mounts.png)

| | A: on the upper arm | B: on the base side |
|---|---|---|
| Turns with the upper arm? | yes | no |
| Motor angle | elbow angle $\beta$ | direction of the forearm, $\varphi=q_2+\beta$ |
| Who holds the forearm? | elbow motor against the upper arm, so the shoulder motor feels everything | elbow motor against the base; the shoulder motor feels only the upper arm |
| Transmission | belt or linkage | parallelogram, or a belt around the shoulder axis |
| Examples | AthenaZero (belt) | ARMADA, MEVION (parallel link), many four-legged robots |

## 2 The equations

$q_2$: angle of the upper arm. $\beta$: elbow angle against the upper arm. $\varphi$: crank angle against the base. $a$, $b$: crank lengths at the shoulder and at the elbow. $L$: upper arm. $c$: length of the bar.

**Closing the loop.** With $\alpha=\varphi-q_2$, the crank angle against the upper arm:

$$\big\|\,(L+b\cos\beta,\; b\sin\beta)-(a\cos\alpha,\; a\sin\alpha)\,\big\| = c$$

This gives $\beta(\alpha)$, with two solutions. One is the normal shape, the other the crossed one.

**Ratio.** With $\gamma$ the direction of the bar and $\mu=\beta-\gamma$ the **transmission angle**:

$$R=\frac{d\beta}{d\alpha}=\frac{a\,\sin(\alpha-\gamma)}{b\,\sin\mu}$$

**Torques and force in the bar** ($u_2$, $u_3$: motor torques at their outputs):

$$\tau_{shoulder}=u_2+u_3,\qquad \tau_{elbow}=\frac{u_3}{R},\qquad F_{bar}=\frac{\tau_{elbow}}{b\,\sin\mu}$$

**Motion.** With $\theta=(q_2,\varphi)$ the motor angles and $\dot\theta=G\,\dot q$:

$$G=\begin{bmatrix}1&0\\1&1/R\end{bmatrix},\qquad \big(M+G^TJ_mG\big)\ddot q+\dots+\tau_g=G^Tu$$

$J_m$: inertia of rotors and cranks. The off-diagonal terms of $G^TJ_mG$ couple shoulder and elbow. If the ratio changes with the angle, there is one more term with $\dot R\,\dot q^2$.

**The parallelogram** has $a=b$ and $c=L$. Then $R=1$ at every angle, and the extra term disappears. A constant ratio other than 1 is not possible with four bars (Rothenhöfer et al. 2010).

**Unequal cranks** give a gear effect that changes with the angle. With cranks of 40 and 50 mm, $1/R$ changes from 1.25 to 2.5 over the range. The elbow needs its largest torque when the *forearm* is level, and this can happen at any elbow angle. So for an arm on a table we see no reason for a changing ratio. A humanoid can want one: RAIPAL uses 0.53 (stretched) to 0.88 (bent) for fast throwing.

## 3 Is the simple model right?

We closed the loop exactly (mass matrix, weight and constraint from MuJoCo) and compared it with the equations above, in 200 poses, for a parallelogram and for unequal cranks:

| Left out of the simple model | Error of the holding torque | Error of the acceleration |
|---|---|---|
| nothing (bars without mass) | 0.00 N m | 0.00 % |
| mass of the crank and the bar, 70 g each | at most 0.09 N m | median 0.3 to 0.5 %, worst 7 % |

So the search can use the simple model and only add the weight of the parts. *This compares resting poses and the start of a motion, not a complete stop with a closed loop.*

## 4 What a real linkage adds

For the reBot: 34 N m at the elbow, cranks of 40 mm, aluminium bar 10 × 10 mm, best angle in the middle of the needed range (20° to 145°, 0° = straight).

| Elbow | Transmission angle | Force in the bar | Twist of the elbow, bar only | Tool error from 0.04 mm play | Tool error from 0.1 mm wrong bar length |
|---|---|---|---|---|---|
| 20° | 28° | 1,850 N | 3.4 mrad | 1.2 mm | 3.0 mm |
| 45° | 53° | 1,080 N | 1.2 mrad | 0.7 mm | 1.7 mm |
| 90° | 98° | 860 N | 0.7 mrad | 0.5 mm | 1.4 mm |
| 145° | 153° | 1,850 N | 3.4 mrad | 1.2 mm | 3.0 mm |

- **Everything follows $1/(b\sin\mu)$.** Longer cranks help force, stiffness and accuracy together, but need space beside the arm.
- The bar does not buckle: its limit is about 10,000 N.
- A constant length error can be calibrated. **Play cannot.** It must be removed with preloaded bearings.
- Real stiffness will be lower. In LIMS the calculated elbow stiffness was 2,420 N m/rad, the measured one 1,440. The bearings, pins and the frame bend, too:

$$\frac{1}{k}=\frac{1}{k_{bar}}+\frac{1}{k_{pins}}+\frac{1}{k_{frame}}+\frac{1}{k_{belt}}$$

**Dead points.** At $\mu=0°$ or $180°$ all bars lie on one line. The force grows without limit, and the linkage can flip into the crossed shape. We propose to stay between 25° and 155°.

**How much of the gain is left?**

| reBot RS with... | Load | Stop with 2 kg | Smallest push it feels (hard direction) |
|---|---|---|---|
| nothing changed | 2.46 kg | 100 mm | 6.2 N |
| elbow motor on the base side, ideal | 3.76 kg (+53 %) | 62 mm (−38 %) | 6.1 N |
| ... 10 % torque loss | 3.75 kg | 67 mm (−33 %) | 6.1 N |
| ... and 0.3 kg of parts, 0.3 N m more friction | 3.75 kg | 67 mm (−33 %) | 6.6 N |
| ... and only 20° to 145° at the elbow | 3.77 kg (+53 %) | 66 mm (−34 %) | 6.0 N |

**Correction: how much of the shorter stop is mechanics?** The table uses the same gains at the motors. Because the elbow motor then also holds the shoulder joint, the joint is stiffer than on the reBot. A fair test gives both arms the same stiffness and damping in the *joints*, the same poses and the same directions (run `20261223-125317_base-side-controller`):

| Base-side motor against the reBot, stop with 2 kg | 90 % of the poses (95 % interval) | Typical pose |
|---|---|---|
| Same gains at the motors | −38 % (−42 to −36) | −21 % |
| **Same joint stiffness, ideal parts** | **−30 % (−33 to −27)** | −12 % |
| **Same joint stiffness, 10 % torque loss and 0.3 kg** | **−27 % (−30 to −24)** | −9 % |
| ... and all gains halved | −13 % (−16 to −11) | −5 % |
| ... and all gains doubled | −29 % (−32 to −26) | −17 % |

About three quarters of the gain is mechanics, one quarter was the controller. In 31 % of the poses the stop is longer. The interval covers only the choice of poses, not errors of the model.

The load does not fall, because now the small wrist motor (joint 4) is the limit, not the elbow. *The losses are assumed values.*

## 5 What other papers teach

- **Check limits at the motors, not at the joints.** With coupled joints, the allowed torques and speeds form a tilted shape and not a box (Kumar et al. 2025; Lutz et al. 2025; Miao et al. 2026). In a design study with coupled belts, a 3 kg load was only possible when the motors were checked directly.
- **Coupling can help or hurt.** In a humanoid leg, a double four-bar knee coupled to the ankle lowered the largest knee torque in a squat from 75 to 51 N m (simulation). But when both joints want torque in opposite directions, the coupling costs torque and speed (Kumar et al. 2026).
- **Tello leg:** sharing motors helps only when the joints do not need their maximum at the same time.
- **Convert the controller gains.** A joint controller must be mapped to the motors with the pose-dependent ratio. In one test, sending only the torque without the converted gains made the robot fall (Lutz et al. 2025).
- **Length errors.** For a parallelogram with one bar 1 % too long, the ratio changes by roughly 10 to 20 % (Rothenhöfer et al. 2010, for cranks ten times shorter than the bar; the paper gives two different values). Our case is similar: 40 to 236 mm.

**Missing in all these papers:** measured play, stiffness and efficiency; the error of a constant-ratio model. Section 3 gives a first answer to the last point for our size.

## 6 Design rules for the search

1. Choice per arm: motor at the elbow, A, or B.
2. For B use motor coordinates: $G$, limits and rotor inertia at the motors.
3. Variables: crank length $b$ (30 to 60 mm), bar section, middle of the elbow range.
4. Limits: $25°\le\mu\le155°$ over the needed range; bar force below the bearing load; tool error from play below 1 mm; room for the bar.
5. Losses: 5 to 15 % torque, 0.1 to 0.5 N m friction, 0.1 to 0.4 kg, until our bench test gives real values.

**A conflict with the seventh joint.** A humanoid arm has a joint that rolls the upper arm. It lies *between* shoulder and elbow, so a parallelogram from the base cannot pass it. Then the elbow motor can only move to the part after the roll joint (type A). See [4c](4c-seven-joints.md).
