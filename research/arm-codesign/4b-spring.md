# 4b Balancing springs

**In short.** A spring at the shoulder carries the weight of the arm without current. Estimate for the reBot: load +33 to +44 %, stop −23 to −26 %, and the arm can hold its own weight for hours in all work poses. The change with the angle is easy to handle. **Friction in the spring's guide is the real problem:** more than about 0.5 to 0.7 N m, and the arm feels a push clearly worse. Together with the base-side motor ([4a](4a-linkage.md)) the spring does not raise the load any more, but it lowers the heat in the shoulder motor by a lot.

## 1 One link, one spring

The spring goes from a point at height $a$ above the joint to a point at distance $L$ on the link. $k$: spring rate, $s_0$: free length, $s$: length now, $\theta$: angle of the link from the vertical.

$$\tau_s(\theta)=k\Big(1-\frac{s_0}{s}\Big)aL\sin\theta,\qquad s=\sqrt{a^2+L^2-2aL\cos\theta}$$

(Checked against the spring model of MuJoCo: the same.)

**Ideal spring, $s_0=0$:** $\tau_s=k\,a\,L\sin\theta$. With $k\,a\,L=m\,g\,l_c$ the link is balanced at **every** angle. This is called a zero-free-length spring.

**How to build one**
- Put a normal spring beside the joint and pull it with a cable over a small roller. The free length is hidden behind the roller.
- Or use a cam (Lee and Yoo 2026) or a slider-crank (Kim and Song, abstract).

**What a normal spring does** (wanted: 10.8 N m, over ±90°):

| Spring | Largest error | Largest force | Steel in the spring, at least |
|---|---|---|---|
| ideal, $a$ = 39, $L$ = 58 mm, $k$ = 4.7 N/mm | 0 | 330 N | 0.08 kg |
| the same points, but 10 mm free length | 1.8 N m | | |
| free length 40 mm, points chosen again ($a$ = 20, $L$ = 160 mm) | 0.2 N m | 555 N | 0.23 kg |

So a normal spring is possible, if the search knows its free length. It is then longer, stronger and heavier. *The steel mass is a lower limit from the stored energy (600 MPa shear stress); housing and guide come on top.*

## 2 Two links

The weight torque at the shoulder depends on the elbow, too. With $W_1=(m_1c_1+m_2l_1)g$ and $W_2=m_2gc_2$ (for the reBot 8.0 and 7.3 N m), $q$ measured from the vertical and absolute:

$$\tau_{g,shoulder}=W_1\sin q_1+W_2\sin q_2,\qquad \tau_{g,elbow}=W_2\sin q_2$$

**One spring at the shoulder** can only follow $\sin q_1$. On the reBot it leaves up to 9.0 of 15.2 N m in the worst pose.

**Perfect balance without a parallelogram** is possible with springs from the base to *both* links and one at the elbow (derived from the conditions of Deepak and Ananthasuresh 2012; base points at height $h$, spring points at $b_{12}$ and $b_{13}$, elbow spring at $c$ on both links):

$$k_{13}\,b_{13}\,h=W_2,\qquad k_{12}\,b_{12}\,h=W_1-l_1k_{13}h,\qquad k_{23}\,c^2=k_{13}\,b_{13}\,l_1=\frac{W_2\,l_1}{h}$$

We tested this in 2,000 poses: the total energy is constant (0.00 of 30.5 J left). But there is a price: **the springs fight each other.** With $h$ = 100 mm the elbow spring must give up to 17 N m, although the weight at the elbow is only 7.3 N m. The rest pushes against the other springs and loads the bearings. The last equation shows the cure: a larger $h$. If $b_{13}=W_2l_1/W_1$ (215 mm for the reBot), the first spring is not needed; below this value it would even have to push.

*Jhuang et al. (2023) study this "counter-torque" for three links. We could not reproduce their optimized table: it seems to break their own balance equation. We use their idea, not their numbers.*

**With a parallelogram** each link has its own reference to the base, and one spring per link is enough.

**With the base-side motor** the shoulder motor feels only the upper arm ($W_1\sin q_1$). One spring of 6.6 N m then balances it completely.

## 3 How strong should the spring be?

![Holding torque of the shoulder motor against the strength of the spring](media/spring_size.png)

*Largest torque over the work zone. Grey line: the spring fitted to the empty arm.*

For a load between 0 and $m_{max}$ and the base-side motor there is a simple answer:

$$K^*=W_1+\tfrac12\,m_{max}\,g\,l_1,\qquad \text{what is left: }\pm\tfrac12\,m_{max}\,g\,l_1$$

For 2 kg: 9.0 N m, and at most 2.3 N m stay on the motor.

**Heat.** The heat in a motor grows with the square of the torque. Average (RMS) torque of the shoulder motor when it holds 2 kg in the work zone:

| | RMS torque | Heat |
|---|---|---|
| reBot RS | 17.7 N m | 100 % |
| with a spring of 10.8 N m | 11.1 N m | 39 % |
| elbow motor on the base side | 7.1 N m | 16 % |
| base side and a spring of 6.6 N m | 2.9 N m | 3 % |

The elbow motor does not get warmer: it gives the same torque as on the reBot. Only its reaction now goes into the base, and no longer through the shoulder motor.

## 4 Is it nonlinear?

| Effect | Kind | Size for the reBot | What to do |
|---|---|---|---|
| Torque follows $\sin\theta$ | smooth, known | acts like up to 10.8 N m/rad, 2 % of the controller's 450 N m/rad | feed-forward $\tau_s(q)$ |
| Free length | smooth, known | see section 1 | exact formula |
| **Friction in the guide** | jumps when the direction changes | 27 % of the weight torque in one test with a sliding pin | rollers; model it; limit it |
| Load changes | not known in advance | ±½ of the load range at best | choose $K^*$; or a second small motor that moves the spring (Chatziandreou et al.) |
| Angle change during a stop | smooth | stop distance changes by less than 0.3 % (median 0, worst 1.1 %, 60 stops) | can be ignored |

**So the nonlinearity you see in the equations is harmless. The one you do not see there, friction, decides.**

**How much friction is allowed?** Push that the arm feels, in the easy and in the hard direction:

| Friction in the shoulder spring | Easy | Hard |
|---|---|---|
| 0 | 1.6 N | 6.2 N |
| 0.25 N m | 1.7 N | 6.6 N (+6 %) |
| 0.5 N m | 1.7 N | 6.7 N (+7 %) |
| 1.0 N m | 1.7 N | 7.0 N (+13 %) |
| 2 to 3 N m | 1.7 N | 7.0 N |

The table looks harmless, because another joint feels the push when the shoulder does not. But in directions where only the shoulder can feel it, the arm can become blind. So we set a limit: **0.5 N m, about 5 % of the spring torque.** The sliding pin of Lee and Yoo (27 %) would be five times too much.

**Correction (23 December 2026): 0.5 N m is too much.** The table uses an *estimated* motor friction. With the friction that others measured on the same motor types, 0.5 N m in the guide makes the smallest felt push 26 % larger, and 11 % larger with the estimate (run `20261223-131443_report-touch`, other poses than the table). For at most 10 % error of a felt force, the guide may have only about **0.17 to 0.33 N m**. First measure the friction of one motor.

## 5 What papers show

- **Lee and Yoo (2026)**, one joint, measured: peak torque −73 % without friction effects, −21 % at the motor. With an empty joint the mechanism can *increase* the motor torque.
- **Kim and Song (2016, abstract):** 6-joint arm with slider-cranks and bevel gears; springs at each joint alone are not enough, because the joints influence each other.
- **Vyas et al. (2025), review:** a 3-joint prototype with 61 to 90 % less joint torque; a 4-joint arm with parallelogram and springs that moves 2 kg with a 1.5 W motor.
- **Del Giudice et al. (2023):** approximate balance, optimized over the work space (simulation of a parallel robot): good on average, but in some places the torque *increases*. They also place springs at the base for safety.
- **Bjelonic et al. (2022):** a spring designed together with the controller improved the efficiency by 33 %; one that only balanced an average pose by 8 %.
- **Abbadi (2026, preprint):** the best balance changes by more than 40 % with the set of tasks.

## 6 Design rules for the search

1. Variables: $K$ at the shoulder, $a$, $L$, $s_0$; optional second spring.
2. Score: the *task poses with and without load*, not one average pose. Report the worst pose, too.
3. Limits: friction ≤ 0.5 N m; steel mass and force of the spring; torque with an **empty hand** below the all-day torque.
4. **Safety:** a spring with too much strength lifts an empty arm when the power fails. Choose $K$ so that the empty arm stays down or add a brake. Cover the spring.
5. The balance is only right when the base stands level. A humanoid that bends its body changes the direction of the weight.
