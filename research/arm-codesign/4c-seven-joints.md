# 4c Seven joints: designing a humanoid arm

**In short.** With seven joints the elbow can move while the hand stays still. Our calculation for a reBot with one more joint shows: it reaches **twice as many random tool poses**, and the position of the elbow changes the possible load by a factor of up to 2. The new motor in the upper arm must be **strong**. The price: more weight, a more difficult controller, and a conflict with the base-side linkage.

## 1 The layout

| Part | Human | Typical humanoid arm | reBot (6 joints) |
|---|---|---|---|
| Shoulder | ball joint | 3 joints: pitch, roll, upper-arm yaw | base yaw, shoulder pitch |
| Elbow | bend | 1 joint | elbow pitch |
| Forearm and wrist | turn, two bends | 3 joints | wrist pitch, yaw, roll |

"Upper-arm yaw" means: the upper arm turns about its own length. This is the joint that the reBot does not have.

**Sizes and limits from papers**

| Source | Upper arm / forearm | Joint limits (degrees) |
|---|---|---|
| Human, 1.80 m tall (fractions used by RAIPAL) | 335 / 263 mm | in daily tasks: raise the arm 0 to 108, elbow 0 to 121, turn the forearm −53 to +13, bend the wrist −40 to +38 (Gates et al. 2016, *abstract*) |
| Humanoid arm, hardware (Zhao et al. 2026) | 292 / 242 mm | ±180, ±130, ±180, ±130, ±180, ±130, ±180 |
| OpenArm 2.0 (its 3D model) | 220 / 216 mm | shoulder −200 to 80 and −190 to 10, yaw ±90, elbow 0 to 140, wrist ±90, ±45, ±90 |
| reBot RS | 236 / 239 mm | see its 3D model |

## 2 The free elbow

$S$, $E$, $W$: shoulder, elbow, wrist centre. The hand pose fixes $S$ and $W$. The elbow can still move on a circle around the line from $S$ to $W$. Its position is the **swivel angle** $\psi$:

$$n=\frac{W-S}{\|W-S\|},\quad \hat e=\frac{(E-S)-\big((E-S)\cdot n\big)n}{\|\cdot\|},\quad \hat r=\frac{r-(r\cdot n)n}{\|\cdot\|},\quad \psi=\mathrm{atan2}\big(n\cdot(\hat r\times\hat e),\;\hat r\cdot\hat e\big)$$

$r$ is a reference direction. The radius of the circle comes from upper arm $U$, forearm $V$ and $D=\|W-S\|$:

$$\cos\alpha=\frac{U^2+D^2-V^2}{2UD},\qquad \rho=U\sin\alpha$$

**Three traps**
1. **Stretched arm:** $\rho\to0$, and $\psi$ has no meaning any more.
2. **Reference direction:** when $r$ is parallel to $n$, the formula fails. This happens somewhere for every choice (Elias and Wen 2024). A vertical $r$ is bad for a humanoid, because a hanging arm is vertical. Better: point it into the body.
3. **Gaps:** joint limits can cut the circle into separate pieces. In one published example only two pieces remain, together about 49° of 360° (Zhao et al. 2026). A search that starts in one piece never finds the other.

If the three shoulder axes and the three wrist axes each meet in one point, all this has a closed solution. With offsets (as on the reBot) we follow the elbow motion numerically.

## 3 New metrics

For a task $T$ (tool place **and** direction), $\Psi(T)$ is the set of swivel angles that respect the joint limits.

| Metric | Formula | Question |
|---|---|---|
| Best load | $P_{best}=\max_{\psi\in\Psi}P$ | What can the arm do if the controller chooses well? |
| Sure load | $P_{sure}=\min_{\psi\in\Psi}P$ | What is left when an obstacle decides about the elbow? |
| Freedom | $w$ = width of $\Psi$, number of pieces | How far can the elbow move away? |
| Reach | share of tasks with a non-empty $\Psi$ | Which tool directions are possible? |
| Stop | $d$ at the $\psi$ the controller uses | How far does the tool move after a stop signal? |

**Sample tasks, not joint angles.** Random joint angles would mix good and bad elbow positions by accident.

**Which elbow position?** Three rules to compare:
1. **Strong:** the $\psi$ with the best load.
2. **Safe middle:** joints far from their limits.
3. **Human-like:** the plane shoulder-elbow-wrist goes through a point at the head. Fitted to each person, this describes human reaching within about 1 to 6° (Kim et al. 2012, five persons, empty hand). A rule of least joint work was wrong by 11 to 43°. So "strong" and "human-like" are different, and a design study should report both.

## 4 First results for the reBot

We added an upper-arm yaw joint in the middle of the upper arm (±150°, 0.15 kg of housing), once with the small motor RS00 (14 N m) and once with the strong RS06 (36 N m).

![Load for the best and the worst elbow position, and the share of random poses reached](media/seven_joints.png)

**The elbow position decides the load** (480 tasks each, load moved with 2 m/s²):

| Load at the same tool pose, typical task | Worst elbow | Random elbow | Best elbow |
|---|---|---|---|
| reBot, 7 joints, RS00 | 2.7 kg | 4.3 kg | 5.8 kg |
| reBot, 7 joints, RS06 | 5.2 kg | 6.1 kg | 7.5 kg |
| OpenArm 2.0 | 9.5 kg | 10.8 kg | 13.2 kg |

*OpenArm: another work zone (0.25 to 0.5 m from the shoulder, all heights) and short-time torque. Do not compare it with the reBot or with its maker's payload of 4.1 kg with the arm stretched out.*

**Freedom:** in a typical task the elbow of the 7-joint reBot can swivel 91°; in two of three tasks more than 60°. OpenArm: 75°.

**Six against seven joints at the same tasks** (2,160 random places with random tool directions):

| | 6 joints | 7 joints, RS00 | 7 joints, RS06 |
|---|---|---|---|
| Tasks it can reach | 14 % | 28 % | 28 % |
| Load in 90 % of the shared tasks | 3.3 kg | 3.5 kg | **4.4 kg** |
| Load, typical shared task | 4.2 kg | 4.8 kg | **6.5 kg** |
| Weight added in the upper arm | – | 0.46 kg | 0.77 kg |

**What we learn**
1. The seventh joint is more than "extra weight". The free elbow gives back more load than the new motor costs, *if* the controller uses it.
2. The upper-arm yaw motor must be strong: with a bent elbow it carries the forearm and the load over the full length of the forearm.
3. The gain in reach is large because *any* tool direction was allowed. For a tool that always points down, it will be smaller.

*Limits of this test:* no collision check of the arm with itself, its table or a body; best of 24 random starts for each arm; the elbow motor's own inertia is simplified. The numbers are for load only, not yet for the stop.

## 5 What papers show

- **X2-N (2026):** 4 against 7 joints: arm +54 % heavier, worst-case payload −56 %, work space +124 %. The 7-joint arm is also longer.
- **RAIPAL (2026):** sized from human tests. Strong motors in the upper arm, light ones in the forearm. An elbow *linkage* lowers the shoulder inertia by 15 %.
- **Bagheri et al.:** tilting the shoulder base (20 to 25° up, 60 to 65° forward) gives more elbow freedom and a better common space for two hands. No torque was considered.
- **Tan et al. (2026):** real two-arm robot: following a human elbow angle costs about 10 mm hand error when the targets are fixed. The elbow rule must fade out near the stretched arm.
- **Shi et al. (2026):** a learned elbow rule is good, but a well-chosen constant angle was as good in one of their scores.
- **Kuhlemann et al. (2016, search summary):** the seventh joint raised the dexterity of one arm by about 17 %, but a good 6-joint arm was still better.
- Many humanoids on the market have 5 to 7 arm joints (*from web pages, not checked*).

## 6 The conflict with linkage and spring

| Idea | With the upper-arm yaw joint |
|---|---|
| Base-side elbow motor (type B) | **not possible** with a parallelogram: the yaw joint lies between base and elbow |
| Elbow motor on the upper arm after the yaw joint (type A, as in RAIPAL) | possible; smaller gain |
| Shoulder pitch spring | possible; but when the arm is raised sideways, the weight leaves the spring's plane |

So there are two families, and the search should treat them separately:

- **Family L (lifter):** 6 joints, base-side elbow motor, spring. Strong and simple.
- **Family H (humanoid):** 7 joints, strong upper-arm yaw motor, elbow linkage inside the upper arm. Reaches around things.

Comparing the best arm of each family at equal reach and price is a clear research question ([part 6](6-plan.md), H5).

## 7 Design variables for family H

| Variable | Range to try |
|---|---|
| Order of the shoulder joints | pitch-roll-yaw, yaw-pitch-yaw, roll-pitch-yaw |
| Tilt of the shoulder base | 0 to 40° up, 0 to 70° forward |
| Upper arm, forearm | 200 to 340 mm, 200 to 270 mm |
| Offset of the elbow | 0 to 60 mm |
| Order of the wrist joints | yaw-pitch-roll, yaw-roll-pitch |
| Seven motors | 17 types each |

Limits to use: human force and speed per axis (RAIPAL, table III) for a human-like arm, or the job of part 1 for a lifter. The arm must not hit the body.
