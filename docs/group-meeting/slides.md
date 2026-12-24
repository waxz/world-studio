# Simulator-in-the-Loop Co-Design of Robot Arms, Guided by System Identification

Group meeting, 12/22/2026, ZHANG WEI. This is the text version of the talk: check it here first, the PowerPoint follows it.
Pictures and animations are in `media/`. Everything marked *ours* is simulation; the scripts are in `tools/`, the data in `docs/design-validation/`.

**What changed from the last version**

| Your comment | Where |
|---|---|
| New ideas need an image, diagram or plot | Every slide except the title and Contents has one |
| Better title | Slide 1 |
| Less over-confident promise | Slide 3: what is shown, what is only expected |
| Diagram of the loop, two layers, as an optimization | Slides 4, 5 |
| Automatic research optimizer | Slides 7, 25 |
| Robot images, plots, GIFs; each metric with a running robot | Slides 8, 9, 10, 13 |
| Link length and mass, and length as a trade-off | Slides 23, 24 |
| More papers | Slides 5, 6, 7 |

---

## 1. Title

**Simulator-in-the-Loop Co-Design of Robot Arms, Guided by System Identification**

## 2. Contents

1. The idea: one loop, two layers
2. What other papers do
3. Our tests, with the robot running
4. Can we trust the simulator?
5. Searching for a better arm
6. Limits and next step

## 3. System identification may help design, not only control

Diagram: real drive → measure → identified model → (a) control, (b) mechanical design. Each block has a picture.

| | Picture | Already shown | Not shown yet |
|---|---|---|---|
| Control | ![](media/anymal.png) | M1: our one-motor model predicts new recordings. PACE (paper): walking without retuning | Our own policy on a real robot (M3, M4) |
| Mechanical design | ![](media/clo_fig1.png) | UR5e: friction **identified by others** improves our predicted stopping times (8 → 11 of 15 right) | That a design chosen this way is better **after it is built** |

This is a question, not a promise.

*ANYmal: our simulation of the PACE recording (Bjelonic et al., IJRR 2026). UR5e photo and friction: Clochiatti et al., Robotica 42(7), 2024, CC BY 4.0. Stopping times: UR5e User Manual SW 5.24.*

## 4. The simulator in the loop: two layers

```mermaid
flowchart LR
  subgraph M[Mechanical layer: outer loop]
    X[motor type, motor place, link length, link mass]
  end
  subgraph A[Algorithm layer: inner loop]
    P[controller gains, planner, policy]
  end
  X -- new body --> S[Simulator]
  P -- commands --> S
  S -- motion, torque --> P
  S -- payload, reach, stop, accuracy --> X
  R[Real drive] -- SysID --> S
```

- **Mechanical layer** (slow): changes the body.
- **Algorithm layer** (fast): finds a good controller for that body.
- **SysID** keeps the simulator close to the real parts.

Papers: Dinev et al. 2022 (legged robots: motion planning inside, design outside); Stackelberg PPO, ICLR 2026 (the body leads, the controller follows); Bahari et al. 2026 (structure and actuators of heavy arms).

## 5. Written as an optimization problem

> choose the body **x** and the controller **c**
> to improve **payload, reach, stopping path** (several goals, so there is no single best: a Pareto front)
> so that: the arm bends no more than today; is no heavier; is no harder to push by hand; holds its own weight at the rated torque as often as today

| Variable | Values in our search |
|---|---|
| Motor type (shoulder, elbow, wrist) | 18 real motors, datasheet values |
| Motor place | at the joint, or moved toward the base |
| Link length | 0.7 to 1.4 × today |
| Link mass (wall thickness) | 0.5 to 2 × today |

![mechanisms](media/hd_Joint_Mechanisms.png)
*Design variables of a heavy electric arm: Bahari, Barjini, Mattila 2026, Fig. 1, CC BY 4.0. They search link lengths, linkages and motors together with NSGA-II, and update the motor weight until it is consistent.*

Also: Kawaharazuka et al. 2026: joint order and link lengths of 6- and 7-axis arms, goals reachability and joint torque, 20,000 trials.

## 6. Three design ideas from papers

| Move the motors | Test by hitting it | Let agents change the body |
|---|---|---|
| ![](media/athena_remote.png) | ![](media/athena_pend.png) | ![](media/d2c_designs.png) |
| AthenaZero 2026: elbow by belt, wrist motors at the elbow, finger motors in the torso | Pendulum impact: mass felt 0.83 kg, against 3.3 kg for a Franka FR3 | Debate2Create 2026: a design agent and a control agent argue, the simulator decides |

*Figures: Morgan et al. 2026 (Figs. 3, 5), Qiu and Cygan 2026 (Fig. 4), CC BY 4.0.*

## 7. From manual design to an automatic search

| Today: manual | Next: automatic |
|---|---|
| A person changes one thing, runs the benchmark, compares, tries again | A program proposes many designs; the same benchmark decides what to keep |

```mermaid
flowchart LR
  P[Propose a change] --> S[Simulate] --> T[Benchmark] --> Q{better?}
  Q -- yes --> K[keep, write down why] --> P
  Q -- no --> D[discard] --> P
```

![auto-robotist](media/autorob.png)
*Auto-Robotist 2026 (Wang et al., Fig. 2, CC BY 4.0): the agent also keeps a library of what it learned.*

- **autoresearch** (Karpathy, 2026): an agent changes one file, runs a 5-minute experiment, keeps the change only if the number improves.
- **A warning, RoboBuilder** (Nehme et al. 2026): with a simulator built from public data, **0 of 15** designs worked on the real course. After the simulator learned from measurements, **73 %** of the simulated passes (levels 1 and 2) worked. *The search is only as good as the simulator.*

## 8. Design tests 1: torque and payload

| Torque budget | Payload over the reach |
|---|---|
| ![](media/torque.gif) | ![](media/payload.gif) |
| Own weight against rated (continuous) and peak (seconds) torque. Stretched out, the shoulder is above its rated torque | The load the motors can move, in 300 poses. Far out it is small |

## 9. Design tests 2: pushing by hand and stopping

| Back-drivability | Safe stop |
|---|---|
| ![](media/backdrive.gif) | ![](media/stop.gif) |
| Motors off. The push grows until the friction gives way: simulation and calculation agree | Full brake from 2.5 m/s, slow motion. Today 161 mm, optimized 128 mm |

## 10. Control tests

| Repeatability | Path tracking | Push test |
|---|---|---|
| ![](media/repeat.gif) | ![](media/track.gif) | ![](media/push.gif) |
| 12 returns to one point: 0.44 mm | A square of straight lines: up to 2.8 mm off | 8 N: hold the position, or be soft |

With an unknown 0.1 kg load and late, noisy, rounded sensors.

## 11. Trust test 1: published robots, datasheet values only

![](media/cut_parol6.png) ![](media/cut_rebot_dm.png) ![](media/cut_fr3.png) ![](media/cut_ur5e.png) ![](media/cut_openarm.png)

| | PAROL6 | reBot DM | Franka FR3 | UR5e | OpenArm (peak) |
|---|---:|---:|---:|---:|---:|
| Published payload (kg) | 0.5 | 1.5 | 3.0 | 5.0 | 6.0 |
| Predicted (kg) | 0.7 | 1.2 | 2.9 | 7.1 | 4.0 |

Within 25 %: payload 3 of 8, mass felt 3 of 5, UR5e stopping times 5 of 15, back-drive 0 of 1. **Not good enough.**

## 12. The UR5e data: who measured what

**We did not identify the UR5e's motors.** We reused a published identification and tested if it improves a design number.

![](media/clo_fig1.png) ![](media/clo_fig11.png)
*Real UR5e; measured (orange) and modelled (blue) motor current. Clochiatti et al. 2024, Figs. 1 and 11, CC BY 4.0.*

| Published data | Where it comes from | What we did |
|---|---|---|
| Link size, mass, torque limit | Universal Robots: official robot model (`ur_description`) | Used as it is |
| Motor and gear inertia, friction | Clochiatti, Scalera, Boscariol, Gasparetto 2024: a real UR5e, two test motions, position, speed and motor current from the robot's own interface (RTDE); fitted by least squares on one motion, checked on the other | Used as it is |
| Stopping times | UR5e user manual: graphs for joints 1 to 3, different loads, speeds and arm positions | Read 15 values by eye; only to compare |

Where we did identify ourselves: M1 (one motor) and the PACE fit of ANYmal's 12 joints. For the reBot arm in this talk: not yet, datasheet values only.

## 13. Trust test 2: add the published friction

![](media/ur5e.gif)

| Our prediction uses | Within 25 % | Typical (median) error |
|---|---:|---:|
| Datasheet torque only | 5 of 15 | 40 % |
| + joints that hold still have limits too | 8 of 15 | 25 % |
| + published friction and motor inertia (**nothing fitted by us**) | **11 of 15** | 22 % |

- Still wrong: 4 of the 5 shoulder stops. In reality the shoulder stops faster.
- Our own one-value fit gave 37 N m. Published friction: about 15 N m (Clochiatti), 21 to 36 (Gnad and Carricato, IEEE Access 2026, range from the listing, full text not read). So our value also hides other errors.
- **Correction:** the earlier version said "4 → 12 of 14 after identifying one value". Part of that came from the holding-joint limit, not from identification.

## 14. What is a contact model?

A contact model answers four questions in each simulation step. Ours answers mainly the second one.

| Part | MuJoCo | PhysX (Isaac Sim) | Ours |
|---|---|---|---|
| 1 Where do bodies touch? | All shapes checked | All shapes checked | One point and direction, set by us |
| **2 How hard?** | Soft constraint; a spring with a special setting | Rigid, or a spring (compliant) | **Spring: force = stiffness × depth** |
| 3 Friction | Yes | Yes | No |
| 3 Energy loss | Damping | Bounce value or damping | Optional damping, 0 until measured |
| 4 Solve all together | All contacts together | All contacts, step by step | One contact alone, in small steps |

- **Ours is a contact force law,** not a full contact model. Good for one clear push or hit, and a large time step.
- **Use MuJoCo or Isaac contact** for grasping, sliding, or many contacts, with the measured stiffness.

**Robot marks in the deck:** QDD (reBot, 9:1) on slides 8 to 10, 16, 23 to 27; GEARED (UR5e, UR10e, Denso) on slides 12, 13, 17 to 20. Slide 21 explains what carries over.

## 15. Contact force: what the simulators give us

Engine contact keeps bodies apart. A design test needs a physical force on a hand. (Chart in the deck: force over time, 2 ms step.)

| Model | Strong | Weak for our tests |
|---|---|---|
| MuJoCo, default | Stable and fast | Force depends on mass, not on the material |
| MuJoCo, spring setting | A real spring, all poses | Units must be converted; needs a small step |
| PhysX, rigid | Very fast, many robots | Overlap removed at once: objects can fly away |
| PhysX, compliant | Real spring in N/m | Needs contact shapes; not measured by us |
| Hydroelastic (Newton, Drake) | Smooth, contact area | Stiffness per area, not the N/mm of the standard |

Not a mistake of the engines: they are made for walking and grasping.

*Le Lidec et al., T-RO 2024; Acosta et al., RA-L 2022; Zhou et al., arXiv 2610.41857; MuJoCo, PhysX 5.4.1 and Isaac Sim documentation. Details: `docs/contact-models.md`.*

## 16. Our contact force: a hand as a spring

We compute the force from the contact depth and apply it in each simulation step. The hand: 75 N/mm, 0.6 kg (ISO/TS 15066); free, trapped or pushing.

| Worst error of the peak force (24 poses, 2 ms) | Free hand | Trapped hand |
|---|---:|---:|
| MuJoCo, default | −77 % | −53 % |
| MuJoCo, stiff | +59 % | +332 % |
| MuJoCo, spring setting | +9 % | +2 % |
| **Ours** | **−0.1 %** | **−0.2 %** |

| Median force on a hand, 0.25 m/s | Today | Optimized |
|---|---:|---:|
| Hit, free hand | 35 N | 37 N |
| Trapped hand | 47 N | 51 N |

- The optimized arm carries 17 % more and stops 21 % shorter, but presses a trapped hand 7 % harder. The search did not know this number.
- **Not shown yet:** our own measured contact, or the same test in Isaac. One contact point, no friction.

## 17. Two real datasets of contact force

One for a single hit, one for pressing. Others measured both; we only use the data.

![](media/ur10e_hit_setup.png)
*Real test bench: UR10e and the force device (left on the table), a later test in the same lab. Rustler et al., Adv. Intell. Syst. 2026, Fig. 2 (arXiv 2409.20184), CC BY 4.0, cropped. The deck also shows the real
52 s force record of the second paper. The photos in the two dataset papers are not openly licensed, so they are not copied.*

| | Svarny et al., ICRA 2021, Prague (arXiv 2009.01036) | Pham and Pham, 2019, Singapore (arXiv 1909.04313) |
|---|---|---|
| Their goal | Safety: how hard does a robot hit a person? | One force controller that is stable on every surface |
| Experiment | The arm moves down and hits a device with a known spring (75 N/mm) once | The arm presses with 5 N and slides over foam, paper, steel, aluminium, carton |
| Robot | UR10e (also a KUKA iiwa, not used here) | Denso VS-060, controlled by position |
| Force sensor | Device on the table, 1,000 values per second | Sensor at the wrist, 125 values per second |
| Measured | 7 distances, 5 heights, 5 speeds, 3 repeats | 52 s over 5 materials, 3 controllers |
| We use | 453 hits; public dataset | Force and height curves, read from the figure |
| It tests | The contact, and the motors after 15 ms | Contact, robot and controller together |

## 18. Real single hits on a known spring

A real UR10e hits a force device once: known spring, 1,000 values per second (Svarny et al. 2021, arXiv 2009.01036, public dataset, 453 hits, 151 conditions). Charts in the deck: one whole hit; predicted against measured peak force.

| Contact and motors identified from 2 hits, 149 conditions predicted | Force after 2 ms | Error, first 15 ms | Peak within 25 % |
|---|---:|---:|---:|
| Real robot | 68 N | | |
| MuJoCo, default | 166 N | 52 % | 125 of 149 |
| MuJoCo + stiffness | 70 N | 8 % | 146 of 149 |
| **Our contact** | 73 N | 12 % | **146 of 149** |

- **First 15 ms, the contact:** ours follows the real force. The default jumps.
- **After 15 ms, the motors:** our simple motor model is wrong here. Over 75 ms the curves differ by 29 % (default 33 %), and the peak comes about 18 ms too late.

## 19. Study case: pressing on a surface

A real Denso arm presses with 5 N (Pham and Pham, arXiv 1909.04313, Fig. 7). **Normal pressing: one first peak, then a steady 5 N. A badly tuned controller bounces.** Charts in the deck: both controllers of the
real robot on aluminium; steady pressing on hard paper, real against our contact (first peak 6.6 N real, 8 N ours, then both 5 N).

| Bouncing on aluminium | Right state, 5 surfaces | Peak force | Between hits |
|---|---:|---:|---:|
| Real robot | | 16 N | 0.33 s |
| MuJoCo, default | 3 of 5 | 78 N | 0.49 s |
| Our contact, stiffness only | 5 of 5 | 15 N | 0.19 s |
| **Our contact + robot identified** | 5 of 5 | 15 N | **0.31 s** |
| MuJoCo + same values | 5 of 5 | 15 N | 0.32 s |

- **More realistic: the measured stiffness.** With it, MuJoCo and our contact give the same answer.
- **SysID closes the gap:** delay and bending of the robot, found on steel only, also predict aluminium.
- **Bouncing is a controller problem,** not normal contact. The next slide explains it.

*Tool mass assumed 10 kg; it changes the MuJoCo default strongly. Details: `docs/contact-models.md`, section 5a.*

## 20. Why a badly tuned arm bounces

It hits every 0.3 s: the controller corrects the force, but the robot reacts too late. (Charts in the deck: one cycle of force and tool height; time between hits against delay.)

1. **Touch:** the force rises above the 5 N goal.
2. **Too late:** "go back" comes about 64 ms late, so the force reaches 15 N.
3. **In the air:** the tool goes back too far. Force 0 N.
4. **Down again:** no force, so the controller moves down until the next hit.

| Robot delay (simulation) | 32 ms or less | 40 ms | 48 ms | 64 ms (identified) | 80 ms |
|---|---:|---:|---:|---:|---:|
| Time between hits | no bouncing | 0.19 s | 0.23 s | 0.31 s | 0.41 s |

The delay sets the time. Tool mass 3 to 30 kg: still 0.30 to 0.31 s.

## 21. Does this fit our QDD arm?

The last tests used arms with 100:1 gears and a force sensor. Ours has 9:1 drives and uses motor current.

| | reBot (QDD) | UR5e |
|---|---:|---:|
| Gear ratio | 9:1, 10:1 | about 100:1 |
| Mass a hand feels | **0.45 kg** | 11 kg |
| Part from the motors | 15 % | 88 % |
| Push to move it, power off | 2.4 N | 22 N |
| Force is felt by | motor current | tool sensor |

| Measured force error on moving tissue (arXiv 2410.03086) | 2.5 N | 5 N | 10 N | 15 N |
|---|---:|---:|---:|---:|
| UR3e | 2.1 N | 4.3 N | 5.4 N | 7.0 N |
| 6:1 QDD tool | 0.6 N | 0.8 N | 1.1 N | 0.9 N |

- **Carries over: the contact.** The same pendulum on a QDD arm and on a Franka gives nearly the same contact stiffness (3 to 13 % apart).
- **Does not carry over: the drives.** The 64 ms delay, the friction, the push of the motors and the 0.3 s bouncing belong to those robots. For our arm we must identify our own QDD drives.

## 22. Our benchmark: define, measure, check

The single metrics are known. We found no other work with the full chain: define → simulate → check → optimize.

| Metric | Definition | Simulation = definition | Against real published data |
|---|---|---:|---:|
| Hand push | Drives off: the smallest push on the tool that moves a joint | within 0.02 % | 0 of 1 |
| Safe stop | Arm stretched out, tool at 1 m/s: brake time and path | within 3 % | 11 of 15 |
| **Hand force** | Tool presses a trapped hand (75 N/mm): peak force | within 0.2 % | **Franka 9 of 10; UR10e 76 of 151** (146 of 149 after identifying two hits) |

| reBot arm | Today | Optimized | Change |
|---|---:|---:|---:|
| Stop path | 26 mm | 20 mm | −21 % |
| Hand push, hard direction | 6.0 N | 6.2 N | same |
| Hand force, trapped | 47 N | 51 N | +7 % |

Test them together: the search improved the stop, but the hand force, which it did not see, became a little worse.

*Pass: within 25 %. Franka forces: Kirschner et al., arXiv 2203.02706. Related: Gingras et al. 2025, TinyARM-X 2026, Vemula et al. 2018, ISO 10218-1. Details: `docs/design-metrics.md`.*

## 23. What we can change on the arm

| Motor type | Motor place | Link length | Link mass (wall) |
|---|---|---|---|
| 18 motors (peak torque against weight) | ![](media/cut_place.png) | ![](media/cut_length.png) | thin or thick tube |
| More torque, but heavier | Elbow motor to the shoulder: lighter arm, but a belt | +40 %: reach +23 %, stop 2.1 × longer, bends 2 × more | Half the wall: −15 % arm weight, bends 2 × more |

## 24. Link length is a trade-off

Same motors, only the links change.

| Short (0.7 ×) | Today | Long (1.4 ×) |
|---|---|---|
| ![](media/ws_short.png) | ![](media/ws_today.png) | ![](media/ws_long.png) |

Colour: the load the arm carries there (light: 1 to 2 kg, dark: more than 4 kg).

| Link length | 0.7 | 0.8 | 0.9 | 1.0 | 1.1 | 1.2 | 1.3 | 1.4 |
|---|---:|---:|---:|---:|---:|---:|---:|---:|
| Workspace, empty hand (m³) | 0.75 | 0.88 | 1.05 | 1.24 | 1.42 | 1.65 | 1.91 | 2.19 |
| Workspace with 2 kg (m³) | 0.75 | 0.88 | 1.05 | 1.24 | 1.33 | 1.36 | 1.42 | 1.49 |

- **Shorter** is not simply better: −30 % length loses 40 % of the workspace.
- **Longer** is not simply better: +40 % length gives +77 % workspace, but only +21 % with 2 kg, and the arm bends twice as much.
- So reach is a **requirement** in the search: a new arm must reach as far as today's.

## 25. The automatic search, running

![](media/optimizer.gif)

- 3,840 simulated designs, about one minute on one PC. NSGA-II: a population of designs, the good ones are mixed and changed.
- It covers 2.5 times more of the trade-off space than random search with the same number of designs.

## 26. The result, and two warnings

| | Today | Optimized | |
|---|---:|---:|---|
| Payload (kg) | 2.5 | 2.9 | +17 % |
| Stopping path from 1 m/s (mm) | 26 | 20 | −21 % |
| Reach (m) | 0.79 | 0.79 | same (required) |
| Arm weight (kg) | 4.8 | 4.8 | same (limit) |
| Bending under load | 1.00 | 0.86 | −14 % |

What it changed: elbow motor moved to the shoulder; upper arm 8 % shorter and thicker; forearm 8 % longer and thinner; smaller elbow and wrist motors.

**Warning 1: it uses what we forget.** Without limits on weight and hand-pushing it "won" with bigger motors: +34 % arm weight, more than 2 × harder to push.
**Warning 2: it believes the datasheet.** With wrong motor values (up to 25 %), the shorter stop survives in 200 of 200 cases, the higher payload only in 146 of 200. This is where SysID is needed.

## 27. The algorithm layer: tune the controller for each body

Largest error from a straight path (mm), position gain × speed gain.

- Today's arm: 3.4 → 1.5 mm after tuning.
- Optimized arm: 2.5 → 1.8 mm after tuning.
- So bodies must be compared **after** tuning: with the old gains the optimized arm looks better at tracking; after tuning, today's arm is slightly better.

## 28. Limits and next step

| Limits | Next |
|---|---|
| No design was built or measured by us | 1. Measure one real drive (friction, inertia, delay, play) |
| Link mass and bending use a simple tube model | 2. Put the identified values into the search |
| Heat, gear life, hands are not in the model | 3. Search again: does the best design change? |
| The two layers are still tuned one after the other | 4. Build one changed link, and compare with the prediction |

## Backup

A. The same measured values answer both questions (table). B. Steppers against MIT drives. C. How much gear play is allowed?

## Sources

| Paper | Used for | Figure licence |
|---|---|---|
| Bahari, Barjini, Mattila 2026, arXiv 2610.36996 | co-design as bilevel optimization | CC BY 4.0, shown |
| Kawaharazuka et al. 2026, Advanced Robotics, arXiv 2601.02704 | link lengths and joint order, many goals | not shown |
| Dinev et al. 2022, arXiv 2103.04660 | design outside, motion inside | not shown |
| Stackelberg PPO, ICLR 2026, arXiv 2603.15388 | body leads, controller follows | not shown |
| Morgan et al. 2026 (AthenaZero), arXiv 2609.19194 | moved motors, impact test | CC BY 4.0, shown |
| Qiu and Cygan 2026 (Debate2Create), ICML, arXiv 2510.25850 | design and control agents | CC BY 4.0, shown |
| Wang et al. 2026 (Auto-Robotist), arXiv 2605.25832 | agent with memory | CC BY 4.0, shown |
| Nehme et al. 2026 (RoboBuilder), arXiv 2611.23855 | simulator learned from real runs | not shown |
| Zhang et al. 2025, arXiv 2510.08368 | co-design helps only when the body does not fit the task | not shown |
| Karpathy 2026, github.com/karpathy/autoresearch | keep-or-discard loop | not shown |
| Clochiatti et al. 2024, Robotica 42(7), doi 10.1017/S0263574724000833 | UR5e friction and motor inertia | CC BY 4.0, shown |
| Gnad and Carricato 2026, IEEE Access | second set of UR5e friction values (range only) | not shown |
| Bjelonic et al. 2026 (PACE), IJRR, arXiv 2509.06342 | identification for control | our own simulation shown |
| Le Lidec 2024 (2304.06372), Acosta 2022 (2110.00541), Zhou 2026 (2610.41857) | contact models and their errors | not shown |
| Kirschner et al. 2022 (2203.02706); Pham and Pham 2019 (1909.04313) | measured hand forces; force control on four materials | numbers only |
| Gingras 2025, TinyARM-X 2026 (2611.24554), Vemula 2018 | related metrics | not shown |
| Rustler et al. 2026 (2409.20184) | photo of the UR10e test bench | CC BY 4.0, shown |
| Svarny et al. 2021 (2009.01036) | 453 measured hits of a UR10e, public dataset | our own charts of the data |
| ISO/TS 15066 hand values, as printed in arXiv 2311.13814 | hand spring, mass and force limit | not shown |
| UR5e user manual SW 5.24 | published stopping times | values read from graphs |
