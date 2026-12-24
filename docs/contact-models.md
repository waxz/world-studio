# Contact models for hand-push and safe-stop tests: what MuJoCo and Isaac offer, and what we add

Date: 2026-12-22. Code: `robotnode/contact.py`; study: `tools/contact_study.py`, `tools/force_contact_study.py`, `tools/contact_design.py`; numbers: `docs/design-validation/contact.json`, `force_contact.json`, `contact_design.json`.

## 1. Short answer

- Contact in MuJoCo and PhysX is made to keep bodies apart in a stable way. It is good for walking and grasping. By default its peak force is **not** a physical number.
- For a design test we need a physical number: how hard does the arm press on a hand? The hand is a spring with a published stiffness (ISO/TS 15066: 75 N/mm, 0.6 kg).
- We compute that spring force ourselves and apply it to the arm in every simulation step. On the reBot arm at 2 ms the peak force is within **0.2 %** of the exact answer of the same spring.
- **MuJoCo can do it too**, with one special setting (section 4). An earlier version of this file said that it must be tuned for each pose. That was wrong.
- **Against reality:** the same spring rule predicts forces measured by others on a real Franka arm with 8 % typical error (section 6). We measured nothing ourselves.

## 1b. What a contact model is, and what ours is

A contact model turns "these bodies touch" into forces, in every simulation step. It has four parts:

| Part | Question | MuJoCo | PhysX (Isaac Sim) | Ours (`robotnode/contact.py`) |
|---|---|---|---|---|
| 1. Detection | Where do the bodies touch, in which direction, how deep? | All shapes | All shapes | One point and one direction, set by the user; depth along that line |
| 2. Normal force | How hard are they pushed apart? | Soft constraint; a plain spring with a special setting | No overlap allowed, or a compliant spring | `F = k d (1 + loss d')`, never pulling |
| 3. Friction and loss | Sideways force? Lost energy? | Friction cone; damping | Coulomb friction; restitution or damping | No friction; `loss` optional, 0 until measured |
| 4. Solver | How do all contacts act together on the robot? | One optimization for all contacts | Iterations over the contacts | One contact alone, solved in small steps with the arm's apparent mass; the mean force goes to the engine |

**So ours is a contact force law (part 2), applied from outside. It is not a full contact model** and does not replace MuJoCo's or PhysX's.

| Evaluation | Result |
|---|---|
| Numbers | Right: within 0.2 % of the exact spring at 2 ms |
| Reality, geared arms | As good as MuJoCo with the same stiffness: 146 of 149 UR10e hits, after identifying two |
| Reality, QDD arm | Only indirect: one pendulum test. Not validated for a motor-current-controlled QDD arm |
| Missing | Shapes, friction, sliding, several contacts |

**Different robots are fine for different questions.** The contact is tested on any robot. Values of the drives (delay, friction, inertia, push of the motors) belong to the robot they were measured on, so every
experiment slide is marked QDD or GEARED.

## 2. Existing models

| Model | How it works | Strong | Weak for our tests |
|---|---|---|---|
| **MuJoCo**, default `solref` | A soft constraint. The user gives a time constant, not a stiffness | Stable and fast at coarse steps; one solution always exists | Force depends on the masses in contact and not on the material. Le Lidec et al.: the added compliance has no physical purpose. Acosta et al.: longer contacts with lower peak force than other simulators |
| **MuJoCo**, direct `solref` | Stiffness and damping given, per unit of mass | Elastic contact possible; MuJoCo's own advice for identification. With a very low impedance it is a plain spring in every pose | Not N/mm: must be converted. With the usual high impedance the force changes with the arm's pose |
| **PhysX** (Isaac Sim), rigid | Bodies may not overlap; an overlap is removed at once | Very fast, many robots | NVIDIA's guide: bodies that start overlapping may "explode"; a speed limit is the remedy. Zhou et al.: a false 2 cm overlap threw a can at up to 22 m/s |
| **PhysX**, compliant | A spring and damper in the material, solved implicitly; a real force spring by default | Physical units (N/m) | Needs contact shapes; the guide says it works best when contact points change little. Accuracy at a coarse step: **not measured by us** |
| **Newton in Isaac Sim**, hydroelastic | Pressure over a contact area | Smooth; good for grasping | Needs a distance field for each shape; stiffness in N/m³, not the N/mm of the safety standard |
| **Drake**, hydroelastic and SAP | Pressure field; compliant contact as a convex problem | Physical stiffness, strong theory | A different simulator. CENIC paper: the convex form does not easily take other laws such as Hertz or Hunt-Crossley |
| **Hunt-Crossley** in human-robot safety work | Spring and damper with no force jump at first touch | Close to tissue; used with ISO/TS 15066 before | Usually a separate calculation, not part of an arm simulator |

A 2026 study (*Actuators* 15, 165; only the search summary was read) reports that the standard's two-mass model with a fully inelastic impact gave too little force against measurements.
So the elastic case, which we use, is the more careful choice, but it is not validated either.

## 3. Our contact force

The hand is a mass on a line behind a spring. The force pushes the arm and the hand apart and never pulls. The hand can be free (0.6 kg), trapped (fixed), or pushing with a given force.

- **No sudden jump:** the contact starts when the two touch, at zero force. There is no overlap to remove.
- **Right at a coarse step:** a hit lasts 6 to 12 ms, so only 3 to 6 steps. We take the arm's apparent mass, solve the hit in small steps *inside* each simulation step, and apply the mean force.
- **One physical number:** 75 N/mm, for every pose and time step.
- **In the program:** the `disturb` task takes `contact: {k, m, loss, press, speed, gap}` and reports the peak force, depth and impulse. Damping (`loss`) is 0 unless given, because the standard has no value for it.

## 4. Test on the reBot arm

24 random poses and directions, tool speed 0.25 m/s, drives at zero torque. Exact: the same spring with a 0.02 ms step (it agrees with the ISO equation within 0.3 %).
Error of the peak force, **median (worst)**, at the project's 2 ms step:

| Contact | Free hand | Trapped hand |
|---|---:|---:|
| MuJoCo, default | −75 % (−77 %) | −47 % (−53 %) |
| MuJoCo, as stiff as its rule allows (2 steps) | +51 % (+59 %) | +217 % (+332 %) |
| **MuJoCo, plain spring (low impedance), one setting** | +9 % (+9 %) | +1 % (+2 %) |
| MuJoCo, usual high impedance, tuned once for the middle pose | +9 % (+15 %) | +2 % (+45 %) |
| MuJoCo, usual high impedance, tuned again for each pose | +9 % (+9 %) | +2 % (+3 %) |
| Ours, simple (without the solve inside the step) | +9 % (+9 %) | +1 % (+2 %) |
| **Ours** | **0 % (−0.1 %)** | **−0.1 % (−0.2 %)** |

- MuJoCo **can** be right: as a plain spring at 0.5 ms it is within 0.4 % in every pose, with one setting. Its default was never meant to be a hand.
- So our gain is only this: right at a coarse step, no shapes needed, and the same code for each simulator.
- Two balls that overlap by 5 mm at rest: MuJoCo's stiff setting pushes with 146 N (median), its default with 6 N, ours with 0 N.

## 5. Study case: pressing on a surface with force control

### 5a. Against real recorded forces

**Data.** Pham and Pham (arXiv 1909.04313, Fig. 7): a real Denso arm presses with 5 N and slides over foam, hard paper, steel, aluminium (two patches) and carton. We took the measured force and height
curves from the vector lines of the figure (`docs/design-validation/data/pham2019_fig7.json`, controller CLf1). The figure keeps only part of the points. On the soft surfaces the arm is stable;
on steel and aluminium it bounces about three times a second.

**The bouncing is not normal pressing.** This controller (CLf1) was tuned for foam only. The paper's own controller (CCSf) in the same figure touches aluminium with one peak of 13 N and then holds a steady 5 N.
We use the bouncing case because it is a hard test for the simulation.

**Rules**, written in `protocol.yaml` before the run (we had looked at the curves): the main controller gain comes from the falling speed in the air (4.9 mm/s, no contact involved); the second gain is
tuned on paper and carton only, for each contact model on its own; steel and aluminium are predicted. Tool: `tools/force_dataset.py`.

| | Right state, 5 surfaces | Peak on steel | Peak on aluminium | Time between hits, steel / aluminium |
|---|---:|---:|---:|---:|
| **Real robot** | | 16.6 N | 16.0 N | 0.34 / 0.33 s |
| MuJoCo, default | 3 of 5 | 78 N | 78 N | 0.49 / 0.49 s |
| MuJoCo, stiff | 3 of 5 | 296 N | 296 N | 1.5 / 1.5 s |
| MuJoCo + measured stiffness | 5 of 5 | 19.5 N | 15.5 N | 0.22 / 0.20 s |
| Our contact, measured stiffness | 5 of 5 | 19.1 N | 15.2 N | 0.22 / 0.19 s |
| **Our contact + robot identified on steel** | 5 of 5 | (fitted) 16.4 N | **14.5 N** | (fitted) 0.33 / **0.31 s** |
| **MuJoCo + the same values** | 5 of 5 | (fitted) 16.6 N | **14.7 N** | (fitted) 0.34 / **0.32 s** |

- **First result:** with the measured stiffness the force is right within 17 %, but the hits come 33 to 42 % too fast.
- **Second step, added after seeing this:** two values of the robot, found on steel only: a total delay of 64 ms (the paper gives 36 ms for the joint control alone) and a bending of the robot of
  80 N/mm in series with the surface. On aluminium, which was not used, the force is then within 9 %, the time between hits within 5 %, and the height swing within 16 %.
- **MuJoCo with the measured stiffness and our contact are equally good.** The data do not prefer one of them.
- MuJoCo's default depends strongly on the tool mass, which is not published: 11 N at 2 kg, 78 N at 10 kg (used here), 234 N at 30 kg.
- **Correction:** an earlier version guessed the controller gain, about twice too high, and got 3 of 4 surfaces right.
- Limits: one robot, one controller, points read from a figure. The two robot values are the best fit; they were not measured separately. The paper does not say if its stiffness values already include the
  robot's bending.

### 5a-2. Against real single hits

The experiment above tests contact, robot and controller together. A single hit is a cleaner test of the contact.

**Data.** Svarny, Rozlivek, Rustler and Hoffmann (arXiv 2009.01036, public dataset): a real UR10e moves straight down on a force device (75 N/mm spring plus a damping pad) at 0.2 to 0.4 m/s, at 7 distances and
5 heights. 151 conditions below the device's 500 N limit, 453 hits, 30 of the conditions with 1 kHz force curves. The arm's posture is taken from the robot's own log. Rules: `protocol.yaml`, round 6. Tool: `tools/hit_dataset.py`.

**First result, nothing fitted, the motors coasting:** the simple rule `F = v sqrt(k m)` with 75 N/mm gets 76 of 151 peaks within 25 % and is 25 % too low (46 % too low near the base). The arm leaves the spring after
about 13 ms; the real one pushes for 22 to 53 ms. **The motors keep pushing.**

**Second step, added after seeing this:** contact stiffness, drive stiffness and reaction time from **two** hits; the other 149 conditions are predicted.

| | Force after 2 ms | Error in the first 15 ms | Peak within 25 % | Typical peak error |
|---|---:|---:|---:|---:|
| Real robot | 68 N | | | |
| MuJoCo, default | 166 N | 52 % | 125 of 149 | 11 % |
| MuJoCo, stiff | 135 N | 312 % | 0 of 149 | 540 % |
| MuJoCo + stiffness (59 N/mm) | 70 N | 8 % | 146 of 149 | 11 % |
| Our contact (61 N/mm) | 73 N | 12 % | 146 of 149 | 11 % |

- **MuJoCo's default jumps at the first touch; the real force rises smoothly.** The rise is a property of the contact: in the first 8 ms its slope is the same at every distance.
- The default still finds many peaks, because on this robot the motors set the peak.
- MuJoCo with the measured stiffness and our contact are equally good again.
- **Weak point:** our drive model is simple. Over the first 75 ms the curves differ by 29 %, and the time of the peak by 18 ms.
- Limits: the first-15-ms measure was chosen after seeing the curves. The record starts at about 25 N, so the very first part is not seen. The rotor inertia of joint 3 is taken from the UR5e.
- A mistake we found: the log lists the elbow first and the base third. With the wrong order the arm had a wrong posture. Now the tool is within 3 mm (sideways) of the logged place.

### Why the hits come every 0.3 s

It is a cycle of the controller (a limit cycle), not a vibration of the metal. The tool touches; the force passes 5 N; the command to go back acts about 64 ms late, so the force reaches about 15 N; the tool
then goes back too far and leaves the surface; without force the controller moves it down again. Tool: `tools/bounce_cycle.py`, numbers: `bounce_cycle.json`.

| | In contact | In the air |
|---|---:|---:|
| Real robot, steel / aluminium / aluminium 2 | 0.18 / 0.18 / 0.17 s | 0.16 / 0.15 / 0.14 s |
| Simulation, aluminium | 0.18 s | 0.14 s |

| Changed in simulation (aluminium) | Time between hits |
|---|---|
| Delay 40 → 64 → 80 ms | 0.19 → 0.31 → 0.41 s; no bouncing at 32 ms or less |
| Tool mass 3 → 30 kg | 0.30 → 0.31 s |
| Surface 40 → 80 N/mm | 0.30 → 0.33 s; no bouncing at 20 N/mm or less |
| Controller gain × 0.75 → 1.25 | 0.29 → 0.34 s; no bouncing at half the gain |

A 10 kg mass on the same spring would swing in 0.11 s, three times faster. So the delay mainly sets the time, and stiffness and gain decide if the arm bounces at all. The real times are read from the corners of
the figure's curve, so they are good to about 0.01 to 0.02 s. The causes were tested in simulation only.

### 5a-3. What carries over to a quasi-direct drive (QDD) arm

The Denso, UR10e and Franka have gears of about 100:1; the UR and the Denso feel force with a sensor at the tool. The reBot arm has 9:1 and 10:1 drives and controls force with the motor current.

| Median over 300 poses (`tools/drive_compare.py`) | reBot | UR5e |
|---|---:|---:|
| Mass felt at the tool | 0.45 kg | 10.9 kg |
| Share of it from the rotors | 15 % | 88 % |
| Push that moves the unpowered arm | 2.4 N | 22 N (friction of joints 1 to 3 only) |

- **Carries over: the contact.** Morgan et al. (arXiv 2609.19194) hit a QDD arm (5:1 to 10.6:1) and a Franka with the same pendulum. From their measured impulse and peak force we estimate the contact stiffness:
  121 and 139 N/mm with the stated 1 kg pendulum, 90 and 88 N/mm with 0.57 kg, which fits the speeds in their figure better (`tools/pendulum_check.py`). With the Franka's stiffness and the QDD arm's measured
  impulse, its peak force is 122 to 133 N; measured: 124 N. Without the measured impulse the prediction is 29 to 40 % too high, because the QDD arm's soft hand loses more energy.
- **Does not carry over: the drives.** Delay, friction, bending, and how hard the motors keep pushing belong to those robots. The bouncing every 0.3 s too.
- **A test that failed.** arXiv 2410.03086 publishes force curves of a 6:1 QDD tool on moving tissue (its loop uses a force sensor and commands motor current). We tried to predict its force error
  (`tools/qdd_dataset.py`, `protocol.yaml` round 7): 0 of 3 levels within 25 %. The tissue's stiffness and the probe's mass are not published, and the result depends strongly on both. It does not decide between
  the contact models. The measured data do show the benefit of QDD: 71 to 88 % less force error than a UR3e.
- **Missing:** a force record of a QDD arm that is controlled by motor current only, like ours. We found none. The reBot arm itself with a cheap load cell would give it.

### 5b. The reBot arm, 10 N down, no force sensor in the loop

| Surface | Contact | Highest force | Steady force | Depth | Bounces |
|---|---|---:|---:|---:|---:|
| Foam | Injected | 12 N | 9.2 N | 3.1 mm | 0 |
| Foam | MuJoCo, default | 13 N | 9.2 N | **0.16 mm** | 0 |
| Steel | Injected | 36 N | 9.2 N | 0.14 mm | 4 |
| Steel | Injected, with damping (an assumed value) | 34 N | 9.2 N | 0.16 mm | 2 |
| Steel | MuJoCo with the measured stiffness | 35 N | 9.1 N | 0.11 mm | 4 |
| Steel | MuJoCo, default | **13 N** | 9.2 N | 0.16 mm | 0 |

- **The steady force is right with every contact model** (10 N less about 0.8 N of friction in the joints). The first touch and the depth are not.
- The default is the same on foam and steel. It is close for the first touch on foam and for the depth on steel, by chance.

### 5c. Which is more realistic, and how to improve it

**More realistic: any contact that uses the measured stiffness of the surface.** Injected and MuJoCo's own contact then give nearly the same result, so the number matters more than the method.

| Need | Use |
|---|---|
| One clear force on a hand, coarse step, the same code for several simulators | Injected contact |
| Pressing with real shapes, friction, sliding, grasping | MuJoCo's contact with the measured stiffness |

How to make it more realistic, most useful first:

1. **Use a measured stiffness.** Press slowly and read force against position. Real robots felt steel as only 60 to 100 N/mm, because the arm and tool bend too. Do not add this bending twice.
2. **Give it to MuJoCo as a plain spring:** `solimp = (0.001, 0.001, …)`, `solref = (−k × w, ~0)`, with `w` the two bodies' `body_invweight0` added. With several contact points, share `k` between them.
3. **Small step for hard surfaces**, 0.5 ms or less, or the solve inside the step (section 3).
4. **Measure the damping** by a small drop or hit. We have no measured value; 0 gives too many bounces.
5. **Identify the robot's side:** total delay, bending, joint friction. In 5a this removed most of the remaining error.
6. Then friction, sliding and contact area.

## 6. Study case: hand push, safe stop, hand force

See `design-metrics.md`. In short: the hand force `F = v sqrt(k m)` meets 9 of 10 forces measured on a real Franka arm within 25 %, typical error 8 %. On a UR10e the same rule gets only 76 of 151, because its motors keep pushing (section 5a-2). For the optimized reBot arm the hand force is
7 % higher than today, while the stop is 21 % shorter.

## 7. The gap we fill

> Co-design papers rarely test how an arm meets a person, and a simulator's default contact force is not physical. We use one hand model with published stiffness as a design test,
> give it to the simulator as a force, check the rule against forces measured on a real robot, and use it beside hand push and safe stop.

| Part | New? |
|---|---|
| Spring and mass model of a hand, Hunt-Crossley damping | No (ISO/TS 15066; Hunt and Crossley 1975) |
| Applying a contact force from outside the engine | No, a common method. The solve inside the step with the arm's apparent mass is useful engineering; we did not search for earlier use |
| Showing how wrong default contact is for a *hand-force design number*, pose by pose | Not found in our searches |
| Hand push, hand force, safe stop and payload together, from definition to design search | Not found in our searches; see `design-metrics.md` for who has the single parts |

## 8. Limits

- One contact point, one fixed direction, no friction, no sliding, no contact area. For grasping use the engine's contact.
- The 0.2 % is for an arm with free drives. With active, stiffly damped drives it was only checked with a steady 20 N push.
- **Isaac:** the same task is written for the Isaac runner, but it was **not run**: the Isaac machine was not reachable. There it uses the simple form (no solve inside the step).
- No force measurement of our own. The next step is a cheap one: push the arm with a force gauge, and hit a spring of known stiffness.

## Sources

- Le Lidec et al., *Contact Models in Robotics: a Comparative Analysis*, T-RO 2024, [arXiv 2304.06372](https://arxiv.org/abs/2304.06372) (parts read)
- Acosta, Yang, Posa, *Validating Robotics Simulators on Real-World Impacts*, RA-L 2022, [arXiv 2110.00541](https://arxiv.org/abs/2110.00541) (parts read)
- Zhou et al., *When the Simulator Fails, Not the Policy*, 2026, [arXiv 2610.41857](https://arxiv.org/abs/2610.41857) (parts read)
- *CENIC*, [arXiv 2511.08771](https://arxiv.org/abs/2511.08771); *SAP*, [arXiv 2110.10107](https://arxiv.org/abs/2110.10107); *pressure field model*, [arXiv 1904.11433](https://arxiv.org/abs/1904.11433) (abstracts, some parts)
- MuJoCo documentation, [solver parameters](https://mujoco.readthedocs.io/en/stable/modeling.html)
- PhysX 5.4.1 guide: [compliant contacts](https://nvidia-omniverse.github.io/PhysX/physx/5.4.1/docs/RigidBodyDynamics.html), [overlapping objects](https://nvidia-omniverse.github.io/PhysX/physx/5.4.1/docs/BestPractices.html);
  Isaac Sim, [hydroelastic contact](https://docs.isaacsim.omniverse.nvidia.com/6.3.0/physics/hydroelastic_contact.html)
- Pham and Pham, *Convex Controller Synthesis for Robot Contact*, [arXiv 1909.04313](https://arxiv.org/abs/1909.04313); *Robotic Assembly across Multiple Contact Stiffnesses*, [arXiv 2003.03047](https://arxiv.org/abs/2003.03047) (stiffness 10 to 100 N/mm)
- Hand values of ISO/TS 15066 as printed in [arXiv 2311.13814](https://arxiv.org/abs/2311.13814) (75 N/mm, 0.6 kg, 140 N); the standard itself was not read
- *Modeling Human-Robot Impact Dynamics in Collaborative Applications*, [doi 10.3390/act15030165](https://doi.org/10.3390/act15030165) (search summary only)
