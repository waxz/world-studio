# 5 Literature

**How it was read.** *Full*: the whole text. *Parts*: abstract, method, results, conclusion. *Abstract*: only the summary or a search result; do not cite it without reading. The reading was done by AI readers on text extracted from the PDFs, where tables and formulas can be damaged. About 60 key numbers were then searched for in the texts; most were found as stated here, a few could not be found automatically because of damaged text.
**Preprint** = we saw no peer review.

The PDFs are not in this folder (copyright). `papers.txt` lists them; `fetch.sh` downloads the free ones.

## 5.1 Motor place and transmissions

| Paper | What it did | Key numbers | Hardware | Read |
|---|---|---|---|---|
| Kim Y.-J., *Design of Low Inertia Manipulator with High Stiffness and Strength Using Tension Amplifying Mechanisms* (LIMS), IROS 2015 | 7-joint arm; elbow and wrist motors at the shoulder, belts and wires | moving mass 3.37 kg; elbow stiffness 2,420 calculated, 1,440 N m/rad measured; rotors 59 % of the elbow inertia | yes | full |
| Kim J. et al., *A low-cost and lightweight 6 DoF bimanual arm* (ARMADA), [2502.16908](https://arxiv.org/abs/2502.16908), 2025 | motors on the body, elbow by a 1:1 parallelogram | 1.09 kg moving, 0.234 kg m², 2.5 kg payload, repeatability 2.63 mm | yes | full |
| Kawaharazuka et al., *MEVION*, [2607.17970](https://arxiv.org/abs/2607.17970), 2026 | QDD arms, elbow motor near the base, parallel link | 7.6 kg peak at full reach (OpenArm 4.5) | yes | full |
| Kumar R. et al., *Parallel Transmission Aware Co-Design*, [2507.00644](https://arxiv.org/abs/2507.00644), 2025 | gear ratios of a coupled belt arm, limits at the motors | 3 kg only possible with limits at the motors; one matrix in the paper seems inconsistent (Eq. 8) | no | full |
| Miao et al., *Preserving Operator Intent Under Actuation Constraints*, [2610.29565](https://arxiv.org/abs/2610.29565), 2026 | control of an arm with a belt differential wrist | speed limits form a diamond, not a box | yes | full |
| Takahashi et al., *SHAFT*, [2609.22677](https://arxiv.org/abs/2609.22677), IROS 2026 | flexible shafts, motors in the shoulder | arm section 280 g; about 51 to 62 % efficiency with four 90° bends | yes | full |
| Luo et al., *D3-ARM*, [2502.12963](https://arxiv.org/abs/2502.12963), 2025 | all motors at the base, cables | 1.6 kg moving, 2.0 kg payload, low stiffness | yes | full |
| Rothenhöfer, Walsh, Slocum, *Transmission ratio based analysis and robust design of mechanisms*, Precision Engineering 34 (2010) | four-bar equations, ratio, length errors | a constant ratio is only possible as 1:1; dead points at 0° and 180° | no | full |
| Lutz et al., *Control of Humanoid Robots with Parallel Mechanisms using Differential Actuation Models*, [2503.22459](https://arxiv.org/abs/2503.22459), 2025 | four-bar knee and coupled ankle: torque and gain conversion | without converted gains the robot fell; simple model good enough on flat ground | yes | full |
| Kumar et al., *Nonlinear Parallel Mechanism Coupling for Dynamic Humanoid Legs*, [2610.16604](https://arxiv.org/abs/2610.16604), 2026 | double four-bar knee coupled to the ankle | knee motor torque in a squat 75 → 50.8 N m (simulation) | yes | full |
| Sim, Ramos, *Tello Leg*, [2203.00644](https://arxiv.org/abs/2203.00644), 2022 | all leg motors at the hip | shared motors help only if the joints do not peak together | yes | full |
| Emre et al., *Load-Based Variable Transmission Mechanism*, [2512.15448](https://arxiv.org/abs/2512.15448), 2025 | a four-bar that changes its ratio with the load | ratio up to +40 % | no | full |
| Dastranj, Mattila, *Modular Kinematic Reduction of Closed-Chain Mechanisms*, [2609.11338](https://arxiv.org/abs/2609.11338), 2026, preprint | fast solution of closed loops | about 46 times faster than Simscape in one example | no | parts |
| Chu et al., *Kinematic and Dynamic Modelling for Hybrid Robots*, [Appl. Sci. 10, 2567](https://www.mdpi.com/2076-3417/10/7/2567), 2020 | general equations for arms with local loops | states that the mass of the bars matters, gives no number | prototype, no measurements | parts |
| Morgan et al., *AthenaZero*, [2609.19194](https://arxiv.org/abs/2609.19194) | low-inertia QDD arms, belt at the elbow | mass after the shoulder 5.99 kg | yes | parts |

## 5.2 Link structure and FEA

| Paper | What it did | Key numbers | Hardware | Read |
|---|---|---|---|---|
| Zhou, Bai, Hansen, *Integrated dimensional and drive-train design optimization of a light-weight anthropomorphic arm*, Robotics and Autonomous Systems 60 (2012) | motors, gears and link ratio together | 16.7 → 9.92 kg (−41 %); no strength check | prototype shown, not measured | full |
| Akande, *AI-Assisted Design Optimization of Modular Robotic Arm Structures*, [Research Square rs-11085266](https://www.researchsquare.com/article/rs-11085266/v1), 2026, preprint | tube diameter, wall, material; beam model and neural surrogate | −19.9 % mass; surrogate errors 2 to 6 % against the beam model; no 3D FEA | no | full |
| Li, *Systematic Lightweight Method Based on Strain Energy Distribution*, [2608.29146](https://arxiv.org/abs/2608.29146), 2026, preprint | equal strain energy per mass, solid FEA | structure 7.12 → 3.30 kg at 2.5 mm | no | full |
| Lee, Yang, Kang, *Multi-objective Generative Design Framework for Quasi-serial Manipulator*, [2402.00032](https://arxiv.org/abs/2402.00032), 2024, preprint | linkage lengths by NSGA-II, then lighter links | torque −25.65 % and −16.50 %; 11,080 simulations took about 20 days | yes, payload only | parts |
| Bahari, Barjini, Mattila, *Structure-Actuation Co-Design of Heavy-Duty Manipulators*, [2610.36996](https://arxiv.org/abs/2610.36996), 2026 | geometry and 68 motors; beam stress check, fixed section | highest stress 128 of 250 MPa | no | parts |
| Chebly et al., *Forte*, [2507.15693](https://arxiv.org/abs/2507.15693), 2025 | printed arm, FEA and topology optimization once | upper arm 337 → 181 g; carries 0.63 kg | yes | parts |
| Külz, Ha, Althoff, *Rapid generative design of task-tailored manipulators*, [2509.13077](https://arxiv.org/abs/2509.13077), IJRR 2026 | a network proposes arms; kinematics only | seconds, not an hour, per task; checked against brute force | yes | parts |
| Lu, Wang, *Differentiable modelling for motion planning and actuator design*, [2405.00882](https://arxiv.org/abs/2405.00882), 2024, preprint | motor size and motion together by gradients | large motor mass cut for one task | no | parts |
| Dogra et al., *Integrated Modular Solution*, [2111.00489](https://arxiv.org/abs/2111.00489), 2021, preprint | smallest number of joints for a task | one example | no | parts |

## 5.3 Seven joints and humanoid arms

| Paper | What it did | Key numbers | Hardware | Read |
|---|---|---|---|---|
| Kim D. et al., *RAIPAL*, [2611.04334](https://arxiv.org/abs/2611.04334), RA-L 2026 | 7-joint humanoid arm sized from human data | 8.9 kg; 20 kg for 60 s; 20.6 m/s | yes | full |
| Sathuluri et al., *A systems design approach for the co-design of a humanoid robot arm*, [2212.14256](https://arxiv.org/abs/2212.14256), 2022 (2 pages) | a box of good values, not one best design | no improvement numbers | no | full |
| Bagheri et al., *Optimal Base Frame Arrangement of Humanoid Shoulders* (IIT) | tilt of the shoulder; swivel range as a metric | 20 to 25° up, 60 to 65° forward (kinematics only) | no | full |
| Sartore et al., *Codesign of Humanoid Robots for Ergonomic Collaboration*, [2312.07459](https://arxiv.org/abs/2312.07459), 2023 | genetic search over links and motors, posture inside | 2,885 robots; static effort −43 % | no | full |
| Tiseo et al., *Geometrical Postural Optimisation of 7-DoF Limb-Like Manipulators*, [2107.02715](https://arxiv.org/abs/2107.02715), 2021 | a fast rule for the elbow position | 30 µs per posture; joint limits not included | no | full |
| Elias, Wen, *Redundancy parameterization and inverse kinematics of 7-DOF revolute manipulators*, [2307.13122](https://arxiv.org/abs/2307.13122), 2024 | swivel angle and its singular poses | closed-form solutions | no | parts |
| Tan et al., *Human-Like Redundancy Resolution for Real-Time Bimanual Humanoid Teleoperation*, [2610.16855](https://arxiv.org/abs/2610.16855), 2026 | robot elbow follows the human elbow | following costs about 10 mm hand error at fixed targets | yes | full |
| Kim H. et al., *Resolving the Redundancy of a Seven DOF Wearable Robotic System*, ICRA 2012 | rule for the human elbow position | errors about 1 to 6° (rule with the head), 11 to 43° (least work) | five persons measured | full |
| Shi et al., *Hybrid Inverse Kinematics for Biomimetic Redundancy Resolution*, [Biomimetics 11, 408](https://www.mdpi.com/2313-7673/11/6/408), 2026 | learned elbow angle | one operator only | yes | parts |
| Zhao et al., *Closed-Form Inverse Kinematic Method for a Humanoid Seven-DOF Manipulator*, [Machines 14, 395](https://www.mdpi.com/2075-1702/14/4/395), 2026 | joint limits as intervals of the elbow angle | example: two pieces, together 49° | yes, four poses | parts |
| Ning et al., *X2-N*, [2604.21541](https://arxiv.org/abs/2604.21541), 2026 | 4 or 7 arm joints on one robot | arm mass +54.5 %, payload −55.9 %, reach +24 % | robot yes, comparison calculated | parts |

## 5.4 Balancing springs

| Paper | What it did | Key numbers | Hardware | Read |
|---|---|---|---|---|
| Lee, Yoo, *Passive Gravity Compensation Using a Compression Spring–Cam Mechanism*, [Mathematics 14, 3998](https://www.mdpi.com/2227-7390/14/21/3998), 2026 | one joint, spring and cam | peak torque −73.19 % without hysteresis, −20.75 % at the motor; spring friction 27 % of the weight torque | yes, slow motion | full |
| Klimchik et al., *Stiffness modeling of robotic manipulator with gravity compensator*, [1311.6751](https://arxiv.org/abs/1311.6751), 2013 | spring as a nonlinear stiffness, KUKA KR-270 | spring rate identified with about ±22 % | yes | full |
| Deepak, Ananthasuresh, *Perfect Static Balance of Linkages by Addition of Springs But Not Auxiliary Bodies*, J. Mechanisms and Robotics 4 (2012) | exact balance of several links without parallelograms | conditions per link; needs springs of zero free length | 2-link model, not measured | full |
| Jhuang et al., *On the Internal Counter-Torque between Springs*, [Machines 11, 200](https://www.mdpi.com/2075-1702/11/2/200), 2023 | how springs load each other | we could not reproduce the optimized table; use with care | no | full |
| Del Giudice et al., *Lightweight, Approximate Static-Balancing of 3RRR Robots*, [2306.13156](https://arxiv.org/abs/2306.13156), 2023 | torsion springs and cams, optimized over the work space | good on average, worse in some places | no | full |
| Abbadi, *Task-Distribution-Aware Counterweight Synthesis*, [2609.15082](https://arxiv.org/abs/2609.15082), 2026, preprint | best counterweight for a set of tasks | reachable tasks 78.1 → 93.7 % (empty hand) | no | full |
| Kayawake et al., *Load-Adaptive Gravity Balancing Mechanisms*, [2609.31386](https://arxiv.org/abs/2609.31386), 2026 | theory of balancing that adapts to the load | no torque numbers | no | full |
| Vyas, van der Wijk, Cocuzza, *A Review of Mechanical Design Approaches for Balanced Robotic Manipulation*, [Robotics 14, 151](https://www.mdpi.com/2218-6581/14/11/151), 2025 | review; 23 built prototypes | 61 to 90 % less torque in one 3-joint arm | review | parts |
| Chatziandreou et al., *Parallel Elastic Actuator with a Continuously-Adjustable Equilibrium Position*, [2212.07601](https://arxiv.org/abs/2212.07601), 2022 | second motor moves the spring's rest position | 1.9 kg actuator, no motor torque while holding | yes | parts |
| Bjelonic et al., *Learning-based Design and Control for Quadrupedal Robots with Parallel-Elastic Actuators*, [2301.03509](https://arxiv.org/abs/2301.03509), RA-L 2022 | knee springs and controller together | torque efficiency +33 %, robot 51.3 → 52.5 kg | yes | parts |
| Johnston, Orekhov, Simaan, *Robustness to Parameter Uncertainty in Wire-Wrapped Cam Mechanisms*, [2306.12971](https://arxiv.org/abs/2306.12971) | cams that forgive spring errors | friction must be in the model | yes, slow motion | parts |
| Vyas, Bottin, *Forbal*, [2509.03119](https://arxiv.org/abs/2509.03119), 2025 | counterweights on a five-bar arm | average torque −66 to −89 % (5-joint arm) | yes | parts |
| Shah, Saund, *SiMPLeR*, [2107.02892](https://arxiv.org/abs/2107.02892), 2021 | series springs in a belt (no balancing) | the belt can skip teeth | yes | parts |

## 5.5 Auto research and co-design (read earlier)

Dinev et al. 2021 ([2103.04660](https://arxiv.org/abs/2103.04660)); Fadini et al. 2022 (RA-L, abstract and poster only); Mohammad et al. 2024 ([2408.15831](https://arxiv.org/abs/2408.15831)); Wang et al. 2026, Auto-Robotist ([2605.25832](https://arxiv.org/abs/2605.25832)); L2D 2026 ([2612.06259](https://arxiv.org/abs/2612.06259)); RoboBuilder 2026 ([2611.23855](https://arxiv.org/abs/2611.23855)): 135 real small robots, and the simulator is corrected from the tests; Gingras et al. 2025 (Front. Robot. AI 12:1581651); Gealy et al. 2019, Berkeley Blue ([1904.03815](https://arxiv.org/abs/1904.03815)); Deb et al. 2002, NSGA-II.

## 5.6 Found but not read

- Kim et al., *Anthropomorphic Low-Inertia High-Stiffness Manipulator for High-Speed Safe Interaction*, IEEE T-RO 2017 (abstract).
- *Reduction in gravitational torques of an industrial robot equipped with 2 DOF passive counterbalance mechanisms*, Korea University, 2016 (abstract: up to 84.3 % less peak static torque).
- *Robots with seven degrees of freedom: Is the additional DoF worth it?*, ICCAR 2016 (search summary).
- Kim, Song, *Multiple-Degree-of-Freedom Counterbalance Robot Arm Based on Slider-Crank Mechanism and Bevel Gear Units*, IEEE T-RO 2016 (abstract). **The closest work on springs in a 6-joint arm.**
- Gates et al., *Range of Motion Requirements for Upper-Limb Activities of Daily Living*, 2016 (abstract).
- Kumar S. et al., *A survey on modularity and distributivity in series-parallel hybrid robots*, Mechatronics 2020 (abstract).
- Herder, *Energy-free systems*, dissertation, Delft 2001; Rahman et al. 1995; Lin, Shieh, Chen 2010 (cited by others): the classics of spring balancing.
- Hollerbach, *Optimum kinematic design for a seven degree of freedom manipulator*, 1985 (cited by others).
- Liu et al., direct-drive SCARA arm with a link surrogate and motor sizing, IET 2025 (search summary). **Read this first before claiming that nobody combines wall thickness and motors.**

## 5.7 What seems to be missing in the literature

"Missing" means: not found in our searches of 23 December 2026. It does not mean that it does not exist.

1. The **stop distance** as a goal of arm design, also together with springs or moved motors. *Close older work, and our own test:* with 2 kg in the hand, the brake model hardly changes the order of the designs (rank correlation 0.90 to 0.99, run `20261223-131505_report-brake-ranking`). Park and Asada (American Control Conference 1993; J. Dyn. Syst. Meas. Control 116, 1994) optimised link geometry, actuator places and gains together for the settling time and built a prototype (known from the abstract). So only the narrow form is open: distance, load in the hand, torque limits, catalogue motors.
2. A search that chooses **motor type, motor place, transmission and spring together** for a QDD arm.
3. **Measured losses, stiffness and play** of belts and parallelograms at 30 to 40 N m, and the error of a constant-ratio model (our first answer: [4a, section 3](4a-linkage.md)).
4. **Spring friction against back-drivability**: how much balancing can a force-feeling arm accept?
5. A 7-joint QDD arm search with a clear rule for the **free elbow** in the metrics; a fair comparison of a 6-joint lifter with a 7-joint arm at equal reach and price.
6. *Withdrawn:* searching structure and motors together is not new (Zhou and Bai 2015; Gulec and Ertugrul 2023, abstract only).
