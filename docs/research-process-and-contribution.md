# Identification and simulation in the design and control processes: where the contribution is

**Superseded for framing by `docs/research-proposal.md`** (2026-12-16, after checking the contribution table against further prior work: reliability-based design
optimisation, application-oriented experiment design, SIMPLER, co-design). The process tables, the maturity ladder, the structured-model table and section 9 stay valid.

Date: 2026-12-16. Follows `docs/research-foundation.md` and `docs/research-gap-analysis.md`; the evidence from the 15 papers read in full is in
`research/paper-notes.md`. Statements about mechanical-design practice in general (V-model, model-based design, digital twins, computational co-design) come from
general knowledge, not from this session's searches, and are marked (not searched).

## 0. Short answer

Using identification and simulation in both processes is the setting, not the contribution: every robotics group already does a version of it, and the parts
(actuator identification, payload sizing by inverse dynamics, policy training in simulation) each exist. What I could not find in the 15 papers, and what I think
can be defended, is narrower and more testable:

1. **Decision-grade simulation.** Validate the simulator by whether it makes the same *decisions* as the real robot (a design is feasible or not, controller A beats B,
   a policy is safe or not), not by trajectory error. No paper read does this for design; the survey names the metric (SRCC) and does not use it for design.
2. **Uncertainty carried into design margins.** Identification gives parameter uncertainty; propagate it into the design quantities (payload by pose, torque margin,
   reach under load) as intervals or a probability of being feasible, and test whether those intervals are calibrated on held-out points. The two design papers use
   constant peak torque limits and no validation; the identification papers stop at the parameters.
3. **A structured model that matches how real arms are built**: an MIT-mode drive law, a transmission (ratio that may vary with pose, belt, backlash), a joint with a
   balancer spring. The identification papers fit a per-joint PD law with independent joints; none of the 15 handles springs, belts or linkages on an arm.

Item 1 is the claim, 2 is the method that makes it more than a metric, 3 is the model that makes both work on real arms. "A tool that links design and control"
(the repository's actual strength) is the vehicle and should be described as such.

## 1. The two processes and where a model enters

### Mechanical design

| stage | decision | what the model supplies | what usually goes wrong | in the repository |
|---|---|---|---|---|
| requirements and kinematics | link lengths, joint ranges, reach, workspace | forward kinematics, reach and collision-free workspace | load and torque ignored until late | Load test scan (reach, collision-free poses) |
| actuator and transmission choice | motor, ratio, belt or gearbox or linkage, balancer spring | torque and speed demand by pose; rated against peak | data-sheet numbers; peak mistaken for continuous; efficiency and friction missing | drives table (motor peak and rated, ratio, efficiency), design check |
| verification before build | payload by pose, torque margin, thermal, stiffness | inverse dynamics with payload; sweeps | nominal model, no uncertainty, never compared with measurement (Sim4RAD says so itself, p19) | Load test (scan, static and moving path tests) |
| prototype and test | does the build meet the numbers | a model identified from the prototype | the model is not updated; the next revision starts from data sheets again | missing: identification feeding back into the design model |

### Control design

| stage | decision | what the model supplies | what usually goes wrong | in the repository |
|---|---|---|---|---|
| structure and gains | controller form, gains, limits | actuator bandwidth, delay, the firmware control law and its limits | gains chosen for an ideal PD; the real law has feed-forward torque, quantisation, latency | actuator file (`pd_dc_motor`); no MIT-law type yet |
| learning or tuning in simulation | policy or gains | a simulator that behaves like the hardware over the used range | wide randomisation hides the gap and costs samples; or a narrow model that is wrong | MuJoCo and Isaac runners, dry-run waves |
| pre-deployment testing | safe or not, with which limits | fault injection, limit checks, recorded replays | no number says how often the simulation's verdict is right | dry-run safety monitor, recordings |
| commissioning and monitoring | does the real robot match | residuals between model and measurement | the model is never revised | missing: the residual loop |

The common thread: **both processes take decisions from the same few numbers about the actuators and the transmission, and today those numbers come from a data
sheet at the start and nobody revises them.**

## 2. The structural problem: design comes before the hardware

Identification needs hardware, and the design decisions that matter are made before the arm exists. So the model has to mature along the project:

| level | what is known | source | uncertainty | decisions it can support |
|---|---|---|---|---|
| L0 data sheet | peak and rated torque, ratio, nominal efficiency | vendor | large and unquantified (ratings are not tested; a rated payload assumes a pose and a centre of gravity) | concept feasibility, ranking by large margins |
| L1 module identified | one motor and gearbox on a bench: efficiency against torque and speed, friction, drive law, delay | a joint test bench | quantified (posterior) | actuator choice, gains, margins with intervals |
| L2 arm identified | transmission, balancer spring, belt, coupling, payload response | the assembled arm, excitation chosen for the weak parameters | quantified, smaller | final verification, policy training, test limits |
| L3 monitored | wear, temperature, drift | residuals in operation | tracked | maintenance, re-identification |

The research opportunity is the **transitions**: how fast the uncertainty (and so the decision error) falls from L0 to L1 to L2, and which measurement to take next.
This is where uncertainty from identification becomes useful to the design side, not only to the randomisation side.

## 3. The model has to match how real arms are built

PACE and its relatives model each joint as `Ia·q̈ + d·q̇ = sat[Kp(q_cmd − q + bias) − Kd·q̇] + friction`, one global delay, joints independent (PACE p7-8; Hwangbo
p8). Real arms differ in three ways the user pointed out, and each changes what can be identified and what the design side must compute:

| real feature | what changes | effect on identification | effect on design |
|---|---|---|---|
| MIT-mode drive (`tau = kp(q* − q) + kd(q̇* − q̇) + tau_ff`, current limit, firmware quantisation and latency) | three command channels, not one; gains in motor units; torque limit by the drive, not the vendor sheet | excite position, velocity and feed-forward channels; the gain-scaling non-identifiability must be re-derived | the drive's envelope, not the motor's, bounds the load |
| balancer (gravity) spring | a torque `tau_s(q)` on the joint, depending on pose and preload | confounded with friction at low speed; needs static holds at many poses | shifts the gravity load by pose: the payload map and the rated margin change |
| timing belt | compliance, backlash, direction-dependent efficiency between motor and joint | motor-side and joint-side data differ; rigid single inertia is wrong | extra deflection and loss; the efficiency used for the torque limit is not constant |
| parallel linkage or coupled joints | transmission ratio depends on pose; joints are not independent | per-joint fits fail; identify the coupled map | reflected inertia and the effective torque limit vary with pose; constant `ratio` is wrong |

The repository's `actuator.py` has a constant ratio per joint, a two-rating torque limit and a torque-speed line, and no MIT-law type, spring, or pose-dependent
transmission. Those are the model extensions that matter.

## 4. What the literature already establishes (15 papers read)

| claim | status | evidence |
|---|---|---|
| encoder-only identification of armature, damping, friction, delay from short chirps | known | PACE (legged), Duclusaud (servo bench, 2R arms), Fey (arm) |
| identification can replace dynamics randomisation | asserted for legged robots, never ablated | PACE p9, p15; SPI-Active beats wide randomisation (Table 1b); hexapod study found wide randomisation of an unmodelled friction was what worked |
| randomisation distributions from data | known, generic | DROPO, BayesSim; no actuator structure, no excitation design |
| excitation by Fisher information | known, legged, point estimate | SPI-Active p6, p18 |
| payload by pose from inverse dynamics | known | super-nominal payload (Panda), Sim4RAD; constant torque limit, no validation |
| cross-engine actuator difference | observed, not decomposed | ANYmal sim-to-sim: gain 40 to 100 plus an action filter were needed for stability |
| decision-level validation of design simulation | not found | survey defines SRCC (p18) for policies only |
| uncertainty propagated into design margins | not found | none of the design papers uses identified or uncertain actuator data |
| springs, belts, linkages in actuator identification | not found | none of the 15 |

## 5. Candidate contributions, evaluated

| id | contribution | novelty (as found) | evidence it needs | risk | verdict |
|---|---|---|---|---|---|
| C1 | decision-grade validation: does the simulator reach the same design and control decisions as the real robot (SRCC and decision accuracy) | not found for design; survey gives the metric | a set of decisions with real outcomes: designs or arms ranked by measured payload; controllers or policies ranked by real tracking | needs real outcomes for several cases; with one arm the sample is small | **core claim**; start with published payload curves as the "real" outcomes |
| C2 | uncertainty-propagating design verification: interval for payload capacity by pose from the identification covariance; calibration of the intervals; which measurement reduces the margin uncertainty most | not found | intervals that cover held-out published or measured points at the stated rate; a measured reduction of interval width from L0 to L1 to L2 | the identified covariance may be too small if the model is structurally wrong; coverage then fails (a useful negative result) | **method that makes C1 more than a metric** |
| C3 | structured actuator and transmission model (MIT law, spring, belt, linkage) with identifiability analysis, implemented equivalently in MuJoCo and Isaac, with a conformance test | pieces known; the combination on arms not found | held-out error by regime (not a random split), parameter intervals, an actuator-only decomposition of the MuJoCo to Isaac difference | needs an arm that has these features and a bench; hardest to validate in simulation alone | **enabling**; the first experiment (conformance) is feasible now |
| C4 | posterior-scaled randomisation against tuned wide randomisation on a manipulator, with a deliberately wrong model structure | partly asserted (PACE, Fey), never ablated on arms | five treatments, 5 or more seeds, two engines, one real run | pre-emption by PACE or Actuator Reality Shaping moving to arms | **the application result**; second after C1 to C3 |
| C5 | a closed loop between design and control: the policy's real torque and speed use sizes the actuators; design limits become control constraints | process-level; co-design is established (not searched) | a worked example where this changes a decision | reads as engineering integration | **the setting; do not claim it as the contribution** |

Honest ranking: C1 and C2 are the most original and the cheapest to test with what exists; C3 is the technical base and carries the hardware risk; C4 is the most
cited type of result and the most likely to be pre-empted; C5 is the story that ties them together and is not a result.

## 6. Framing

**Working title.** *Decision-grade simulation for robot arms: identifying the actuator and the transmission, with uncertainty, to verify mechanical designs and
validate controllers before the hardware is built.*

**Central claim (falsifiable).** A simulator whose actuator and transmission model is identified with quantified uncertainty reaches the same design and control
decisions as the real arm more often, and says how sure it is, than the same simulator with a data-sheet model or with wide randomisation, at a given amount of
bench time.

**Hypotheses**
- **H-A (decisions).** The identified model ranks designs (or arms) by payload capacity with higher rank correlation to the reference outcome than the data-sheet model. Fails if the correlation is no better, which would mean the data sheet is good enough for ranking (Sim4RAD's untested claim).
- **H-B (calibration).** The 90 % intervals on payload capacity by pose cover held-out reference points at 85 to 95 %. Fails if coverage is much lower: the covariance is too small because the structure is wrong.
- **H-C (value of data).** The interval width on the worst-pose payload falls by a measurable factor from L0 to L1 to L2, and a Fisher-chosen excitation reaches a given width in less bench time than a generic one.
- **H-D (equivalence).** With matched parameters the MuJoCo to Isaac difference on the same command is below the identification error for the plain PD law, and above it for the MIT law with feed-forward unless implemented in the same order.
- **H-E (control).** A policy or gain set that passes the simulator's tests (with posterior-scaled randomisation) fails on the real arm less often than one tested with wide randomisation, and trains in fewer samples.

**Reference outcomes without owning the arm** (what each can and cannot show):

| reference | gives | cannot show |
|---|---|---|
| published payload against centre-of-gravity curves (UR5e and others with a curve) | held-out points for H-A and H-B | any real actuator identification; the model torque limit must be fitted on one point |
| a second simulator with a different actuator implementation | H-D, and a check that conclusions do not depend on one engine | absolute truth |
| one joint on a bench (torque, speed, efficiency) | L1 for H-C and the identified drive law | transmission features |
| the reBot B601 variants in the repository (DM and RS drives) and PAROL6, if one can be borrowed or built | L2, real outcomes for H-A and H-E | needs hardware and a scale |

The minimum credible package is the curve-based reference plus one bench joint. Without any measurement the paper can claim consistency and sensitivity, not accuracy.

## 7. What a reviewer will say, and the answer

- *"Integration of known parts."* The parts are known; the claim is the decision-level validation and the calibrated margins, which have a measurable pass or fail.
- *"The identified model will fit its own training data."* Hence held-out by regime and the published curves, not a random split (Hwangbo's split is random, Duclusaud's is over logs).
- *"One arm."* State it, and use the published curves and a second simulator to widen the evidence; if the second arm is not available, say the study is a method paper with one case.
- *"Co-design already does this."* (not searched) Computational co-design optimises design and controller jointly in simulation with nominal models; the question here is how far the simulation can be trusted for the decision, which co-design assumes.
- *"The simulation is circular."* It is, unless anchored: the anchors are the published curves, the second engine and the bench joint.

## 8. Order of work

1. **Conformance first (H-D, no hardware):** an MIT-law actuator type in the runners and the shared actuator file; the cross-engine test and the per-component decomposition.
2. **UR5e curve prediction (H-A, H-B, no hardware):** the closed-loop payload check, then the held-out curve points with intervals.
3. **Uncertainty in the Load test:** carry a parameter covariance through the scan; show interval bands next to rated and peak.
4. **Structured transmission terms** (spring, pose-dependent ratio) in the actuator and the scan, with identifiability from simulated data first (can the model recover known parameters, and which are confounded).
5. **Bench joint and the arm** for L1 and L2, and the five-treatment control comparison (H-E).

Steps 1 to 3 need no hardware and already test the central claim's weakest points.

## 9. Design-space search by parallel simulation

Added after the user's point that parallel simulation can search for the best mechanical design, for example payload capability over motor type and link length.

### What the search is

- **Design vector `x`:** link lengths (and so reach), the motor and ratio per joint from a catalogue, link wall or material (mass), and where relevant the balancer spring preload.
- **Outputs per design:** payload capacity (worst pose over the required workspace, rated and peak), reach and collision-free workspace, arm mass, torque and speed margins, deflection, and cost.
- **Result:** a Pareto front (payload against reach against mass), not one best design, with the constraints (rated torque at holding, peak torque in motion, deflection, collision) applied.

### What parallelism buys, honestly

| evaluation | cost | needs parallel simulation? |
|---|---|---|
| payload by pose, static, from inverse dynamics (the Load test scan) | microseconds per pose; a batch over designs and poses is a vectorised loop | no: a batched dynamics library on a CPU or GPU is enough. Simulation adds nothing here |
| dynamic task feasibility: a controller drives the arm with the payload through the actuator model (saturation, delay, drive law, friction) | seconds of simulated time per design and sample | **yes**: thousands of environments (Isaac Lab, MuJoCo MJX or Warp, or `mujoco.rollout` on many cores), one design per environment |
| uncertainty: each design under samples of the identified actuator and spring parameters | the two rows above times the sample count (50 to 500) | **yes**: this is the natural parallel axis, designs x parameter samples x poses |
| link stress and deflection by FEM | minutes and gigabytes per link | no, and not in the loop: finalists only. The memory note applies (heavy FEM crashed the WSL VM before): measure and cap first |

So a multi-fidelity pipeline: analytic screening of thousands of designs, closed-loop parallel simulation of the Pareto set with parameter samples, FEM of the top few.

### What the repository has and lacks

- Has: the design check (motor catalogue per joint with peak and rated torque, ratio and efficiency, a `--sweep LINK=...` over one link parameter, a payload `capacity()` search, FEM per link), and the Load test scan with collision filtering. All run one design at a time.
- Lacks: a parametric robot (link lengths and masses regenerated consistently), batch evaluation across designs, the closed-loop evaluation with the actuator model, parameter samples, and the Pareto and ranking-stability outputs.

### Two validity problems that decide whether the result means anything

1. **The mass and inertia model drives the answer.** At long reach the payload capacity is mostly what the arm's own weight leaves. If a longer link is modelled by scaling the URDF, mass and inertia must follow a stated rule (tube mass per length, motor mass from the catalogue, printed-link infill), otherwise the search finds artefacts. The PAROL6 shows the size of the issue: its URDF masses add up to 6.3 kg against the manual's 5.5 kg (a 15 % gap) in `examples/design_check/parol6.design.yaml`. Validate the rule against two or three real CAD masses before searching.
2. **An optimiser exploits model error.** A search over link length and ratio goes where the model is least accurate: extreme ratios where the efficiency map is extrapolated, link lengths outside the mass rule's range. Restrict the search to the validated range, penalise designs by model uncertainty, and always re-evaluate the top candidates with a held-out check (a second simulator or measurement). A search that is not validated this way is a demonstration, not a result.

### Evaluating the design, or the design with its controller

A design's capacity depends on the controller. Inverse dynamics at the torque limit is an upper bound; a PD or MIT-law controller with delay gets less. Use a fixed model-based controller (computed torque or impedance on the identified actuator) as the evaluator so the comparison between designs is fair, and report the gap between the upper bound and the realistic value: that gap is something simulation shows and a data-sheet calculation cannot. Training a policy per design is too expensive; a design-conditioned policy is an option for later (not searched).

### Where this sits in the contribution

It is the experiment engine for C1 and C2, not a new contribution. Parametric design sweeps and motor-selection studies are established (Sim4RAD does posture sweeps and layout comparison; a motor co-design paper exists, snippet only). What the search can test that those do not:
- **Robust Pareto front:** designs ranked by probability of meeting the payload with the identified uncertainty, against the data-sheet ranking. How many designs enter or leave the front, and how many flip between feasible and infeasible? This is RQ4(c) at scale.
- **Calibration:** the uncertainty-aware predictions checked on held-out reference points.
- **Reference designs with published numbers:** a family of arms of one maker, with published reach and payload per size, is a ranking test for the model. The payload numbers of the Universal Robots e-Series are an example (to verify from the datasheets; recalled, not looked up in this session); the unpublished joint torques have to be fitted, so only the ranking and the scaling with link length are tested, not the absolute values.
- **Scaling-law check as a unit test:** for a single joint carrying a point mass on a link, capacity is torque divided by (reach times g) minus the link's own weight; the batched evaluation must reproduce it exactly before anything else.

### First build

1. A parametric URDF generator for a serial arm (link lengths, per-link mass rule, motor from the catalogue) and the scaling-law unit test.
2. A batched static scan across designs, reusing the Load test's collision filtering and the design check's catalogue.
3. Parameter samples (efficiency, friction, spring preload) and the probability of feasibility per design.
4. The closed-loop evaluation of the Pareto set in parallel simulation with the actuator file.
5. The ranking comparison, data sheet against identified, and the top-k validation in the second simulator.
