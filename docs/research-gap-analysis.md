# Literature map, gap analysis and research questions

Date: 2026-12-15. Follows `docs/research-foundation.md` (which evaluates the repository). This file replaces its sections 2 and 4 where they differ.

**Update 2026-12-16.** The 15 key papers were read in full text afterwards (`research/paper-notes.md`). Where that file and this one differ, the notes win; the
main corrections: the actuator gap is not listed as open in the reality-gap survey; PACE names neither MuJoCo nor Isaac Lab; the "transfer budget" paper is a two-parameter
pendulum; the "ANYmal Isaac Lab to MuJoCo" link is a different (humanoid) paper, and the real ANYmal sim-to-sim study had to raise the position gain from 40 to 100 and filter
the actions to stay stable in MuJoCo.

**How far to trust this.** The map comes from about 20 web searches and the abstracts or snippets they returned, not from reading the papers. "I found no
paper that..." means the searches did not surface one; it is not proof that none exists. Before any novelty claim in a manuscript, run a systematic
search (Semantic Scholar and Google Scholar, forward citations of the papers marked ★, the last 24 months of CoRL, RSS, ICRA, IROS, RA-L, Science Robotics)
and read the full text of the ★ papers. Items marked (snippet) were taken from a secondary summary.

## 1. The map: who does what

| thread | work | what it does | what it leaves open (for our purpose) |
|---|---|---|---|
| Learned actuator model | ★ [Hwangbo et al. 2019](https://arxiv.org/abs/1901.08652) | MLP on a history of position error and velocity gives torque; legged, real data | needs torque data; behaviour outside the training envelope; one robot |
| | ★ [Unsupervised Actuator Net, Fey et al. 2025](https://arxiv.org/abs/2502.10894v1) | learns a corrective torque from encoder data only, by matching sim and real encoder traces; quadruped with arm | legged base; no identifiability or uncertainty; Isaac only |
| | [NeuralActuator](https://arxiv.org/pdf/2607.11734) (snippet) | torque surrogate through differentiable simulation, no torque sensor; low-cost arms | no design or payload use; no transfer comparison against randomisation |
| Parametric identification | ★ [PACE, Bjelonic et al.](https://arxiv.org/html/2509.06342v1) | CMA-ES fit of armature, friction, delay, bias, gains in Isaac Lab; transfer to ten robots without dynamic randomisation (snippet) | point estimates, legged robots, one simulator |
| | [Extended friction models, Duclusaud et al.](https://arxiv.org/abs/2410.08650) | friction beyond Coulomb-viscous for servos, pendulum bench, 2R arms; about half the error of the classic model (snippet) | no policy training; no uncertainty; no design side |
| | open tools: [mujoco-sysid](https://pypi.org/project/mujoco-sysid), [so100-sysid](https://github.com/akshit9162/so100-sysid), [actuatorid](https://pypi.org/project/actuatorid/0.11.0/), [ActuatorID.jl](https://github.com/KarinaKKarinaK/ActuatorID.jl), Isaac Sim's [sysid extension](https://docs.isaacsim.omniverse.nvidia.com/latest/robot_setup/ext_isaacsim_robot_setup_sysid.html) | fit friction, gain, delay, latency from logs for MuJoCo (and Isaac) | tools, not studies; no held-out protocol across simulators; hobby-arm servos |
| Identification with active data | ★ [SPI-Active, CoRL 2025](https://arxiv.org/abs/2505.14266v1) | sampling-based identification, then commands chosen to maximise Fisher information; 42 to 63 % better than baselines (snippet) | quadrupeds, offline, needs a pretrained policy |
| | [Swevers et al. 1997](https://core.ac.uk/download/357214712.pdf), [excitation with collision avoidance](https://arxiv.org/pdf/2401.16566) | optimal excitation for rigid-body parameters | not applied to actuator parameters with uncertainty read into a simulator |
| Distribution over simulator parameters | ★ [BayesSim](https://arxiv.org/abs/1906.01728), ★ [DROPO](https://arxiv.org/pdf/2201.08434) | a posterior (or fitted distribution) of simulator parameters from real data, randomise over it | generic dynamics, not actuator structure or identifiability |
| Randomisation versus identification | [gear-driven humanoid](https://arxiv.org/pdf/2204.03897), [friction-aware randomisation with an actuator net](https://arxiv.org/pdf/2503.01255), [budget study](https://arxiv.org/pdf/2606.22062), [reality-gap survey](https://arxiv.org/html/2510.20808v1) | evidence is mixed; the two are complements | almost all legged; the budget study is a sim-to-sim pendulum; no arm head-to-head found |
| Shape the real actuator instead | ★ [Actuator Reality Shaping, 2026](https://arxiv.org/abs/2607.02205) | a two-degree-of-freedom controller makes the real joint follow a reference model, so policies trained on the reference transfer without learned actuator models (snippet): a single servo and a 7-DOF arm reaching | a direct competitor to claim B; the comparison against identification is not made in what I found |
| Simulator mismatch | [Isaac Lab PhysX to Newton guide](https://isaac-sim.github.io/IsaacLab/release/3.1.0/source/how-to/transfer_policies_between_physx_and_newton.html), [ANYmal Isaac Lab to MuJoCo](https://arxiv.org/pdf/2510.01708v1) (snippet) | actuator, damping, armature and timing must be matched first; engines differ in solvers, integrators, actuator models | no quantified per-component decomposition of the sim-to-sim gap; no conformance test |
| Design verification | [Sim4RAD](https://arxiv.org/pdf/2610.17534), [super-nominal payload](https://arxiv.org/html/2409.18939v2), Bowling and Khatib, [motor co-design](https://arxiv.org/abs/2310.03132v1) | torque against rated and peak limits, payload by pose, actuator sizing | models are nominal (data sheet), not identified; no measured holding payload shown with them |
| Data-sheet honesty | vendor notes only (e.g. [Universal Robots](https://www.universal-robots.com/blog/why-20-kg-is-never-really-20-kg/)) | the headline payload assumes a centre of gravity and a pose | I found no independent audit of published payload, reach or torque against measurement |
| Pre-deployment testing | [EAST](https://arxiv.org/pdf/2610.34358), [Real-is-Sim](https://arxiv.org/pdf/2504.03597), software-testing survey | fault injection in a twin; a synchronised twin | the transfer of predicted faults is "a separate validation"; no quantified hit and miss rate for actuator faults |

## 2. Gap evaluation

Scored by how likely the gap is real (from the search), how much a result would matter, and whether we can close it with what we have or can get.

| # | gap | real? | worth | feasible for us | verdict |
|---|---|---|---|---|---|
| G1 | A conformance test and a quantified decomposition of the MuJoCo, PhysX and Newton gap in actuator behaviour (order of delay, clip, friction, armature) | high: guidance exists, numbers do not | medium to high: every cross-simulator paper needs it | high: both runners, the shared actuator file and the dry-run exist; no hardware | do first; it is also the floor for every later claim |
| G2 | Identification versus randomisation versus actuator reshaping for manipulator arms with geared or QDD joints, controlled comparison | medium to high: arms appear only as validations inside legged papers | high | medium: needs an arm, 5 or more seeds, a real run | the scientific core |
| G3 | Identifiability-aware actuator identification (excitation chosen for the actuator parameters, uncertainty out), whose posterior then sets the remaining randomisation | medium: the ingredients exist separately (SPI-Active, BayesSim, DROPO, PACE) | medium to high | medium to high: the fitting and the posterior are software; the excitation uses the existing dry-run waves | the method that makes G2 more than a replication |
| G4 | One identified model feeding design verification and training, with the payload by pose checked against a measured holding payload | high for the link; the audit part is medium (my search is thin) | medium: an applied result, valued by builders | needs hardware and a scale | second paper, or a section |
| G5 | Measured hit and miss rate of pre-deployment simulation for actuator-related faults | medium | medium | needs seeded faults on hardware | later |

What is **not** a gap: "system identification of actuators for MuJoCo and Isaac" (tools and papers exist in both), "actuator networks close the gap" (2019), "identification
lets you drop randomisation on legged robots" (PACE claims it). Presenting any of these as the contribution would be rejected as known.

What is **at risk**: the claim that identification beats randomisation on arms may be pre-empted by Actuator Reality Shaping, by PACE moving to arms, or by one of the
hobby-arm tools being written up. Check the forward citations of these every month until submission.

## 3. Research questions (framed)

**Central question.** For manipulator arms with geared or quasi-direct-drive joints, *how much of the actuator-side sim-to-real gap can an identified model with quantified
uncertainty remove, and can that uncertainty replace hand-set actuator randomisation ranges?*

**Sub-questions, each answerable by one experiment**

- **RQ1 Identification, with uncertainty.** Which actuator model structure (PACE's parameters; plus torque-dependent efficiency and Stribeck friction; plus a small learned residual) and which
  excitation give the smallest held-out error per minute of data, and which parameters are identifiable at all? Held-out means a different trajectory family and speed range, and a loaded
  case. Output: error, parameter intervals, an identifiability table. Baselines: PACE's CMA-ES with its fixed parameter set, a UAN-style residual, an actuator net.
- **RQ2 Simulator equivalence.** Given identical actuator parameters, how large is the MuJoCo to Isaac (PhysX, Newton) difference on the same command, and how much comes from each of delay,
  clipping, friction, armature and integrator? Output: a conformance test with a pass bound, and the decomposition. This bounds every later number and is the enabling result.
- **RQ3 Transfer.** On reach and tracking tasks with and without a load, how do five treatments compare in samples to a return threshold, real tracking error and robustness to a changed actuator
  (temperature, wear, a swapped motor): wide actuator randomisation; identified and fixed; identified plus randomisation scaled to the posterior; a learned residual (UAN-style); actuator reshaping (ARS-style)?
- **RQ4 Design in the simulator.** Can the design stage (reach, payload by pose, torque and speed limits, link length, motor and ratio) be evaluated in simulation with the same identified
  actuator model, and does that change the decisions? Three checks, none needs the finished arm:
  (a) *verification*: the scan's prediction against the simulator running the same arm closed-loop with the payload mass physically attached and raised until a joint saturates (this removes the
  analytic payload shortcut of the current Load test); (b) *retrospective validation on published curves*: predict the payload-against-centre-of-gravity-offset curve of an arm whose maker publishes one
  (the UR5e's [datasheet curve](https://www.universal-robots.com/manuals/latest/en/datasheets/ur5e/); the URDF is in `examples/robots`) from its model, with the unpublished joint torque limit fitted
  on one point of the curve and the rest held out; (c) *decision sensitivity*: a design sweep (link lengths, motors and ratios from a catalogue) ranked under the data-sheet model and under the identified
  model: how many rankings change, and how many designs flip between feasible and infeasible.

**Hypotheses (each can fail).**
H1 a structured model with identified torque-dependent efficiency beats the plain PACE set on held-out loaded runs for a 40:1 joint, and does not beat it for a 9:1 joint.
H2 the simulator-to-simulator error with matched parameters is within the noise of the identification error; if it is larger, the implementation order differs and cross-simulator claims need the conformance fix.
H3 posterior-scaled randomisation matches wide randomisation on robustness to a changed actuator and needs fewer samples; fixed identification is fastest but loses robustness to the change.
H4 the identified model changes the ranking or the feasibility of a non-trivial share of designs relative to the data-sheet model, most for high-ratio joints where efficiency and the rated against peak torque matter; and the model reproduces the held-out points of a published payload curve within 15 %. (A measured holding payload on the real arm, the earlier H4, stays a stretch goal.)

**Contribution statement (what to defend).**
1. A method: identifiability-aware actuator identification whose uncertainty sets the remaining randomisation (G3).
2. An empirical result: the controlled comparison of five treatments on manipulator arms in two simulators and one real arm (G2).
3. A tool and a test: the cross-simulator conformance test and an open pipeline from recorded runs to a simulator actuator file (G1).
4. A design-in-simulation study: how much an identified actuator model changes mechanical design decisions, with a verification against closed-loop simulation and a retrospective validation on published payload curves (G4, reached without hardware for the arm under design).

**Scope advice.** The simulator-only design leg is in scope, with two limits to state in the paper. First, it shows consistency, decision sensitivity and agreement with published curves; it does not show
the absolute accuracy of an arm that was never built, so write the claim that way. Second, its credibility rests on the one hardware anchor the identification already needs: a single joint on a bench
(torque-speed, efficiency, rated against peak), since the design side depends on exactly those limits. Structure the paper around H3 and the identified model as the single thread: identify (RQ1), check the
simulators agree (RQ2), use it to train (RQ3) and to evaluate designs (RQ4). Risk: four questions can read as a survey of ideas. If the reviewers' reading would be "does everything, proves little", split
it: RQ1 + RQ2 + RQ3 as the paper, RQ4 as a second paper on design decisions.
Do not promise "the whole design and development process" as a result: it is the introduction's vision, and no reviewer can falsify it. The falsifiable claim is H3, the cost-effectiveness of identification over randomisation on arms, with the conformance test as the credibility base.
The process view, the structured model (MIT law, balancer spring, belt, linkage) and the decision-level framing that came after reading the papers are in `docs/research-process-and-contribution.md`.

## 4. What the repository needs to answer them

| need | state |
|---|---|
| a conformance test and a MuJoCo to Isaac comparison | missing; infrastructure present (dry-run, both runners, shared actuator file) |
| excitation design and a fitting module with uncertainty and a held-out split | missing |
| structured model terms beyond PACE's (efficiency map, Stribeck, current loop) | missing in the actuator model |
| real-arm data (one joint on a bench; the arm with a known load) | missing |
| the policy-training experiment (five treatments, seeds, real run) | missing |
| design side: payload by pose, rated and peak, scan, path test | done in simulation with the payload added analytically; missing: the closed-loop physical-payload check, the published-curve prediction (UR5e), the data-sheet-versus-identified design sweep (the design check has a sweep and a motor catalogue to build on) |
| a quantified fault-injection run | missing |
