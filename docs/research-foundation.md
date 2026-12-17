# Research foundation: one identified actuator model from design to deployment

Status: an evaluation of the repository as it stands (2026-12-15) and a proposed research topic. The literature below was read through
search results and abstracts, not in full: check each claim against the paper before citing it. Items marked (unverified) rest on a
secondary summary only.

## 1. The idea, stated so it can be tested

> A robot arm's actuators are identified once, from short recorded runs, into a model that is used three times: to **verify the
> mechanical design** (reach, payload by pose, torque and speed limits) before building, to **train control policies without wide
> actuator randomisation**, and to **find faults in a controller in simulation** before it touches hardware.

Four claims are inside it, and each needs its own evidence:

| claim | what would support it | what exists today |
|---|---|---|
| A. A model fitted to short runs predicts a held-out run of the same joint, in MuJoCo and in Isaac | held-out RMS error, per joint, per simulator, with parameter uncertainty | forward model only; no fitting code of ours |
| B. With that model, wide actuator randomisation is unnecessary: training converges faster and transfers at least as well | sample-to-threshold and real tracking error, 5+ seeds, against wide randomisation | nothing run |
| C. The same model gives payload, torque and reach limits that match measurements better than the data sheet | held-out measured holding payloads by pose | model and tool exist; no measurement |
| D. A dry run in simulation finds the faults that would hurt on hardware | a recorded case where it predicted a real failure (and a count of misses) | the dry-run loop exists; one replication of someone else's data |

## 2. Where the literature already is (and what that does to the novelty)

**Claim A is not new.** Learned actuator networks closed the gap for ANYmal ([Hwangbo et al., Science Robotics 2019](https://arxiv.org/abs/1901.08652):
an MLP from a short history of position errors and velocities to torque, trained on real data). PACE ([Bjelonic, Tischhauser, Hutter, arXiv 2509.06342](https://arxiv.org/html/2509.06342v1))
identifies physical actuator and joint parameters (armature, friction, delay) with CMA-ES in Isaac Lab as an alternative to a black box, and
reports transfer to ten more robots without randomising dynamic parameters (unverified: from summaries). Isaac Lab ships ideal-PD,
DC-motor, delayed-PD and net actuators ([docs](https://isaac-sim.github.io/IsaacLab/release/3.1.0/source/concepts/actuators.html)),
Isaac Sim has a [System Identification extension](https://docs.isaacsim.omniverse.nvidia.com/latest/robot_setup/ext_isaacsim_robot_setup_sysid.html),
and MuJoCo has [mujoco-sysid](https://pypi.org/project/mujoco-sysid) (inertial parameters, not gains) and a differentiable MJX approach
([Kovalev et al., arXiv 2508.04696](https://arxiv.org/html/2508.04696v1), unverified). Identification of the robot's rigid-body parameters from
optimised excitation is classical ([Swevers et al. 1997](https://core.ac.uk/download/357214712.pdf) and the Gautier line).

**Claim B is contested, not settled.** Evidence for: a learned actuator model with randomisation off transferred where randomisation over an
idealised model failed ([arXiv 2611.03138](https://arxiv.org/pdf/2611.03138), unverified); a small number of identification rollouts
closed most of the gap in a sim-to-sim pendulum study, and broad randomisation that contained the true system did not replace measurement
([arXiv 2606.22062](https://arxiv.org/pdf/2606.22062)). Evidence against or qualifying: a learned actuator net helped on flat ground and
failed on stairs, until friction-aware randomisation was added ([arXiv 2503.01255](https://arxiv.org/pdf/2503.01255)); gear-driven humanoid work
argues randomisation can make policies conservative but cannot teach fine actuator behaviour ([arXiv 2204.03897](https://arxiv.org/pdf/2204.03897));
a manipulation paper randomises an actuator model that already has torque-speed saturation and backlash ([arXiv 2601.02778](https://arxiv.org/pdf/2601.02778)).
The survey on the [reality gap](https://arxiv.org/html/2510.20808v1) treats identification and randomisation as complements. Nearly all of this is
legged robots; I did not find a head-to-head on a manipulator arm.

**Claim C has a long history in one corner and a gap in another.** Dynamic load-carrying capacity (Wang and Ravani 1988), dynamic
capability equations ([Bowling and Khatib](https://ai.stanford.edu/manips/publications/pdfs/Bowling_2005_TransRA.pdf)), a 2024 analysis showing a
published payload is one worst-case number and that arms can carry more along a given trajectory ([arXiv 2409.18939](https://arxiv.org/html/2409.18939v2)),
and design-phase toolkits ([Sim4RAD, arXiv 2610.17534](https://arxiv.org/pdf/2610.17534), MATLAB) all compute torque against rated and peak limits.
Motor and geometry co-design is further along ([Stein et al., arXiv 2310.03132](https://arxiv.org/abs/2310.03132v1)). What I did not find: such an analysis
driven by an actuator model that was identified from the same robot and then checked against a measured holding payload.

**Claim D** is the premise of every sim-to-real paper; the new part would be a quantified miss rate.

Consequence: "system identification of actuators for MuJoCo and Isaac" is a tool, not a contribution. A contribution has to sit in the
join (one model, three uses), in the evidence (claim B on arms), or in the audit (claim C against data sheets).

## 3. Evaluation of the current work

**Strengths, in the repository now**

- A single actuator definition for every simulator runner, PACE-compatible (DC-motor torque-speed line, torque delay, encoder bias,
  armature, viscous and Coulomb friction; `robotnode/src/robotnode/actuator.py`), with a two-rating motor model (rotor peak and rated torque,
  ratio, efficiency, current) that gives the output peak and rated torque.
- `dryrun`: commands (waves, chirps, steps, replays), the same run loop on MuJoCo, Isaac and a real robot, a safety monitor, recordings in a fixed format
  (`docs/dryrun.md`). It reproduced PACE's published ANYmal in-air recording from the authors' fit at 1.08 degrees RMS against PACE's own simulation's 0.83.
  That is a replication of their result, not a result of ours, and the gap to their simulation is unexplained.
- The design check and Load test: budget, finite elements, payload held at each pose by rated and by peak torque, weakest and strongest pose,
  static and moving path tests with the payload added by inverse dynamics.
- A worked comparison with a data sheet (reBot B601-RS): the published reach and joint ranges differ from the URDF (785 against 754 mm; joints 2 and 3 are 180 degrees in the URDF and 220 on the page);
  the published 2.5 kg is inside the peak torque everywhere but a continuous hold only near the base; the published 5 kg fails by peak torque at reach.

**Weaknesses, stated plainly**

1. **There is no identification yet.** The studio reads a fit; it does not make one. No excitation design, no fitting, no uncertainty, no held-out validation.
2. **No real data.** No hardware run exists in the repository for any arm of the design work. The reBot's motor ratings come from dealer listings,
   and the rotor-side values are worked back from output torques with efficiency fixed at 1.
3. **The Load test is circular as evidence.** It measures a simulated arm built from the URDF and the actuator file we supplied, with the payload added
   analytically. It checks that the pieces agree with each other, not that they agree with the world. Its value is as a design tool until a measured holding
   payload confirms it.
4. **The model structure is thin for the actuators in question.** Quasi-direct-drive and geared joints have efficiency that depends on torque, speed and
   direction, stiction (Stribeck), backlash, temperature drift, current-loop and voltage limits. The model has a constant efficiency, Coulomb and viscous
   friction, and a pure delay. That may be enough for PACE's legged robots; it is a hypothesis for a 40:1 arm joint.
5. **No sim-to-sim number.** MuJoCo and Isaac runners share the actuator file, but the gap between the two simulators on the same command has not been
   measured, and it bounds how much of any later "sim-to-real gap" is the simulator rather than the actuator.
6. **No policy-training experiment.** Claim B, the strongest selling point, has no code and no data behind it in this repository.
7. **The unmodelled residual.** A point estimate with no uncertainty cannot say how much randomisation is still needed. "No randomisation" is a risky claim;
   "randomisation scaled to the identified uncertainty" is a defensible one.

## 4. The polished topic

**Working title:** *Identify once, use three times: an identified actuator model for design verification, randomisation-free policy training and pre-deployment
fault finding on low-cost robot arms.*

**One-sentence claim:** for geared and quasi-direct-drive arm joints, an actuator model identified from a few minutes of optimised excitation data
(with parameter uncertainty) predicts held-out joint behaviour in both MuJoCo and Isaac to within a stated error, lets a manipulation policy trained
without wide actuator randomisation reach a given performance in fewer samples and transfer with a smaller real-robot gap than wide randomisation, and
predicts the arm's payload limits by pose better than its data sheet.

**Research questions**

- RQ1 (identify): which model structure, from the PACE parameter set plus torque-dependent efficiency, Stribeck friction and a current-loop term, and which excitation, predicts
  held-out runs best per minute of data? Baselines: PACE-style CMA-ES with the plain parameter set, an actuator net, a hybrid (physical model plus a small residual net).
  Report held-out RMS of position and torque, calibrated parameter intervals, and data needed.
- RQ2 (transfer): on a manipulator (reach and track tasks, a loaded variant), compare wide actuator randomisation, identified-and-fixed, and identified plus randomisation
  scaled to the posterior. Measure samples to a return threshold, real tracking error, and robustness to a deliberately changed actuator (temperature, wear, a swapped motor).
- RQ3 (design): how far is the model's pose-dependent holding payload from measured payload (held at a pose until a joint skips, the data sheet's number, and the
  rated-torque thermal limit)? What share of the workspace does the published payload actually hold?
- RQ4 (faults): out of N seeded faults (a limit, a delay, an unmodelled load), how many does the dry run flag before hardware, and how many does it miss?

**Hypotheses (falsifiable):** H1 identified-and-scaled beats wide randomisation in samples to threshold at equal or better real error; H2 the gap between
MuJoCo and Isaac on the same identified model is smaller than the gap between either and the real arm, so the real arm is the thing being identified; H3 published payloads are
worst-case figures that hold across less than the whole workspace by rated torque, and the measured holding payload agrees with the model within 15 %.
Each can fail, and a failure is publishable if the experiment is clean.

**What would be new:** the closed loop (the same identified model drives design, training and verification) with held-out evidence on each leg; a manipulator-arm
study of identification versus randomisation (the literature found is mostly legged); an auditing method for published payloads with measured validation; and an open, reproducible
toolchain. The first is a systems contribution, the second and third are empirical ones. Aim for the empirical ones to carry the paper.

## 5. Plan, cheapest evidence first

1. **Sim-to-sim gap (days, no hardware).** One dry-run spec, identical commands and actuator file, MuJoCo against Isaac. Report per-joint RMS and where it comes from
   (integrator, contact, actuator order of operations). Also explain the 1.08 against 0.83 degree difference on the PACE recording. This is the floor for everything after.
2. **The identification module.** Optimised Fourier excitation with joint, speed and collision limits (Swevers-style, D-optimality); fitting by least squares or CMA-ES with
   profile or Fisher uncertainty; a train and a held-out split by trajectory type; synthetic recovery test first (simulate with known parameters, check they are recovered, and
   show which are not identifiable from the data).
3. **Bench data.** A single joint (DM4310 or RS00 on a bar with a known mass) gives torque, speed, temperature and efficiency curves, and the measured holding torque. Then the arm with a
   known payload held at three poses. This is the step that turns the Load test into evidence.
4. **Policy experiment.** Reach and tracking in Isaac and MuJoCo, three arms of the comparison, 5 or more seeds, a changed-actuator robustness test, then the real arm.
5. **Fault-seeding study** (claim D) on the same arm.
6. **Write-up**, with the negative results: what the model does not capture and where it overfits.

## 6. Risks to the claim

- Identification can fit a trajectory and still fail on a task that visits other speeds and loads (the out-of-distribution problem of actuator nets, which the
  hydraulic-leg and low-cost-servo papers also report). Excitation must span the task's range; validate outside the training envelope.
- Gear efficiency and friction drift with temperature and wear; one identification is a snapshot. Plan a re-identification protocol and measure the drift.
- Randomisation may still win on robustness even when identification wins on speed. The scaled-posterior arm is there to find the trade-off honestly.
- With dealer-quoted motor data and a third-party URDF the physical model starts wrong; the identification must absorb that, and the paper should say what was assumed.
- Different simulators apply armature, friction and the actuator in different orders and units: "the same model" must be tested to be the same, not assumed.

## 7. References (all via search; open and verify before citing)

- Hwangbo et al., Learning agile and dynamic motor skills for legged robots, Science Robotics 2019: https://arxiv.org/abs/1901.08652
- Bjelonic, Tischhauser, Hutter, Towards bridging the gap: systematic sim-to-real transfer for diverse legged robots (PACE): https://arxiv.org/html/2509.06342v1
- Isaac Lab actuators: https://isaac-sim.github.io/IsaacLab/release/3.1.0/source/concepts/actuators.html ; Isaac Lab paper: https://arxiv.org/pdf/2511.04831
- Isaac Sim System Identification extension: https://docs.isaacsim.omniverse.nvidia.com/latest/robot_setup/ext_isaacsim_robot_setup_sysid.html
- mujoco-sysid: https://pypi.org/project/mujoco-sysid ; differentiable MJX identification: https://arxiv.org/html/2508.04696v1
- Swevers et al., Optimal robot excitation and identification, IEEE TRA 1997 (via https://core.ac.uk/download/357214712.pdf); excitation with self-collision avoidance: https://arxiv.org/pdf/2401.16566
- The reality gap in robotics (survey): https://arxiv.org/html/2510.20808v1 ; how a transfer budget should be spent: https://arxiv.org/pdf/2606.22062
- Actuator network with and without randomisation: https://arxiv.org/pdf/2503.01255 ; gear-driven humanoid: https://arxiv.org/pdf/2204.03897 ; dexterous manipulation with an actuator model: https://arxiv.org/pdf/2601.02778
- Low-cost actuator network and torque-sensor-free modelling: https://arxiv.org/pdf/2601.11143 , https://arxiv.org/pdf/2607.11734
- Super-nominal payload handling by inverse dynamics: https://arxiv.org/html/2409.18939v2 ; Sim4RAD: https://arxiv.org/pdf/2610.17534
- Bowling and Khatib, dynamic capability equations: https://ai.stanford.edu/manips/publications/pdfs/Bowling_2005_TransRA.pdf
- Stein et al., application-oriented co-design of motors and motions: https://arxiv.org/abs/2310.03132v1
- Wensing et al., proprioceptive actuator design in the MIT Cheetah: https://dspace.mit.edu/handle/1721.1/119863
