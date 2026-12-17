# Case study: keeping a tray steady while a humanoid changes posture

Date: 2026-12-16. Input: an inbound collaboration message from a business development manager at TianJi Intelligence (arm and dual-arm supplier). Purpose: use it to test
`docs/research-proposal.md` on a concrete task, from the industry and the research side, and improve the plan. **Nothing has been sent to the sender, and I have not seen the
attached product overview.**

## 1. What the message offers, read critically

| offer | what it really is | what it leaves out |
|---|---|---|
| 1. map a representative torso motion to an equivalent change in the arms' target poses | a kinematic substitution: replay on a fixed-base arm the arm-side motion that would hold the tray still while the torso moves. This is the "delta-command" idea already published ([arm-torso compensation for industrial carrying](https://arxiv.org/pdf/2511.21169): a compensatory offset to the end-effector pose in the torso frame) | the disturbance itself: torso acceleration, base compliance, torso-state latency, vibration. A fixed bench base is rigid and still, so only the arm's *response to a perfect command* is tested, not the detect-and-compensate loop |
| 2. reproduce the compensated lift on Marvin Pro with several tray loads | an arm tracking test under load | how the tray is held (two arms: a closed chain with an indeterminate squeeze force; hand or gripper contact compliance), the friction of the tray surface and object, and which arm variant and low-level interface is used |
| 3. compare tray tilt and settling time before the full humanoid | two proxy metrics | the quantity that decides whether an unsecured object stays: tangential against normal contact force at the object (see 2), and repeat counts, baselines, and an equivalence claim between bench and humanoid |

**The sender.** The company and the product are real in public sources: a fixed-base dual-arm platform, 14 degrees of freedom (7 per arm, hands excluded), about 80 kg, shown
by NVIDIA at CoRL 2026 on a custom build ([TechNode](https://technode.global/prnasia/tianji-intelligence-debuts-21-dof-dexterous-hand-at-corl-2026-as-nvidia-demos-gr00t-2-on-custom-marvin-pro/),
[retailer listing](https://www.roboticscenter.ai/store/product/tianji-marvin-pro)). The arm figures I found come only from retailer pages and differ between listings (5 kg at 615 mm
and 6 kg at 696 mm for two variants; a series page gives 3 to 20 kg); there is no official data sheet in what I found. "Supplied arms to Galbot" is not confirmed by my searches.
Treat it as a plausible, unverified offer; verify through the company's official channels before sharing lab information, and do not open attachments from an unverified
sender on a lab machine.

**Questions to settle before saying yes (these also decide whether the research is possible):**
1. Low-level access: control modes (position, velocity, torque, impedance), rate, latency, current or torque read-back, firmware gains, a documented command law. Without feedback signals identification is much weaker.
2. Joint data: motor, ratio, transmission type, rated and peak torque, efficiency, URDF or CAD with inertias, and how the rated payload is defined (pose, centre of gravity).
3. Is there a lift axis or waist on Marvin Pro, or is it fixed-base only? The "torso motion" has to come from somewhere: a motion platform or the lab's humanoid.
4. Terms: loan or purchase, who owns the data, publication freedom (including negative results), no exclusivity, safety responsibility for a 80 kg system near people.
5. Which torso motion: the lab must supply logged joint and IMU data from its humanoid; the vendor has none.

## 2. The task, as physics

An unsecured object on a tray stays if the contact force is inside the friction cone. With the tray frame's acceleration `a` (gravity included as `a - g`), normal component
`a_n` and tangential component `a_t`:

`object stays  <=>  m |a_t| <= mu m (a_n)`  (and, for a tall object, the moment about its edge keeps it from tipping)

So the decision-relevant quantity is the **retention margin** `mu a_n - |a_t|` over the whole motion, not the tilt angle: a tray tilted by `atan(mu)` already makes a static object slide, and a
level tray can still fail under a horizontal acceleration above `mu g`. Tilt and settling time are inputs to that margin, useful but not the verdict. (`mu` is object and surface
dependent and has to be measured; it is the largest single uncertainty in the task.)

What limits how well the arms can keep the margin positive when the torso moves:
- the **bandwidth and delay** of the arm and its command path: a compensation command with delay `T` cannot cancel disturbance components much faster than about `1/(2 pi T)` and can make them worse near the loop's limit;
- **torque saturation** during the lift with the tray load (the Load test's moving-path result for the heaviest tray);
- **joint friction, backlash and belt or gear compliance** at the wrist, which put a small, load-dependent orientation error on the tray (and stiction can make it hunt);
- the **drive law and gains** (a stiff position law passes base motion into the tray; an impedance law trades tracking for compliance);
- the **grasp**: two arms holding one tray make a closed chain whose internal force is set by the contact and controller, not by statics.

## 3. How simulator evaluation answers "which design and which controller for this task"

The pipeline, as a loop (it is the model-maturity ladder of the process report applied to one task):

1. **Task requirements as numbers, not words:** tray mass range and size, lift range and time, allowed retention margin, torso disturbance spectrum (from the lab's logs), `mu` range.
2. **Candidates:** arm variants (payload class, reach, drive), mounting geometry (shoulder separation, offset from the torso), controller (no compensation, feed-forward delta-command with delay compensation, tray-tilt feedback from an IMU, impedance, learned residual such as [SteadyTray](https://arxiv.org/pdf/2603.10306), which in the snippets I saw is a simulation result).
3. **Parallel evaluation:** candidates x loads x disturbance realisations x actuator-parameter samples, with the identified drive law, delay and friction, closed chain for the two arms, tray and object with contact friction. Output per candidate: probability that the margin stays positive, settling time, torque margin, and the **compensation envelope**: the set of torso motions (amplitude, frequency) the candidate can hold, per tray load.
4. **Select and stress** the best few: worst-case disturbance, actuator posterior corners, degraded friction.
5. **Bench** (the vendor's offer) on a motion platform where the base moves for real, then **humanoid**.
6. **Compare** predicted and measured verdicts; update the posterior; repeat.

What the simulator can say that a bench cannot: the whole design space at once (arms, loads, mountings), stability with margin (the compensation loop's gain and phase margin under delay uncertainty), and failure modes before an 80 kg machine is near a person. What it cannot say without the
identification step: whether the arm really has the bandwidth and friction it was given in the data sheet, which is exactly the decision-accuracy question of the proposal.

## 4. Industry view

- **Buyer of arms for a humanoid:** the question is "will this arm hold a tray steady with the torso I have, with margin, and which of the three variants is enough"; a calibrated verdict in advance saves integration iterations on a full humanoid.
- **Vendor:** a published, task-level result with the arm; a credible way to show payload and bandwidth honestly (rated against peak, as in the reBot B601 check where one data-sheet figure passes in 100 % or 17 % of poses depending on the torque reading); data from a research lab; lead generation. The incentive to show only favourable cases is real: agree the metrics and the right to publish before the tests.
- **Acceptance test:** a task-level pass or fail with a confidence statement is what a customer can put in a contract; "tilt below x degrees at y kg" is the proxy usually written; the retention margin is better.
- **Lab:** loaned hardware, a real task, access to a commercial arm's behaviour without its internals (gray-box identification).

## 5. Research view

- The proposed bench is itself a **surrogate** for the humanoid, exactly as a simulator is a surrogate for the bench. The proposal's question applies at every level: how well does each level predict the verdict at the next, and how sure is it? This turns the offer from a vendor demonstration into the proposal's **real anchor (E7) and a bench-to-humanoid transfer study**: three levels (simulation, bench, humanoid), one set of verdicts, predictive validity measured along the chain.
- It extends the proposal from **static design verdicts** (payload at a pose) to a **dynamic task verdict** (retention margin under base motion), where delay, bandwidth and friction decide, so identification matters more and the "does the data sheet suffice" curve should be steeper.
- Prior art on the task (from search snippets): [SteadyTray](https://arxiv.org/pdf/2603.10306) (residual RL for tray transport on a biped, simulation results seen), SoFTA (end-effector stabilisation), the delta-command arm-torso approach above, and [a paper observing that decoupled approaches treat the payload as a static mass](https://arxiv.org/html/2603.14308v1). None of these, as far as the snippets show, validates the simulator's verdicts against a bench or reports calibration of a stability or retention verdict; the controllers are the contribution there, not the evaluation.
- The compensation concept is **not** our contribution. The contributions are the verdict protocol, the compensation envelope with confidence, and the bench-to-humanoid validity measurement.

**Weaknesses to fix in the experiment as offered**

| weakness | fix |
|---|---|
| bench base is rigid and still, torso disturbance missing | put the arm base on a motion platform (or a linear stage or shaker) driven by logged torso motion; otherwise state that only arm-side tracking is tested |
| metrics are tilt and settling time | add retention margin from a tray-mounted IMU, measured `mu`, success count over repeats |
| no baselines | no compensation; open-loop delta-command; delta-command with feed-forward delay compensation; tilt feedback |
| "several tray loads" | span the arm's rated and peak torque readings (the same loads the Load test marks as passing by peak and failing by rated) |
| one arm, one operator | repeats, several mounting poses, report spread; pre-register the metrics |
| unknown arm internals | gray-box identification from encoder (and current if exposed) with excitation before the task runs |

## 6. Changes to the research plan

Added to `docs/research-proposal.md`:

- **E8 Task verdict in simulation (hardware-free):** extend the virtual-arm pool with the tray task (two arms, closed chain, a sliding object, a base-motion disturbance from a logged or synthetic spectrum). Verdicts: retention, settling time, torque margin, stable compensation gain. Measures: decision accuracy and coverage against the richer truth simulator, as in E2, plus the compensation envelope per candidate.
- **E9 Bench-to-humanoid validity:** with the vendor offer or an equivalent bench, run the same verdicts at three levels and report how well each predicts the next. Needs hardware and the lab's torso logs.
- **Hypothesis H-F (dynamic):** for the tray task the identified delay and friction change the compensation envelope by more than the data-sheet-only model does (the envelope's bandwidth edge moves with delay), and decision accuracy rises faster with bench time than for the static payload verdict.
- **Hypothesis H-G (surrogate chain):** a bench with a moving base predicts the humanoid's retention verdict better than a bench with a fixed base replaying the delta command; if not, the fixed-base bench is a tracking test only.

The payload model in the Load test is a rigid point mass at the tool frame; the tray task needs a **sliding or contact payload** and a **closed-chain two-arm** model. That is also a MuJoCo against Isaac conformance case (closed chains and contact friction are handled differently).

## 7. A counter-proposal, if the lab wants to proceed

Accept the bench idea, but on these terms: the arm side of the experiment goes on a motion platform with the lab's logged torso trajectories; metrics (retention margin, settling time, success rate over repeats) and baselines agreed in writing beforehand; low-level data and the arm's model parameters shared; the lab may publish all results including negative ones and any identified parameters; no exclusivity; safety review for the 80 kg system. In return the lab provides the torso logs, the identification and simulation study, and a task-level report the vendor may cite with attribution.

Do not reply or share lab data until the sender is verified and the lab (or the user) has decided to proceed.
