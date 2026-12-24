# Certified, risk-aware design of robot arms and their controllers from identified actuator models

Research proposal, version 2 (2026-12-16). Mathematics and workflow: `docs/research-formulation.md`. Evidence: `research/paper-notes.md` (items 1 to 32).
Checked against the 2026 co-design papers, and against what is built, in `docs/codesign-related-work.md` (2026-12-22).
Earlier framing documents (`research-gap-analysis.md`, `research-process-and-contribution.md`) stay as working notes; where they differ, this file and the formulation win.

## Abstract

Robot arms are sized, tuned and accepted in simulation from data-sheet numbers combined with an engineering safety factor, and the probability that such a verdict is wrong is not stated. We
formulate the choice of an arm's mechanical design (link lengths, motor and ratio per joint, transmission) and of its controller for a given task as a mixed-integer chance-constrained problem in which the
epistemic uncertainty is the posterior of an identified, module-factorised actuator and transmission model and the aleatory uncertainty is the task. We solve it on a finite, enumerated candidate set
against sampled scenarios, which yields a distribution-free certificate on the violation probability of the selected design with respect to the simulator, and we calibrate the whole pipeline (optimiser included)
on a pool of reference arms with known ground truth in a second simulator, which replaces the fixed safety factor by a calibrated one with a finite-sample statement. We further plan which catalogue modules to
measure on a bench by the expected value of the measurement for the design decision. The work is evaluated by the price of ignorance (excess mass or cost at equal true failure rate), the failure rate of
passed designs, the tightness of the certificate and the value of planned measurements, on virtual arms with known truth, on published payload curves and public logs, and on a dynamic tray-holding task.

## 1. Motivation

1. **The decision depends on a reading that the data sheet does not fix.** For the reBot B601-RS, the published rated payload of 2.5 kg is carried in 100 % of sampled poses if the motors' peak torque is the limit (moving) and in
   17 % if the rated torque is (holding); for 5 kg the figures are 75 % and 1 % (`tools/check_rebot_specs.py`, joint-torque Load test). Which torque applies, at what efficiency, in which pose, is not in the number.
2. **Data sheets are not conservative in a known direction.** A two-page simulation study reports a Panda carrying 2.7 times its 3 kg rating over part of its workspace (Pasricha and Roncone, arXiv 2409.18939); the payload definition assumes a pose and a centre of gravity.
3. **Safety factors are conventions.** The design check of this repository uses 2.0 for printed links; nothing ties the number to a failure probability.
4. **Identification improves the model but is not connected to the decisions.** Encoder-only identification of armature, friction and delay is established (PACE, Bjelonic et al.; Duclusaud et al.; Fey et al.) but reports trajectory error and gives point estimates;
   design papers use constant peak-torque limits with no validation (Pasricha and Roncone; Sim4RAD).
5. **Real arms are not independent PD joints.** MIT-mode drives (position, velocity and feed-forward torque channels, firmware limits and latency), balancer springs, timing belts and linkages (pose-dependent ratio, coupled joints) break the per-joint model used in the identification papers.

## 2. Related work and the gap (all papers named were read in full text unless marked; see `research/paper-notes.md`)

| line of work | what it provides | what it does not provide here |
|---|---|---|
| actuator identification and models: PACE, Hwangbo, Fey et al., Duclusaud et al., SPI-Active | models, excitation, Fisher-information experiment design | no parameter uncertainty (PACE, Duclusaud: three optimiser repeats), point estimates; legged or servo benches; no design use; no springs, belts or linkages |
| distributions of simulator parameters: DROPO, BayesSim | a posterior or fitted distribution as the randomisation law | generic dynamics; no actuator structure; no excitation; no design |
| robust and probabilistic actuator and robot design: Bolivar et al. (SEA); Huang and Zardini; reliability-based design optimisation (Bowling, Renaud et al., **not read**, page refused) | robust or probabilistic feasibility with physical limit sets | uncertainty assumed (box sets from the literature; independent Gaussians "taken as given"); no measured posterior; no validation against hardware |
| scenario theory: Garatti and Campi (CDC 2023: generic decision space, mixed-integer allowed), Care et al. 2026, applications by Altiner et al. and Shirai et al. | a distribution-free certificate after solving; robotics uses in control and trajectory design | certificate is about the sampling law; applications show the pitfalls (stated sample size not used; Gaussian tightening optimistic); not applied to design with an identified posterior |
| simulator error, selection and calibration: Flynn (Fidelity Regret), Stanton et al., Arcones et al., Pourkamali-Anaraki et al., Learn-then-Test, conformal risk control, conformal selection | regret as a metric; the failure of guarantees under optimiser selection; the discrepancy-parameter identifiability problem; finite-sample calibration of a tuned parameter | no application to a design safety factor; selection effect handled by weighting or ignored; discrepancy models shown on synthetic data |
| experiment design for a goal: Zhong et al., Attia et al., Go et al. | goal-oriented criteria, the c-optimal equivalence, a preposterior decision-cost criterion | no robot, no actuator model, one observation design (Go et al.), no catalogue-module selection |
| ranking simulators by outcomes: SIMPLER (Pearson, MMRV), prediction-powered real-to-sim evaluation (summary) | decision-level validation for policies | not for designs or gain choices |
| design sweeps and co-design: whegged and manipulator co-design, Sim4RAD (**snippets**) | design search by simulation | nominal models; hardware check by the standard route only |

**Gap.** No work found connects (a) a measured, module-factorised actuator-and-transmission posterior, (b) a certificate on the violation probability of an optimiser-selected mixed-integer design, (c) a calibration of the whole pipeline to a ground truth that yields a safety factor with a finite-sample
statement, and (d) a plan for which modules to measure to reduce design risk. Each of (b), (c), (d) has a close published relative named above; none was seen applied to arm design with actuators. This is a statement about the papers read and the searches made, not a proof of absence.

## 3. Problem statement

Design `x` (continuous and catalogue-discrete), controller `kappa`, task scenarios `s ~ P_S` and disturbances `omega ~ P_Omega`, actuator and transmission parameters `theta ~ pi(. | D)` (posterior, module-factorised), simulator `F`, normalised margins `g_j >= 0`
(torque, speed, retention of an unsecured object, loop stability, reach, deflection). Problems (P1) joint chance constraint and (P2) `(epsilon, delta)`-feasibility (confidence `1 - delta` about the actuators that at least `1 - epsilon` of the tasks succeed) are defined in `docs/research-formulation.md`, sections 3 and 4.
The nominal problem (P0: data-sheet parameters, worst scenario, safety factor) is the baseline.

## 4. Approach

1. **Identification into a module-factorised posterior.** Structured model: drive law (MIT mode) then transmission (ratio possibly varying with pose, belt compliance and backlash, direction-dependent efficiency) then joint with balancer spring. Posterior by Laplace or MCMC; decision identifiability (the width of the verdict interval, not of the parameters) is reported alongside parameter identifiability, because the margin at a held pose depends on the sum of gravity, spring and friction torque, which can be determined while their split is not.
2. **Solve and certify.** Enumerate a finite candidate set (catalogue pruning by equal-mass dominance), evaluate it on `N` posterior-and-task scenarios in parallel, solve the scenario program with constraint removal, and obtain `eps(s_N)` from the Garatti-Campi equation (for example `N = 1000`, `beta = 1e-3`, `k = 10` gives 2.9 %).
3. **Calibrate against truth.** Treat one design problem instance (an arm with its truth simulator and task) as the calibration unit; run the identical pipeline on every instance of a reference pool; choose the margin `lambda_hat` by Learn-then-Test so that among passed designs the true failure probability is at most `alpha` with confidence `1 - delta` over the pool. The optimiser's selection effect is inside the unit, so exchangeability holds across instances.
4. **Plan measurements.** Select catalogue modules (and excitation) to bench-test by the expected value of the measurement for the design objective at fixed certified risk; screen by the c-optimal criterion with `c = grad_theta g_j` at the incumbent.
5. **Control verdicts.** Stable gain with probability `1 - epsilon` from the delay posterior (closed form `k = pi / (2 F_T^{-1}(1 - epsilon))` for an integrator loop); compensation envelope `A(omega) <= mu g / (omega (T + tau_b))` at low frequency; both used as simulator unit tests and screens.

## 5. Research questions and hypotheses

- **RQ1 Price of ignorance.** At equal true failure rate, how much mass or cost does a nominal data-sheet design carry compared with a design from the identified posterior, and compared with a worst-case box-robust design?
  **H1** the posterior design has lower `J` than both at the same true failure rate; **H5** the gap is larger for belt, harmonic and spring joints than for direct drive. Falsified if the data-sheet design with a modest safety factor is as good.
- **RQ2 Calibrated guarantee.** Does the pool-calibrated margin keep `P(fail | pass) <= alpha` on a fresh pool, and does the uncalibrated posterior pipeline exceed `alpha` under model mismatch?
  **H2** yes for the calibrated pipeline (checked by repeated resampling of calibration and test pools), no for the uncalibrated one. **H3** the scenario certificate `eps(s_N)` is within a stated factor of the true violation probability of the selected design when the model is matched and looser, but still valid for the simulator world, under mismatch (the certificate is about the simulator; the calibration is about the truth).
- **RQ3 Measurement planning.** Does planning by expected value choose bench measurements that reduce `J` at fixed certified risk more than random, cheapest-first or uniform selection, and how often does the c-optimal screen agree with the nonlinear criterion? **H4** yes; the agreement is reported, no threshold promised.
- **RQ4 Model and conformance.** How large is the MuJoCo to Isaac difference of the same actuator law per component (delay, clipping, friction, armature, integrator), and does the structured model reduce held-out error by regime? **H7** the difference is below identification error for the plain PD law and above it for the MIT law with feed-forward unless implemented identically.
- **RQ5 Dynamic task.** For the two-arm tray task under base motion, do identified delay and friction move the compensation envelope more than the data-sheet model, and does a moving-base bench predict the humanoid better than a fixed-base replay? **H6** yes to both; if not, the simple bench suffices (a useful negative).

## 6. Evaluation plan

**Reference pool with known truth.** Hundreds of virtual arms: link lengths, motor and ratio, transmission type, spring preload, belt stiffness, friction. The truth simulator is a different engine with richer physics (Stribeck friction, backlash, belt compliance, firmware quantisation), so that the identifier does not
identify its own model. The truth gives the exact feasibility, the true violation probability by Monte Carlo and the truth-optimal design.

**Baselines.** B0 nominal data sheet with safety factor 2.0 (P0). B1 box-robust worst case (Bolivar-style sets). B2 point-estimate identification (PACE-style). B3 posterior with certificate but no calibration. B4 the full method.

**Metrics.** Price of ignorance (`J` above the truth optimum at equal true failure rate); failure rate among passed designs; selection regret `max_d s_ref(d) - s_ref(d_chosen)` (Flynn); certificate tightness `eps(s_N)` against true `V`; coverage and width of verdict intervals; rank correlation and MMRV for design rankings (SIMPLER); bench minutes and number of simulator evaluations.

| id | experiment | tests | hardware |
|---|---|---|---|
| E1 | data-sheet audit: published rated and peak figures against the two torque readings for arms with published payload (reBot RS, PAROL6, a manufacturer family to be taken from datasheets) | motivation (1) | none |
| E2 | decision identifiability and coverage on the virtual pool, generic against decision-targeted excitation | H2 (interval part), RQ3 | none |
| E3 | accuracy and interval width against bench minutes, per transmission type | H5 | none |
| E4 | certificate tightness: `eps(s_N)` against truth `V`, matched and mismatched model | H3 | none |
| E5 | MuJoCo and Isaac conformance with an MIT-law actuator type, per-component decomposition | H7 | none |
| E6 | calibrated safety factor by Learn-then-Test, repeated resampling of pools | H2 | none |
| E7 | price of ignorance B0 to B4 | H1, H5 | none |
| E8 | measurement planning: planned module sets against random, cheapest-first, uniform | H4 | none |
| E9 | control verdicts: stable-gain probability and compensation envelope against simulation | H6 (analytic part) | none |
| E10 | dynamic tray task on the virtual pool (two arms, sliding object, base motion), compensation envelope per candidate | RQ5 | none |
| E11 | real anchors: published payload curves with one point fitted and the rest held out; public logs (BAM servo logs, PACE dataset); a bench joint | validity of the pool's conclusions | public data (needs the user's yes to download), a bench joint if available |
| E12 | bench-to-humanoid validity: the same verdicts at three levels (simulation, bench with moving base, humanoid) | RQ5 | the vendor bench and the lab's torso logs (`docs/case-study-tray-compensation.md`) |

E1, E5 and a first version of E4 are the cheapest and decide whether the rest is worth running.

## 7. Contributions (what may be claimed, and what may not)

**Claimed (each to be defended by the experiments, and each could come out negative):**
- **C1** a formulation of arm design plus task as a chance-constrained mixed-integer problem with a module-factorised identification posterior as the epistemic law, and its certified solution on a finite candidate set (certificate of Garatti and Campi applied with an exact support count);
- **C2** pipeline-level calibration giving a calibrated safety factor with a finite-sample statement against a ground-truth reference, covering optimiser-selected designs, and its price in the structured-model setting;
- **C3** measurement planning over catalogue modules by the expected value of the measurement for the design decision, with a c-optimal screen;
- **C4** the structured drive, transmission and spring model with decision identifiability analysis, and the cross-simulator conformance test with per-component decomposition (enabling result and open benchmark).

**Not claimed:** scenario theory, Learn-then-Test, conformal methods, expected value of information, actuator identification, or that simulation replaces hardware. The statement proved is about the truth simulator; the link to a real arm rests on the anchors (E11, E12).

## 8. Assumptions and threats to validity

A1 the target design problem is exchangeable with the pool (report a distance; no claim outside the pool's support); A2 the truth simulator represents the real arm (anchors, different engine, richer physics); A3 the pipeline holds no state fitted across instances; A4 the margin grid and loss are fixed before outcomes are seen;
A5 a minimum pass rate. Further: the scenario certificate needs a deterministic selection rule (enumeration, fixed tie-break) so that `s_N` is defined; large `s_N` loosens it; the mass and inertia rule used when scaling link lengths drives the result and must be validated against real CAD masses (the PAROL6 URDF masses exceed the manual's by about 15 %);
an optimiser exploits model error, so candidates are restricted to the validated range and finalists are re-scored at higher fidelity. Venue (my judgment): with virtual pool, public logs and published curves this suits a methods paper (RA-L, T-ASE or ICRA level); a top learning venue would want the hardware result.

## 9. Work plan

1. Verify the mathematics on paper: the dominance proposition, the loss equivalence, the consistency conditions of the Garatti-Campi decision scheme for constraint removal; read the remaining parts listed in `research/paper-notes.md`.
2. E1 and E5 (MIT-law actuator type in both runners); virtual-arm generator with a validated mass rule and the truth engine.
3. Pipeline, scenario solver and certificate (E4), calibration (E6), price of ignorance (E7).
4. Measurement planning (E8), control verdicts (E9), tray task (E10).
5. Anchors (E11), then the bench study (E12) if the lab and the vendor proceed.

## 10. References (links from the searches; items marked * read in full or in large part)

*[PACE](https://arxiv.org/abs/2509.06342); *[Hwangbo et al.](https://arxiv.org/abs/1901.08652); *[Fey et al.](https://arxiv.org/abs/2502.10894); *[Duclusaud et al.](https://arxiv.org/abs/2410.08650); *[SPI-Active](https://arxiv.org/abs/2505.14266);
*[DROPO](https://arxiv.org/abs/2201.08434); *[BayesSim](https://arxiv.org/abs/1906.01728); *[Actuator Reality Shaping](https://arxiv.org/abs/2607.02205); *[Hu et al., static friction](https://arxiv.org/abs/2503.01255); *[transfer budget](https://arxiv.org/abs/2606.22062);
*[Pasricha and Roncone](https://arxiv.org/abs/2409.18939); *[Sim4RAD](https://arxiv.org/abs/2610.17534); *[reality-gap survey](https://arxiv.org/abs/2510.20808);
*[Bolivar et al.](https://arxiv.org/abs/1812.04771); *[Huang and Zardini](https://arxiv.org/abs/2603.14047); *[Altiner et al.](https://arxiv.org/abs/2407.11392); *[Shirai et al.](https://arxiv.org/abs/2203.02616);
*[Garatti and Campi, CDC 2023](https://marco-campi.unibs.it/pdf-pszip/2023-CDC.pdf); [Campi and Garatti 2018](https://marco-campi.unibs.it/pdf-pszip/Wait-and-judge.PDF); *[Care et al. 2026](https://arxiv.org/abs/2602.15568);
*[Fidelity Regret](https://arxiv.org/abs/2611.22263); *[Stanton et al.](https://arxiv.org/abs/2210.12496); *[Arcones et al.](https://arxiv.org/abs/2312.00664); *[Pourkamali-Anaraki et al.](https://arxiv.org/abs/2401.02008);
*[Zhong et al.](https://arxiv.org/abs/2403.18072); *[Go et al.](https://arxiv.org/abs/2605.26093); *[Attia et al. / Saibaba](https://arxiv.org/abs/1802.06517);
*[Learn then Test](https://arxiv.org/abs/2110.01052); *[conformal risk control](https://arxiv.org/abs/2208.02814); *[conformal selection](https://arxiv.org/abs/2210.01408);
[SIMPLER](https://arxiv.org/abs/2405.05941); [SteadyTray](https://arxiv.org/abs/2603.10306) (summary); [arm-torso compensation](https://arxiv.org/abs/2511.21169) (summary); [whegged co-design](https://arxiv.org/abs/2405.05096) (summary);
[heavy-duty manipulator co-design](https://arxiv.org/abs/2610.36996) (summary); [Bombois et al. least costly identification](https://dumas.ccsd.cnrs.fr/LMC-IMAG/hal-00413370v1) (summary); [Hjalmarsson 2009](https://www.kth.se/social/upload/525e5cdaf276545124e66218/hjalmarsson_ejc_2009.pdf) (summary);
[RBDO of robot dynamic performance](https://curate.nd.edu/show/00000001s1r) (not read: HTTP 403).
