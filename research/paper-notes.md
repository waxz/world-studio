# Reading notes on the key papers

Status: all 15 papers read (main text, extracted with pdftotext; figures were not viewed, so results that exist
only in plots are not covered, and some appendices were skipped). Readers were subagents; I re-read the one
paper they could not match myself.
Page numbers are PDF pages. Nothing here is copied from the papers beyond short phrases.

Correction found while reading: the file for arXiv 2510.01708 is **PolySim** (a G1 humanoid,
multi-simulator training), not the ANYmal Isaac Lab to MuJoCo study. The real ANYmal paper is
"Towards Effective Sim-to-Real Policy Transfer via Sim-to-Sim Transfer on Quadruped Robots"
(a course-report-style preprint, hosted on the author's site; no arXiv ID found). Both are in `papers/`.

## 1. PACE (Bjelonic, Tischhauser, Hutter; arXiv 2509.06342)
- **Model.** PD torque, saturated, with joint dynamics `Ia*qdd + d*qd = sat[Kp(q_cmd-q+q_b) - Kd*qd] + comp + friction`
  and one global delay. Identified per joint: armature, viscous damping, Coulomb friction, bias; one delay.
  Saturation limits are taken from the vendor, not fitted (p7-8). PD gains and torque constant are left out
  because scaling them together leaves trajectories unchanged (non-identifiable, p8).
- **Data.** 20-60 s chirps, base fixed in air, no contact, encoders only (no torque sensor); about 20 s per robot.
- **Optimiser.** CMA-ES, 4096 parallel environments each with its own parameter vector, about 100 iterations, 10-24 h.
- **Simulator.** Isaac Gym only. No MuJoCo, no second simulator.
- **Evaluation.** Held-out PD gains and trajectories are shown as overlays, not as a table of errors. The baseline
  (the 2019 actuator net) is not an equal-data comparison (p15).
- **No randomisation claim.** Dynamics randomisation was not used (p9), but there is no ablation against it, so
  "unnecessary" is asserted, not tested. The authors say it does not remove the value of randomisation (p15).
- **Gaps.** No uncertainty or identifiability analysis of the fit, no manipulator, no loaded joints. Full-robot fitted
  inertia on one robot is about 4x the single-drive expectation (p18): the fitted values are lumped, not physical.
- **Code.** github.com/leggedrobotics/pace-sim2real.

## 2. Actuator Reality Shaping (Yamamori et al.; arXiv 2607.02205)
- Opposite approach: reshape the real joint to behave like the simulator's ideal PD model, with a 2-DoF cascaded
  controller and a disturbance observer. Only motor constant and inertia are fitted, coarsely.
- A 7-DoF arm reaches with 1.3e-3 m end-effector deviation against 3.7e-2 m for the factory cascade (p7), 5 trials.
- It still uses domain randomisation for some tasks (p14). It has no comparison with identification (no PACE, no
  actuator-net baseline). It admits constant inertia fails for quasi-direct-drive joints (p8).
- Isaac Sim only, high-ratio Dynamixel servos only.

## 3. Impact of static friction (arXiv 2503.01255, hexapod)
- A sealed-motor hexapod where static friction was about 1% of peak torque. Conventional randomisation without
  static friction failed on forward walking.
- Fix: randomise static friction over a very wide range (0 to 1.2x), not match it. Training directly on the identified
  friction left the robot stationary (p6). The actuator net, trained on narrow backward-walking data, did not climb
  stairs; the authors only hypothesise why (p5).
- Qualitative only: one robot, no seeds, no statistics. Evidence that an unmodelled friction regime is decisive,
  and a warning that "identify and then narrow" is not automatically right when the friction structure is wrong.

## 4. Transfer budget (Rizvi and Tomar; arXiv 2606.22062)
- A toy: a pendulum with 2 unknown parameters, identifier model class contains the truth. 10 seeds, paired bootstrap.
- Result: 10 rollouts of identification gives +427 return; then a zero-width randomisation band is best; wide bands
  are significantly worse (p3). The authors state this does not show fidelity beats breadth under model mismatch (p4).
- Point estimate only; band not tied to a posterior. Supports "identify first" in the identifiable regime, nothing more.

## 5. PolySim (arXiv 2510.01708)  [the mislabeled file]
- Trains a G1 humanoid across IsaacGym, IsaacSim and Genesis, tests on MuJoCo. Unseen-MuJoCo success 0.564 with all
  three, 0.500 with IsaacGym alone, 0.036 with IsaacSim alone (Table I, p6): the engine matters a lot.
- Engine differences are listed in one sentence (p2); no per-component decomposition, no seeds or intervals.

## 6. Sim-to-sim ANYmal, PhysX to MuJoCo (the real one)
- ANYmal-C flat-ground PPO policy trained in Isaac Lab 2.3.0, replayed in MuJoCo 3.3.6, 25 s rollouts.
- Directly relevant finding about actuators: to keep the policy stable in MuJoCo the authors had to raise the
  position gain from 40 to 100 and low-pass filter the actions (coefficient 0.2), chosen empirically (p5).
  So the "same" PD actuator did not behave the same in the two engines, and the fix was a hand-tuned patch.
- Result: base position RMS about 0.41 m (x), 0.46 m (y); joint RMS 0.07 to 0.40 rad, worst on hip flexion;
  contact forces differ by hundreds of newtons and are asymmetric left-right (p5-6).
- The paper lists the differences (solver, contact model, coordinates, actuator) but does not separate their shares
  and runs no actuator-only experiment. Names "system identification for cross-sim alignment" as future work.
- One robot, one terrain, no seeds. **This is the closest prior art to our conformance idea, and it leaves the
  decomposition open.**

## 7. Super-nominal payload (Pasricha and Roncone; arXiv 2409.18939)
- A 2-page extended abstract. Franka Panda, 100,000 cuRobo trajectories, inverse dynamics per waypoint with the
  payload as an extra link; a single constant torque limit per joint. Claims 2.7x the nominal 3 kg (p2).
- No torque-speed curve, no friction, no efficiency, no hardware validation, no code stated.

## 8. Sim4RAD (Li; arXiv 2610.17534)
- MATLAB toolkit for design-phase sizing: random and exhaustive postures, gravity-only and inverse-dynamics torque,
  a linear torque-speed envelope, constant efficiency. One synthetic 7-DoF arm.
- Its own limitations list: "no experimental validation and no cross-check against another dynamics
  implementation" (p19). The URDF verification path is implemented but not exercised. Its claim that rankings are
  more robust than absolute torques is argued, not tested.
- It is the right baseline to beat for design evaluation: data-sheet peak numbers only.

## 9. Reality gap survey (Aljalbout et al., arXiv 2510.20808)
- Names actuation as a gap source (Sec 3.3, p10) and system identification as "crucial" (Sec 4.1.1, p12), but gives
  no head-to-head evidence and no recommendation between identification and randomisation.
- Sec 5.1 defines the sim-to-real correlation coefficient (SRCC), the right metric for "does the simulator rank
  designs as the real world does" (p18). Sec 6.4 notes the inverse problem is ill-posed and multimodal.
- The actuator gap is not listed as an open problem.

## 10. SPI-Active (Sobanbabu et al.; CMU)
- **Model.** Inertial block (base mass, centre of mass, inertia as a log-Cholesky pseudo-inertia so samples stay
  feasible) plus an actuator model `tau = alpha*tanh(tau_PD/alpha)` per joint group and a linear gain (p4).
- **Objective.** Multi-step simulation error over clips with a random horizon, replayed from the real state, with a
  regulariser to the nominal URDF (Eq. 4). Optimiser: CMA-ES, parallel rollouts in Isaac Gym.
- **Excitation design (the reusable part).** Stage 2 minimises tr(F^-1), the Cramer-Rao bound, with finite-difference
  sensitivities, so it works on a non-differentiable simulator (Eq. 6-7, p6). The decision variable is the command
  sequence of a pretrained locomotion policy, a legged-specific workaround.
- **Evidence.** Go2 and G1 hardware, Isaac Gym. Held-out 60 s prediction error and four real tasks; for example
  forward jump 1.75 (heavy randomisation), 0.60 (identification), 0.48 (with active exploration) (Table 1b, p8).
  Identification followed by nominal randomisation beat wide randomisation, which was worse than no randomisation on
  jumps. Per-joint-group tanh gain beat a linear gain (0.55 vs 1.30, p8).
- **Gaps.** Point estimate, no uncertainty output (the CMA-ES covariance is discarded); the identified ranges do not set
  the randomisation; only the tanh gains are actuator parameters (no friction, backlash, delay); active exploration
  on the quadruad only; the authors note inertias came out "unexpectedly large", an unflagged identifiability
  failure (p19-20). Code: github.com/LeCAR-Lab/SPI-Active.

## 11. DROPO (Tiboni, Arndt, Kyrki)
- Fits a (mean, std) truncated normal per dynamics parameter by maximising the likelihood of real next states from an
  offline dataset, replaying each transition from the real state (Eq. 1-3, p2-4); CMA-ES; an epsilon tuned by an
  elbow rule. Output is the randomisation distribution itself.
- MuJoCo, a Kuka hockey puck (18 parameters, controller gains included) and a Franka Panda pushing task with 13 s of
  kinesthetic data; it beat uniform randomisation, and tied DROID on the puck.
- Gaps: no excitation design, no identifiability analysis (friction and mass were poorly identified, p9),
  independent Gaussians so no correlation, no actuator model beyond gains, one real task. Code: github.com/gabrieletiboni/dropo.

## 12. BayesSim (Ramos, Possas, Fox)
- Likelihood-free inference: a mixture-density network over simulator parameters given trajectory summary
  statistics; the posterior, which can be multimodal and correlated, is the randomisation distribution.
- Simulation only, no real robot, no actuator parameters, hand-chosen summary statistics (p6); the "real" data in the
  paper are simulated. DROPO reports that it over-widens the posterior on real data.

## 13. Hwangbo et al. 2019 (arXiv 1901.08652), actuator net
- MLP (3 x 32, softsign) maps position error and velocity at t, t-10 ms, t-20 ms to joint torque; one net per
  series-elastic actuator (p8-9). Needs a torque sensor (0.2 N m resolution). Under 4 min at 400 Hz of sine foot
  trajectories, 1 to 25 Hz.
- In-house simulator only, no MuJoCo or Isaac. Validation 0.74 N m RMS, 0.97 on policy-run data, against 3.55 and 5.74
  for an ideal actuator (p9). Policies on an ideal or hand-tuned model could not take a step (p4).
- The validation split is random over one robot's data, so it shows no generalisation across regimes. No actuator
  uncertainty, no randomisation ablation (the "uncertainty" in Fig. 1 is a CAD inertia guess, p8). No arm.

## 14. Unsupervised Actuator Net (Fey et al.; arXiv 2502.10894)
- A residual torque, an MLP on 20 steps of position and velocity error, trained with PPO so that simulated
  transitions match real ones; no torque sensor needed (p2-3). Unitree Z1 harmonic-drive arm, Isaac Sim only.
- Closest evidence to our claim (b): no randomisation on arm joints, because default, randomised and
  randomisation-plus-adaptation policies were unstable on the arm throwing task (p4, p6). Weak as proof: one task,
  one robot, the arm randomisation ranges are not given, no tuned-randomisation upper bound, and the numbers are
  only in a plot (Fig. 7).
- It learns a correction to Isaac's own PD model, so it is likely not portable to another engine, and it can absorb
  non-actuator effects (contact, link flexibility). No uncertainty. No code link, project page only.

## 15. Extended friction models for servos (Duclusaud et al.; arXiv 2410.08650)
- Six nested friction models from Coulomb-viscous to Stribeck, load-dependent and directional (2 to 11 parameters),
  with servo electrical constants, identified from position logs alone on a pendulum bench (no torque sensor);
  CMA-ES, about 100 six-second logs per actuator (p3-6).
- Dynamixel and eRob harmonic drives; best model cuts the error 1.5x to 2.9x against Coulomb-viscous (p6); not every
  actuator needs the big models, and the largest overfits. Checked on two planar 2R arms in MuJoCo.
- Closest to our identification step: parametric, interpretable, arm actuators. Missing: parameter uncertainty (three
  optimiser repeats only), validation split by regime (it is 75/25 over logs), Isaac, quasi-direct-drive, any
  policy training, any randomisation comparison. The text says engine integration is future work although MuJoCo
  runs are reported, and equivalence with its own integrator is not shown. Code: github.com/Rhoban/bam.

## What all fifteen papers say (final reading)
- **Pre-empted:** generic encoder-only identification of armature, damping, friction and delay (PACE); a parametric
  friction-model ladder for arm servos (Duclusaud); a learned residual for harmonic-drive arms (Fey); identification
  beating wide randomisation on legged robots (SPI-Active, PACE).
- **Open in every paper read:** parameter uncertainty and identifiability for actuators; validation held out by
  regime (load, speed, gains), not by a random split; an actuator-only cross-simulator comparison; a tuned
  randomisation baseline against which "identified" is compared on a manipulator, with seeds; identified actuator
  data feeding mechanical design; torque-limit realism (peak, rated, speed-torque) validated on published curves.
- **The three-way comparison we should run is therefore:** wide randomisation (tuned), a point estimate, and an
  identified posterior with the randomisation width taken from it, on a manipulator, in both engines, with seeds,
  and including a case where the model structure is deliberately wrong (the hexapod study's failure mode).

## What the nine papers change in the gap analysis
1. **G1 conformance (MuJoCo vs Isaac actuator implementation): confirmed open, and motivated.** The only
   cross-engine actuator evidence is a gain patch (40 to 100) plus an action filter. Nobody separates actuator,
   contact and solver contributions. Keep, and make the actuator-only decomposition the experiment.
2. **Identification generically is pre-empted by PACE.** What it lacks is exactly our list: uncertainty and
   identifiability, held-out numbers, a second simulator, arms.
3. **"Identified model makes actuator randomisation unnecessary" needs a careful form.** PACE asserts it without an
   ablation; the transfer-budget toy supports it only when identifiable; the hexapod study found wide randomisation
   of an unmodelled friction was what worked. State the hypothesis as: identification with uncertainty lets the
   randomisation range shrink to the posterior, and test it against wide randomisation, including a structurally
   wrong model case.
4. **Actuator Reality Shaping is a competing paradigm, not a competitor on our question.** It does not compare with
   identification and is limited to constant inertia.
5. **Identification with uncertainty is split across papers, never joined.** SPI-Active has actuator-aware
   identification with Fisher-information excitation but outputs a point estimate; DROPO and BayesSim give a
   randomisation distribution but no excitation design and almost no actuator parameters. Our contribution is the
   join, for arm joints: identify, take F^-1 (or a Laplace approximation) as the posterior, flag the
   non-identifiable directions, and set the remaining randomisation width from it. Reusable: SPI-Active's objective
   and tr(F^-1) criterion, DROPO's likelihood fit and epsilon-elbow rule. For arms, optimise joint-space excitation
   directly instead of locomotion commands.
6. **Design evaluation: our RQ4 is not pre-empted.** The two design papers use constant peak torque limits and no
   validation. Use Sim4RAD-style data-sheet analysis as the baseline, and SRCC as the metric.
7. **Corrections to earlier claims.** The survey does not list the actuator gap as open; PACE does not name MuJoCo or
   Isaac Lab; the "transfer budget" paper is a toy and says so.

---

# Second reading round (2026-12-16): design under uncertainty, certification, calibration, experiment design

Read through web fetch (arXiv HTML or the harness-saved PDF text), not saved into `research/papers/`. Coverage is stated per paper; "verbatim" means the paper text
itself, "summary" means a fetch-tool or reader summary that was not checked against the text. Quotes are short.

## 16. Garatti and Campi, scenario optimisation with constraint relaxation in a non-convex setup (CDC 2023)
- Verbatim (Theorem 1 and the setting; the rest of the paper not read by me). The decision space X is "completely generic" (no vector-space structure), the cost c(x) and the
  constraint f(x, delta) are arbitrary functions; the only assumption is that a solution exists. It excludes neither mixed-integer problems nor accumulation of constraints.
- Theorem 1: for confidence beta, eps(k) is the unique root in (0,1) of `C(N,k)(1-v)^(N-k) - (beta/N) sum_{m=k}^{N-1} C(m,k)(1-v)^(m-k) = 0` (eps(N)=1), and
  `P^N{ V(x_N) > eps(s_N) } <= beta`. `s_N` = the violated scenarios plus the scenarios needed so that a program with only those returns the same `x_N`.
  So the output is a certificate computed after solving: "with confidence 1-beta, the violation probability of the returned design is at most eps(s_N)", with P unknown.
- Our computation of the root (`scratchpad/wj.py`), beta = 1e-3: N=1000: eps = 0.0091 (k=0), 0.0162 (k=3), 0.0285 (k=10), 0.0574 (k=30); N=2000: 0.0045, 0.0081, 0.0143, 0.0289.
  Hold-out with zero failures on N fresh samples: 0.0069 (N=1000), 0.0034 (N=2000). Needing only 135 fresh samples for eps = 5 % at beta = 1e-3 (59 for beta = 5 %).

## 17. Campi and Garatti, wait-and-judge scenario optimisation (Math. Programming 2018)
- Verbatim abstract and introduction only (convex problems; the robustness level is evaluated after solving from the number of support constraints, which can be smaller than
  the dimension). Superseded for our purpose by 16, which removes convexity.

## 18. Care, Campi, Garatti, scenario approach with post-design certification (arXiv 2602.15568, 2026)
- First 40k characters verbatim, rest summary. Bounds the risk of a user-specified property that was not enforced in the design, from the scenarios alone (no test data):
  `R''(z*) <= eps(s+)` with confidence 1-beta (Theorem 1, eq. 2 and 4). Examples are convex (H2 control, pole placement): N = 2000, post-design complexity up to 199, bound widens with it.
  Discrete variables and black-box constraints are not addressed in the text read. The decision scheme must be consistent (permutation invariant, confirmed under appropriateness).

## 19. Bolivar, Rezazadeh, Summers, Gregg, robust design of energy-efficient series elastic actuators (arXiv 1812.04771)
- One continuous variable (compliance), convex QP, box uncertainty sets (load mass, load kinematics, transmission efficiency +-20 %, spring tolerance +-20 %), worst-case guarantee
  only. Uncertainty ranges taken from the literature or experience, nothing measured; standard deviations used as hard bounds. Simulation only; motor torque, speed and voltage limits
  enter as constraints. The closest actuator-envelope robust design found; deterministic, one parameter.

## 20. Huang and Zardini, distributional uncertainty and adaptive decision-making in system co-design (arXiv 2603.14047, 2026)
- Category-theoretic co-design with discrete implementations (actuators, batteries), distributions over component parameters (independent truncated Gaussians, +-5 % assumed),
  Monte Carlo feasibility probability, adaptive multi-stage policies. Distributions are "taken as given"; estimating them from data is future work. No torque, thermal or stress model;
  composed confidence levels multiply (0.9^30 = 0.04), so intervals are very conservative. No hardware. Closest in framing to our (epsilon, delta) feasibility; the posterior step is the open gap.

## 21. Altiner et al., scenario convex programs for dexterous manipulation (arXiv 2407.11392)
- LMI controller design with sampled contact and operating-point uncertainty; Theorem 1 gives N = 111 scenarios for eps = 0.5, beta = 1e-3 (a weak guarantee). The optimality-gap guarantee
  would need N = 111,714 but 16,607 were used "due to Matlab limitations": the stated guarantee does not hold at the claimed level. Ranges are design choices, not measurements. Simulation only.
  A caution on sample sizes and on treating the sampling distribution as the real one.

## 22. Shirai et al., chance-constrained optimisation in contact-rich systems (arXiv 2203.02616)
- Mixed-integer QP with joint chance constraints split by Boole's inequality (conservative), Gaussian process and parameter noise assumed small. Monte Carlo check: the target
  violation level is exceeded at the smallest levels (box: specified 0.01 and 0.002, obtained 0.027 and 0.010). Contact force treated as deterministic. Simulation only; relevant to
  friction-limited tray retention, no actuator limits.

## 23. Flynn, Fidelity Regret (arXiv 2611.22263, workshop paper)
- Regret `Reg = max_d s_ref(d) - s_ref(d_cheap)` with `d_cheap` the argmax of the cheap simulator; exact by enumeration over 21,362 designs of genetic circuits (not robotics), no theorems.
  Mean normalised regret 0.369 over 72 cells, 34.7 % of cells at least 0.5. A discrepancy model fitted on ordinary designs loses power on optimiser-chosen ones (median R^2 0.212 for L2, 0.740 for L3).
  A fixed rule that re-scores the top cheap designs with the expensive model had the lowest excess regret (0.016 against 0.305 cheap-only); the fraction was chosen in-sample. Appendices summary only.

## 24. Stanton, Maddox, Wilson, Bayesian optimisation with conformal prediction sets (arXiv 2210.12496)
- Conformal sets with density-ratio weights `w_i ~ p'(x_i)/p(x_i)` to correct feedback covariate shift caused by the optimiser (Eq. 3, Sec. 4.3). The coverage guarantee needs
  pseudo-exchangeability and "does not apply" under active selection (verbatim); the density-ratio step is heuristic. Synthetic benchmarks only. Read about 30 % verbatim.

## 25. Arcones et al., model-bias identification for Bayesian calibration of digital twins of bridges (arXiv 2312.00664)
- Ignoring discrepancy gives overconfident parameters (1D case: no-bias estimate 3.33 with SD 0.01 against 3.6 for the L2 reference); Kennedy-O'Hagan with a GP bias term has a
  parameter/bias identifiability problem (posterior does not collapse); the orthogonal GP fixes it at higher cost. Synthetic data, no real sensors. Verbatim through Sec. 3.1.

## 26. Pourkamali-Anaraki et al., two-stage surrogate design with conformal intervals (arXiv 2401.02008)
- A learner proposes the B candidates closest to the target, a second surrogate gives a K-fold conformal interval and a candidate is accepted if its interval contains the target.
  The coverage claim is asserted, not proved; selection of candidates by the learner makes them non-exchangeable with the calibration residuals, which is not discussed. Synthetic and simulated data.

## 27. Zhong, Shen, Catanach, Huan, goal-oriented Bayesian optimal experimental design (arXiv 2403.18072)
- Utility = expected KL gain on a prediction quantity (Eq. 10-12), nested Monte Carlo with MCMC and KDE (Eq. 17-23), Bayesian-optimisation outer loop. No decision enters the utility; its
  own example shows the prediction-optimal and parameter-optimal designs differ. Simulated examples only. Verbatim through Sec. 4.1.

## 28. Go, Qian, Yoon, goal-driven Bayesian OED for robust decision-making under model uncertainty (arXiv 2605.26093, 2026)
- Design criterion `xi* = argmin E_y[ J*(y, xi) ]` (Eq. 3), where `J*` is the optimal robust decision cost (chance or CVaR constraints, Eq. 2, 6-8) after observing y: a preposterior,
  expected-value-of-sample-information type criterion (the paper does not use the name). Amortised variational posterior, convex decision problems, single non-adaptive observation design,
  examples in epidemic control and dosing (no robots). Closest to our measurement-planning idea; ours differs in the design variable (which catalogue modules to measure, with what
  excitation), a verdict loss, and the actuator setting.

## 29. Attia, Alexanderian, Saibaba, goal-oriented optimal design of experiments (Inverse Problems 2018; arXiv 1802.06517)
- Linear-Gaussian: for a goal `rho = P theta`, minimising the trace of the goal covariance is the expected squared error of the goal; with `P = c^T` it is exactly the classical c-optimal
  criterion (Sec. 3.1). Binary sensor selection by l1-relaxation and thresholding. Nonlinear goals left open. Verbatim through Sec. 3.3.1, rest summary.

## 30. Angelopoulos, Bates, Candes, Jordan, Lei, Learn then Test (arXiv 2110.01052)
- Calibrates a tuning parameter lambda on a finite grid so that `P( R(lambda_hat) <= alpha ) >= 1 - delta` over the calibration draw (Definition 1, Theorem 1), by multiple testing of the nulls
  `R(lambda_j) > alpha` with Hoeffding-Bentkus p-values (Prop. 1, eq. 2) and fixed-sequence or Bonferroni procedures; no monotonicity needed; bounded loss in [0,1]; i.i.d. calibration;
  no distribution-shift treatment found. Examples use n = 3000 to 8000. Code: github.com/aangelopoulos/ltt. Verbatim through the main text; appendices summary only.
- Our computation of the Hoeffding term for a loss `1{pass and fail} + alpha*1{not pass}` with zero failures among passing arms: alpha = 0.05, pass rate 0.5, delta = 0.1: n >= 288;
  pass rate 0.8: n >= 94; alpha = 0.1, pass rate 0.8, delta = 0.05: n >= 59 (a pool of one to a few hundred ground-truthed arms; more if failures occur).

## 31. Angelopoulos, Bates, Fisch, Lei, Schuster, conformal risk control (arXiv 2208.02814)
- `lambda_hat = inf{ lambda : n/(n+1) R_hat(lambda) + B/(n+1) <= alpha }` gives `E[L_{n+1}(lambda_hat)] <= alpha` (Theorem 1) for a non-increasing, bounded loss under exchangeability; marginal, in expectation;
  non-monotone losses need a conservative monotonisation; shift only with known likelihood ratios (Prop. 3, Prop. 4 with a TV term).

## 32. Jin and Candes, selection by prediction with conformal p-values (arXiv 2210.01408)
- Conformal p-values plus Benjamini-Hochberg select units whose outcome exceeds a threshold with `FDR <= q` (Theorem 2.3) under i.i.d. calibration and test data and a monotone score; the model must be trained
  independently of calibration and test data; no shift handling; marginal. Verbatim through Sec. 4.2.1.

## Not read
Reliability-based design optimisation of robot dynamic performance (Bowling, Renaud et al.): the page returned HTTP 403, only the search summary is known. The 2018 wait-and-judge theorem proofs; the
Care et al. appendices; Learn-then-Test appendices.

# Third reading round (2026-12-22): robot design, actuator choice and placement
Twelve papers in `papers/robot_design/`; what each one does, how it was checked and which of its numbers we test against: `docs/design-validation/report.md`, section 1.

# Fourth reading round (2026-12-22): simulation-based co-design
RoboBuilder, Dogger, L2D, geared-actuator co-design, heavy-duty arm co-design, fixed-wing co-design, Fadini 2022 (poster only): comparison, reading depth and what is left for us: `docs/codesign-related-work.md`.

# Fifth reading round (2026-12-22): contact models
Le Lidec 2024, Acosta 2022, Zhou 2026, CENIC, SAP, pressure field (`papers/contact_models/`); MuJoCo and PhysX guides: strengths, weak points and the gap: `docs/contact-models.md`.

# Sixth reading round (2026-12-22): design metrics and measured contact
Kirschner 2021 and 2022, Gingras 2025, TinyARM-X 2026, Vemula 2018, NIST on ISO 10218-1 (`papers/design_metrics/`), Pham and Pham 2019: `docs/design-metrics.md`, `docs/contact-models.md`.

# Seventh reading round (2026-12-23): motor place, link structure, seven joints, balancing springs
45 papers in `papers/design_extensions/` and `papers/design_extensions2/`; notes, key numbers and reading depth: `arm-codesign/5-literature.md`; what they change in our model: `arm-codesign/4-extensions.md` and its chapters 4a to 4d.
