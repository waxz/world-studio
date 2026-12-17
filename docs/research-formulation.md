# Robot mechanical design and task as a certified optimisation problem under uncertainty

Date: 2026-12-16. Companion to `docs/research-proposal.md` (which states the research plan). This file is the mathematics and the workflow; the evidence for each
building block is in `research/paper-notes.md` (items 16 to 32). Anything marked **[derived]** is my own derivation, not taken from a paper, and should be checked before it
goes into a manuscript. Anything marked **[unverified]** rests on a search summary or a reader's summary.

## 1. Data of the problem

| symbol | meaning | example for an arm |
|---|---|---|
| `x = (x_c, x_d) in X` | design: continuous `x_c` (link lengths, wall thickness, spring preload, mounting offset), discrete `x_d` (motor and ratio per joint from a catalogue, transmission type) | `x_c in R^8`, `x_d in M_1 x ... x M_6` |
| `kappa in K` | controller parameters (gains, compensation delay, limits) | MIT-law gains, feed-forward delay compensation |
| `z = (x, kappa)` | the decision (design and controller together, co-design) | |
| `s in S`, `s ~ P_S` | task scenario (aleatory) | tray mass, friction `mu`, lift path, torso disturbance spectrum |
| `omega ~ P_Omega` | realisation of noise and disturbance (aleatory) | torso trajectory sample, sensor noise |
| `theta in Theta`, `theta ~ pi(. | D)` | actuator and transmission parameters (epistemic), posterior from identification data `D` | efficiency map, friction, delay, spring `tau_s(q)` |
| `F` | simulator | `y = F(z, theta, s, omega)` |
| `g_j(z, theta, s, omega)`, `j = 1..J` | normalised margins, `g_j >= 0` means requirement met | torque margin, speed margin, retention margin, stability margin, reach margin, deflection margin |
| `J(x)` | objective, to minimise | arm mass, cost, energy |

Margins are normalised to be dimensionless: `g_tau = min_{t,i} (tau_lim,i - |tau_i(t)|) / tau_lim,i`; `g_ret = min_t (mu a_n(t) - |a_t(t)|) / (mu g)` (retention margin of
an unsecured object, tangential against normal contact acceleration); `g_stab` = phase margin of the compensation loop over the required margin; `g_reach` = coverage of the required
workspace; `g_defl` = allowed over actual tip deflection. The feasibility event is `A(z, theta, s, omega) = { g_j >= 0 for all j }`.

`theta` is a vector of **modules**: `theta = (theta_m)_{m in M}`, one block per catalogue item (motor, gearbox, belt type), plus blocks for the structure (spring, mounting).
The identification posterior factorises over the blocks that are measured separately, `pi(theta | D) = prod_m pi_m(theta_m | D_m)`. This matters later: one bench measurement of a module
informs every design that uses it.

## 2. What is usually solved, and what it hides

**(P0, nominal)**  `min_z J(x)  s.t.  g_j(z, theta_hat, s, omega_0) >= 0 for the worst scenario s_w, for all j`, with `theta_hat` the data-sheet values and an engineering safety factor.

It hides three quantities: the uncertainty in `theta` (epistemic, reducible by measurement), the variability of the task (aleatory, not reducible), and the error of `F` itself (model form). The first two are
risks that can be sampled; the third is a bias that can only be calibrated against something external.

## 3. The risk-aware problems

**(P1, joint chance constraint)**
`min_{z} J(x)   s.t.   P_{theta, s, omega}( A(z, theta, s, omega) ) >= 1 - epsilon.`

**(P2, epistemic and aleatory kept apart: (epsilon, delta)-feasibility)** [derived]
Define the conditional success probability `p(z, theta) = P_{s, omega}( A(z, theta, s, omega) )`. Require
`P_{theta ~ pi(.|D)}( p(z, theta) >= 1 - epsilon ) >= 1 - delta`.
Reading: with confidence `1 - delta` about the actuators, the design completes at least a fraction `1 - epsilon` of the tasks. If `D` is enlarged the confidence rises or `delta` can be tightened without
changing the design: this is the quantity that measurement buys, and (P1) cannot show it because it averages the two kinds of uncertainty into one number.

**(P3, tail risk)** `min J(x)  s.t.  CVaR_{alpha}( -min_j g_j ) <= 0`, for problems where the size of a failure matters (Rockafellar-Uryasev reformulation). Not used in the first study; stated so that the objective class is explicit.

**Co-design.** `z` contains `kappa`. Either `kappa` is an outer variable (one problem) or `kappa*(x) = argmax_kappa P(A)` is an inner problem (bilevel). The first study uses a fixed controller family with `kappa` in the outer set,
because training a policy per design is too costly (the co-design papers read note the same cost).

**Class.** Mixed-integer (`x_d`), nonconvex, with constraints available only through simulation (black-box, noisy). There is no closed-form global solution. The formulation is solvable in the sense of section 4: a finite candidate set is
searched exhaustively against sampled scenarios, and the result carries a probabilistic certificate that does not depend on the solver being globally optimal.

## 4. The solution method in four layers

### 4.1 Candidate set and pruning
Discretise `x_c` on a grid or a space-filling set and enumerate the catalogue to get a finite `X_h`, `|X_h|` of the order 10^3 to 10^5. Prune with dominance.

**Proposition 1 (catalogue dominance, equal mass)** [derived]. Let motors `a` and `b` have the same mass, ratio, transmission type, efficiency map and interface, and let `a` have peak and rated torque and no-load speed not lower and cost not higher than `b`.
Then for every `z, theta, s, omega`, replacing `b` by `a` leaves the required torques unchanged (same masses and inertias) and does not decrease the limits, so `g_tau` and `g_speed` do not decrease and no other margin or `J` changes; hence `b` can be removed without loss.
*Why only equal mass:* a lighter motor does not always lower the required torque, because added mass can counterbalance gravity in some poses (the net joint torque can fall when mass is added on the other side of the axis), so the margin is not monotone in mass and the pruning of a heavier-but-stronger or lighter-but-weaker item must be done by evaluation, not by dominance.
The proposition removes only catalogue duplicates, which is the cheap part; it is not claimed to make the discrete problem polynomial.

### 4.2 Evaluation against samples: the margin tensor
Draw `N` joint samples `xi_i = (theta_i, s_i, omega_i)`, `i = 1..N`, i.i.d. from `pi(theta | D) x P_S x P_Omega`. Evaluate `G[h, i, j] = g_j(z_h, xi_i)` for all candidates `h` and samples `i`. This tensor is the only expensive object; it is embarrassingly parallel and has three
fidelity tiers: batched inverse dynamics for static margins (microseconds each), closed-loop parallel simulation for dynamic margins (retention, stability), finite elements for deflection and stress of the final few only.

### 4.3 Scenario program with constraint removal, and its certificate
**(SP)** over the finite set: `z_N in argmin { J(x_h) : the number of samples i with min_j G[h,i,j] < 0 is at most r }`, with a fixed tie-break rule (so `z_N` is a deterministic function of the samples). `r` is the number of removed samples (constraint relaxation).

**Certificate.** [Garatti and Campi, CDC 2023, Theorem 1; read verbatim for the statement] For a completely generic decision space (no convexity, discrete variables allowed) and unknown sampling law `P`:
`P^N{ V(z_N) > eps(s_N) } <= beta`, where `V(z) = P(not A)` is the violation probability, `s_N` is the number of violated samples plus the further samples needed so that solving with only those returns `z_N`, and `eps(k)` is the root in `(0,1)` of
`C(N,k)(1-v)^(N-k) - (beta/N) sum_{m=k}^{N-1} C(m,k)(1-v)^(m-k) = 0`. In words: after solving, count `s_N`, read off `eps(s_N)`, and with confidence `1 - beta` the design violates a new sample with probability at most `eps(s_N)`.

Values computed from the equation [derived, `scratchpad/wj.py`; beta = 1e-3]:

| N | k = 0 | k = 3 | k = 10 | k = 30 | hold-out check, zero failures in N fresh samples |
|---|---|---|---|---|---|
| 500 | 0.0181 | 0.0321 | 0.0564 | 0.1133 | 0.0137 |
| 1000 | 0.0091 | 0.0162 | 0.0285 | 0.0574 | 0.0069 |
| 2000 | 0.0045 | 0.0081 | 0.0143 | 0.0289 | 0.0034 |

Notes. (i) Because `X_h` is finite, `s_N` is found exactly by testing, for each sample, whether removing it changes the returned design: no heuristic support search is needed. (ii) A plain hold-out check needs only about 59 fresh samples for `eps = 5 %`, `beta = 5 %` (135 for `beta = 1e-3`),
but the scenario route lets all `N` samples drive the design and allows removal of samples (a chance constraint, not a worst case), which is what keeps the design from being over-conservative. Use both: the scenario bound for the designed `z_N`, a fresh-sample check as an independent sanity test. (iii) The certificate is about the sampling law `P`,
that is the simulator world with the posterior; it says nothing about the real arm (section 5). (iv) Heuristic optimisers (Bayesian optimisation) can be used for the search only if the final `z_N` is reproduced by the deterministic selection rule on the finite candidate set, otherwise `s_N` is not defined; the 2026 post-design certification paper
(Care et al.) has examples with convex problems only and its bound widens as the number of post-design failures grows (k up to 199 at N = 2000 in its examples) **[summary]**.

**(P2) from the same tensor.** Group the samples by `theta_i`; for each `theta` value estimate `p(z, theta)` over the `(s, omega)` samples and take the `1 - delta` quantile over `theta`. This needs a nested sample (`N_theta x N_s`) and is the second certificate; its interpretation is stated for the posterior, again not for reality.

### 4.4 Re-scoring the finalists
Re-evaluate the best `K` candidates (and the nearest infeasible ones) with higher-fidelity models (closed-loop dynamics, FEM). In the one study found that measured it, re-scoring the top cheap designs with the expensive model had the lowest excess regret
(0.016 against 0.305 for cheap-only), and a discrepancy model fitted on ordinary designs lost accuracy on optimiser-chosen ones (Flynn, Fidelity Regret, genetic circuits, workshop paper **[summary for appendices]**). That is the reason the calibration in section 5 must include selected designs.

## 5. From the model to reality: calibrating the whole pipeline

**Why a second layer.** Section 4 certifies `z_N` against `P`, the simulator world with the identified posterior. It does not cover the model-form error `b = g_true - g_sim`. Ignoring discrepancy gives overconfident parameters (Arcones et al., 1D case: SD 0.01 on an estimate that sits 0.27 from
the L2 reference), but adding a flexible discrepancy term makes parameter and bias non-identifiable together; the orthogonal-GP fix costs more compute and was shown on synthetic data only. So a bias model is not relied on.

**Calibration unit = one design problem instance.** [derived; the statement built from Learn-then-Test] Let a *problem instance* `w` be an arm with its truth simulator (a different engine, richer physics) and its task. Let `T_lambda(w)` be the *whole pipeline* run on `w` with a safety margin `lambda`:
identify from simulated bench data, solve (SP), compute the scenario certificate `eps(s_N)`, and return "pass" if the certified margin is at least `lambda` (equivalently, if the design is feasible with the requirement inflated by `lambda`). The pipeline is applied identically to every instance.
Let `fail(w)` be the event that the returned design violates the requirement in the truth simulator (true violation probability above the tolerated level `epsilon_0`, computed by Monte Carlo in the truth world).

Define the loss `l_w(lambda) = 1{pass_w(lambda) and fail(w)} + alpha * 1{not pass_w(lambda)}`, in `[0, 1]`. Then `E[l(lambda)] <= alpha` is equivalent to `P(fail | pass) <= alpha` when `P(pass) > 0` **[derived]**. Learn-then-Test (Angelopoulos et al., Definition 1, Theorem 1 and Prop. 1;
verbatim) gives, for a fixed grid of `lambda`, i.i.d. instances and Hoeffding-Bentkus p-values with fixed-sequence testing, a `lambda_hat` such that
`P( R(lambda_hat) <= alpha ) >= 1 - delta` over the calibration pool, with no monotonicity in `lambda` needed.

**Meaning.** Among designs that the pipeline passes at the calibrated margin, the probability that the truth-world design fails is at most `alpha`, with probability `1 - delta` over the choice of the reference pool. This replaces a fixed engineering safety factor (the PAROL6 design check uses 2.0)
by a *calibrated safety factor with a finite-sample statement*. Why the optimiser's curse is covered: the selection by the optimiser happens *inside* the pipeline applied to each instance, so the calibration residuals are those of optimiser-selected designs; exchangeability is across instances, not across designs
within an instance. (This is the way around the two problems reported by readers: conformal sets in Bayesian optimisation lose their guarantee under active selection, and the two-stage conformal design veto never addresses that its candidates are not exchangeable with the calibration residuals.)

**Pool size** [derived, Hoeffding term of Prop. 1 with zero failures among passed instances, `h1(a,b) = a ln(a/b) + (1-a) ln((1-a)/(1-b))`, `n >= ln(1/delta) / h1(alpha(1 - pass rate), alpha)`]:

| alpha | pass rate | delta | instances needed (lower bound; failures raise it) |
|---|---|---|---|
| 0.05 | 0.5 | 0.10 | 288 |
| 0.05 | 0.8 | 0.10 | 94 |
| 0.05 | 0.8 | 0.05 | 122 |
| 0.10 | 0.5 | 0.10 | 138 |
| 0.10 | 0.8 | 0.05 | 59 |

A pool of a few hundred virtual arms is enough; the papers' own calibration sets are 1,000 to 30,000. Conformal risk control would give an expectation guarantee (`E[L_{n+1}] <= alpha`, Theorem 1 with the `B/(n+1)` correction) but requires a loss non-increasing in `lambda`, which this loss is not; conformal selection (Jin and Candes) controls the false discovery rate among selected designs, an alternative reading for batches of designs.

**Assumptions to state in any paper** (A1 to A5):
A1 the reference instances and the target design problem are exchangeable (drawn from one population of arms and tasks); shift is handled only if the likelihood ratio is known (conformal risk control, Prop. 3 and 4) and is otherwise a threat, which a distance check between the target and the pool must report;
A2 the truth simulator is representative of the real arm: the guarantee is *to the truth simulator*, and the real-world link is the anchors of the proposal (published payload curves, public logs, a bench joint);
A3 the pipeline contains no state fitted across instances (no shared surrogate trained on the pool, otherwise exchangeability breaks);
A4 the margin grid and the loss are fixed before the truth outcomes are seen;
A5 a minimum pass rate is imposed so `P(pass) > 0` and the conditional statement is meaningful.

## 6. Choosing what to measure: the value of a bench measurement

Let `S` be a subset of catalogue modules (with an excitation and duration each, cost `c_m`) to measure on a bench, giving data `D_S`. Let `Phi(D)` be the optimal value of the risk-aware design problem under posterior `pi(. | D)` (the minimum `J` over designs that are feasible
with the requirement of section 3). The **expected value of the measurement** is
`EVSI(S) = Phi_0 - E_{D_S}[ Phi(D_0 u D_S) ]`   (a preposterior quantity, `Phi_0 = Phi(D_0)`; the measurement is valuable when it lets us choose a lighter or cheaper design at the same certified risk),
and the planning problem is `max_S EVSI(S)  s.t.  sum_{m in S} c_m <= B`. **[derived]** with the form of the criterion following Go, Qian and Yoon (Eq. 3, `xi* = argmin E_y[J*(y, xi)]`; their decision problems are convex and the design is one observation time; theirs is the nearest published criterion **[verbatim, Sections 1 to 5]**).

*Cheap screen (linear-Gaussian).* For the margin `g_j` at the incumbent design and a Gaussian posterior with covariance `Gamma_post(S)`, the variance of the margin is `c_j^T Gamma_post(S) c_j` with `c_j = grad_theta g_j`. This is exactly the classical c-optimal criterion, which is the goal-oriented
A-criterion with goal operator `P = c^T` (Attia, Alexanderian, Saibaba, Sec. 3.1 **[verbatim]**); it is cheap, supports sensor-style subset selection by l1-relaxation and thresholding, and is the *screen*. It minimises variance, not verdict risk: if the margin threshold is far from its mean the variance ranks modules badly, so the shortlist is re-scored with the
nonlinear EVSI by nested Monte Carlo (the estimator of Zhong et al., Eq. 17 to 23, **[verbatim]**; their utility has no decision in it, and their Case T3 shows the prediction-optimal and parameter-optimal designs differ, which supports goal-driven selection).

*Within a module:* the excitation is chosen by the same criterion over the module's own parameters (SPI-Active's `tr(F^{-1})` with finite-difference sensitivities generalises by weighting with `c_j c_j^T`). No approximation guarantee is claimed for greedy selection.

*Sequential use:* design, find the active and most uncertain constraint, measure the module with the highest EVSI per cost, update the posterior, re-solve (the maturity ladder L0 to L2 of the process report).

## 7. Control-side verdicts with closed forms (unit tests and fast screens)

**Stable gain with probability.** [derived] A compensation or position loop with gain `k` acting through a delay `T` on an integrator-like plant has `L(s) = k e^{-sT} / s`; the crossover is `omega_c = k` and the phase margin is `pi/2 - kT`, so the loop is stable iff `k T < pi/2`.
With a posterior `T ~ F_T`: `P(stable) = F_T( pi / (2k) )`, and the gain that is stable with probability `1 - epsilon` is `k_epsilon = pi / (2 F_T^{-1}(1 - epsilon))`. This is the control analogue of the design verdict: a gain with a stated probability, from the same identification posterior (delay is one of its parameters).
The ANYmal sim-to-sim study needed its position gain raised from 40 to 100 and an action filter before the policy stayed stable in MuJoCo (verbatim p5): the gain limit depends on the actuator implementation, which is what the posterior and the conformance contract pin down.

**Compensation envelope for the tray.** [derived] Feed-forward compensation of a torso disturbance with acceleration amplitude `A(omega)` through an arm modelled as first order (time constant `tau_b`) with delay `T`: the residual transfer is `|1 - e^{-j omega T} / (1 + j omega tau_b)|`, which for `omega (T + tau_b) << 1` is about `omega (T + tau_b)`.
The unsecured object stays if the residual tangential acceleration is below `mu` times the normal one, about `mu g` for a level tray, so the envelope is `A(omega) <= mu g / ( omega (T + tau_b) )`. With posteriors for `T` and `tau_b` and a distribution for `mu` the envelope becomes a probability map over `(omega, A)`. The closed forms are valid only at low frequency and for the linear model; they are the *unit tests* for the simulator
(the simulated envelope must reproduce them in that regime) and a screen to prune controllers before simulation.

## 8. What each paper read contributes to this formulation, and what remains new

| element | taken from | what the paper does not provide, and so what we add |
|---|---|---|
| risk-aware actuator design with a physical limit set | Bolivar et al. (SEA, box sets, convex, one variable) | measured uncertainty; discrete motor and ratio choice; distribution instead of box sets; transmission and payload dynamics |
| probability of feasibility over component distributions, adaptive staging | Huang and Zardini | the posterior from identification (they take distributions as given); physical torque, thermal and stress models |
| sample-based certificates | Garatti and Campi 2023; Care et al. 2026; Altiner et al.; Shirai et al. | a finite, enumerated mixed-integer design set with an exact `s_N`; the sampling law being an identification posterior; the link to reality (the cited uses stop at the sampling law, and two of them show how guarantees fail when the stated sample size is not used or when Gaussian tightening is optimistic) |
| simulator error and selection effects | Flynn (regret, top-k re-scoring), Stanton et al., Arcones et al., Pourkamali-Anaraki et al. | a calibrated margin whose guarantee holds for optimiser-selected designs by calibrating at the instance level |
| calibration with finite-sample statement | Learn-then-Test, conformal risk control, conformal selection | their use for a design safety factor with a pool of ground-truthed arms; none of the structural-reliability conformal papers found translates the guarantee into a safety factor (search summary) |
| experiment design for a goal | Zhong et al., Attia et al., Go et al., SPI-Active | design variable = which catalogue modules to measure and how; actuator-and-transmission model; verdict loss; cost per module; sequential loop with the design problem |

**What is new, stated exactly (claims C1 to C3 of the proposal):**
1. the formulation of arm design plus task as (P2) with a module-factorised identification posterior as the epistemic law, certified by a scenario certificate on a finite mixed-integer set;
2. pipeline-level calibration (Learn-then-Test on a pool of ground-truthed design instances, with the optimiser inside the pipeline) giving a calibrated safety factor with a finite-sample statement about the truth simulator;
3. measurement planning by the expected value of bench measurements of catalogue modules through the design constraints, with a c-optimal screen.
Each ingredient exists; the combination, the setting (actuators and transmissions of arms) and the test of the guarantee against a truth simulator are what a reviewer has not seen in the papers read.

## 9. What would make this fail (and is therefore the experiment)

- The posterior is too narrow under model mismatch, so the scenario certificate is tight and the truth failure rate is high: the calibrated margin `lambda_hat` then becomes large. That is a result (how large is the price of model-form error), not a failure of the method.
- The pool is not representative of the target arm (A1): report a distance between target and pool; do not claim a guarantee outside the pool's support.
- `s_N` is large (many removed samples), so `eps(s_N)` is loose: report the tightness `eps(s_N)` against the true violation probability of `z_N` in the truth world.
- EVSI-chosen modules are no better than random or cheapest-first: report it.
- Truth simulator and identifier share an implementation mistake (the inverse crime): they are run in different engines and with different physics.

## 10. Reading status of this section's sources

Verbatim for the statements used: Garatti and Campi 2023 (Theorem 1 and the setting; the rest not read), the first part of Care et al. 2026, Bolivar et al., Huang and Zardini, Altiner et al., Shirai et al., Arcones et al. (through Sec. 3.1), Pourkamali-Anaraki et al.
(through Sec. 6), Flynn (main text; appendices summary), Stanton et al. (about 30 %), Zhong et al. (through Sec. 4.1), Go et al. (Sections 1 to 5), Attia et al. (through Sec. 3.3.1), Learn-then-Test, conformal risk control and conformal selection (main text; appendices summary).
Not read: the RBDO robot paper (HTTP 403), the 2018 wait-and-judge proofs, the Care et al. appendices. Before a manuscript: read the full Garatti-Campi theory (including the consistency requirements on the decision scheme for the constraint-removal variant) and re-derive Proposition 1 and the loss equivalence in writing.
