# Drive design study: hybrid_arm

How do these 3 drive designs compare on payload, back-drivability and a safe stop? Each is measured against **All QDD**.

## Summary of findings

1. Rated payload (peak torque, 90 % of the workspace), highest: *as_built*: **All QDD** (2.57 kg, against 1.26 at worst); *same_torque*: **All QDD** (2.57 kg, against 2.43 at worst).
2. Maximum payload (peak torque, median pose), highest: *as_built*: **Hybrid, 3 QDD joints** (6.26 kg, against 4.14 at worst); *same_torque*: all within 5 % (4.86–4.88 kg).
3. Effort to twist the tool by hand, lowest: **All QDD** (1.19 N·m, against 3.51 at worst).
4. Contact force the monitor needs, least sensitive direction, lowest: **All QDD** (6.01 N, against 18.9 at worst).
5. Peak force on a trapped hand, monitored stop, lowest: *as_built*: **All QDD** (78.7 N, against 85.8 at worst); *same_torque*: **All QDD** (78.7 N, against 85.6 at worst).
6. Force left on the trapped hand after the stop, lowest: **All QDD** (2.04 N, against 4.05 at worst).
7. Drive mass, lowest: **All high-ratio** (2.25 kg, against 2.99 at worst).
8. Transient contact force (free hand), lowest: **All QDD** (66.8 N, against 85.9 at worst).

Every metric was computed twice, by a closed-form equation and by a simulation of the whole arm in MuJoCo (192 cases, Table 4): the two agree within the stated tolerances in every case.

## 1. Designs

**Table 1.** The drive designs. Torques at the joint output; J_m N²: the rotor's inertia reflected through the gear; † the design's own value over the library's.

| Design | Joints | Motor | Ratio N | τ_rated / τ_peak (N·m) | J_m N² (kg·m²) | τ_f (N·m) | η | Drive mass (kg) |
|---|---|---|---:|---:|---:|---:|---:|---:|
| All QDD (reference) | 1–3 | RobStride RS06 | 9 | 11 / 36 | 0.00998 | 0.55 | 0.9 | 0.621 |
|  | 4–6 | RobStride RS00 | 10 | 5 / 14 | 0.00157 | 0.25 | 0.9 | 0.31 |
| Hybrid, 3 QDD joints | 1–3 | RobStride RS06 | 9 | 11 / 36 | 0.00998 | 0.55 | 0.9 | 0.621 |
|  | 4–6 | DAMIAO DM-J4340P-2EC (24 V) | 40 | 9 / 27 | 0.039 | 0.45 | 0.81 | 0.375 |
| All high-ratio | 1–6 | DAMIAO DM-J4340P-2EC (24 V) | 40 | 9 / 27 | 0.039 | 0.45 | 0.81 | 0.375 |

**Conditions.** *as_built*: each joint at its own drive's rated and peak torque; *same_torque*: every design given All QDD's rated and peak torque, joint by joint: only the gearing, friction, inertia and mass differ.

**Set-up.** 300 poses sampled (seed 1, even over reach and height); tip acceleration a = 2.0 m/s²; torque monitor: current noise n = 0.01 N·m at the rotor, σ = 3.0, unc = 0.3; body region a hand, k = 75 N/mm, m_H = 0.6 kg (ISO/TS 15066); trapped hand: the tool moving down at 0.1 m/s, reaction time t_r = 10 ms; motor drag τ_drag = 0.02 N·m (an estimate); the URDF is taken to hold 0.375 / 0.375 / 0.375 / 0.31 / 0.31 / 0.31 kg of drive per joint, each design's drive mass replacing it.

## 2. Results

**Table 2.** Key results over the 300 poses: the rated payload is the mass carried at 90 % of them (the 10th percentile), every other value the median; in brackets the change from All QDD; **bold** the best (a 1 % gap is a tie). Every metric with its 10th–90th percentile is in Appendix A.

| Metric | Unit | Better | Condition | All QDD (ref.) | Hybrid, 3 QDD joints | All high-ratio |
|---|---|---|---|---:|---:|---:|
| Rated payload (peak torque, 90 % of the workspace) | kg | ↑ | as_built | **2.57** | 2.43 (−6 %) | 1.26 (−51 %) |
| Rated payload (peak torque, 90 % of the workspace) | kg | ↑ | same_torque | **2.57** | 2.43 (−6 %) | 2.5 (−3 %) |
| Maximum payload (peak torque, median pose) | kg | ↑ | as_built | 4.88 | **6.26** (+28 %) | 4.14 (−15 %) |
| Maximum payload (peak torque, median pose) | kg | ↑ | same_torque | 4.88 | 4.88 | 4.86 |
| Effort to twist the tool by hand | N·m | ↓ | all | **1.19** | 2.69 (×2.3) | 3.51 (×3) |
| Contact force the monitor needs, least sensitive direction | N | ↓ | all | **6.01** | 10.6 (+76 %) | 18.9 (×3.2) |
| Peak force on a trapped hand, monitored stop | N | ↓ | as_built | **78.7** | 82.1 (+4 %) | 85.8 (+9 %) |
| Peak force on a trapped hand, monitored stop | N | ↓ | same_torque | **78.7** | 82.1 (+4 %) | 85.6 (+9 %) |
| Force left on the trapped hand after the stop | N | ↓ | all | **2.04** | 2.13 (+4 %) | 4.05 (+99 %) |
| Drive mass | kg | ↓ | all | 2.79 | 2.99 (+7 %) | **2.25** (−19 %) |

The payload depends on where the tool is: the farther out, the longer the lever on the shoulder. Table 3 and Figure 1 give it over the reach.

**Table 3.** Payload over the reach (the horizontal distance of the tool from the base axis, as a share of the farthest sampled, 0.76 m): the rated payload (carried at 90 % of the poses in the band) / the median, kg, at the peak torque and 2.0 m/s².

| Condition | Reach | Poses | All QDD | Hybrid, 3 QDD joints | All high-ratio |
|---|---|---:|---:|---:|---:|
| as_built | 0–40 % | 122 | 3.87 / 6.99 | 7.03 / 9.94 | 4.54 / 7.53 |
| as_built | 40–60 % | 70 | 3.94 / 5.75 | 4.56 / 6.28 | 2.83 / 4.18 |
| as_built | 60–80 % | 65 | 2.78 / 3.72 | 2.63 / 3.75 | 1.4 / 2.27 |
| as_built | 80–100 % | 43 | 1.99 / 2.44 | 1.86 / 2.31 | 0.847 / 1.24 |
| same_torque | 0–40 % | 122 | 3.87 / 6.99 | 3.82 / 7.02 | 3.77 / 6.92 |
| same_torque | 40–60 % | 70 | 3.94 / 5.75 | 3.94 / 5.66 | 3.92 / 5.6 |
| same_torque | 60–80 % | 65 | 2.78 / 3.72 | 2.63 / 3.71 | 2.69 / 3.71 |
| same_torque | 80–100 % | 43 | 1.99 / 2.44 | 1.86 / 2.31 | 1.9 / 2.36 |

![Payload over the reach, at the peak torque: the line the rated payload (10th percentile of the poses at that reach), the band up to the median. One panel per condition.](figures/reach.png)

*Figure 1. Payload over the reach, at the peak torque: the line the rated payload (10th percentile of the poses at that reach), the band up to the median. One panel per condition.*

![Back-drivability, the safe stop and the drive mass, condition as_built (each joint at its own drive's rated and peak torque); values as in Table 2.](figures/bars_as_built.png)

*Figure 2. Back-drivability, the safe stop and the drive mass, condition as_built (each joint at its own drive's rated and peak torque); values as in Table 2.*

![Back-drivability, the safe stop and the drive mass, condition same_torque (every design given All QDD's rated and peak torque, joint by joint: only the gearing, friction, inertia and mass differ); values as in Table 2.](figures/bars_same_torque.png)

*Figure 3. Back-drivability, the safe stop and the drive mass, condition same_torque (every design given All QDD's rated and peak torque, joint by joint: only the gearing, friction, inertia and mass differ); values as in Table 2.*

## 3. Safe stop

A collision is made safe in two steps: the torque monitor has to see it, and the stop then has to leave the person free. Three metrics follow that order.

- **Force for the monitor to trip**, in the direction the monitor is least sensitive (a contact can come from any side). The monitor reads the motor current, so a joint's threshold is what the current cannot tell from the drive's own torque: the current noise, amplified N times by the gear; the share of the back-drive friction (the rotor's drag, again times N) the friction model does not know; and the same share of the gear mesh's friction, which grows with the torque the gear carries ((1 − η)·∣g∣, η falling with each planetary stage). A high ratio raises all three.
- **Peak force on a trapped hand**: the tool moving down at 0.1 m/s meets a hand on the table (k = 75 N/mm). The position controller holds the speed, its drives pushing back as hard as the hand, up to the most they give, until the monitor trips; the stop acts t_r = 10 ms later and the arm coasts to rest against its own friction. The force grows at k·v, so the peak is the force at which the monitor trips, plus k·v·t_r, plus what the moving mass adds: a monitor that trips earlier gives a lower peak. A monitor that never trips leaves the hand clamped.
- **Force left after the stop**: the drives are off, and the hand is still pressed by whatever the joints' friction holds. A back-drivable arm lets the hand push it away.

The transient force of a free hand struck at speed is set by the hand's own mass more than by the arm's and is over before any stop can act; it is in Appendix A.

![Force on the trapped hand against time at one pose: the closed-form equation (lines) and the MuJoCo simulation of the whole arm (rings); ▽ the monitor trips (0.22–0.65 ms after contact), ▼ the stop acts; the force rises at k·v while the speed is held.](figures/clamp.png)

*Figure 4. Force on the trapped hand against time at one pose: the closed-form equation (lines) and the MuJoCo simulation of the whole arm (rings); ▽ the monitor trips (0.22–0.65 ms after contact), ▼ the stop acts; the force rises at k·v while the speed is held.*

## 4. Method and its check against simulation

Each metric is computed by a closed-form equation on Pinocchio's rigid-body model (robotnode/drive_arch.py) and again, independently, by a simulation in MuJoCo, a separate physics engine compiled from the same URDF (robotnode/drive_verify.py). Δ = ∣equation − simulation∣ / the larger of the two. The check runs at 2 poses (where the reference carries a load) for every design and condition, MuJoCo 4.1.0.

**Table 4.** Metrics, the equation and the simulation. u: the direction of the force; a = J_vᵀu; B_i = (τ_f,i + N_i τ_drag)/η_i, the back-drive torque; θ_i, the monitor threshold; M includes J_m N².

| Metric | Equation | Simulation (MuJoCo) | Cases | Max Δ | Agree |
|---|---|---|---:|---:|---|
| Arm model | M(q) + diag(J_m N²), g(q), J(q): Pinocchio (CRBA, RNEA) | MuJoCo compiled from the same URDF with the drives' masses: mj_mulM, qfrc_bias, mj_jac | 36 | 8.1e-08 % | yes (≤ 0.0001 %) |
| Static push held | F_hold = max F such that ∣g_i − F a_i∣ ≤ τ_rated,i for every joint i, a = J_vᵀ u, the worse of ±u | a PID servo clipped at τ_rated holds the pose while the push is ramped in; bisection on F | 12 | 0.012 % | yes (≤ 1 %) |
| Payload | m_max = max m such that ∣M q̈ + g + m J_vᵀ(a u + g ẑ)∣ ≤ τ_lim (peak or continuous), with J_v q̈ = a u first, then J_ω q̈ = 0 | a point-mass body on the tip; bisection on MuJoCo's inverse dynamics (mj_inverse) | 24 | 3.7e-05 % | yes (≤ 2 %) |
| (payload, consistency) | a, the tip acceleration asked for | MuJoCo's forward dynamics with that torque and that mass: the tip acceleration it gives | 24 | 1.7e-13 % | yes (≤ 1 %) |
| Push that moves the arm | F_bd(u) = min_i B_i / ∣a_i∣, B_i = (τ_f,i + N_i τ_drag) / η_i | drives off, the arm's weight carried, B_i as joint dry friction (noslip); bisection on the push that sets a joint moving | 12 | 0.076 % | yes (≤ 2 %) |
| Twist that moves the arm | T_bd(u) = min_i B_i / ∣(J_ωᵀ u)_i∣ | the same with a moment on the tool | 24 | 0.04 % | yes (≤ 2 %) |
| Force / twist the monitor needs | θ_i = σ N_i n + unc (B_i + (1 − η_i) ∣g_i∣);  F_det(u) = min_i θ_i / ∣a_i∣;  least sensitive direction: max over u | that force applied at the tip in MuJoCo (mj_applyFT): max_i ∣τ_i∣ / θ_i must be 1 | 12 | 1e-05 % | yes (≤ 1 %) |
| Tip mass felt | m_u = 1 / (uᵀ J_v M⁻¹ J_vᵀ u) | a 1 ms force impulse on the tip at rest: m = F Δt / (u · v) | 12 | 0.00054 % | yes (≤ 2 %) |
| Transient contact force | F = v √(k μ), μ = (1/m_u + 1/m_H)⁻¹  (ISO/TS 15066, Annex A) | the two masses and the body's spring, integrated in time: the peak force | 12 | 0.00015 % | yes (≤ 1 %) |
| Peak force on a trapped hand | the speed held: F = k v t until the drives' push reaches F_d; then F = F_d + v √(k m_u) sin ω(t − t₁), ω = √(k/m_u); the monitor trips at F = F_det, the drives stop t_r later; after it F_peak = −F_fr + √((F_s + F_fr)² + k m_u v_s²) | the whole arm in MuJoCo: the drives push back as hard as the body (at most F_d) until the simulated monitor (joint torque over threshold) trips, stop t_r later; joint dry friction after; the body a spring under the tool | 12 | 0.4 % | yes (≤ 3 %) |
| Force left on the hand after the stop | F_left = min(F_peak, F_bd(−u)): soft tissue does not spring the arm back | min(the simulated peak, the push along −u that back-drives the arm in MuJoCo, by bisection) | 12 | 0.058 % | yes (≤ 2 %) |

In the simulation only the drives hold the arm: no joint limits, no self-collision, no URDF friction.

## 5. How many joints should be QDD?

**Table 5.** The first k joints QDD, the rest high-ratio; in brackets the change from All QDD. Payload in each condition; the other columns condition as_built.

| k | Drive mass (kg) | Rated payload, as_built (kg) ↑ | Rated payload, same_torque (kg) ↑ | Twist to back-drive (N·m) ↓ | Monitor force (N) ↓ | Force left after the stop (N) ↓ |
|---:|---:|---:|---:|---:|---:|---:|
| 6 | 2.79 | 2.57 | 2.57 | 1.19 | 6.01 | 2.04 |
| 5 | 2.86 (+2 %) | 2.52 | 2.52 | 1.83 (+54 %) | 6.04 (+1 %) | 2.04 |
| 4 | 2.92 (+5 %) | 2.47 | 2.47 | 2.58 (×2.2) | 8.07 (+34 %) | 2.04 |
| 3 | 2.99 (+7 %) | 2.43 | 2.43 | 2.69 (×2.3) | 10.6 (+76 %) | 2.13 (+4 %) |
| 2 | 2.74 (−2 %) | 2.49 | 2.52 | 2.69 (×2.3) | 14.1 (×2.3) | 2.38 (+17 %) |
| 1 | 2.5 (−11 %) | 1.26 | 2.5 | 3.06 (×2.6) | 17 (×2.8) | 4.05 (+99 %) |
| 0 | 2.25 (−19 %) | 1.26 | 2.5 | 3.51 (×3) | 18.9 (×3.2) | 4.05 (+99 %) |

## Appendix A. Every metric

**Table 6.** Condition as_built: the median over the poses [10th, 90th percentile]; **bold** the best.

| Metric | Unit | Better | All QDD | Hybrid, 3 QDD joints | All high-ratio |
|---|---|---|---:|---:|---:|
| *Payload* | | | | | |
| Rated payload (peak torque, 90 % of the workspace) | kg | ↑ | **2.57** | 2.43 | 1.26 |
| Maximum payload (peak torque, median pose) | kg | ↑ | 4.88 [2.57, 9.11] | **6.26** [2.43, 13] | 4.14 [1.26, 11.5] |
| Payload at the continuous torque (median pose) | kg | ↑ | **0.513** [0, 2.09] | 0.368 [0, 2.72] | 0 [0, 1.46] |
| Static push held at the continuous torque | N | ↑ | **11.1** [0, 28.3] | 9.92 [0, 36.5] | 4.55 [0, 28.5] |
| *Back-drivability* | | | | | |
| Easiest push that moves the arm | N | ↓ | **1.51** [1.19, 2.14] | **1.51** [1.19, 2.22] | 2.88 [2.27, 4.23] |
| Hardest push that moves the arm | N | ↓ | **7.12** [4.71, 13.3] | 11.3 [7.72, 20.2] | 15.8 [11.6, 28.6] |
| Effort to twist the tool by hand | N·m | ↓ | **1.19** [0.914, 2.78] | 2.69 [2.03, 5.98] | 3.51 [2.74, 7.8] |
| *Safe stop* | | | | | |
| Contact force the monitor needs, least sensitive direction | N | ↓ | **6.01** [4.02, 10.2] | 10.6 [6.7, 18.2] | 18.9 [13.4, 33.7] |
| Twist the monitor needs, least sensitive direction | N·m | ↓ | **1.07** [0.839, 2.45] | 2.62 [1.96, 5.59] | 3.85 [3.01, 8.56] |
| Transient contact force (free hand) | N | ↓ | **66.8** [63.7, 73.9] | 85.2 [81.8, 89.4] | 85.9 [82.7, 90.4] |
| Peak force on a trapped hand, monitored stop | N | ↓ | **78.7** [73.1, 80.8] | 82.1 [79.9, 85.9] | 85.8 [81.4, 91.2] |
| Force left on the trapped hand after the stop | N | ↓ | **2.04** [1.36, 3.3] | 2.13 [1.36, 4.84] | 4.05 [2.59, 7.8] |
| *Weight and feel* | | | | | |
| Drive mass | kg | ↓ | 2.79 | 2.99 | **2.25** |
| Tip mass felt, vertical | kg | ↓ | **0.422** [0.303, 1] | 1.13 [0.783, 2.27] | 1.17 [0.811, 2.52] |
| Tip give, vertical | mm/N | ↓ | 4.02 [1.23, 9.94] | **3.27** [0.868, 9.08] | 4.24 [1.03, 11.7] |

**Table 7.** Condition same_torque: the median over the poses [10th, 90th percentile]; **bold** the best.

| Metric | Unit | Better | All QDD | Hybrid, 3 QDD joints | All high-ratio |
|---|---|---|---:|---:|---:|
| *Payload* | | | | | |
| Rated payload (peak torque, 90 % of the workspace) | kg | ↑ | **2.57** | 2.43 | 2.5 |
| Maximum payload (peak torque, median pose) | kg | ↑ | 4.88 [2.57, 9.11] | 4.88 [2.43, 8.98] | 4.86 [2.5, 8.92] |
| Payload at the continuous torque (median pose) | kg | ↑ | **0.513** [0, 2.09] | 0.368 [0, 1.93] | 0.351 [0, 1.94] |
| Static push held at the continuous torque | N | ↑ | **11.1** [0, 28.3] | 9.92 [0, 27.2] | 10 [0, 27.5] |
| *Back-drivability* | | | | | |
| Easiest push that moves the arm | N | ↓ | **1.51** [1.19, 2.14] | **1.51** [1.19, 2.22] | 2.88 [2.27, 4.23] |
| Hardest push that moves the arm | N | ↓ | **7.12** [4.71, 13.3] | 11.3 [7.72, 20.2] | 15.8 [11.6, 28.6] |
| Effort to twist the tool by hand | N·m | ↓ | **1.19** [0.914, 2.78] | 2.69 [2.03, 5.98] | 3.51 [2.74, 7.8] |
| *Safe stop* | | | | | |
| Contact force the monitor needs, least sensitive direction | N | ↓ | **6.01** [4.02, 10.2] | 10.6 [6.7, 18.2] | 18.9 [13.4, 33.7] |
| Twist the monitor needs, least sensitive direction | N·m | ↓ | **1.07** [0.839, 2.45] | 2.62 [1.96, 5.59] | 3.85 [3.01, 8.56] |
| Transient contact force (free hand) | N | ↓ | **66.8** [63.7, 73.9] | 85.2 [81.8, 89.4] | 85.9 [82.7, 90.4] |
| Peak force on a trapped hand, monitored stop | N | ↓ | **78.7** [73.1, 80.8] | 82.1 [76.3, 85.6] | 85.6 [78.1, 91.2] |
| Force left on the trapped hand after the stop | N | ↓ | **2.04** [1.36, 3.3] | 2.13 [1.36, 4.84] | 4.05 [2.59, 7.8] |
| *Weight and feel* | | | | | |
| Drive mass | kg | ↓ | 2.79 | 2.99 | **2.25** |
| Tip mass felt, vertical | kg | ↓ | **0.422** [0.303, 1] | 1.13 [0.783, 2.27] | 1.17 [0.811, 2.52] |
| Tip give, vertical | mm/N | ↓ | 4.02 [1.23, 9.94] | **3.27** [0.868, 9.08] | 4.24 [1.03, 11.7] |

## Appendix B. Effect of the gear ratio

DAMIAO DM-J4340P-2EC (24 V) on joints joint1, joint2, joint3, joint4, joint5, joint6 behind each ratio, the output torque ratings held, the other joints as in All QDD.

**Table 8.** The gear ratio N: reflected inertia J_m N², the back-drive torque B and what follows; medians over the poses.

| N | J_m N² (kg·m²) | B (N·m) | Rotors' share of the tip mass | Push to back-drive (N) | Monitor force (N) | Payload (kg) |
|---:|---:|---:|---:|---:|---:|---:|
| 9 | 0.00197 | 0.325 | 21 % | 0.618 | 0.826 | 0.494 |
| 20 | 0.00974 | 0.772 | 50 % | 1.47 | 1.85 | 0.476 |
| 40 | 0.039 | 1.54 | 69 % | 2.94 | 3.49 | 0.389 |
| 80 | 0.156 | 3.09 | 84 % | 5.87 | 6.7 | 0.0829 |

## Appendix C. Sensitivity to the assumed values

Motor drag and current noise are estimates; each is halved and doubled. A ranking that holds along a row does not hang on the estimate.

**Table 9.** Sensitivity of the twist to back-drive (N·m) to τ_drag.

| τ_drag (N·m) | All QDD | Hybrid, 3 QDD joints | All high-ratio |
|---:|---:|---:|---:|
| 0.01 | 0.95 | 2.01 | 2.38 |
| 0.02 | 1.19 | 2.69 | 3.51 |
| 0.04 | 1.67 | 4.13 | 5.75 |

**Table 10.** Sensitivity of the monitor force (N) to n.

| n (N·m) | All QDD | Hybrid, 3 QDD joints | All high-ratio |
|---:|---:|---:|---:|
| 0.005 | 4.28 | 7.54 | 13 |
| 0.01 | 6.01 | 10.6 | 18.9 |
| 0.02 | 8.88 | 15.6 | 31.4 |

**Table 11.** The rated payload / maximum payload (kg) as the high-ratio drive gets lighter, condition same_torque (equal torque: the mass and the gearing differ); in brackets the arm's drive mass (kg). The QDD drives keep their mass; where the high-ratio drive is lighter than the URDF's own, the URDF is taken to hold that lighter mass on every joint, for every design in the row (the rows then differ by that, the designs in a row do not).

| high-ratio drive (kg) | All QDD | Hybrid, 3 QDD joints | All high-ratio |
|---:|---:|---:|---:|
| 0.375 | 2.57 / 4.88 (2.79) | 2.43 / 4.88 (2.99) | 2.5 / 4.86 (2.25) |
| 0.25 | 2.41 / 4.77 (2.79) | 2.55 / 4.92 (2.61) | 2.65 / 4.97 (1.5) |
| 0.15 | 2.14 / 4.58 (2.79) | 2.51 / 4.92 (2.31) | 2.65 / 4.97 (0.9) |

## Assumptions and limits

- Rigid drives: no gearbox compliance or backlash. Efficiency scales the drive's torque and the friction felt back-driving it, not the rotor's inertia.
- Back-drive begins when one joint's static friction gives; the joints are independent. The payload is a point mass at the tip.
- The torque monitor is a threshold on each joint's torque (no filter, no observer); the stop removes the drive torque after t_r and carries the arm's weight.
- The trapped hand is a linear spring; until the stop the controller holds the speed, the drives pushing up to their peak torque (a stiff position servo).
- The gear efficiency is the library's estimate, 0.9 a planetary stage (a 9:1 actuator 0.9, a 40:1 one 0.81); the friction model knows the friction to within unc.
- Medians over the sampled poses; the arm's self-collisions are not excluded. Every number is a model estimate from the actuator library; none is bench-measured.

## Reproduce

```
python -m worldstudio.study run spec.yaml -o <folder>      # rerun (the simulations need MuJoCo)
python -m worldstudio.study render <folder>                # redraw this report from results.json
```

Manifest: git `ace5b07` (modified), library `29aaad65ea03`, spec `fac66f6f3ad6`, robot `09880db8b0d3`, Python 3.12.3, NumPy 2.5.2, Pinocchio 4.1.0, MuJoCo 4.1.0, run 2026-12-22T05:22:18+00:00.
