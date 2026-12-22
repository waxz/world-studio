# Drive design study: parol6_drives

How do these 3 drive designs compare on payload, back-drivability and a safe stop? Each is measured against **PAROL6 as built (steppers, per-joint gearing)**.

## Summary of findings

1. Rated payload (peak torque, 90 % of the workspace), highest: *as_built*: **All QDD (RS00 / AK40-10)** (2.07 kg, against 0.914 at worst); *same_torque*: **All QDD (RS00 / AK40-10)** (1.02 kg, against 0.905 at worst).
2. Maximum payload (peak torque, median pose), highest: *as_built*: **All QDD (RS00 / AK40-10)** (4.36 kg, against 1.59 at worst); *same_torque*: all within 5 % (1.58–1.63 kg).
3. Effort to twist the tool by hand, lowest: **PAROL6 as built (steppers, per-joint gearing)** (0.444 N·m, against 0.655 at worst).
4. Contact force the monitor needs, least sensitive direction, lowest: **QDD J1-J3, steppers J4-J6** (6.35 N, against 8.35 at worst).
5. Peak force on a trapped hand, monitored stop, lowest: *as_built*: **PAROL6 as built (steppers, per-joint gearing)** and **QDD J1-J3, steppers J4-J6** (42.5 N, against 78.4 at worst); *same_torque*: **PAROL6 as built (steppers, per-joint gearing)** and **QDD J1-J3, steppers J4-J6** (42.5 N, against 46.9 at worst).
6. Force left on the trapped hand after the stop, lowest: **QDD J1-J3, steppers J4-J6** (2.08 N, against 2.41 at worst).
7. Drive mass, lowest: **All QDD (RS00 / AK40-10)** (1.5 kg, against 1.69 at worst).
8. Transient contact force (free hand), lowest: **PAROL6 as built (steppers, per-joint gearing)** and **QDD J1-J3, steppers J4-J6** (55.8 N, against 67.2 at worst).

Every metric was computed twice, by a closed-form equation and by a simulation of the whole arm in MuJoCo (192 cases, Table 4): the two agree within the stated tolerances in every case.

## 1. Designs

**Table 1.** The drive designs. Torques at the joint output; J_m N²: the rotor's inertia reflected through the gear; † the design's own value over the library's.

| Design | Joints | Motor | Ratio N | τ_rated / τ_peak (N·m) | J_m N² (kg·m²) | τ_f (N·m) | η | Drive mass (kg) |
|---|---|---|---:|---:|---:|---:|---:|---:|
| PAROL6 as built (steppers, per-joint gearing) (reference) | 1 | NEMA17 65 N cm, belt 6.4:1 | 6.4 | 2.33 / 3.32† | 0.000221† | 0.05† | 0.94† | 0.28† |
|  | 2 | NEMA17 65 N cm, planetary 20:1 | 20 | 7.96 / 9.95† | 0.00216† | 0.15† | 0.9† | 0.28† |
|  | 3 | NEMA17 45 N cm, planetary + belt 18.1:1 | 18.1 | 4.71 / 5.88† | 0.00115† | 0.2† | 0.85† | 0.28† |
|  | 4–5 | NEMA17 45 N cm, belt 4:1 | 4 | 1.15 / 1.44† | 5.6e-05† | 0.04† | 0.94† | 0.28† |
|  | 6 | NEMA17 16 N cm, planetary 10:1 | 10 | 1.08 / 1.22† | 0.00018† | 0.08† | 0.9† | 0.2† |
| QDD J1-J3, steppers J4-J6 | 1–3 | RobStride RS00 | 10 | 5 / 14 | 0.00157 | 0.25 | 0.9 | 0.31 |
|  | 4–5 | NEMA17 45 N cm, belt 4:1 | 4 | 1.15 / 1.44† | 5.6e-05† | 0.04† | 0.94† | 0.28† |
|  | 6 | NEMA17 16 N cm, planetary 10:1 | 10 | 1.08 / 1.22† | 0.00018† | 0.08† | 0.9† | 0.2† |
| All QDD (RS00 / AK40-10) | 1–3 | RobStride RS00 | 10 | 5 / 14 | 0.00157 | 0.25 | 0.9 | 0.31 |
|  | 4–6 | CubeMars AK40-10 V3.0 KV170 | 10 | 1.3 / 4.1 | 0.000973 | 0.06 | 0.9 | 0.19 |

**Conditions.** *as_built*: each joint at its own drive's rated and peak torque; *same_torque*: every design given PAROL6 as built (steppers, per-joint gearing)'s rated and peak torque, joint by joint: only the gearing, friction, inertia and mass differ.

**Set-up.** 300 poses sampled (seed 1, even over reach and height); tip acceleration a = 2.0 m/s²; torque monitor: current noise n = 0.01 N·m at the rotor, σ = 3.0, unc = 0.3; body region a hand, k = 75 N/mm, m_H = 0.6 kg (ISO/TS 15066); trapped hand: the tool moving down at 0.1 m/s, reaction time t_r = 10 ms; motor drag τ_drag = 0.02 N·m (an estimate); the URDF is taken to hold 0.28 / 0.28 / 0.28 / 0.28 / 0.28 / 0.2 kg of drive per joint, each design's drive mass replacing it.

## 2. Results

**Table 2.** Key results over the 300 poses: the rated payload is the mass carried at 90 % of them (the 10th percentile), every other value the median; in brackets the change from PAROL6 as built (steppers, per-joint gearing); **bold** the best (a 1 % gap is a tie). Every metric with its 10th–90th percentile is in Appendix A.

| Metric | Unit | Better | Condition | PAROL6 as built (steppers, per-joint gearing) (ref.) | QDD J1-J3, steppers J4-J6 | All QDD (RS00 / AK40-10) |
|---|---|---|---|---:|---:|---:|
| Rated payload (peak torque, 90 % of the workspace) | kg | ↑ | as_built | 0.914 | 1.64 (+79 %) | **2.07** (×2.3) |
| Rated payload (peak torque, 90 % of the workspace) | kg | ↑ | same_torque | 0.914 | 0.905 (−1 %) | **1.02** (+12 %) |
| Maximum payload (peak torque, median pose) | kg | ↑ | as_built | 1.59 | 2.2 (+38 %) | **4.36** (×2.7) |
| Maximum payload (peak torque, median pose) | kg | ↑ | same_torque | 1.59 | 1.58 | **1.63** (+3 %) |
| Effort to twist the tool by hand | N·m | ↓ | all | **0.444** | 0.49 (+10 %) | 0.655 (+47 %) |
| Contact force the monitor needs, least sensitive direction | N | ↓ | all | 7.17 | **6.35** (−11 %) | 8.35 (+16 %) |
| Peak force on a trapped hand, monitored stop | N | ↓ | as_built | **42.5** | **42.5** | 78.4 (+85 %) |
| Peak force on a trapped hand, monitored stop | N | ↓ | same_torque | **42.5** | **42.5** | 46.9 (+10 %) |
| Force left on the trapped hand after the stop | N | ↓ | all | 2.29 | **2.08** (−9 %) | 2.41 (+5 %) |
| Drive mass | kg | ↓ | all | 1.6 | 1.69 (+6 %) | **1.5** (−6 %) |

The payload depends on where the tool is: the farther out, the longer the lever on the shoulder. Table 3 and Figure 1 give it over the reach.

**Table 3.** Payload over the reach (the horizontal distance of the tool from the base axis, as a share of the farthest sampled, 0.43 m): the rated payload (carried at 90 % of the poses in the band) / the median, kg, at the peak torque and 2.0 m/s².

| Condition | Reach | Poses | PAROL6 as built (steppers, per-joint gearing) | QDD J1-J3, steppers J4-J6 | All QDD (RS00 / AK40-10) |
|---|---|---:|---:|---:|---:|
| as_built | 0–40 % | 118 | 1.37 / 1.97 | 1.64 / 2.33 | 4.66 / 5.93 |
| as_built | 40–60 % | 75 | 0.863 / 1.62 | 1.65 / 2.4 | 2.79 / 4.44 |
| as_built | 60–80 % | 64 | 0.977 / 1.29 | 1.7 / 2.29 | 2.24 / 2.96 |
| as_built | 80–100 % | 43 | 0.765 / 0.949 | 1.62 / 1.85 | 1.78 / 2.1 |
| same_torque | 0–40 % | 118 | 1.37 / 1.97 | 1.37 / 1.97 | 1.46 / 2 |
| same_torque | 40–60 % | 75 | 0.863 / 1.62 | 0.837 / 1.61 | 1.06 / 1.7 |
| same_torque | 60–80 % | 64 | 0.977 / 1.29 | 0.962 / 1.29 | 1.11 / 1.4 |
| same_torque | 80–100 % | 43 | 0.765 / 0.949 | 0.755 / 0.938 | 0.872 / 1.08 |

![Payload over the reach, at the peak torque: the line the rated payload (10th percentile of the poses at that reach), the band up to the median. One panel per condition.](figures/reach.png)

*Figure 1. Payload over the reach, at the peak torque: the line the rated payload (10th percentile of the poses at that reach), the band up to the median. One panel per condition.*

![Back-drivability, the safe stop and the drive mass, condition as_built (each joint at its own drive's rated and peak torque); values as in Table 2.](figures/bars_as_built.png)

*Figure 2. Back-drivability, the safe stop and the drive mass, condition as_built (each joint at its own drive's rated and peak torque); values as in Table 2.*

![Back-drivability, the safe stop and the drive mass, condition same_torque (every design given PAROL6 as built (steppers, per-joint gearing)'s rated and peak torque, joint by joint: only the gearing, friction, inertia and mass differ); values as in Table 2.](figures/bars_same_torque.png)

*Figure 3. Back-drivability, the safe stop and the drive mass, condition same_torque (every design given PAROL6 as built (steppers, per-joint gearing)'s rated and peak torque, joint by joint: only the gearing, friction, inertia and mass differ); values as in Table 2.*

## 3. Safe stop

A collision is made safe in two steps: the torque monitor has to see it, and the stop then has to leave the person free. Three metrics follow that order.

- **Force for the monitor to trip**, in the direction the monitor is least sensitive (a contact can come from any side). The monitor reads the motor current, so a joint's threshold is what the current cannot tell from the drive's own torque: the current noise, amplified N times by the gear; the share of the back-drive friction (the rotor's drag, again times N) the friction model does not know; and the same share of the gear mesh's friction, which grows with the torque the gear carries ((1 − η)·∣g∣, η falling with each planetary stage). A high ratio raises all three.
- **Peak force on a trapped hand**: the tool moving down at 0.1 m/s meets a hand on the table (k = 75 N/mm). The position controller holds the speed, its drives pushing back as hard as the hand, up to the most they give, until the monitor trips; the stop acts t_r = 10 ms later and the arm coasts to rest against its own friction. The force grows at k·v, so the peak is the force at which the monitor trips, plus k·v·t_r, plus what the moving mass adds: a monitor that trips earlier gives a lower peak. A monitor that never trips leaves the hand clamped.
- **Force left after the stop**: the drives are off, and the hand is still pressed by whatever the joints' friction holds. A back-drivable arm lets the hand push it away.

The transient force of a free hand struck at speed is set by the hand's own mass more than by the arm's and is over before any stop can act; it is in Appendix A.

![Force on the trapped hand against time at one pose: the closed-form equation (lines) and the MuJoCo simulation of the whole arm (rings); ▽ the monitor trips (0.29–0.33 ms after contact), ▼ the stop acts; the force rises at k·v while the speed is held.](figures/clamp.png)

*Figure 4. Force on the trapped hand against time at one pose: the closed-form equation (lines) and the MuJoCo simulation of the whole arm (rings); ▽ the monitor trips (0.29–0.33 ms after contact), ▼ the stop acts; the force rises at k·v while the speed is held.*

## 4. Method and its check against simulation

Each metric is computed by a closed-form equation on Pinocchio's rigid-body model (robotnode/drive_arch.py) and again, independently, by a simulation in MuJoCo, a separate physics engine compiled from the same URDF (robotnode/drive_verify.py). Δ = ∣equation − simulation∣ / the larger of the two. The check runs at 2 poses (where the reference carries a load) for every design and condition, MuJoCo 4.1.0.

**Table 4.** Metrics, the equation and the simulation. u: the direction of the force; a = J_vᵀu; B_i = (τ_f,i + N_i τ_drag)/η_i, the back-drive torque; θ_i, the monitor threshold; M includes J_m N².

| Metric | Equation | Simulation (MuJoCo) | Cases | Max Δ | Agree |
|---|---|---|---:|---:|---|
| Arm model | M(q) + diag(J_m N²), g(q), J(q): Pinocchio (CRBA, RNEA) | MuJoCo compiled from the same URDF with the drives' masses: mj_mulM, qfrc_bias, mj_jac | 36 | 1e-07 % | yes (≤ 0.0001 %) |
| Static push held | F_hold = max F such that ∣g_i − F a_i∣ ≤ τ_rated,i for every joint i, a = J_vᵀ u, the worse of ±u | a PID servo clipped at τ_rated holds the pose while the push is ramped in; bisection on F | 12 | 0.037 % | yes (≤ 1 %) |
| Payload | m_max = max m such that ∣M q̈ + g + m J_vᵀ(a u + g ẑ)∣ ≤ τ_lim (peak or continuous), with J_v q̈ = a u first, then J_ω q̈ = 0 | a point-mass body on the tip; bisection on MuJoCo's inverse dynamics (mj_inverse) | 24 | 3.4e-06 % | yes (≤ 2 %) |
| (payload, consistency) | a, the tip acceleration asked for | MuJoCo's forward dynamics with that torque and that mass: the tip acceleration it gives | 24 | 2.2e-13 % | yes (≤ 1 %) |
| Push that moves the arm | F_bd(u) = min_i B_i / ∣a_i∣, B_i = (τ_f,i + N_i τ_drag) / η_i | drives off, the arm's weight carried, B_i as joint dry friction (noslip); bisection on the push that sets a joint moving | 12 | 0.04 % | yes (≤ 2 %) |
| Twist that moves the arm | T_bd(u) = min_i B_i / ∣(J_ωᵀ u)_i∣ | the same with a moment on the tool | 24 | 0.0031 % | yes (≤ 2 %) |
| Force / twist the monitor needs | θ_i = σ N_i n + unc (B_i + (1 − η_i) ∣g_i∣);  F_det(u) = min_i θ_i / ∣a_i∣;  least sensitive direction: max over u | that force applied at the tip in MuJoCo (mj_applyFT): max_i ∣τ_i∣ / θ_i must be 1 | 12 | 4.6e-05 % | yes (≤ 1 %) |
| Tip mass felt | m_u = 1 / (uᵀ J_v M⁻¹ J_vᵀ u) | a 1 ms force impulse on the tip at rest: m = F Δt / (u · v) | 12 | 0.0021 % | yes (≤ 2 %) |
| Transient contact force | F = v √(k μ), μ = (1/m_u + 1/m_H)⁻¹  (ISO/TS 15066, Annex A) | the two masses and the body's spring, integrated in time: the peak force | 12 | 0.00075 % | yes (≤ 1 %) |
| Peak force on a trapped hand | the speed held: F = k v t until the drives' push reaches F_d; then F = F_d + v √(k m_u) sin ω(t − t₁), ω = √(k/m_u); the monitor trips at F = F_det, the drives stop t_r later; after it F_peak = −F_fr + √((F_s + F_fr)² + k m_u v_s²) | the whole arm in MuJoCo: the drives push back as hard as the body (at most F_d) until the simulated monitor (joint torque over threshold) trips, stop t_r later; joint dry friction after; the body a spring under the tool | 12 | 0.4 % | yes (≤ 3 %) |
| Force left on the hand after the stop | F_left = min(F_peak, F_bd(−u)): soft tissue does not spring the arm back | min(the simulated peak, the push along −u that back-drives the arm in MuJoCo, by bisection) | 12 | 0.044 % | yes (≤ 2 %) |

In the simulation only the drives hold the arm: no joint limits, no self-collision, no URDF friction.

## Appendix A. Every metric

**Table 5.** Condition as_built: the median over the poses [10th, 90th percentile]; **bold** the best.

| Metric | Unit | Better | PAROL6 as built (steppers, per-joint gearing) | QDD J1-J3, steppers J4-J6 | All QDD (RS00 / AK40-10) |
|---|---|---|---:|---:|---:|
| *Payload* | | | | | |
| Rated payload (peak torque, 90 % of the workspace) | kg | ↑ | 0.914 | 1.64 | **2.07** |
| Maximum payload (peak torque, median pose) | kg | ↑ | 1.59 [0.914, 2.63] | 2.2 [1.64, 4.4] | **4.36** [2.07, 7.21] |
| Payload at the continuous torque (median pose) | kg | ↑ | **1.02** [0.393, 1.93] | 0.655 [0, 1.77] | 0.806 [0, 1.96] |
| Static push held at the continuous torque | N | ↑ | **15.1** [8.12, 27.6] | 12.2 [0, 22.3] | 13 [0.497, 24.6] |
| *Back-drivability* | | | | | |
| Easiest push that moves the arm | N | ↓ | **1.01** [0.547, 1.68] | 1.57 [1.18, 1.8] | 1.57 [1.18, 2.21] |
| Hardest push that moves the arm | N | ↓ | **5.59** [3.34, 12.3] | 6.1 [3.9, 14.8] | 7.58 [6.03, 19.9] |
| Effort to twist the tool by hand | N·m | ↓ | **0.444** [0.352, 0.692] | 0.49 [0.37, 0.778] | 0.655 [0.516, 0.884] |
| *Safe stop* | | | | | |
| Contact force the monitor needs, least sensitive direction | N | ↓ | 7.17 [4.42, 15.9] | **6.35** [4.28, 15.8] | 8.35 [6.34, 23.1] |
| Twist the monitor needs, least sensitive direction | N·m | ↓ | **0.563** [0.447, 0.914] | **0.563** [0.467, 0.774] | 0.758 [0.675, 0.997] |
| Transient contact force (free hand) | N | ↓ | **55.8** [52.8, 59.5] | **55.8** [52.9, 59.5] | 67.2 [64.8, 70.8] |
| Peak force on a trapped hand, monitored stop | N | ↓ | **42.5** [33.8, 71.8] | **42.5** [33.8, 76.7] | 78.4 [71.1, 83.2] |
| Force left on the trapped hand after the stop | N | ↓ | 2.29 [1.79, 4.06] | **2.08** [1.56, 3.52] | 2.41 [1.56, 4.79] |
| *Weight and feel* | | | | | |
| Drive mass | kg | ↓ | 1.6 | 1.69 | **1.5** |
| Tip mass felt, vertical | kg | ↓ | **0.219** [0.125, 0.599] | **0.219** [0.125, 0.602] | 0.373 [0.267, 0.866] |
| Tip give, vertical | mm/N | ↓ | 5.36 [1.86, 10.9] | 3.49 [1.37, 7.08] | **2.58** [0.783, 6.05] |

**Table 6.** Condition same_torque: the median over the poses [10th, 90th percentile]; **bold** the best.

| Metric | Unit | Better | PAROL6 as built (steppers, per-joint gearing) | QDD J1-J3, steppers J4-J6 | All QDD (RS00 / AK40-10) |
|---|---|---|---:|---:|---:|
| *Payload* | | | | | |
| Rated payload (peak torque, 90 % of the workspace) | kg | ↑ | 0.914 | 0.905 | **1.02** |
| Maximum payload (peak torque, median pose) | kg | ↑ | 1.59 [0.914, 2.63] | 1.58 [0.905, 2.62] | **1.63** [1.02, 2.69] |
| Payload at the continuous torque (median pose) | kg | ↑ | 1.02 [0.393, 1.93] | 1.02 [0.384, 1.93] | **1.11** [0.497, 1.96] |
| Static push held at the continuous torque | N | ↑ | 15.1 [8.12, 27.6] | 15 [8.01, 27.6] | **15.5** [9.26, 28.3] |
| *Back-drivability* | | | | | |
| Easiest push that moves the arm | N | ↓ | **1.01** [0.547, 1.68] | 1.57 [1.18, 1.8] | 1.57 [1.18, 2.21] |
| Hardest push that moves the arm | N | ↓ | **5.59** [3.34, 12.3] | 6.1 [3.9, 14.8] | 7.58 [6.03, 19.9] |
| Effort to twist the tool by hand | N·m | ↓ | **0.444** [0.352, 0.692] | 0.49 [0.37, 0.778] | 0.655 [0.516, 0.884] |
| *Safe stop* | | | | | |
| Contact force the monitor needs, least sensitive direction | N | ↓ | 7.17 [4.42, 15.9] | **6.35** [4.28, 15.8] | 8.35 [6.34, 23.1] |
| Twist the monitor needs, least sensitive direction | N·m | ↓ | **0.563** [0.447, 0.914] | **0.563** [0.467, 0.774] | 0.758 [0.675, 0.997] |
| Transient contact force (free hand) | N | ↓ | **55.8** [52.8, 59.5] | **55.8** [52.9, 59.5] | 67.2 [64.8, 70.8] |
| Peak force on a trapped hand, monitored stop | N | ↓ | **42.5** [33.8, 71.8] | **42.5** [33.8, 71.6] | 46.9 [38, 76] |
| Force left on the trapped hand after the stop | N | ↓ | 2.29 [1.79, 4.06] | **2.08** [1.56, 3.52] | 2.41 [1.56, 4.79] |
| *Weight and feel* | | | | | |
| Drive mass | kg | ↓ | 1.6 | 1.69 | **1.5** |
| Tip mass felt, vertical | kg | ↓ | **0.219** [0.125, 0.599] | **0.219** [0.125, 0.602] | 0.373 [0.267, 0.866] |
| Tip give, vertical | mm/N | ↓ | 5.36 [1.86, 10.9] | 3.49 [1.37, 7.08] | **2.58** [0.783, 6.05] |

## Appendix C. Sensitivity to the assumed values

Motor drag and current noise are estimates; each is halved and doubled. A ranking that holds along a row does not hang on the estimate.

**Table 7.** Sensitivity of the twist to back-drive (N·m) to τ_drag.

| τ_drag (N·m) | PAROL6 as built (steppers, per-joint gearing) | QDD J1-J3, steppers J4-J6 | All QDD (RS00 / AK40-10) |
|---:|---:|---:|---:|
| 0.01 | 0.288 | 0.319 | 0.414 |
| 0.02 | 0.444 | 0.49 | 0.655 |
| 0.04 | 0.757 | 0.798 | 1.07 |

**Table 8.** Sensitivity of the monitor force (N) to n.

| n (N·m) | PAROL6 as built (steppers, per-joint gearing) | QDD J1-J3, steppers J4-J6 | All QDD (RS00 / AK40-10) |
|---:|---:|---:|---:|
| 0.005 | 4.51 | 4.3 | 5.47 |
| 0.01 | 7.17 | 6.35 | 8.35 |
| 0.02 | 12.4 | 10.5 | 14.1 |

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

Manifest: git `ace5b07` (modified), library `75d9163a07f7`, spec `7f9b872c85fd`, robot `d139972eb102`, Python 3.12.3, NumPy 2.5.2, Pinocchio 4.1.0, MuJoCo 4.1.0, run 2026-12-22T03:18:44+00:00.
