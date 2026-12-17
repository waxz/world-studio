# Data-sheet audit (experiment E1 of `docs/research-proposal.md`)

Question: a published payload figure carries a hidden reading (which torque limit, which pose). How much does the verdict depend on that reading?
Method: static joint torque at the tip over randomly sampled poses within the joint limits (`tools/check_rebot_specs.py`, `tools/check_parol6_specs.py`,
run in the WSL venv, 2026-12-17). Two limits: **peak** torque (moving) and **rated** torque (holding, continuous). Static only: no acceleration, no heating model, constant gearbox efficiency.

| arm | published payload | poses that carry it, by peak torque (moving) | by rated torque (holding) | worst sampled pose, peak / rated |
|---|---|---|---|---|
| reBot B601-DM | 1.5 kg | 100 % | 15 % | 1.47 kg / 0.00 kg |
| reBot B601-RS, rated payload | 2.5 kg | 100 % | 17 % | 2.77 kg / 0.00 kg |
| reBot B601-RS, peak payload | 5.0 kg | 75 % | 1 % | same |
| PAROL6 (manual: 0.5 kg whole workspace, 1 kg near base) | 0.5 kg | all poses (worst 0.71 kg) | all poses (worst 0.27 kg: 0.5 kg fails in part of the workspace) | 0.71 kg / 0.27 kg |

## Readings

1. **The same number is true or false depending on the torque reading.** Read as a peak-torque (moving) figure, the reBot rated payloads hold everywhere sampled; read as a continuous holding
   figure, they hold in 15 to 17 % of poses. The data sheet does not say which, so a design verdict made from it carries a hidden factor of about 6 in pose coverage.
2. **The arm alone already exceeds the rated torque** in 34 % (DM, joint 2) and 20 % (RS, joint 2) of sampled poses, so "rated payload while holding" is zero there: those poses heat the joint with no load.
   Holding is then a thermal question (duty), not a static-torque one; the static audit cannot decide it. This is the case for a thermal term in the actuator model (module-level identification, level L1).
3. **PAROL6 is the check in the other direction.** Its manual figure (0.5 kg over the whole workspace) is conservative against the peak reading (worst 0.71 kg) but not against the holding reading
   (worst 0.27 kg), and the URDF masses (6.3 kg) exceed the manual's 5.5 kg, which moves every torque result by the same unmodelled amount.
4. **Geometry figures agree** (reach within 5 %, joint ranges exact, masses within 10 to 15 %), so the model errors that matter are in the actuator rows, not the kinematics.

## Limits of this audit

Static torque only; no thermal model; one efficiency per joint; sampling of 40,000 poses with joint 1 free (reBot) or fixed (PAROL6), worst case per radius ring, not a global optimum; the published figures'
exact test conditions are not given by the vendors. This audit motivates E4 and the thermal and drive-law terms; it does not itself show which reading is right (that needs a bench joint, E11).

Reproduce: `wsl ... ~/.venv/bin/python tools/check_rebot_specs.py` and `tools/check_parol6_specs.py`.
