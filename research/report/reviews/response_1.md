# Response to review 1

Report: version 2, 23 December 2026. Section and table numbers are those of version 2.

Every point was checked against files, code or literature. No number marked [R] in the review is quoted; each was calculated again in a recorded run (`research/experiments/`, all times 20261223):

| Run | Question |
|---|---|
| `131612_report-equal-reach` | equal reach, floor of the gains, 85 % and 100 % torque |
| `131505_report-brake-ranking` | order of designs when one thing changes |
| `131443_report-touch` | touch per joint, both friction values |
| `131452_report-wrong-load` | stop when the controller assumes a wrong load |
| `131752_report-draws` | random errors of motor data and losses |
| `125317_base-side-controller` | equal joint gains (coordinator's run, checked) |

Five earlier runs of these programs had a poor choice of tasks. They are kept and named in appendix C.

| Point | Decision |
|---|---|
| M1 | accepted; full text of Park and Asada not available |
| M2 | accepted |
| M3 | **partly accepted**: no load gain, but a stop gain of about 6 % remains |
| M4 | accepted, except the gain rule: **partly** |
| M5 | accepted, with other numbers |
| M6 | accepted |
| M7 | accepted |
| M8 | accepted, with one change in H7 |
| M9 | accepted |
| m1 to m3, m5 to m9, m11, m12 | accepted |
| m4 | **partly accepted**: both signs were noise |
| m10 | **partly accepted**: twelve months kept, but with three tests |

## Major points

**M1, novelty. Accepted.** Park and Asada (1993, 1994) are now the first related work (3.1.1). We read the abstracts only. No open full text was found, and the text says so, not only the reference list. Added: Bicchi and Tonietti (read), Zinn et al. (abstract), Vermeulen and Wisse (abstract), Ravichandran et al. (descriptions by others), Buondonno et al. (first pages), and two older sources for motors away from the joint: Asada and Youcef-Toumi 1984 (abstract) and Kazerooni 1989 (read). Figure 2, Table 4, Table 18 and the search protocol are updated.
- "Stopping behaviour as a new design goal" and "searching the motor place" are withdrawn.
- What remains is in 5.2: an isolated effect with its conditions, a friction limit from touch, and a test of predicted changes.
- Bowling and Khatib 2003 is still known only from the abstract. The server's certificate was refused, and we did not work around it.

**M2, search history. Accepted.** The statement was wrong. Table 6 lists all four searches with variables, stop model, result and reason for replacement. Table 2 and Figure 2 are corrected. The quarter of the load that comes from the thin forearm is in 7.2. We add one point: the best arms of the second and third search are also shorter (0.757 and 0.750 m), so the argument of M3 applies to them, too. We therefore do not use their +29 % as a known reachable gain.

**M3, equal reach. Partly accepted.** We calculated the control on the *same tool tasks*, not on each arm's own poses. Arm 1 against the shortened baseline, same reach and price:
- load +1.0 % [−0.1, 2.5]: the review is right, there is no clear gain;
- stop −5.7 % [−7.2, −3.9], and −5.8 % at 85 % torque: this part is *not* explained by the shorter arm.

The answer to Q2 is rewritten (abstract, 7.2.1, Table 7, conclusion). The number of shared tasks is given as a limit of the comparison.

**M4, gains and stop metric.**
- *Floor: accepted.* It is defined in 6.3 and printed in Table 8 and Figure 8. Typical stop: 47 of 56 mm. We state that little is left for mechanics after case B.
- *Ranking: accepted, and it goes against us.* With only the brake model changed (2 kg), the rank correlation is 0.99 (random designs) and 0.90 (good designs), with the same best arm. With only the load changed it is 0.41 and 0.43. The old N1 is dropped (5.2, 7.4).
- *Gain rule: partly accepted.* We use equal stiffness and damping in the joints of every arm, and show half and double stiffness. We do not scale the gains with inertia or tune each arm in the main comparison, because this mixes the change of the arm with a change of the controller. Tuning per arm is an exploratory question in 8.5.

**M5, equal joint stiffness. Accepted.** We read the coordinator's program and repeated its result with our own code: −29.6 % ideal, −26.7 % with assumed losses. These numbers replace −37 % everywhere (Tables 8 and 9). The review found −33 %. The difference comes from the sample: 809 poses against 2,441, and other sets of allowed directions; its baseline is 104.5 mm, ours 100.1 mm. Another draw of 1,188 tasks gave −27.8 %.

One result is worse than the review expected. On 1,319 tasks that arms with other lengths also reach, case B with losses gives only +22 % load and −15 % stop. This is stated in the abstract, 7.3 and the conclusion.

**M6, driver limit. Accepted.** It is now in the problem definition (2.1). Main tables show 100 % and 85 %. At 85 % the baseline moves 1.72 kg on our tasks and misses the 2 kg job. The maker's 5 kg maximum is in Table 1, 2.1 and 6.2. All hardware tests are predicted at 85 %.

**M7, touch. Accepted.** The equation contains *G* (eq. 14), and the back-drive torque is defined (eq. 13). Two metrics are added: the push per motor, and the error of a force estimated from motor currents. Table 12 shows both friction values. The review's main point is confirmed: at 0.5 N m of spring friction the least push grows by 11 % (estimated friction) or 26 % (measured by others), so our old limit fails in both cases. The new limit is relative to the motor friction: about 0.33 or 0.17 N m. The spring is out of the plan until its friction is measured. The friction of one RS06 and one RS00 is the first step of E4.

**M8, tests. Accepted.**
- Intervals are called sampling error. Verdicts use 300 draws of the parameters. The sample size and its rule are fixed (8.1).
- *H7:* moved to the outlook. Selection rule and 10 % margin are fixed in 8.6. *Change against the review:* the strong hand design uses the J4340P in joint 4 ($1,142) and not the RS06. With the RS06 the load is lower (3.97 against 4.09 kg), the stop is longer and the price is higher ($1,206).
- Thresholds: at 85 % torque, about two thirds of the estimate, openly post hoc. 8.2 says what would surprise us and why it can happen. New condition: the linkage must keep at least 90 % of the tasks.
- H1 to H6 are replaced by one main claim and exploratory questions.
- E4: five assemblies per transmission.
- E7: 12 poses predicted one by one, spread over the predicted change, at least 3 with a longer stop, repeat scatter first. Pass needs a slope of 0.7 to 1.3, so a factor of two no longer passes.
- E0 is removed; its content is done in 7.2.1.

**M9, validation. Accepted.** Table 5 separates measurements, ratings and models of others: payload 2 of 8, felt mass 0 of 1 measured. The post-hoc rule is marked, and joint 1 is shown (1 of 5). The abstract says that there is no evidence yet that changes are predicted better than absolute values.

## Medium and minor points

- **m1. Accepted.** Calculation in 1.2: 27 mm is about 4 % of the separation distance; with a proportionally shorter stopping *time* about 17 %. Time will be recorded in all new tests. 6.3 says that a position hold is not a safety-rated stop.
- **m2. Accepted.** The title no longer promises an optimization of touch; 2.2 says that touch is a limit.
- **m3. Accepted.** Table 8 and its text name the small losses in cases A and B, and what is added.
- **m4. Partly accepted.** We agree that the statement had to go. But "4 % better" is no result either: on the same 691 tasks both arms are practically equal (6.21 against 6.25 N; with the other friction values 3.32 against 3.19 N).
- **m5. Accepted.** Sign convention (eq. 6), *G* (eq. 10, 11), direction of *g* (eq. 9). The wrong load is already calculated (Table 10): if the controller assumes an empty hand, the advantage falls from 24 % to 10 %.
- **m6. Accepted.** 9.3: broken bar or belt, power failure, pinching, spring energy.
- **m7. Accepted.** Table 1 and 2.1. The maker does not describe the points of its reach value, so the difference stays unexplained.
- **m8. Accepted.** 1.2.
- **m9. Accepted.** G4 is now "a missing measurement" (Table 4), and the old N4 is listed under "not new".
- **m10. Partly accepted.** E2, E3, E5 and E6 are removed or moved to the outlook; E1, E4 and E7 remain. We keep twelve months, because delivery of parts sets the time. The plan says what happens if E4 is late. The bench budget is only a proposal ($1,500); parts are not quoted yet.
- **m11. Accepted.** Metrics come before results. The large comparison table is in the appendix, and gaps and solutions are one table. Undefined terms are removed or explained. Figures 1 and 6 to 9 are new or redrawn. Three unused references are deleted. The length is 32 pages with references and appendix; some half-empty pages remain, because tables are kept in one piece.
- **m12. Accepted.** The proposed sentence is the contribution statement in 4.1.

## What remains weak

1. Nothing is measured: no motor, no transmission, no arm.
2. The size of the gain depends on the set of poses, the torque limit and the controller gains.
3. Collisions and the closed linkage are not calculated.
4. Park and Asada is known from abstracts only. The full text can still narrow the contribution.
