# 2 Auto research: how the computer searches

## 2.1 The loop

1. **Propose** a design (a person, an algorithm, or an AI agent).
2. **Check the limits.** Forbidden designs lose against allowed ones.
3. **Score** it with the benchmark of part 1.
4. **Keep or throw away**, and write down both.
5. **Verify** the last few with a more exact model, then with hardware.
6. **Learn:** correct the model, then search again.

Our work covers steps 1 to 5 in simulation. Hardware and step 6 are open.

## 2.2 How other papers define and solve the problem

| Paper | What can change | Goal | Optimizer |
|---|---|---|---|
| Zhou et al. 2012 | motors, gearboxes, ratio of two link lengths | lightest drives | Complex method, population 130 |
| Dinev et al. 2021 | link lengths, body shape, gear of a legged robot | least energy | gradient |
| Fadini et al. 2022 | link size, motor mass, gear | good average under disturbances | CMA-ES outside, optimal control inside |
| Mohammad et al. 2024 | 11 to 17 geometry values of a parallel robot | safe contact, small motors | particle swarm |
| Sartore et al. 2023 | 16 link values and 13 motor choices of a humanoid | smallest worst-case torque | genetic algorithm outside, nonlinear program inside; 2,885 designs |
| Kumar et al. 2025 | gear ratios of a parallel belt transmission | cost of a motion | CMA-ES outside, trajectory optimization inside |
| Bahari et al. 2026 | link geometry, mechanism, 68 catalogue motors | weight, cost, energy | NSGA-II on two levels |
| Akande 2026 (preprint) | tube diameter, wall, material | mass, bending | NSGA-II with a neural surrogate |
| Wang et al. 2026 | shape of soft robots | task score | language model proposes, simulator tests |
| **This work** | 6 motors, 4 lengths; next: part 4 | load, stop, price | NSGA-II |

**Three families**

- **Gradient** (follow the slope): fast, but needs smooth numbers. A motor list has no slope.
- **Population** (evolution, swarm, Complex): needs only the score, works with lists and several goals, needs many tests.
- **AI agent** (a language model proposes): can use earlier results and ideas in words; the physics must still decide.

We use NSGA-II, because motors come from a list and we have three goals.

![The search round by round](media/search_rounds_direct.png)

*Our search: 96 arms, 80 rounds. Left is a shorter stop, up is more load, light is cheaper. Black square: reBot RS. Red: the three arms of part 3.*

## 2.3 Rules against wrong conclusions

Each rule comes from a mistake we made or found in this project.

| Rule | Why |
|---|---|
| Fix the goals, limits and test before the search | A search finds every hole in the metric. With a "perfect brake" as the stop model, our best arm was only number 22 of 153 with a real controller |
| Give every number its uncertainty | A length of 0.90 or 0.91 seemed to change the stop by 8 mm. It was only sampling |
| Compare arms on the same tasks | Random poses hid the effect of the wrist length; equal tool poses showed it |
| Say when a choice was made after seeing results | Our three arms were picked with an extra rule that we added later |
| Check the winners with another engine | Isaac Sim and MuJoCo use different solvers |
| Check the check | One of our own audits had the test load at the wrong place, and seemed to prove an error that did not exist |
| Report what does not work | For the same price the gain is small. This is a result, too |

## 2.4 Extending the search space safely

New variables make the space larger and give the search new holes. For each new variable we need, *before* the search:

1. its physics in the model, with the losses (part 4),
2. a limit that stops impossible values (room, range, stress),
3. a test on a known arm,
4. a small brute-force search to check that the optimizer finds the best (Külz et al. 2026 use such a check).
