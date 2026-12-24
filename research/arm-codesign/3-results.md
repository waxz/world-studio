# 3 Results so far

**What could change:** the type of each of the six motors (17 real types from four makers) and four link lengths. Motor places, walls and controller were fixed.
**Search:** NSGA-II, 96 arms, 80 rounds, three runs: 23,040 arms. 273 were measured again with more poses; 214 of them respected all limits.

| | reBot RS | 1 Same price | 2 Strong | 3 Cheap |
|---|---|---|---|---|
| Six motors | $1,092 | $1,092 | $1,633 | $914 |
| Load | 2.45 kg | 2.58 kg (+5 %) | **3.25 kg (+33 %)** | 2.67 kg (+9 %) |
| Stop with 2 kg | 99 mm | 93 mm (−6 %) | **74 mm (−25 %)** | 98 mm (0 %) |
| Stop, empty hand | 43 mm | 39 mm | 36 mm | 50 mm |
| Press force | 41 N | 42 N | 36 N | 23 N |
| Reach | 0.79 m | 0.76 m | 0.75 m | 0.76 m |

![The strong arm in front of the reBot](media/overlap_new.png)

*Arm 2 over the reBot RS (pale blue). Orange: another motor type, drawn with the old shape.*

**Correction (23 December 2026).** Arm 1 also has less reach (0.760 against 0.786 m), and a shorter arm is always stronger. Compared on the same tasks with the reBot whose upper arm is shortened to the same reach, arm 1 has **no clear load gain (+1.0 %, interval −0.1 to 2.5)** and a 5.7 % shorter stop (run `20261223-131612_report-equal-reach`). So the reBot is already good for its motors.

**What the search found**

1. **A shorter first wrist link** in all three arms (about 80 mm, not 104). The small wrist motor then has a shorter lever arm. A wrist that is 1.4 times longer costs 12 % load.
2. **A lighter last motor** in all three arms: at the hand, weight costs more than torque helps.
3. **More torque at the shoulder** only when the budget allows it.

**How robust?** With 300 random errors in the motor data, arm 2 carried more than the reBot in 96 % of the tests and stopped earlier in 99 %.

**Be careful**

- The three arms were chosen after we saw the results: no stop may be longer than on the reBot (arms 1 and 2).
- In a typical pose the strong arm stops at 53 mm, the reBot at 56 mm. The large gain is in the difficult poses.
- The search used small pose sets, so the order of nearly equal arms is uncertain.

**The lesson.** The shoulder is the bottleneck: stretched out, the reBot needs 15 N m there only for its own weight, and its motor can give 11 N m all day. Stronger motors fight this load. The extensions in part 4 *remove* it.
