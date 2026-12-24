# Response to review 2

Report: version 3, 23 December 2026. All points F1 to F8 are accepted. No number marked [R] is quoted. One result is worse for us than the review expected, and the main claim has changed.

New recorded runs in `research/experiments/` (20261223): `134224_report-job-tasks`, `134333_report-task-sets`, `134356_report-job-draws`, `134550_report-job-limits`.

| Point | What was done | Place |
|---|---|---|
| F1 | 9,000 job tasks, fixed before any arm was compared. The baseline reaches 3,535 (39 %); 822 tasks count for the load and 3,534 for the stop. Case B with losses at 85 % torque: load +23 % [21, 24], stop -14 % [13, 15]. At 100 %: +13 % [12, 15] and -14 % [12, 15]. This set decides; the random poses are the second test. | 6.1, 7.3.1, 7.3.2, abstract |
| F2 | Load is the claim, "stop not longer" the condition, and the stop gain has no limit. The load limit is **+15 %**, about two thirds of the estimate, chosen after the run; the text says so. The word "surprise" is gone. | 4.1, 8.1, 8.2, Table 16, 10 |
| F3 | 300 draws on job tasks at fixed 85 % torque. Both limits are met in 39 % of all draws, and in 71 % of the 103 draws with a total loss of at most 14.5 %. By our own rule the claim is undecided, and only with that loss limit, which is now part of the claim. | 7.3.5, 4.1, 8.2 |
| F4 | The belt is the main version; its stretch (about 8 mm at the tool at peak torque) is a new risk. The parallelogram is the variant. | 4.3, 8.2, 9.2 |
| F5 | The largest load and the stop with 2 kg are measured in all 12 poses, each with its own verdict. The empty hand has no verdict. | 8.4 |
| F6 | Text corrected as proposed, and limited to 2 kg in the abstract and the conclusion. | 7.4, abstract, 5.2, 10 |
| F7 | The disadvantages of the stronger motor 4 are given for both sets. It no longer belongs to the hand design of the outlook, because it does not raise the load at 85 % torque. | 7.3.1, 8.6 |
| F8 | Torque limits stand beside all main numbers; tasks for the 1,319 set (195 / 1,286) and for Table 7 (211 and 207); "easier" removed; sentence on the floor corrected; appendix C corrected. | 7.2, 7.3, C |
| Extra | The claim about five minutes of computing is removed. | 5.3 |

## Where our numbers differ from the review

- **Size of the effect.** The review expected +45 to +59 % load on job-like tasks. We find +45 % only when we filter the random poses (61 tasks for the load), and +23 % when the tasks are drawn directly from the job. Poses near the edge of the reach explain a part of the difference (24 % of the random poses, 0.3 % of the job tasks). The rest comes from the way of drawing and is not separated further.
- **Elbow range.** On the job tasks a window of 125 degrees keeps 93.6 %, so the parallelogram passes the 90 % rule before collisions. We still call the risk high, because collisions may take only a few per cent more.
- **"The baseline misses the 2 kg job at 85 %"** was true only for random poses (1.72 kg). On the reached job tasks it moves 2.31 kg. Corrected in 2.1.

## Changes that were not asked for

- 7.3.1 says which motor limits the load, and that the elbow motor and motor 4 stay above their rated torque when 2 kg is held.
- 7.3.5 has a table with one wrong value at a time. Transmission loss and real peak torque decide, so test E4 comes first.
- The first job run (`133751`) stopped with a program error in its last printed table, after results had been seen. The repetition also has a more exact search for joint angles. No change in the main table moved by more than 0.1 points (appendix C).
