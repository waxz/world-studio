= Experiments <sec:experiments>

The plan has three main tests: E4 (one joint on the bench), E1 (calculation with the values of E4) and E7 (one changed arm). The numbers follow our internal list. The other ideas are an outlook (@sec:outlook).

== Rules that are fixed now

- *Sample.* The job tasks of @sec:tasks, 9,000 drawn with a new random start, the same for all arms. The number is raised only if two halves of the set differ by more than 2 percentage points in a change, and this is decided before the comparison with a limit.
- *Verdict for a calculation.* It is based on 300 random draws of the unknown values (@eq:robust), not on the sampling error. *Passed:* the limit is met in at least 90 % of the draws. *Failed:* it is met in less than 50 %. *Undecided:* between these.
- *Verdict for a measurement.* It is given in the description of the test.
- *One main claim* (@sec:claim). Everything else is *exploratory*: we report it, also if it is negative, and do not call it "supported".
- *Torque limit.* All predictions for hardware use 85 %, the limit of the real drive.

#figure(
  [#show table: set text(size: 8.3pt)
  #table(
    columns: (.35fr, 1.35fr, 1.9fr, 1.75fr, 1.75fr),
    table.header(table.hline(), [], [*Question*], [*Test and baseline*], [*Passed*], [*Failed, and what follows*], table.hline(stroke: .5pt)),
    [E1], [Does the gain survive collisions, bending and real losses?], [Case B with a belt (main version) and with a parallelogram of 125°, against the baseline with the same joint stiffness; 85 % torque; 300 draws; 200 full stops in MuJoCo, 100 in Isaac Sim], [$P$ ≥ +15 % and $d_90$ not longer, together in at least 90 % of the draws with the values of E4; at least 90 % of the tasks kept], [both limits are met in less than 50 % of the draws, or too many tasks are lost: the main claim has failed; the size that remains is reported],
    [E4], [What does a real transmission cost?], [One RS06 drives a dummy forearm of 239 mm: directly, by belt, by parallelogram. 5 assemblies of each transmission, 5 repeats, 7 angles, 5 to 34 N m], [upper end of the 95 % interval over assemblies: total loss ≤ 14.5 %, play at the tool ≤ 1 mm], [the mean loss is above 14.5 % for both transmissions: the main claim has failed. Play above 1 mm: the joint is changed before anything is built],
    [E7], [Are _changes_ predicted correctly?], [The real reBot RS before and after the change; 12 poses, predicted one by one], [see @sec:e7], [wrong direction or size: the model is identified again; no design claim is made],
    table.hline(),
  )],
  caption: [Main tests, with limits fixed before the test.],
) <tab:experiments>

== E1: the calculation that can still fail

Equal joint stiffness, the torque limit and assumed losses have been calculated on the job tasks (@sec:estimates). E1 adds what is missing: the elastic belt or the closed bar linkage during the whole stop, their mass, joint end stops, self-collision, and stopping time beside distance.

*How it can fail.* Today both limits are met in 71 % of the draws if the total loss is at most 14.5 %, and in 39 % if it can reach 24 % (@sec:wrongdata). So the claim is open, not nearly proven. E1 uses the loss and the peak torques that E4 has measured, with their intervals. Collisions with a belt or a bar beside the arm can remove tasks, and bending can lengthen the stop. There is a second condition: case B must still reach at least 90 % of the job tasks that the baseline reaches. The belt loses none through its elbow range. The parallelogram already loses 6.4 % through a range of 125°, so collisions may take only a few per cent more. If more than 10 % are lost, the claim counts as failed for that transmission.

*Cases that are also calculated:* gains at half and double stiffness; the load assumed as 0, 1 and 3 kg; case A as a second reference; and OpenArm 2.0 with case A, as a check on another open arm. The seven joints of OpenArm do not allow a parallelogram from the base.

== E4: one joint on the bench

*First, two motors.* The friction and the usable peak torque of one RS06 and one RS00 are measured before anything else: torque against speed in both directions, and the torque at which the motor is first turned from outside. This takes little time, and @tab:touch and @tab:oneatatime depend on it.

*Then the transmissions.* A force sensor at the end of the dummy forearm and an encoder at the output are compared with motor current and motor angle. Loss is the difference between input and output torque; play is the angle at the change of the torque direction; stiffness is the slope after the play. In LIMS the real stiffness was 1,440 instead of the calculated 2,420 N m/rad @lims2015, so we expect less than calculated. For the belt, stiffness is the critical value. Assemblies are taken apart and built again, because play depends on the assembly. With five assemblies the 95 % interval of the mean uses the factor 2.8 (Student's $t$, four degrees of freedom); with only two it would use 12.7, and no verdict would be possible. A spring guide is measured in the same way if time allows, without a verdict.

*Budget.* One RS06 and one RS00 cost about \$364 at the prices in our catalogue. // src: prices of 22 December 2026 in actuator_library.yaml: 239 + 125 USD
Force sensor, encoder, bearings, belts and milled parts must be quoted. We propose an upper limit of \$1,500 for the whole bench, to be decided by the supervisor.

== E7: one changed arm, predicted pose by pose <sec:e7>

$P$ and $d_90$ are percentiles over hundreds of poses, so they cannot be measured with a few. E7 therefore tests the model where it can be tested: *the change in single poses.*

+ *Repeat scatter first.* On the unchanged arm, 3 poses are stopped 10 times each. If the standard deviation is $sigma$, the number of repeats per pose is chosen so that the 95 % interval of a change is smaller than a quarter of the predicted change, and at least 5.
+ *Choice of poses.* From the outer job tasks of E1, 12 poses are drawn so that their _predicted changes of the load_ are spread evenly from the 5th to the 95th percentile. At least 3 must be poses in which the stop is predicted to become _longer_. A model that only says "better" cannot pass.
+ *Prediction.* Stop way, stop time and largest load for each pose, before and after the change, at 85 % torque, with the values measured in E4. The file is stored with a checksum and date before the arm is changed.
+ *Measurement.* The order of poses is random. The stop is made with 0 and 2 kg. The largest load is found in all 12 poses, with weights in steps of 0.1 kg. If the real drive does not reach its set torque, this is measured and reported, and the prediction is _not_ adjusted.
+ *Two verdicts.* The first uses the largest load in all 12 poses, the second the stopping distance with 2 kg in all 12 poses. For each we fit one line, measured change against predicted change. Passed: the slope is between 0.7 and 1.3 and its 95 % interval excludes 0.5; for the stop, the sign must also be right in at least 10 poses. Failed: the slope is below 0.5, or the sign of the stop is wrong in 4 or more poses. Otherwise undecided. The main claim needs the first verdict; the stops with an empty hand are reported without a verdict.

If the unchanged arm already differs from the prediction by more than 25 %, this is reported first. The test of the _change_ is still made, because it answers the question if errors cancel.

== Exploratory questions

- *Heat:* does the shoulder motor stay as cool as calculated, and how long can the elbow motor hold 2 kg?
- *Touch:* does the push at the shoulder double in case B, as calculated, and is the force error unchanged?
- *Controller:* how much shorter are the stops if each arm gets its own best stable gains, as in the approach of Park and Asada @park1994?

== Outlook: when is a search worth it? <sec:outlook>

After E1 and E4, the extended search (motors, lengths, place with base-side reaction, spring) can be judged by a rule that we fix now. *Hand design:* case B with the reBot's lengths and its six motors (\$1,092, @tab:main), with the measured losses. The stronger motor 4 is not used, because it does not raise $P$ at 85 % torque. *Selection:* among all arms of the final front with a motor price of at most \$1,092 and a level reach of at least 0.786 m, take the one with the largest $P$ whose $d_90$ is not longer than that of the hand design. *Margin:* the search is worth it only if this arm carries at least 10 % more than the hand design, on new job tasks and in at least 90 % of the parameter draws. Otherwise we conclude that the mechanism is good and the search is not needed.

Two further ideas are left out of the plan, because they do not serve the main claim. Thinner walls need a strength analysis first. A seventh joint makes a parallelogram from the base impossible; a first estimate reached twice as many random tool poses, but the load then depends on the position of the elbow (2.7 to 5.8 kg in a typical task). // src: run 20261223-113016_seven-joints
