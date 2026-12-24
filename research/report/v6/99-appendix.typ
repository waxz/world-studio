#pagebreak()
#counter(heading).update(0)
#set heading(numbering: "A.1")

= Evidence register <sec:register>

Every main statement, its kind of evidence, the way to check it, and what would disprove it. "Row" means a line of `research/requirements/work_data.csv`. A calculation is repeated from the main folder with

#block(inset: (left: 1em))[`PYTHONPATH=robotnode/src:linkmsg/src python tools/` _program_]

and all records are checked with `python tools/exprec.py verify`.

#show figure.where(kind: table): set block(breakable: true)
#figure(
  [#show table: set text(size: 7.6pt)
  #table(
    columns: (1.9fr, .95fr, 1.5fr, 2.1fr, 1.6fr),
    inset: (x: 3pt, y: 3pt),
    table.header(table.hline(), [*Statement*], [*Type*], [*Source or run*], [*Check*], [*Would be disproved by*], table.hline(stroke: .5pt)),
    [78 % of sold items ≤ 2 kg], [measured by others; mass declared by sellers], [W01–W03 @olist2018], [`study_figures.py` counts the raw file], [another shop with much heavier items],
    [17 of 19 cobot parts ≤ 1 kg; cycle 6 / 20 / 90 s; two to three shifts], [study by others], [F01–F03 @bauer2016], [the 21 data sheets, counted again], [newer study with other parts],
    [Filling shelves: 15 s an item], [*company statement*, one site], [W16 @hudson2025], [243 per hour], [other sites],
    [Lifting cell 2.5–3.5 kg; lathe part 0.5 kg; 32 s a part], [cases; the last is a *vendor statement*], [F15, F01, J16], [the pages], [visits (@tab:visit)],
    [Sanding 48 N; clip 70 N], [measured by others], [S07, F13], [the papers], [visits],
    [Contact limits hand 140 N, face 65 N], [standard, repeated in a paper], [S14, S15 @contactlimits2023], [the standard itself (not opened)], [the text of the standard],
    [Small firms use few robots], [official statistics], [@eurostatrobots], [Eurostat table], [new data],
    [The arm is about one third of the cost], [survey, 25 applications], [F08 @bauer2016; J20 @nistsme], [the studies], [real quotes],
    [37 of 61 arms pass for small parts, none with a price below 10,000 for 6 kg], [*vendor* data, our comparison], [`-162730_study-robot-match`], [`study_match.py`], [one more arm or price],
    [No light arm (≤ 10 kg) with both load for hours and stopping data], [our search; 24 arms without price], [`robots.md`, section 5], [read the 69 rows], [one such data sheet],
    [A 4,900 euro cobot publishes its stop], [*vendor* data], [@fairinomanual], [the manual], [–],
    [Gripper 1 kg; reach 0.65 m; directions], [*assumption*], [job files], [–], [visits],
    [Hand example: 27.1 N m; 2.5 kg; 18.2 N m], [our calculation], [`-152311_study-example`], [`study_example.py`, or a pocket calculator], [other masses in the model],
    [J2 limits 66 % of the far places; heat 111 % at J2], [our calculation], [`-145538_study-demand`], [`study_demand.py`], [T2, T3],
    [Single changes], [our calculation, 60 draws], [`-152013_study-ranking`; `-150114` to `-152107`], [`study_changes.py` _group_; `study_draws.py`], [T2–T5],
    [Same joint: choose one; next joint: multiply], [our calculation], [`-151420_study-pairs-pairs`, `-154149_study-changes-final`], [`study_pairs.py pairs`, `study_changes.py final`], [T6],
    [R6b: 38 % as sold, 64 % turned mount, 92 % long mount or 7th motor], [our calculation, no collisions checked], [`-165947_study-jaw-grid-30`; new places `-171059`], [`study_jaw.py grid`, `final`], [T0],
    [Cool pose: 9 → 69 % at 15 s; range 55–90 %], [our calculation], [`-161432_study-case-bench`; samples `-162828`; second way `-163640_study-case-check`], [`study_case.py ranking`; `study_case_check.py`], [T1],
    [Set A: 3 kg in all far places that are reached], [our calculation], [`-161432_study-case-bench`, `-170858_study-mounts-heat`; new places `-170937`], [`study_case.py`, `study_mounts.py heat`], [T2, T3, T6],
    [Set A stops earlier in hard cases, later in slow ones], [our calculation], [`-161836_study-dir-stop`], [`study_dir.py stop`], [T6],
    [Claim falls at 33 N m peak, 9.4 N m rated (elbow motor)], [our calculation], [`-171216_study-mounts-sure`], [`study_mounts.py sure`], [T6 in conflict with T2, T3],
    [Sanding reverses the order], [our calculation], [`-162553_study-case-sanding`], [`study_push.py`], [test with a force sensor],
    [Lifting cell on the border, lathe part possible], [our calculation], [`-162358_study-case-lift`, `-162456_study-case-turning`], [`study_case.py ranking`], [T2; real cycle],
    [Motor torques, masses, prices], [*vendor* data], [`actuator_library.yaml`], [links in the file], [T2, T3],
    [Belt, spring, linkage: price, mass, loss], [*assumption*], [`study_cases.py`], [–], [quotes, T4, T5],
    table.hline(),
  )],
  caption: [Evidence register. All run names begin with `20261223`. The cases need `--job tools/study_job_….yaml`.],
) <tab:register>
#show figure.where(kind: table): set block(breakable: false)

#include "_protocol.typ"
#include "_elbow.typ"

= Runs and corrections <sec:data>

#figure(
  [#show table: set text(size: 8pt)
  #table(
    columns: (2.6fr, 3fr),
    table.header(table.hline(), [*Run (`20261223-…`)*], [*Content*], table.hline(stroke: .5pt)),
    [`145538_study-demand`], [demand of each joint],
    [`150114`, `150206`, `150301_study-changes-motors1` to `3`], [motors in each joint],
    [`150424`, `150727_study-changes-ratio`, `-limits`], [gear ratios; peak and rated torque],
    [`150955`, `151136_study-changes-lengths1`, `2`], [link lengths],
    [`150645`, `145813`, `152107`, `145844_study-changes-walls`, `-places`, `-wrists`, `-springs`], [walls, motor places, wrist belts, springs],
    [`151420`, `151509_study-pairs-pairs`, `-sets`; `154149_study-changes-final`], [combinations],
    [`151621`, `151723`, `151819`, `151915_study-draws-0` to `3`; `152013_study-ranking`], [random errors, simple job],
    [`152311_study-example`], [the hand example],
    [`151303`, `152427`, `152516`, `154222_study-check…`], [checks with MuJoCo; ratio rule against real motors],
    [`162730_study-robot-match`], [robots on sale],
    [`163034_study-reach-single`; `163124_study-reach-sets`; `163806_study-sketch`], [reach by direction, repairs, side view],
    [`161432_study-case-bench`; `162358_study-case-lift`; `162456_study-case-turning`; `162553_study-case-sanding`], [case 1, lifting cell, lathe, sanding],
    [`163214_study-dir-heat`; `161836_study-dir-stop`; `163312_study-dir-final`], [load, heat and stop for each direction; new places],
    [`162623_study-byhand`; `162828_study-case-sample`; `163640_study-case-check`], [one station in detail; other samples; heat checked with drawn items],
    [`165833`, `165947`, `170057`, `170205_study-jaw-grid-20` to `50`], [mounts with a given jaw angle, one run for each base height],
    [`170319_study-jaw-job`; `170547_study-jaw-tie`; `171059_study-jaw-final`], [whole job; all mounts with equal points; new places],
    [`170858`, `170937_study-mounts-heat`; `171016_study-mounts-stop`], [load and heat on the new mounts, old and new places; stop and touch],
    [`163402_study-sure`; `171216_study-mounts-sure`], [wrong motor data and breaking points],
    [`162209_study-dir-heat`; `155019_study-case-sample`], [base at the table, for comparison],
    table.hline(),
  )],
  caption: [Runs used in this report. Each folder holds raw data, settings, code and environment.],
) <tab:runs>

*Base at the table.* The same arms with the base at the height of the table: the arm as sold carries 3 kg in 7 % of the far places and passes 86 % of the stations at 15 s in a cool pose; R6 14 %. Set A: 100 % and 100 %. So the height of the base changes the reach, and the heat of the arm as sold, but not the order of the arms.

*The sample of stations.* We repeated case 1 with ten other samples of 120 stations. For the arm as sold at 15 s the share within the rated torque was between 9 and 21 % where it waits at the pick place (9 % in the main run), and between 62 and 79 % in a cool pose (69 %). For set A at 5 s it was 33 to 51 % (33 %), for set B 86 to 93 % (87 %). So single percentages have an error of about ± 5 to 10 points from the sample alone.

*All values wrong at once.* In 60 repetitions with errors in motors, losses, friction and masses, set A (gripper as sold) carried 3.2 to 4.0 kg (90 % range) and passed both limits in 59. These ranges begin at peak 0.9 and rated 0.8, so they have the same weakness as the first line of @tab:wide.

*Corrections against version 4.* (1) The 3.5 kg part belongs to a lifting cell and not to a lathe; the lathe part that we found has 0.5 kg. (2) The 80 N were read as pressing into a full bin; in the source they are a downward force on an item on a conveyor and a clamping force. They are removed. (3) "Two shifts" is now "two to three shifts". (4) Pushing is no longer turned into kilograms. (5) "No low-cost arm publishes its stop" was wrong (Fairino FR5). (6) "97 % of the draws" is no longer used as support. (7) The main case now has a base 0.2 m high. (8) The stop is no longer part of the claim, and the price of set A is open. *Older corrections:* "walls 30 % thinner: +5 % load" is about +2 %; the 12.5:1 gear at joint 4, which nobody sells, is replaced by a motor on sale.

*Correction against version 5.* "The turned mount repairs the reach with the tool down" was too strong. It holds for round parts and suction cups only, because the program had not asked for the angle of the jaws.

*Runs that are not used.* `165656` had the bracket of motor 6 turned to the wrong side. `170428` is the same as `171059` with two mounts fewer. `170803` is the long mount with 60° in place of 75°; its loads differ by at most 0.2 kg. `161222`, `161320`, `161739`, `162119` and `162810` had the gripper turned to the wrong side, so that joint 6 stood at its end stop. `161937` was replaced by `163402`, `163010` by `163806`. `145932` was stopped before the end; `152223` has a small error in the levers. The runs of version 4 (`153425`, `153433`, `155137`, `154255`, `154351`, `154421`, `154914`, `155259` and the draws `153625` to `154629`) are replaced by the runs above. In the job file of run `162456` a comment names wrong places for the two directions; the values are right.

#include "_symbols.typ"
