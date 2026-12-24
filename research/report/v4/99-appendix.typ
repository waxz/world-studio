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
    [17 of 19 cobot parts ≤ 1 kg; cycle 6 / 20 / 90 s; two shifts], [study by others], [F01–F03 @bauer2016], [tables of the study], [newer study with other parts],
    [Goods to person: 15 s an item], [measured by others], [W16 @hudson2025], [243 per hour], [other sites],
    [Lathe part 2.5–3.5 kg; exchange 30 s; 32 s a part], [cases; the last is a *vendor statement*], [F15, J09, J16], [the pages], [visits (@tab:visit)],
    [Sanding 48 N; clip 70 N], [measured by others], [S07, F13], [the papers], [visits],
    [Full bin 80 N], [*vendor statement*], [W19 @hudson2025], [the paper], [force gauge],
    [Contact limits hand 140 N, face 65 N], [standard, repeated in a paper], [S14, S15 @contactlimits2023], [the standard itself (not opened)], [the text of the standard],
    [Small firms use few robots], [official statistics], [@eurostatrobots], [Eurostat table], [new data],
    [The arm is about one third of the cost], [survey, 25 applications], [F08 @bauer2016; J20 @nistsme], [the studies], [real quotes],
    [37 of 61 arms pass for small parts, none with a price below 10,000 for 6 kg], [*vendor* data, our comparison], [`-153425_study-robot-match`], [`study_match.py`], [one more arm or price],
    [No low-cost arm with both continuous load and stopping data], [our search], [`robots.md`, section 5], [read the 69 rows], [one such data sheet],
    [Gripper 1 kg; reach 0.65 m; directions], [*assumption*], [job files], [–], [visits],
    [Hand example: 27.1 N m; 2.5 kg; 18.2 N m], [our calculation], [`-152311_study-example`], [`study_example.py`, or a pocket calculator], [other masses in the model],
    [J2 limits 66 % of the outer tasks; heat 111 % at J2], [our calculation], [`-145538_study-demand`], [`study_demand.py`], [T1, T2],
    [Single changes], [our calculation, 60 draws], [`-152013_study-ranking`; `-150114` to `-152107`], [`study_changes.py` _group_; `study_draws.py`], [T1–T4],
    [Same joint: choose one; next joint: multiply], [our calculation], [`-151420_study-pairs-pairs`, `-154149_study-changes-final`], [`study_pairs.py pairs`, `study_changes.py final`], [T5],
    [Base 0.2 m higher: 42 → 53 % reached], [our calculation], [`-153433_study-mount`], [`study_mount.py`], [a test with the arm],
    [Cool pose: 12 → 86 % at 15 s], [our calculation], [`-155137_study-case-light`; second way `-154421_study-case-check`], [`study_case.py ranking`; `study_case_check.py`], [T0],
    [Set A: 3 kg in all outer tasks, −\$24], [our calculation; price of the spring *assumed*], [`-155137_study-case-light`; draws `-154914`], [`study_case.py`, `study_case_summary.py`], [T1, T2, T5],
    [Claim falls at 32 N m peak, 8.8 N m rated (elbow motor)], [our calculation], [`-155259_study-margin`], [`study_margin.py`], [T5 in conflict with T1, T2],
    [Sanding reverses the order], [our calculation], [`-154351_study-case-sanding`], [`study_push.py`], [test with a force sensor],
    [Lathe: 145 and 131 % of rated torque], [our calculation], [`-154255_study-case-lathe`], [`study_case.py ranking`], [T1; real cycle],
    [Motor torques, masses, prices], [*vendor* data], [`actuator_library.yaml`], [links in the file], [T1, T2],
    [Belt, spring, linkage: price, mass, loss], [*assumption*], [`study_cases.py`], [–], [quotes, T3, T4],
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
    [`153425_study-robot-match`; `153433_study-mount`], [robots on sale; height of the base],
    [`155137_study-case-light`; `154255_study-case-lathe`; `154351_study-case-sanding`], [the three cases],
    [`154421_study-case-check`; `153506_study-case-check`; `155019_study-case-sample`], [heat checked with drawn items; other samples of cycles],
    [`154531`, `154629_study-case-draws-0`, `1`, and the next two; `154914_study-case-summary`], [random errors, case 1],
    [`155259_study-margin`], [breaking points of the claim],
    table.hline(),
  )],
  caption: [Runs used in this report. Each folder holds raw data, settings, code and environment.],
) <tab:runs>

*Older runs of the same cases.* `153112` and `154027` are earlier runs of case 1 with fewer arms or fewer columns; common values are the same. `153303` and `153233` are the earlier runs of the lathe and of sanding, before the motor DM-J4340P was included. The draws `153625` to `153903` and their summary `153954` used other sets.

*The sample of cycles.* The heat of case 1 uses 200 stations. We repeated it with ten other samples of 120 stations. For the arm as sold at 15 s without a cool pose, the share within the rated torque was between 10 and 22 % (12 % in the main run); with the cool pose between 78 and 91 % (86 %). For set A at 5 s it was 8 to 17 % (8 %), for set B 78 to 88 % (85 %). So single percentages have an error of about ± 5 to 8 points from the sample alone.

*Corrections.* (1) "Walls 30 % thinner: +5 % load" is replaced by about +2 %. (2) Earlier we said that a 12.5:1 gear at joint 4, which nobody sells, is needed. A motor on sale, the DM-J4340P, does it better once the shoulder is relieved. (3) Two runs are not used: `145932` was stopped before the end, and `152223` has a small error in the levers. One run (`145728`) was deleted and replaced by `145813`.

#include "_symbols.typ"
