#pagebreak()
#counter(heading).update(0)
#set heading(numbering: "A.1", supplement: [Appendix])

= Evidence register <sec:register>

@tab:register lists every principal statement with its type of evidence, its source or run, the method of verification, and the observation that would refute it. "Row" identifiers refer to `research/requirements/work_data.csv`. A calculation is repeated from the main folder with

#block(inset: (left: 1em))[`PYTHONPATH=robotnode/src:linkmsg/src python tools/` _program_]

All records are checked with `python tools/exprec.py verify`.

#show figure.where(kind: table): set block(breakable: true)
#figure(
  [#show table: set text(size: 7.6pt)
  #table(
    columns: (1.9fr, .95fr, 1.5fr, 2.1fr, 1.6fr),
    inset: (x: 3pt, y: 3pt),
    table.header(table.hline(), [*Statement*], [*Type*], [*Source or run*], [*Verification*], [*Refuted by*], table.hline(stroke: .5pt)),
    [78 % of sold items ≤ 2 kg], [measured by others; mass declared by sellers], [W01–W03 @olist2018], [`study_figures.py` counts the raw file], [another shop with much heavier items],
    [17 of 19 cobot parts ≤ 1 kg; cycle 6 / 20 / 90 s; two to three shifts], [study by others], [F01–F03 @bauer2016], [the 21 data sheets, counted again], [newer study with other parts],
    [Filling shelves: 15 s an item], [*company statement*, one site], [W16 @hudson2025], [243 per hour], [other sites],
    [Lifting cell 2.5–3.5 kg; lathe part 0.5 kg; 32 s a part], [cases; the last is a *vendor statement*], [F15, F01, J16], [the pages], [visits (@tab:visit)],
    [Sanding 48 N; clip 70 N], [measured by others], [S07, F13], [the papers], [visits],
    [Contact limits hand 140 N, face 65 N], [standard, repeated in a paper], [S14, S15 @contactlimits2023], [the standard itself (not opened)], [the text of the standard],
    [Small firms use few robots], [official statistics], [@eurostatrobots], [Eurostat table], [new data],
    [The arm is about one third of the cost], [survey, 25 applications], [F08 @bauer2016; J20 @nistsme], [the studies], [real quotes],
    [37 of 61 arms pass for small parts, none with a price below 10,000 for 6 kg], [*vendor* data, our comparison], [`20261224-013819_study-robot-match`], [`study_match.py`], [one more arm or price],
    [Classes of arms: payload per own mass 0.09–0.28 (conventional), 0.20–0.24 (collaborative), 0.09–0.75 (open)], [*manufacturer* data, our calculation], [`20261224-055812_study-case-arms`; `case_arms.csv`], [`study_case_arms.py`; the manuals], [other products of the same class],
    [Own mass per outer volume 1.28–1.72 kg/L; closed outer contour of the upper arm in all closed arms], [our measurement of *published design files*], [`20261224-065707_study-cad`; `cad_sources.csv`], [volume method compared with 14 exact bodies: error ≤ 2.8 %], [design files that differ from the product],
    [Deflection of the reBot links with 2 kg: about 6 mm (2.0–8.1); closed links 0.6 mm], [calculated (finite elements, joints rigid)], [`20261224-090623_study-links`], [plain bar: bending within 1 %, torsion within 4 % of theory; finer mesh: change ≤ 1 %], [test T0b],
    [Elbow screws of the reBot slide below peak torque; tilting moment at the base up to 32 N m (rest), 39 N m (motion)], [calculated (finite elements with contact); screw class and friction assumed], [`20261224-100922_study-joints`], [Hertz contact within 1 %; force balance exact; finer mesh: change 1 % at 30 N m], [test T0c],
    [Distance to a person: LR Mate 2.3 m, UR5e 0.9 m; not calculable for the reBot], [calculated from *manufacturer* stopping data; reaction time assumed], [same run; @lrmatemanual @ur5emanual], [Worked example 1, by hand], [stopping data of the reBot],
    [Mass perceived at the tool: UR5e 10.9 kg, reBot 0.4 kg], [calculated], [same run; motor data @clochiatti2024], [`study_case_arms.py`], [a push test with a force gauge],
    [No light arm (≤ 10 kg) with both continuous payload and stopping data], [our search; 24 arms without price], [`robots.md`, section 5], [read the 69 rows], [one such data sheet],
    [Case 1 is satisfied by 29 of 34 arms above 10 kg, by 1 of 23 lighter arms and by none of 6 open arms], [*vendor* data, our classification], [`20261224-055728_study-classes`; `robots.csv`; @tab:allarms], [`study_classes.py`], [published values of one more light arm; a shorter required reach],
    [The combination of method elements is new], [our search, three rounds; closest works known from abstracts], [@sec:protocol; @sec:innovation], [–], [one earlier study with the same combination],
    [Stopping data of a 4,900 euro cobot are published], [*vendor* data], [@fairinomanual], [the manual], [–],
    [Gripper 1 kg; reach 0.65 m; directions], [*assumption*], [job files], [–], [visits],
    [Reference pose: 27.1 N m; 2.5 kg; 18.2 N m], [our calculation], [`-152311_study-example`], [`study_example.py`, or manual calculation], [other masses in the model],
    [J2 limits 66 % of the outer poses; effective torque 111 % of rated at J2], [our calculation], [`-145538_study-demand`], [`study_demand.py`], [T2, T3],
    [Individual changes], [our calculation, 60 draws], [`-152013_study-ranking`; `-150114` to `-152107`], [`study_changes.py` _group_; `study_draws.py`], [T2–T5],
    [Changes at the same joint are interchangeable; at the next limiting joint they reinforce each other], [our calculation], [`-151420_study-pairs-pairs`, `-154149_study-changes-final`], [`study_pairs.py pairs`, `study_changes.py final`], [T6],
    [R6b: 38 % baseline, 64 % rotated mount, 92 % long mount or seventh motor], [our calculation, no collisions checked], [`-165947_study-jaw-grid-30`; new target poses `-171059`], [`study_jaw.py grid`, `final`], [T0],
    [Low-torque pose: 9 → 69 % at 15 s; range 55–90 %], [our calculation], [`-161432_study-case-bench`; samples `-162828`; second way `-163640_study-case-check`], [`study_case.py ranking`; `study_case_check.py`], [T1],
    [Set A: 3 kg in all outer target poses that are reached], [our calculation], [`-161432_study-case-bench`, `-170858_study-mounts-heat`; new target poses `-170937`], [`study_case.py`, `study_mounts.py heat`], [T2, T3, T6],
    [Set A stops within a shorter distance in unfavourable cases, a longer one from low joint speed], [our calculation], [`-161836_study-dir-stop`], [`study_dir.py stop`], [T6],
    [Claim falls at 33 N m peak, 9.4 N m rated (elbow motor)], [our calculation], [`-171216_study-mounts-sure`], [`study_mounts.py sure`], [T6 in conflict with T2, T3],
    [Sanding reverses the ranking], [our calculation], [`-162553_study-case-sanding`], [`study_push.py`], [test with a force sensor],
    [Lifting cell at the limit of feasibility, lathe part feasible], [our calculation], [`-162358_study-case-lift`, `-162456_study-case-turning`], [`study_case.py ranking`], [T2; measured cycle],
    [Motors are about 70 % of the parts cost; set A costs \$15 to \$151 more], [*vendor* prices of one day; spring and belts assumed], [`20261224-032251_study-prices`; `motor_prices.csv`; @rebotbom], [`study_prices.py`], [a spring below \$25 at shop prices],
    [Of eleven arms on AliExpress, two cobots are not excluded for case 1; ten arms cost less from other sellers], [*vendor* data; search lists of one day, versions not verified], [`20261224-053613_study-market`; `aliexpress_arms.csv`], [`study_market.py`], [an offer opened and confirmed below the price of the manufacturer],
    [Motor torques, masses, prices], [*vendor* data], [`actuator_library.yaml`], [links in the file], [T2, T3],
    [Belt, spring, linkage: price, mass, loss], [*assumption*], [`study_cases.py`], [–], [quotes, T4, T5],
    table.hline(),
  )],
  caption: [Evidence register. All run names begin with `20261223` unless stated otherwise. The cases need `--job tools/study_job_….yaml`.],
) <tab:register>
#show figure.where(kind: table): set block(breakable: false)

#include "_protocol.typ"
#include "_elbow.typ"
#include "_arms.typ"

= Runs, sensitivity and corrections <sec:data>

#figure(
  [#show table: set text(size: 8pt)
  #table(
    columns: (2.6fr, 3fr),
    table.header(table.hline(), [*Run (`20261223-…`)*], [*Content*], table.hline(stroke: .5pt)),
    [`145538_study-demand`], [demand of each joint],
    [`150114`, `150206`, `150301_study-changes-motors1` to `3`], [motors in each joint],
    [`150424`, `150727_study-changes-ratio`, `-limits`], [gear ratios; peak and rated torque],
    [`150955`, `151136_study-changes-lengths1`, `2`], [link lengths],
    [`150645`, `145813`, `152107`, `145844_study-changes-walls`, `-places`, `-wrists`, `-springs`], [walls, motor locations, wrist belts, springs],
    [`151420`, `151509_study-pairs-pairs`, `-sets`; `154149_study-changes-final`], [combinations],
    [`151621`, `151723`, `151819`, `151915_study-draws-0` to `3`; `152013_study-ranking`], [random errors, simple job],
    [`152311_study-example`], [the reference pose],
    [`151303`, `152427`, `152516`, `154222_study-check…`], [checks with MuJoCo; ratio rule against real motors],
    [`20261224-013819_study-robot-match`], [commercial and open-source arms; replaces `162730`],
    [`20261224-055812_study-case-arms`], [case study: payload per own mass, distance to a person, mass perceived at the tool],
    [`20261224-032251_study-prices`], [motor prices, parts cost, price of the sets],
    [`20261224-053613_study-market`], [arms offered on AliExpress: price, capability],
    [`20261224-055728_study-classes`], [strengths and limitations of all 69 arms by class],
    [`20261224-065707_study-cad`; `20261224-090623_study-links`], [design files of closed and open arms: volume, sections, walls, plates; deflection of the reBot links with 2 kg, closed links],
    [`20261224-103648_study-tube-joint`], [closed links: forces on screws and pins between plates and tube; replaces `20261224-103208`, in which the wrist motor was given the torque of the elbow motor],
    [`20261224-130157_arm-limits`; `20261224-120543_bom-faze4`; `20261224-115317_bom-coverage`; `20261224-110118_study-open-arms`], [working limits and improvements of five open arms; parts list and gearboxes of the Faze4; parts lists of four arms; payload, play and construction],
    [`20261224-100922_study-joints`], [screw joints and bearings of the reBot; check of the strength program],
    [`163034_study-reach-single`; `163124_study-reach-sets`; `163806_study-sketch`], [reachability by orientation, modifications, side view],
    [`161432_study-case-bench`; `162358_study-case-lift`; `162456_study-case-turning`; `162553_study-case-sanding`], [case 1, lifting cell, lathe, sanding],
    [`163214_study-dir-heat`; `161836_study-dir-stop`; `163312_study-dir-final`], [payload, thermal load and stopping distance by orientation; new target poses],
    [`162623_study-byhand`; `162828_study-case-sample`; `163640_study-case-check`], [one station in detail; other samples; thermal load checked with drawn items],
    [`165833`, `165947`, `170057`, `170205_study-jaw-grid-20` to `50`], [mounts with a specified jaw angle, one run for each base height],
    [`170319_study-jaw-job`; `170547_study-jaw-tie`; `171059_study-jaw-final`], [entire case; all mounts with equal points; new target poses],
    [`170858`, `170937_study-mounts-heat`; `171016_study-mounts-stop`], [payload and thermal load on the modified mounts, first and new target poses; stopping distance and contact sensitivity],
    [`163402_study-sure`; `171216_study-mounts-sure`], [uncertainty of motor data and limits of refutation],
    [`162209_study-dir-heat`; `155019_study-case-sample`], [base at the table, for comparison],
    table.hline(),
  )],
  caption: [Runs used in this report. Each folder holds raw data, settings, code and environment.],
) <tab:runs>

*Base at table height.* With the base at table height, the baseline arm carries 3 kg in 7 % of the outer target poses and satisfies the thermal criterion in 86 % of the stations at 15 s with a low-torque idle pose; R6 is 14 %. Set A reaches 100 % in both cases. The base height thus affects reachability and the thermal load of the baseline arm, but not the ranking of the arms.

*Sampling error of the stations.* Case 1 was repeated with ten other samples of 120 stations. For the baseline arm at 15 s, the share within the rated torque was between 9 and 21 % when idling at the pick position (9 % in the main run), and between 62 and 79 % in a low-torque pose (69 %). At 5 s it was 33 to 51 % for set A (33 %) and 86 to 93 % for set B (87 %). Individual percentages therefore have a sampling error of about ± 5 to 10 percentage points.

*Simultaneous variation of all parameters.* In 60 repetitions with random errors in motors, losses, friction and masses, set A (original gripper) carried 3.2 to 4.0 kg (90 % range) and satisfied both limits in 59 cases. The ranges begin at 0.9 for the peak and 0.8 for the rated torque and are therefore subject to the same limitation as the first row of @tab:wide.

*Corrections to version 4.* (1) The 3.5 kg part belongs to a lifting cell and not to a lathe; the lathe part found has a mass of 0.5 kg. (2) The 80 N were interpreted as pressing into a full bin; in the source they are a downward force on an item on a conveyor and a clamping force. They were removed. (3) "Two shifts" was changed to "two to three shifts". (4) Process forces are no longer converted into kilograms. (5) The statement that no low-cost arm publishes its stopping distance was incorrect (Fairino FR5). (6) "97 % of the draws" is no longer used as support. (7) The main case now has a base height of 0.2 m. (8) The stopping distance is no longer part of the claim, and the price of set A is open. *Earlier corrections:* the effect of 30 % thinner walls on the payload is about +2 % and not +5 %, because only the tubes and not the entire structure become lighter; the 12.5:1 gear at joint 4, which is not commercially available, was replaced by a commercial motor.

*Correction to version 5.* The statement that the rotated mount removes the deficiency in reachability with the tool pointing down was too general. It holds for round parts and suction grippers only, because the program had not considered the jaw angle.

*Changes to version 11.* An evaluation of five open arms, including the Faze4, was added (@sec:open). No earlier result was changed. The run `20261224-130050_arm-limits` stopped with a program error and contains no results.

*Changes to version 10.* A section on screw joints and bearings (@sec:screws) and test T0c were added. The joint between plates and tube of the closed links was recalculated and now has pins and threaded strips (@sec:cad). The closed forearm plates received pilot holes for two pins; at the elbow bracket, their plain holes of 3.2 mm were replaced by holes for M3 threads, because the screws of the bracket end in this plate. The calculated deflection is not affected, because each screw is modelled as a rigid spot. The friction limit of an M3 screw is now stated as 350 N (class 8.8) and 250 N (stainless) instead of 370 N, because the friction in the thread was changed from 0.10 to 0.12. Runs `20261224-094745_study-joints` and `20261224-095959_study-joints` are replaced by `20261224-100922_study-joints`: the first included movements that exceed the torque of the shoulder motor and loaded the pins during tightening; the second did not state the average force of the screws.

*Changes to version 9.* The forearm was recalculated with its actual parts, and closed links were designed (@sec:cad). *Correction of version 9:* the range of 3.9 to 6.3 mm was based on an incorrect connection. It was assumed that the printed box is attached to the three screws in the middle of the plates; these hold only the outer fillers, whereas the box is held by four screws on each side near the ends. With the correct connection and the recalculated forearm, the value is about 6.1 mm, with a range of 2.0 to 8.1 mm. The conclusion that the links are considerably more flexible than stated up to version 8 is unchanged.

*Changes to version 8.* A section on the construction of the arms (@sec:cad) and test T0b were added. *Correction of the deflection:* earlier versions stated a deflection of 1.2 mm with 2 kg for the baseline arm. This value assumed that the two link plates act as one straight beam. With the actual shape of the upper-arm plates, the calculated value is 3.9 to 6.3 mm. Payload, reachability, thermal load and price are not affected.

*Changes to version 7.* A case study of conventional, collaborative and open arms (@sec:cases), a comparison of parts cost and motor prices (@sec:bom), a comparison of arms offered on AliExpress (@sec:market), an analysis of all 69 arms by class (@sec:classes), a revised statement of the innovation (@sec:innovation) and a discussion of the need for further research (@sec:need) were added. *Correction of the price:* version 7 stated a price change of −\$24 for set A, provided that the 48 V motor costs as much as the 24 V version (\$175). The 48 V version costs \$185 or more, and the RS06 is now available for \$210 instead of \$239. Set A therefore costs \$15 to \$151 more, and requirement R5 is not satisfied by any set. The mechanical results are not affected. *Correction of the stopping data:* the manuals of the FANUC LR Mate 200iD, CRX-5iA and CRX-10iA/L contain stopping data. They were not found in the first search. The number of arms with published stopping data is therefore 13 of 69 and not 10. All other values of @tab:match are unchanged, and the statement on lightweight arms is not affected. For the ABB IRB 1200, the stopping table exists, but its values could not be assigned to the joints with certainty in the copy read and are not used.

*Changes from version 6 to version 7.* The title, the wording, the terminology and the figure labels were revised. No calculation was repeated and no result was changed.

*Restored program.* While the case study was written, the program `study_cases.py`, which defines the design changes of @sec:results, was overwritten by a program of the same name. The original was restored from the copy in run `20261223-171216`, and the new program was renamed `study_case_arms.py`. A repetition of the payload and thermal calculation (`20261224-055831_study-mounts-heat`) gave the same table as `20261223-170858`; the case study was also repeated with the same result. No published value is affected.

*Runs not used.* `20261224-013733_study-case-arms` is replaced by the identical run `20261224-055812`, and `20261224-055435_study-classes` by `20261224-055728`, in which only names and the form of prices were changed. `20261224-014834_study-prices` did not contain the shop price of the 48 V motor (\$185) and gave \$41 as the lower limit for set A; it is replaced by `20261224-032251`. `20261224-053459_study-market` gives the same prices, but recorded missing sales numbers as zero; it is replaced by `20261224-053613`. In `165656`, the bracket of motor 6 was rotated to the wrong side. `170428` is identical to `171059` with two mounts fewer. `170803` is the long mount with 60° instead of 75°; its payloads differ by at most 0.2 kg. In `161222`, `161320`, `161739`, `162119` and `162810`, the gripper was rotated to the wrong side, so that joint 6 was at its end stop. `161937` was replaced by `163402`, and `163010` by `163806`. `145932` was stopped before completion; `152223` contains a small error in the lever arms. The runs of version 4 (`153425`, `153433`, `155137`, `154255`, `154351`, `154421`, `154914`, `155259` and the draws `153625` to `154629`) are replaced by the runs above. In the task file of run `162456`, a comment states incorrect positions for the two orientations; the values are correct.

#include "_symbols.typ"
