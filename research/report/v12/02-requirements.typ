#import "lib.typ": *
= Application requirements <sec:needs>

#startbox[Which object masses, distances, forces, cycle times and operating durations characterize the work?][The application areas of @sec:why.]

== Data collection

The requirement data are recorded in `work_data.csv`. Each entry contains one value, its source, the sample, the type of evidence (measurement, survey, standard or vendor statement) and an identifier. The identifiers W, F, J and S denote warehouse, factory, workshop and single force measurements, respectively (for example W01, F01, J01 and S07). They are cited in the text so that each value can be traced to its source.

== Object mass

#figure(
  image("../figures/v7_items.svg", width: 72%),
  caption: [Cumulative distribution of the mass of 112,632 items sold by an online marketplace in Brazil @olist2018. The mass is declared by the seller and may include packaging (W01 to W03).],
) <fig:items>
// src: tools/study_figures.py items(); research/papers/requirements/olist_*.csv

The mass distribution of retail items is strongly skewed (@fig:items). The median is approximately 0.7 kg; 78 % of the items have a mass of up to 2 kg and 88 % of up to 5 kg. In the German factory study, 17 of 19 robot-handled parts had a mass of 1 kg or less (F01). Grocery cases form a separate class, with a median mass of 6.7 kg @kagerer2023 (W06).

== Summary of requirements

@tab:needs summarizes the requirements of seven types of work.

#figure(
  table(
    columns: (1.35fr, 1.15fr, 1.35fr, 1.15fr, 1.4fr),
    table.header(table.hline(), [*Type of work*], [*Object mass*], [*Force and direction*], [*Cycle time*], [*Further conditions*], table.hline(stroke: .5pt)),
    [Item picking into cartons], [≤ 2 kg: 78 %; ≤ 5 kg: 88 % (W01–W03)], [weight only; downward and forward], [45 s including walking (W21); 15 s for shelf filling (W16, one site)], [shelf height 11–169 cm (W26); about 30 °C (W34)],
    [Transfer of small parts, tester to tray], [0.01–1 kg: 17 of 19 (F01)], [weight only; mostly downward], [6 / 20 / 90 s: minimum, median, maximum (F02)], [2 to 3 shifts (F03); person nearby (F09)],
    [Lifting of parts from a line to a pallet], [2.5–3.5 kg in one cell (F15)], [weight only; downward], [600–700 lifts per day (F16)], [intermediate quality inspection],
    [Loading of a small lathe], [0.5 kg in one cell (F01)], [forward into the chuck], [part change in 30 s (J09); 32 s per part (J16, vendor)], [spindle height 0.96–1.07 m (J01); protection against water (J11)],
    [Insertion of clips and plugs], [≤ 0.5 kg (F01)], [clip 70 N (F13); all directions], [6–90 s (F02)], [initial position error 0.5–2 mm (S11)],
    [Surface sanding], [no data found for the tool], [48 N by inexperienced persons (S07); 2.5–15 N in robot studies (S08, S09)], [tool speed 0.016 m/s (S07)], [dust],
    [Stacking of grocery cases], [median 6.7 kg (W06)], [weight only; downward], [no single value], [pallet corner at up to 1.44 m],
    table.hline(),
  ),
  caption: [Requirements of seven types of work. Sources: @olist2018 @hudson2025 @batt2018 @lavender2021 @warehouseheat2026 @bauer2016 @oshalift @mmspartial @urtrcka @takamaz @zare2016 @kernbach2026 @eiband2025 @sanding2021 @nguyensanding @kagerer2023. Eleven more detailed task descriptions are given in `requirements.md`.],
) <tab:needs>

Three observations are relevant for the subsequent analysis.

+ *Process forces cannot be expressed as payload.* A process force of 48 N is numerically equal to the weight of 4.9 kg, but the two load cases are not equivalent. When the tool presses downward, the weight of the arm contributes to the process force; when it presses forward, different joints are loaded than in lifting. In addition, a force that is feasible for a short time may not be sustainable over hours (@sec:border).
+ *Cycle times differ by more than one order of magnitude*, from 6 s per part in assembly to many minutes in machine tending. Since the thermal load of the motors depends on the duty cycle, the cycle time is a primary design parameter (@sec:problem).
+ *The mass of the gripper must be included.* The gripper loads the arm throughout the cycle, including motions without an object. No measured gripper masses were found. A mass of 1 kg is assumed, and the influence of other values is reported.

== Missing data <sec:holes>

Several quantities could not be obtained from published sources. They are listed in @tab:holes together with their treatment in this report, so that assumptions remain distinguishable from data.

#figure(
  table(
    columns: (2.4fr, 2.6fr),
    table.header(table.hline(), [*Missing quantity*], [*Treatment in this report*], table.hline(stroke: .5pt)),
    [reach required at real workstations (data for one truck line only)], [0.30 to 0.65 m assumed and marked; measurement planned (@sec:field)],
    [orientation of the tool], [downward, 45° and forward assumed with equal frequency; results reported for each],
    [mass of grippers, sanders and screwdrivers], [1 kg assumed; 0.5 and 1.5 kg considered in the market comparison, and lighter grippers for the arm under study],
    [distribution of part mass in small machine shops], [individual cases used as border cases only],
    [annual operating hours and failure modes of cobots in use], [no statement on service life],
    [required protection against water and dust for each task], [no statement],
    table.hline(),
  ),
  caption: [Missing requirement data and their treatment.],
) <tab:holes>

The available data are also subject to sampling bias. The item masses originate from one marketplace in Brazil. The sanding force of 48 N was measured with 21 participants with a mean age of 26 years and low self-reported experience, not with professional sanders. The factory data originate mainly from large German companies and from the year 2016. Hardly any task data were found for China, where more robots are installed than in all other countries combined. The commercially distributed standards were not consulted directly; contact limits are cited from publications that reproduce them @contactlimits2023.

#endbox[A large and comparatively simple class of tasks exists: objects of up to 2 kg, one every 6 to 20 s, over two to three shifts. Small parts are mostly handled with the tool pointing down. Other tasks involve 3.5 to 12 kg, or process forces of 48 to 70 N.][`research/requirements/work_data.csv`, with one source for each value (corrections: end of `requirements.md`). The item masses can be recomputed from the raw data with `tools/study_figures.py`.][Required payload (including the gripper) and reach, for comparison with existing arms.]
