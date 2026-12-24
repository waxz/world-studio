#pagebreak()
#counter(heading).update(0)
#set heading(numbering: "A.1")

= Search protocol <sec:protocol>

*Date:* 23 December 2026, in two rounds; the second followed the review. *Tool:* one general web search engine, then the papers' own pages. *Local collection:* papers from earlier project searches, read from extracted text. *Selection:* studies that search or optimize a robot arm's mechanics, or that build low-cost arms with moved motors or springs. *Limits:* one day, one person's judgement, English queries only, no systematic search in Scopus, Web of Science or patents. Several publisher pages refused automated access; we did not work around this. The first round missed the work of Park and Asada, because it uses the words "settling time". Other works can still be missing.

#figure(
  table(
    columns: (2.6fr, 3fr),
    table.header(table.hline(), [*Topic of the query*], [*Outcome*], table.hline(stroke: .5pt)),
    [co-design, manipulator, braking or stopping distance as a goal], [none with a stop as design goal],
    [stopping distance, mechanical design optimization], [control and standards only, e.g. @hamad2023],
    [stopping or braking time as a goal in drive-train design], [none found],
    [collaborative robot design, braking energy, actuator selection], [@marvel2017; no design study],
    [dynamic capability equations; actuator selection], [@bowling2005 @bowling2003: root of our stop measure],
    [n-joint collaborative arm with preloaded joints, stopping], [impact studies only],
    [QDD arm, NSGA-II, catalogue motors], [@bahari2026 @gulec2023; no search for a QDD arm],
    [Pareto front, drive train and structure, NSGA-II], [@gulec2023: ended our claim on walls and motors],
    [springs and actuator selection together], [Aalborg group @zhou2012, counterweights @abbadi2026; none with both],
    [parallel elastic arm, co-design], [@marchal2024; none with motors and lengths],
    [counterbalance arm, slider-crank, bevel gears], [@kimsong2016],
    [parallelogram elbow, motor place, optimization], [hand designs @armada2025 and patents],
    [low-cost QDD arm with parallel link], [@gealy2019 @armada2025 and others],
    [back-drivability as a design goal], [no joint formulation with load and stop for serial arms],
    [six or seven joints, is it worth it], [mostly web guides; one known conference paper not found],
    [seven-joint arm, search of joint order], [@kawaharazuka2025],
    [direct-drive SCARA arm, link surrogate and motor sizing (two attempts)], [not found; known only from an earlier note],
    [flexible collaborative arm, link and controller design], [not found],
    table.hline(stroke: .5pt),
    [_second round:_ concurrent design of structure and control, settling time, actuator location], [@park1993 @park1994 (abstracts; no open full text), @ravichandran2006 (descriptions by others)],
    [intrinsically safe arm, static balancing, low power], [@vermeulen2010 (abstract, laboratory page)],
    [safe brachistochrone, soft arm tactics], [@bicchi2004 (read)],
    [macro-mini actuation, main actuator at the base], [@zinn2004 (abstract)],
    [actuator design by optimal control], [@buondonno2017 (first pages read)],
    [parallelogram or five-bar drive, base-mounted motors, direct drive], [@asada1984 (abstract), @kazerooni1989 (read)],
    [arm design with stopping distance, motor place, torque saturation], [none with a stop as a goal],
    table.hline(stroke: .5pt),
    [background: robot statistics, ageing, standards, robot learning data, prices], [sources in @sec:background],
    table.hline(),
  ),
  caption: [Queries by topic (about 40 queries) and outcome.],
) <tab:protocol>

*Not opened:* the texts of ISO 10218:2025, ISO 13855:2024 and ISO/TS 15066. We cite papers that discuss them. *Known from the abstract only:* @park1993 @park1994 @asada1984 @zinn2004 @vermeulen2010 @gulec2023 @bowling2005 @bowling2003 @kimsong2016 @marchal2024; from descriptions by others only: @ravichandran2006; from abstract and poster: @fadini2022; from the bibliographic record only: @wang1988. The copies of @bowling2003 and of a related paper by the authors of @zinn2004 on a university server could not be opened, because its certificate was not accepted. All other papers were read in the parts that we use.

= Comparison of design studies <sec:comparison>

#figure(
  [#show table: set text(size: 7.6pt)
  #table(
    columns: (1.25fr, 1.5fr, 1.35fr, 1.4fr, 1.4fr, 1.2fr, 1.7fr),
    inset: (x: 3pt, y: 2.8pt),
    table.header(table.hline(), [*Paper*], [*Variables*], [*Goals*], [*Optimizer*], [*Motor model*], [*Hardware*], [*Limit for our purpose*], table.hline(stroke: .5pt)),
    [Park, Asada 1993, 1994 (a) @park1993 @park1994], [link geometry, actuator places, feedback gains], [settling time], [nonlinear programming], [not stated in the abstract], [prototype built and tested], [two links; catalogue motors, load in the hand and spring not named in the abstract],
    [Ravichandran et al. 2006 (a) @ravichandran2006], [two-link arm and PD controller], [weighted sum], [evolution strategy], [not known], [not known], [two links; known only from descriptions by others],
    [Zhou, Bai, Hansen 2012 @zhou2012], [motors, gearboxes, length ratio], [mass], [Complex method (population, no gradient)], [catalogue; rated, peak, speed limits], [prototype shown], [strength and stiffness left open; no stop, no touch],
    [Zhou, Bai 2015 @zhou2015], [the same, and link section], [mass], [Complex method with FEA], [catalogue], [two prototypes], [one goal; fixed task paths; layout fixed],
    [Gulec, Ertugrul 2023 (a) @gulec2023], [motors, gearboxes, link thickness], [mass, bending], [NSGA-II], [catalogue], [not stated in the abstract], [three joints; no stop or touch in the abstract],
    [Bahari et al. 2026 @bahari2026], [11 mechanical values, 68 motors, gears], [mass, cost, energy], [NSGA-II on two levels], [catalogue, losses], [none], [heavy-duty; 12 poses; link section fixed],
    [Sartore et al. 2023 @sartore2023], [links and motor choices of a humanoid], [effort in joint lifting], [genetic algorithm and nonlinear program], [motor characteristics], [none], [no stop, no motor place],
    [Kumar et al. 2025 @kumar2025], [4 belt ratios], [cost of a motion], [CMA-ES outside, path optimization inside], [limits at motors], [none], [motors and lengths fixed],
    [Mohammad et al. 2024 @mohammad2024], [11 to 17 geometry values, structure type], [clamping, felt mass, back-drivability, motor load], [particle swarm], [limits; no catalogue choice], [none], [parallel robots; no stop],
    [Gingras et al. 2025 @gingras2025], [gear ratios, actuator type, reach, wrist motor place], [felt mass], [sweeps; gradient method for ratios], [special fluid clutches and harmonic drives], [collision model against two robots], [back-drivability and stop not treated],
    [Marchal et al. 2024 (a) @marchal2024], [springs, motion], [motor torque], [evolution in a physics engine], [fixed arm], [three-joint arm tested], [motors and lengths not named as variables],
    [Kawaharazuka et al. @kawaharazuka2025], [joint types, link lengths], [reach, joint torque], [tree-structured Parzen estimator], [motor mass only], [none], [no real motors; no stop],
    [Fadini et al. 2022 (a) @fadini2022], [link size, motor size, gear], [mean cost with disturbances], [CMA-ES outside, optimal control inside], [friction and bandwidth], [not stated], [legged robots],
    [Lu et al. 2024 @lu2024], [motor design and motion], [motor efficiency], [distributed optimization], [detailed motor physics], [none], [continuous motor design, no catalogue],
    table.hline(stroke: .5pt),
    [*Our four searches*], [catalogue motors, lengths; three of them also elbow place (reaction on the upper arm) and walls], [load, stop; price in three], [NSGA-II], [catalogue; friction partly estimated], [none], [see @tab:searches; reaction on the base side never searched],
    table.hline(),
  )],
  caption: [Related design studies, the same columns for every paper. "None" means that we found no hardware test of the _optimized design_ in the text. CMA-ES, particle swarm and tree-structured Parzen estimator are search methods without gradients.],
) <tab:related>

= Data and reproduction <sec:data>

#figure(
  table(
    columns: (2.5fr, 2.2fr, 1.7fr),
    table.header(table.hline(), [*Recorded run in `research/experiments`*], [*Used for*], [*Program in `tools`*], table.hline(stroke: .5pt)),
    [`20261223-134224_report-job-tasks`], [@tab:main, @tab:fair, @fig:distributions, @fig:floor], [`report_job.py`],
    [`20261223-134356_report-job-draws`], [random errors on job tasks], [`report_job_draws.py`],
    [`20261223-135411_report-posture`], [@sec:estimates, posture of the arm], [`report_posture.py`],
    [`20261223-134550_report-job-limits`], [@tab:oneatatime, limiting motor, heat], [`report_job_limits.py`],
    [`20261223-134333_report-task-sets`], [@sec:sets], [`report_sets.py`],
    [`20261223-131612_report-equal-reach`], [@tab:reach, @tab:sets], [`report_reach.py`],
    [`20261223-125317_base-side-controller`], [@tab:fair], [`controller_fairness.py`],
    [`20261223-131505_report-brake-ranking`], [@tab:ranking, @fig:ranking], [`report_brakes.py`],
    [`20261223-131443_report-touch`], [@tab:touch], [`report_touch.py`],
    [`20261223-131452_report-wrong-load`], [@tab:wrong], [`report_load_error.py`],
    [`20261224-014050_isaac-mujoco-equation`], [@fig:simulators], [`isaac_check.py`],
    [`20261223-113248_arm-extensions`], [walls, spring], [`extension_estimates.py`],
    [`20261223-113228_elbow-linkage`], [check of the linkage model], [`linkage_model.py`],
    [`20261223-113016_seven-joints`], [outlook], [`seven_joints.py`],
    table.hline(),
  ),
  caption: [Recorded runs. Each folder has raw data, settings, code and environment.],
) <tab:runs>

*Runs that are not used for results.* Our rule is to keep all runs. Five earlier runs exist (`20261223-131113`, `131145`, `131155`, `131211` and `131409`): their sets of tasks were cut by arms with other lengths, or by a rule that the load does not need. Only `131113` is used, for the third row of @tab:sets. Run `131752` drew random errors on random poses and is replaced by `134356`. Run `133751` is the first run of the job tasks. It stopped with a program error in the last printed table, after the results had been seen. Before the repetition we corrected that table and made the search for joint angles more exact near the edge of the reach; no task, limit or arm was changed, and no change in @tab:main moved by more than 0.1 points. Run `135223` is a first, less detailed version of `135411` with the same numbers. The run `20261224-014050` carries the clock of a computer in another time zone; it was made before this report.

*Search for joint angles.* A test showed that it finds all tasks except about one in ten directly at the edge of the reach, which are about 0.3 % of the job tasks. Of the tasks that are reached, 98.8 % have only one posture; for the others we take the one farthest from the end stops.

*Not recorded:* the four searches (`docs/design-validation/`), the comparison with published robots (`report.md` there), and the stop map. All figures except @fig:mounts are drawn by `tools/report_figures.py`.

= Symbols <sec:symbols>

#figure(
  table(
    columns: (auto, 1fr, auto, 1fr),
    table.header(table.hline(), [*Symbol*], [*Meaning*], [*Symbol*], [*Meaning*], table.hline(stroke: .5pt)),
    [$x$], [design], [$theta$], [uncertain physical parameters],
    [$P$, $lambda$], [load, kg; torque limit of the driver], [$d$, $d_90$], [stopping distance; value for 90 % of the poses, mm],
    [$C$], [price, US dollars], [$F_s$, $F_i$, $E_F$], [least push; push for motor $i$; force error, N],
    [$q$, $q_s$], [joint angles; at the stop signal], [$theta_m$], [motor output angles],
    [$G$], [coupling matrix, joints to motors], [$R$, $s$], [ratio of a four-bar linkage; sign of the axes],
    [$M$, $J_m$], [inertia of arm; of rotors], [$J$], [Jacobian],
    [$u$, $tau$], [motor torque; joint torque], [$tau_g$, $tau_s$, $tau_f$], [weight, spring, back-drive torque],
    [$tau_"loss"$], [loss of added parts], [$K$, $k$, $s_0$], [spring strength, rate, free length],
    [$K_p$, $K_d$], [controller gains at the joints], [$m_L$, $hat(m)_L$], [load in the hand; assumed by the controller],
    [$S$], [separation distance, m], [$mu$], [angle between bar and output crank],
    table.hline(),
  ),
  caption: [Main symbols.],
) <tab:symbols>
