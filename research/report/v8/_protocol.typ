= Search protocol <sec:protocol>

*Date:* 23 December 2026, in two rounds; the second followed the review. A third round of four queries took place on 24 December 2026. *Tool:* one general web search engine, followed by the pages of the publications. *Local collection:* papers from earlier project searches, read from extracted text. *Selection:* studies that search or optimize the mechanics of a robot arm, or that present low-cost arms with relocated motors or springs. *Limitations:* one day, one reviewer, English queries only, no systematic search in Scopus, Web of Science or patent databases. Several publisher pages refused automated access and were not consulted. The first round did not find the work of Park and Asada, because it uses the term "settling time". Further relevant works may be missing.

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
    [Pareto front, drive train and structure, NSGA-II], [@gulec2023: precludes a claim of novelty for walls and motors],
    [springs and actuator selection together], [Aalborg group @zhou2012, counterweights @abbadi2026; none with both],
    [parallel elastic arm, co-design], [@marchal2024; none with motors and lengths],
    [counterbalance arm, slider-crank, bevel gears], [@kimsong2016],
    [parallelogram elbow, motor location, optimization], [hand designs @armada2025 and patents],
    [low-cost QDD arm with parallel link], [@gealy2019 @armada2025 and others],
    [back-drivability as a design goal], [no joint formulation with load and stop for serial arms],
    [six or seven joints, benefit], [mostly web guides; one known conference paper not found],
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
    [arm design with stopping distance, motor location, torque saturation], [none with a stop as a goal],
    table.hline(stroke: .5pt),
    [_third round, 24 December, four queries:_ continuous payload of QDD arms; design for a set of tasks; measured comparison of low-cost arms; gear ratio by joint], [@stein2023 (abstract), @lowratiopatent (extracts read); no measured comparison and no joint-by-joint study with thermal load found],
    table.hline(stroke: .5pt),
    [background: robot statistics, ageing, standards, robot learning data, prices], [sources in @sec:why],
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
    [Park, Asada 1993, 1994 (a) @park1993 @park1994], [link geometry, actuator locations, feedback gains], [settling time], [nonlinear programming], [not stated in the abstract], [prototype built and tested], [two links; catalogue motors, load in the hand and spring not named in the abstract],
    [Ravichandran et al. 2006 (a) @ravichandran2006], [two-link arm and PD controller], [weighted sum], [evolution strategy], [not known], [not known], [two links; known only from descriptions by others],
    [Zhou, Bai, Hansen 2012 @zhou2012], [motors, gearboxes, length ratio], [mass], [Complex method (population, no gradient)], [catalogue; rated, peak, speed limits], [prototype shown], [strength and stiffness left open; no stop, no touch],
    [Zhou, Bai 2015 @zhou2015], [the same, and link section], [mass], [Complex method with FEA], [catalogue], [two prototypes], [one goal; fixed task paths; layout fixed],
    [Gulec, Ertugrul 2023 (a) @gulec2023], [motors, gearboxes, link thickness], [mass, bending], [NSGA-II], [catalogue], [not stated in the abstract], [three joints; no stop or touch in the abstract],
    [Bahari et al. 2026 @bahari2026], [11 mechanical values, 68 motors, gears], [mass, cost, energy], [NSGA-II on two levels], [catalogue, losses], [none], [heavy-duty; 12 poses; link section fixed],
    [Sartore et al. 2023 @sartore2023], [links and motor choices of a humanoid], [effort in joint lifting], [genetic algorithm and nonlinear program], [motor characteristics], [none], [no stop, no motor location],
    [Kumar et al. 2025 @kumar2025], [4 belt ratios], [cost of a motion], [CMA-ES outside, path optimization inside], [limits at motors], [none], [motors and lengths fixed],
    [Mohammad et al. 2024 @mohammad2024], [11 to 17 geometry values, structure type], [clamping, effective mass, back-drivability, motor load], [particle swarm], [limits; no catalogue choice], [none], [parallel robots; no stop],
    [Gingras et al. 2025 @gingras2025], [gear ratios, actuator type, reach, wrist motor location], [effective mass], [sweeps; gradient method for ratios], [special fluid clutches and harmonic drives], [collision model against two robots], [back-drivability and stop not treated],
    [Marchal et al. 2024 (a) @marchal2024], [springs, motion], [motor torque], [evolution in a physics engine], [fixed arm], [three-joint arm tested], [motors and lengths not named as variables],
    [Kawaharazuka et al. @kawaharazuka2025], [joint types, link lengths], [reach, joint torque], [tree-structured Parzen estimator], [motor mass only], [none], [no real motors; no stop],
    [Fadini et al. 2022 (a) @fadini2022], [link size, motor size, gear], [mean cost with disturbances], [CMA-ES outside, optimal control inside], [friction and bandwidth], [not stated], [legged robots],
    [Lu et al. 2024 @lu2024], [motor design and motion], [motor efficiency], [distributed optimization], [detailed motor physics], [none], [continuous motor design, no catalogue],
    table.hline(stroke: .5pt),
    [*Our four searches*], [catalogue motors, lengths; three of them also elbow place (reaction on the upper arm) and walls], [load, stop; price in three], [NSGA-II], [catalogue; friction partly estimated], [none], [earlier searches of this project; reaction on the base side never searched],
    table.hline(),
  )],
  caption: [Related design studies, the same columns for every paper. "None" means that we found no hardware test of the _optimized design_ in the text. CMA-ES, particle swarm and tree-structured Parzen estimator are search methods without gradients.],
) <tab:related>

