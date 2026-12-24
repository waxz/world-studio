#import "class_rows.typ": arm-rows
= Strengths and limitations of each surveyed arm <sec:allarms>

The marks in @tab:allarms follow fixed rules. *Strengths:* L own mass of 10 kg or less; C case 1 satisfied (3 kg or more at 0.65 m or more); R repeatability of 0.05 mm or better; S stopping data found; T duration of the payload stated; P price below 5,000; O hardware files published. *Limitations:* l own mass above 10 kg; c case 1 not satisfied; r repeatability of 0.5 mm or worse; s no stopping data found; t no duration found; p price above 20,000. No mark is given for a missing value of mass, payload, reach, repeatability or price. Sources and conflicts between sources are recorded for each arm in `robots.csv`.

#show figure.where(kind: table): set block(breakable: true)
#figure(
  [#show table: set text(size: 7.2pt)
  #table(
    columns: (1.75fr, .6fr, .6fr, .6fr, .6fr, .65fr, .8fr, .5fr, 1.45fr, 1fr, .9fr),
    align: (left, right, right, right, right, right, right, left, left, left, left),
    inset: (x: 2.5pt, y: 2.3pt),
    table.header(table.hline(), [*Arm*], [*Pay\u{00AD}load, kg*], [*Reach, m*], [*Mass, kg*], [*Pay\u{00AD}load / mass*], [*Repeat\u{00AD}ability, mm*], [*Price, \$*], [*Stop data*], [*Duration of payload*], [*Strengths*], [*Limita\u{00AD}tions*], table.hline(stroke: .5pt)),
    ..arm-rows,
    table.hline(),
  )],
  caption: [All 69 surveyed arms with published values and marks by rule. Run `20261224-055728_study-classes`.],
) <tab:allarms>
#show figure.where(kind: table): set block(breakable: false)
