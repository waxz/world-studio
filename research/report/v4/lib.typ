#let startbox(question, need) = block(fill: rgb("#EEF4FA"), inset: 9pt, radius: 3pt, width: 100%, breakable: false)[
  #set par(justify: false)
  *Question.* #question \
  *Needed from the step before.* #need
]
#let endbox(answer, evidence, next) = block(fill: rgb("#F0F6F1"), inset: 9pt, radius: 3pt, width: 100%, breakable: false)[
  #set par(justify: false)
  *Answer.* #answer \
  *Evidence, and how to check it.* #evidence \
  *What the next step takes.* #next
]
#let hand(title, body) = block(stroke: (left: 2.5pt + rgb("#D55E00")), inset: (left: 10pt, y: 3pt, right: 2pt), width: 100%)[
  #text(fill: rgb("#B24F00"), weight: "bold")[By hand: #title] \
  #body
]
#let run(name) = raw(name)
