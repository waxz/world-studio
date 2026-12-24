// Chapter frame: every chapter states its question and input, and closes with its finding, evidence and output.
#let frame-block(body) = block(stroke: (top: .6pt + rgb("#444"), bottom: .6pt + rgb("#444")), inset: (x: 4pt, y: 7pt), width: 100%, breakable: false)[
  #set text(size: 9.8pt)
  #set par(justify: true, spacing: 0.65em)
  #body
]
#let startbox(question, input) = frame-block[
  *Research question.* #question

  *Input.* #input
]
#let endbox(finding, evidence, output) = frame-block[
  *Finding.* #finding

  *Evidence and verification.* #evidence

  *Output to the next stage.* #output
]
#let ex = counter("worked-example")
#let hand(title, body) = block(stroke: (left: 1.2pt + rgb("#777")), inset: (left: 10pt, y: 3pt, right: 2pt), width: 100%)[
  #ex.step()
  *Worked example #context ex.display()* (#title). \
  #body
]
