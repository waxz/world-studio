// Build: typst compile --root . main.typ report.pdf
#set document(title: "Requirement-Driven Design of a Lightweight, Low-Cost Robot Arm: Application Requirements, Market Assessment, and a Verifiable Selection of Motors, Gear Ratios, Transmissions, Springs and Links")
#set page(paper: "a4", margin: (x: 2.4cm, y: 2.5cm), numbering: "1", number-align: center)
#set text(font: "New Computer Modern", size: 10.5pt, lang: "en")
#set par(justify: true, leading: 0.65em, spacing: 1em)
#set heading(numbering: "1.1")
#set math.equation(numbering: "(1)")
#show heading.where(level: 1): it => { v(1em); text(size: 15pt, it); v(0.4em) }
#show heading.where(level: 2): it => { v(0.6em); text(size: 12pt, it); v(0.2em) }
#show link: set text(fill: rgb("#1a4f8b"))
#show figure.caption: set text(size: 9pt)
#show figure.where(kind: table): set figure.caption(position: top)
#show figure.where(kind: table): set block(breakable: false)
#set table.cell(breakable: false)
#set table(stroke: none, inset: (x: 5pt, y: 4pt), align: left)
#show table: set text(size: 9pt)
#show table: set par(justify: false)

#show regex(" %"): "\u{00A0}%"
#align(center)[
  #set par(justify: false)
  #text(size: 15.5pt, weight: "bold")[Requirement-Driven Design of a Lightweight, Low-Cost Robot Arm: Application Requirements, Market Assessment, and a Verifiable Selection of Motors, Gear Ratios, Transmissions, Springs and Links]
  #v(0.5em)
  #text(size: 12pt)[A calculation study based on the reBot B601-RS, covering peak and rated torque, link length, wall thickness and mounting geometry]
  #v(0.2em)
  Version 9, 24 December 2026
]
#[#set text(size: 10pt); #set par(leading: 0.58em, spacing: 0.8em)
#include "v9/00-abstract.typ"]
#pagebreak()
#[#set text(size: 8.7pt); #set par(leading: 0.3em, spacing: 0.34em)
#outline(depth: 2, indent: auto)]
#pagebreak()
#include "v9/01-why.typ"
#include "v9/02-requirements.typ"
#include "v9/03-robots.typ"
#include "v9/04-case.typ"
#include "v9/05-problem.typ"
#include "v9/06-related.typ"
#include "v9/07-method.typ"
#include "v9/08-results.typ"
#include "v9/09-contribution.typ"
#include "v9/10-plan.typ"
#include "v9/11-conclusion.typ"
#[#set text(size: 9.3pt); #set par(spacing: 0.8em)
#bibliography("refs.bib", style: "ieee", title: "References")]
#include "v9/99-appendix.typ"
