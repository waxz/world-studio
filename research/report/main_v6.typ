// Build: typst compile --root . main.typ report.pdf
#set document(title: "From real work to a robot arm: requirements, market gaps, and a verifiable choice of motors, gear ratios, transmissions, springs and links for a light low-cost arm")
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

#align(center)[
  #text(size: 17pt, weight: "bold")[From real work to a robot arm: requirements, market gaps, and a verifiable choice of motors, gear ratios, transmissions, springs and links for a light low-cost arm]
  #v(0.5em)
  #text(size: 12pt)[Every joint counts: peak and rated torque, link length, wall thickness and mount, judged by the work that the arm must do]
  #v(0.2em)
  Version 6, 23 December 2026
]
#include "v6/00-abstract.typ"
#[#set text(size: 9pt); #set par(leading: 0.42em, spacing: 0.5em)
#outline(depth: 2, indent: auto)]
#pagebreak()
#include "v6/01-why.typ"
#include "v6/02-requirements.typ"
#include "v6/03-robots.typ"
#include "v6/04-case.typ"
#include "v6/05-problem.typ"
#include "v6/06-related.typ"
#include "v6/07-method.typ"
#include "v6/08-results.typ"
#include "v6/09-contribution.typ"
#include "v6/10-plan.typ"
#include "v6/11-conclusion.typ"
#[#set text(size: 9.3pt); #set par(spacing: 0.8em)
#bibliography("refs.bib", style: "ieee", title: "References")]
#include "v6/99-appendix.typ"
