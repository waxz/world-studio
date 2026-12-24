= Innovation: what is new, and why we can do it <sec:innovation>

== What is not new

Co-design of structure, actuator places and controller; settling or stopping behaviour as a goal; motors and lengths from a catalogue; NSGA-II; parallelograms and belts for the elbow; balancing springs; touch through the motor current; and correcting a simulator with tests. @sec:related gives the sources.

== What may be new

+ *N1, an isolated effect.* The change of load, stop, heat and touch when only the reaction path of the elbow motor changes, with the same motors, tool tasks and joint stiffness, for a QDD arm with a load in the hand (G1). The result is a number with its conditions, not a new mechanism. A part of it is a warning: random poses show the effect about three times too large.
+ *N2, a friction limit from touch.* A limit for the friction of an added mechanism, relative to the friction of the motor (G3). It turns "less torque" into a trade-off.
+ *N3, a test of predicted changes.* A prediction of the change in each pose, written down before the arm is changed, and then measured. The method is good practice; the data for this kind of arm would be new.

These are small steps in theory. A first version of this report had a stronger point: the closed-loop stop as a new measure that changes the chosen design. It is withdrawn. The measure has relatives since 1993, and our own test shows that the brake model hardly changes the order of designs when the hand carries 2 kg (@sec:brakes).

== Why we can do it

*The parts exist as data.* We have a table of 17 QDD motors of four makers with torque, mass, inertia and price. The baseline arm is open, so its geometry and masses are available. // src: docs/design-metrics.md, motor list

*The calculation is fast.* One full evaluation with 6,000 poses takes about 9 s on one processor core. // src: research/arm-codesign/6-plan.md


*The checks exist.* The same arm can be calculated with our equations, with MuJoCo and with Isaac Sim. Runs are recorded with raw data, settings and code, and a program checks that no file has changed since. // src: research/experiments/GUIDE.md

*The hardware step is small.* Case B needs no new motor, only a changed elbow drive on an arm that can be bought.

What we do _not_ have: a measured loss of any transmission, a test stand, or a built prototype. Groups that build arms, for example those of @armada2025 @mevion2026 @athena2026, are ahead of us in this respect.
