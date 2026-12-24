#heading(numbering: none, outlined: false)[Abstract]

A robot arm must do real work, for hours, at a price that a small firm can pay. This report follows one chain from work to motors and back.

(1) *The need.* We collected what factories, warehouses and workshops ask for, with a source for each number. Most loose objects are light: 78 % of the items sold in a web shop weigh 2 kg or less. A new object comes every 6 to 20 s, for two to three shifts.

(2) *The market.* We compared 69 existing arms with these needs. Many can lift such objects, and one of the cheap ones also publishes how far it travels after a stop. What we did not find is a _light_ low-cost arm with published proof that it works for hours and stops in a known distance.

(3) *The calculation.* For one open low-cost arm, the reBot B601-RS, we calculated what each design choice does: the motor of every joint, its peak and rated torque, gear ratio, belt and linkage, spring, link length and wall thickness. *All results are calculated only; nothing has been built or measured.*

- _Reach comes first, before motors._ Small parts are mostly picked with the tool pointing down. In this direction the arm reaches only 38 % of the places that we ask for. No motor, spring or gear changes this. A gripper mounted at a right angle and a higher base raise it to 95 %.
- _Then load._ The arm must lift a 2 kg item, with a gripper, far from its base. As sold it can do this in 7 of 100 places. With a spring at the shoulder, a stronger motor at wrist joint 4 and a smaller motor at the base it can do it in all of the far places that it reaches. These far places are places with the tool forward or tilted.
- _Then heat._ Folding the arm while it waits costs nothing and solves most of the heat problem of slow work. Fast work needs the wrist motors at the elbow.

The price of these changes is a less sensitive touch, and the price of one motor is still open. Continuous sanding stays out of reach.

(4) *The test.* We state one claim that can fail, as a difference to the unchanged arm. It falls if the elbow motor gives less than 28 N m for a short time, instead of the 36 N m of its data sheet. The plan starts with cheap tests of reach, waiting pose and this motor, and with visits to real workplaces that replace our assumptions.
// src: W01-W03, F02, F03; runs 162730 robot match; 163034 reach single (R6 37.9), 163124 (94.8); 161432 case bench (6.9 %); 163402 sure (A with turned mount: J3 peak 0.79)
