#heading(numbering: none, outlined: false)[Abstract]

A robot arm must do real work, for hours, at a price that a small firm can pay. This report follows one chain from work to motors and back.

(1) *The need.* We collected what factories, warehouses and workshops ask for, with a source for each number. Most loose objects are light: 78 % of the items sold in a web shop weigh 2 kg or less. A new object comes every 6 to 20 s, for two to three shifts.

(2) *The market.* We compared 69 existing arms with these needs. Many can lift such objects, and one of the cheap ones also publishes how far it travels after a stop. What we did not find is a _light_ low-cost arm with published proof that it works for hours and stops in a known distance.

(3) *The calculation.* For one open low-cost arm, the reBot B601-RS, we calculated what each design choice does: the motor of every joint, its peak and rated torque, gear ratio, belt and linkage, spring, link length and wall thickness. *All results are calculated only; nothing has been built or measured.*

- _Reach comes first, before motors._ Small parts are mostly picked with the tool pointing down. In this direction the arm reaches only 38 % of the places that we ask for, even on a base 0.2 m high (14 % with its base on the table). No motor, spring or gear changes this. For round parts, or with a suction cup, a gripper mounted at a right angle and a higher base are enough. A box must be gripped at a given angle of the jaws. For this, two links must also be 30 % longer, _or_ a seventh motor must turn the gripper: both reach 92 %.
- _Then load._ The arm must lift a 2 kg item, with a gripper, far from its base. With the new mount and longer links but its old motors it can do this in 3 of 100 places. With a spring at the shoulder, a stronger motor at wrist joint 4 and a smaller motor at the base it can do it in nearly all.
- _Then heat._ Folding the arm while it waits costs nothing and removes much of the heat of slow work. Fast work needs the wrist motors at the elbow.

These changes make the arm less sensitive to touch, the price of one motor is still open, and deep crates remain a problem. Continuous sanding stays out of reach.

(4) *The test.* We state one claim that can fail, as a difference between old and new motors on the same mount. It falls if the elbow motor gives less than 33 N m for a short time, instead of the 36 N m of its data sheet. The plan starts with cheap tests of reach, waiting pose and this motor, and with visits to real workplaces that replace our assumptions.
// src: runs 163034 (14, 38), 165947 grid-30 (92.3 long, 92.0 seventh motor), 170858 mounts-heat (3.2 % old motors, 100 % set A), 171216 mounts-sure (J3 peak 0.92 x 36 = 33)
