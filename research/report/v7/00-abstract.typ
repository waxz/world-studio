#heading(numbering: none, outlined: false)[Abstract]

*Background.* Lightweight robot arms are increasingly offered at low prices, but their design is rarely derived from documented application requirements. This report establishes a traceable chain from the requirements of industrial handling work to the selection of motors, gear ratios, transmissions, springs, link dimensions and mounting geometry, and back to a verification of the requirements.

*Requirements and market.* Published data on work in factories, warehouses and workshops were collected with one source for each value. Most loose objects are light: 78 % of the items sold by a large online marketplace have a mass of 2 kg or less. Reported cycle times range from 6 to 20 s, over two to three shifts per day. A comparison of 69 existing arms with these requirements shows that many arms have a sufficient rated payload, and that one low-cost collaborative robot also publishes its stopping distance. No _lightweight_ arm (own mass of 10 kg or less) was found for which both the continuous payload and the stopping distance are published.

*Method.* For an open low-cost arm, the reBot B601-RS, the effect of each design variable was calculated on identical tasks: the motor of every joint, its peak and rated torque, gear ratio, belt and linkage transmissions, spring balancing, link length and wall thickness. *All results are calculated. No hardware has been built or measured.*

*Results.* Three limitations were identified, in the following order.

- _Reachability._ Small parts are mostly picked with the tool pointing down. In this orientation the baseline arm reaches only 38 % of the required target poses, even with its base raised by 0.2 m (14 % with the base at table height). This value does not depend on motors, springs or gear ratios. A gripper mounted at a right angle, together with a higher base, is sufficient for round parts and for suction grippers. Parts that require a specified jaw angle additionally require two links that are 30 % longer, _or_ a seventh actuated joint; both solutions reach 92 %.
- _Payload._ The arm must lift a 2 kg item and a 1 kg gripper at a large distance from its base. With the modified mount, the longer links and the original motors, this is possible in 3 % of the outer target poses. A shoulder spring, a stronger motor at joint 4 and a smaller motor at joint 1 raise this share to nearly 100 %.
- _Thermal load._ A folded pose during idle time removes a large part of the thermal load of slow work without additional hardware. Fast work additionally requires the wrist motors to be relocated to the elbow.

These modifications reduce the sensitivity of the arm to external contact. The price of one motor remains open, access to deep crates is unresolved, and continuous sanding exceeds the capability of all variants.

*Conclusion.* The results are condensed into one falsifiable claim, formulated as a difference between original and modified motors on the same mount. The claim fails if the peak torque of the elbow motor is below 33 N m instead of the 36 N m stated in its data sheet. The proposed validation plan begins with inexpensive tests of reachability, idle pose and this motor, and with visits to workplaces that replace the present assumptions by measurements.
// src: runs 163034 (14, 38), 165947 grid-30 (92.3 long, 92.0 seventh motor), 170858 mounts-heat (3.2 % old motors, 100 % set A), 171216 mounts-sure (J3 peak 0.92 x 36 = 33)
