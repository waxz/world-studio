#import "lib.typ": *
= Limitations and conclusion <sec:conclusion>

#startbox[Which conclusions are supported by the evidence, and which are not?][The findings of all preceding chapters.]

== Limitations

+ *Calculated results only.* No motor, spring, belt or arm was measured in this work. The checks verify the programs and not the input data.
+ *Motor data.* All motor values are manufacturer data. Friction and rotor inertia are partly estimated. The rated torque in a warm, closed housing is unknown.
+ *Added components.* Mass, price, friction and losses of springs and belts are assumed and are not supported by detailed designs or quotations. The same applies to the bracket, the longer links and the seventh motor.
+ *Task definition.* Reach, gripper mass, tool orientations, idle times and the limit of R6 are assumed. The item masses originate from one marketplace in Brazil.
+ *Physical effects not modelled.* Collisions of the arm with itself and with the table are checked only roughly for the idle pose, and not at all for the rotated gripper. The walls of deep crates are not included. The deflection of the links was recalculated with the actual parts, but the stiffness of the joints is unknown (@sec:cad). The influence of link flexibility on the stopping distance is not included. The reduction of torque with speed is considered only in the calculation of the stopping distance. Backlash of the gears, fatigue of screws and parts, and failure of the spring are not included; screw joints and bearings were examined for the original arm only (@sec:screws).
+ *Post-hoc selection.* Sets A and B and the limits of the claim were defined after results were known. The selection rule for the mount was fixed before its run, but its point values are a subjective assessment. The design space was not searched exhaustively.
+ *Coverage of user needs.* Reliability, environmental protection, changeover and safety approval are not addressed. For users who only need to handle 2 kg at present, a 5 kg cobot for 4,900 euros may be the more suitable solution (@sec:why-arm).

== Conclusion

The requirements of industrial handling work are diverse, but one large class of tasks is comparatively simple: objects of up to 2 kg, one every 6 to 20 s, over two to three shifts. Many commercially available arms can lift these objects. Conventional and collaborative arms already provide precision, speed or certified safety, and they remain the better choice where their mass, price or safeguard is acceptable (@sec:cases). No _lightweight_ arm was found for which both continuous operation with such a load and the stopping distance are documented.

According to published values, 29 of 34 arms above 10 kg satisfy the main case, but only one of 23 lighter arms (@sec:classes). Of the five open arms evaluated with the same tools, none holds the load of the main case continuously, and each requires a different improvement (@sec:open). The contribution of this work is a method for closing this difference in a traceable manner (@sec:innovation).

For one open lightweight arm, the requirements were traced from the task to every joint. The main result is the order in which the limitations must be resolved:

+ *Reachability.* With the tool pointing down, the usual orientation for small parts, the baseline arm reaches 38 % of the target poses. Motors in the existing joints cannot improve this value. A rotated gripper and a higher base are sufficient only for round parts and suction grippers. Boxes additionally require links that are 30 % longer, or a seventh motor that rotates the gripper. Deep crates remain unresolved.
+ *Stiffness.* The offset plates of the links are considerably more flexible than assumed in earlier versions (about 6 instead of 1.2 mm with 2 kg). Straight plates remove most of the deflection at lower mass; an aluminium tube between them is required for lateral loads and longer links.
+ *Screw joints.* The forearm requires locating pins at the elbow bracket. The permitted tilting moment of the base motor must be obtained from the manufacturer or measured (@sec:screws).
+ *Thermal load, without hardware changes.* The arm should assume a folded low-torque pose during idle time.
+ *Payload.* The payload is limited by the shoulder and subsequently by joint 4. A spring and one stronger wrist motor remove both limits, also with the longer links.
+ *Thermal load, with hardware changes.* For one item every 6 s, the wrist motors should be relocated to the elbow.

These changes reduce the contact sensitivity and increase the cost: at the prices of December 2026, the stronger wrist motor with the spring adds \$15 to \$151, or 1 to 8 % of the price of the arm (@sec:bom). Heavy parts at short cycle times and continuous sanding remain outside the capability of the configurations examined.

All results are calculated and have not yet been validated by measurement. A printed bracket, a low-torque idle pose and a bench test of one motor are sufficient to refute the central assumptions. These tests are the next step of the investigation.

#endbox[The chain from application requirements to motors and back is complete at the level of calculation. Experimental validation is outstanding.][The evidence register in @sec:register.][Tests T0 to T2 and the first workplace visit.]
