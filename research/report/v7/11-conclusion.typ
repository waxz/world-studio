#import "lib.typ": *
= Limitations and conclusion <sec:conclusion>

#startbox[Which conclusions are supported by the evidence, and which are not?][The findings of all preceding chapters.]

== Limitations

+ *Calculated results only.* No motor, spring, belt or arm was measured in this work. The checks verify the programs and not the input data.
+ *Motor data.* All motor values are manufacturer data. Friction and rotor inertia are partly estimated. The rated torque in a warm, closed housing is unknown.
+ *Added components.* Mass, price, friction and losses of springs and belts are assumed and are not supported by detailed designs or quotations. The same applies to the bracket, the longer links and the seventh motor.
+ *Task definition.* Reach, gripper mass, tool orientations, idle times and the limit of R6 are assumed. The item masses originate from one marketplace in Brazil.
+ *Physical effects not modelled.* Collisions of the arm with itself and with the table are checked only roughly for the idle pose, and not at all for the rotated gripper. The walls of deep crates are not included. The increased deflection of longer links is only estimated. The reduction of torque with speed is considered only in the calculation of the stopping distance. Backlash, fatigue, bearing life and failure of the spring are not included.
+ *Post-hoc selection.* Sets A and B and the limits of the claim were defined after results were known. The selection rule for the mount was fixed before its run, but its point values are a subjective assessment. The design space was not searched exhaustively.
+ *Coverage of user needs.* Reliability, environmental protection, changeover and safety approval are not addressed. For users who only need to handle 2 kg at present, a 5 kg cobot for 4,900 euros may be the more suitable solution (@sec:why-arm).

== Conclusion

The requirements of industrial handling work are diverse, but one large class of tasks is comparatively simple: objects of up to 2 kg, one every 6 to 20 s, over two to three shifts. Many commercially available arms can lift these objects. No _lightweight_ arm was found for which both continuous operation with such a load and the stopping distance are documented.

For one open lightweight arm, the requirements were traced from the task to every joint. The main result is the order in which the limitations must be resolved:

+ *Reachability.* With the tool pointing down, the usual orientation for small parts, the baseline arm reaches 38 % of the target poses. Motors in the existing joints cannot improve this value. A rotated gripper and a higher base are sufficient only for round parts and suction grippers. Boxes additionally require links that are 30 % longer, or a seventh motor that rotates the gripper. Deep crates remain unresolved.
+ *Thermal load, without hardware changes.* The arm should assume a folded low-torque pose during idle time.
+ *Payload.* The payload is limited by the shoulder and subsequently by joint 4. A spring and one stronger wrist motor remove both limits, also with the longer links.
+ *Thermal load, with hardware changes.* For one item every 6 s, the wrist motors should be relocated to the elbow.

These changes reduce the contact sensitivity. Heavy parts at short cycle times and continuous sanding remain outside the capability of the configurations examined.

All results are calculated and have not yet been validated by measurement. A printed bracket, a low-torque idle pose and a bench test of one motor are sufficient to refute the central assumptions. These tests are the next step of the investigation.

#endbox[The chain from application requirements to motors and back is complete at the level of calculation. Experimental validation is outstanding.][The evidence register in @sec:register.][Tests T0 to T2 and the first workplace visit.]
