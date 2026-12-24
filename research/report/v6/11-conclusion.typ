#import "lib.typ": *
= Limits and conclusion <sec:conclusion>

#startbox[What may a reader believe, and what not?][Everything above.]

== Limits

+ *Calculated only.* No motor, spring, belt or arm was measured by us. The checks prove the programs and not the data.
+ *Motor values are vendor values.* Friction and rotor inertia are partly estimates. The rated torque in a warm, closed housing is unknown.
+ *Added parts are assumed.* Mass, price, friction and loss of spring and belts have no drawing and no quote. The same is true for the bracket, the longer links and the 7th motor.
+ *The job has assumed parts:* reach, gripper mass, tool directions, waiting times, and the limit of R6. The items come from one shop in Brazil.
+ *Missing physics:* collisions of the arm with itself and with the table are checked only roughly for the waiting pose, and not at all for the turned gripper. The walls of a deep crate are not in the model. Longer links bend more; this is only estimated. Torque falls with speed only in the stop calculation. Play, fatigue, bearing life and a broken spring are not included.
+ *Choice after the fact.* Sets A and B and the limits of the claim were chosen after results were known. The rule for the mount was fixed before its run, but its points are our own judgement. No search over all designs was made.
+ *The research covers a small part of the clients' needs.* Reliability, protection, change of jobs and safety approval are not answered. For a client who only wants to move 2 kg today, a 5 kg cobot for 4,900 euros may be the better answer (@sec:why-arm).

== Conclusion

Real work asks for very different arms. One large group of tasks is simple: objects up to 2 kg, every 6 to 20 s, for two to three shifts. Many arms on sale can lift this. What we did not find is a _light_ arm with published proof that it can do it for hours, and with a known stopping distance.

For one open light arm we followed the way from these tasks to every joint. The order of the answers is the main result:

+ *Reach.* With the tool down, the usual direction for small parts, the arm gets to 38 % of the places. Motors in the old joints cannot repair this. A turned gripper and a higher base can, but only for round parts and suction cups. For boxes the arm needs links that are 30 % longer as well, or a 7th motor that turns the gripper. Deep crates stay open.
+ *Heat, the free part.* The arm should fold itself while it waits.
+ *Load.* The shoulder limits the lift, then joint 4. A spring and one stronger wrist motor solve this, also with the longer links.
+ *Heat, the paid part.* For one item every 6 s the wrist motors should move to the elbow.

The changes cost some sense of touch. Heavy parts at high speed and sanding for hours stay out of reach.

All of this is calculated and not yet measured. A printed bracket, a waiting pose and one motor on a bench can show whether we are wrong. These tests come next.

#endbox[The chain is closed on paper: from work to motors and back to work. It is open where hardware begins.][The evidence register in @sec:register.][Tests T0 to T2, and the first visit.]
