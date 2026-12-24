#import "lib.typ": *
= Limits and conclusion <sec:conclusion>

#startbox[What may a reader believe, and what not?][Everything above.]

== Limits

+ *Calculated only.* No motor, spring, belt or arm was measured by us. The checks prove the programs and not the data.
+ *Motor values are vendor values.* Friction and rotor inertia are partly estimates. The rated torque in a warm, closed housing is unknown.
+ *Added parts are assumed.* Mass, price, friction and loss of spring and belts have no drawing and no quote.
+ *The job has assumed parts:* reach, gripper mass, tool directions, waiting times. The items come from one shop in Brazil.
+ *Missing physics:* collisions of the arm with itself and with the table are checked only roughly for the waiting pose. Torque does not fall with speed. Play, fatigue, bearing life and a broken spring are not included.
+ *Choice after the fact.* Sets A and B were built after the single results and the first results of case 1 were known. No search over all designs was made.
+ *The research covers a small part of the clients' needs.* Reliability, protection, change of jobs and safety approval are not answered.

== Conclusion

Real work asks for very different arms. One large group of tasks is simple: objects up to 2 kg, every 6 to 20 s, for two shifts. Many arms on sale can lift this. What we did not find is a light, low-cost arm with published proof that it can do it for hours, and with a known stopping distance.

For one open arm we followed the way from these tasks to every joint. The calculation says:

- The shoulder limits the lift, and heat limits the day. Joints 1, 5 and 6 have too much motor for this job.
- Folding the arm while it waits costs nothing, and solves most of the heat problem at 15 to 20 s for one item.
- Spring, larger motor, larger gear ratio and a base-side elbow all help the same joint. One of them is enough. The next gain comes from joint 4.
- A spring, a stronger motor at joint 4 and a smaller one at the base carry a 2 kg item with a 1 kg gripper in the whole outer zone that the arm reaches, at about the same motor price. The arm then feels a touch less well.
- For one item every 5 s, the wrist motors should move to the elbow. For lathes and sanding, this class of arm is too weak for all-day work.

All of this is calculated and not yet measured. One motor test, the elbow motor in its housing, can refute the main claim. This test comes next.

#endbox[The chain is closed on paper: from work to motors and back to work. It is open where hardware begins.][The evidence register in @sec:register.][Tests T0 and T1, and the first visit.]
