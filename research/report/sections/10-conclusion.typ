= Conclusion <sec:conclusion>

This report studied how much of a low-cost arm's load and stop is decided by where the reaction torque of the elbow motor goes. The first answers, all calculated:

- *Q1, correctness:* The calculation is consistent: two simulators agree within 4.2 %. It is not validated: 2 of 8 published payloads were right, and the shoulder of a known robot stops earlier than we predict.
- *Q2, motors and lengths:* At equal price and equal reach, 23,040 calculated arms gave no clear gain in load and about 6 % in the stop. The open baseline arm is already good.
- *Q3, reaction torque:* On tasks drawn from the job, with the same motors and joint stiffness and with assumed losses, the base-side elbow motor gives +23 % load and −14 % stop at the real driver limit of 85 %, and +13 % and −14 % at full torque. The typical stop at 85 % is only 4 % shorter, and in 55 % of the tasks it is longer. On random poses the numbers are +78 % and −41 %; they are not used for the claim.
- *Q4, reality:* open, and decisive. With a total torque loss of about a quarter the load gain disappears. No loss has been measured, and collisions are not calculated.
- *Q5, touch:* The base-side motor leaves the sensitivity of the whole arm about unchanged, but its shoulder motor alone needs twice the push. A spring may have only a few tenths of a newton metre of friction.

Three ideas that we had at the start did not survive: that a closed-loop stop is a new design goal, that the controller changes the order of designs with 2 kg in the hand, and that the base-side motor gives half more load on the tasks that matter.

*The claim that remains:* at least 15 % more load on the job tasks at 85 % torque, with a stop that is not longer and a transmission loss of at most 14.5 %. By our own rule it is undecided today.

The next step is not a larger search. It is the measurement of two motors and of one belt and one parallelogram, a simulation that can still refute the claim, and then one changed arm, with the change predicted pose by pose. If the predicted changes do not appear, we will report that. In both cases the field gets a number that we could not find in the literature.
