# 10-minute talk: speaking script

Deck: `group_meeting_10min_v15.pptx` (17 slides, then a list and 25 backup slides). Times at about 125 words a minute, without pauses.

## 1. Automatic Design of a QDD Robot Arm: First Step to Co-Design  (24 s, until 0:24)

Good morning, everyone. The topic is the automatic design of a robot arm. Our goal is co-design: the computer chooses the body and the controller together. Today I show the first step: the computer chooses only the body. I use QDD motors. QDD means a strong motor with a small gear.

## 2. Can a simulator help us choose a robot?  (26 s, until 0:50)

Until now, I used the simulator only for control. The robot was fixed, and I tuned the controller. Now I ask a new question: can the computer also help us choose the robot itself? Which motors should we use? How long should each link be? The search uses fast equations. The simulator checks them.

## 3. Our baseline: the reBot arm  (34 s, until 1:24)

This is our baseline, the reBot arm from Seeed Studio. The reBot RS is our current arm. The maker says that it carries 2.5 kilograms and reaches 75 centimetres. We chose this arm because it is open source, so we can change its model in the computer. And its QDD motors can feel a force. Other open arms, like PAROL6, have stepper motors, which do not show us a force.

## 4. Three metrics that matter in real use  (39 s, until 2:03)

What is a good arm? I use three metrics. The first is payload and reach. The map shows the reBot from the side. Near the base, it moves more than four kilograms, but far out only two or three. The second is back-drivability. Can the motor feel an outside force? Then it works as a force sensor. The third is the stop. In an emergency, how far does the arm still move? And if it hits something, how large is the force?

## 5. The three metrics as equations  (37 s, until 2:40)

These are the metrics as equations. Payload: the largest load that every motor can still move. Back-drivability: the smallest push that is larger than the friction of one joint. Active stop: the controller holds the stop position, and we measure how far the tool still moves. Passive stop: the force of the first hit. One position of the arm is not enough. So we test many, and take the value that is true in 90 percent of them.

## 6. Active stop depends on place and load  (18 s, until 2:58)

The maps show the reBot from the side. Dark means a long stop. Near the base with an empty hand, the tool needs 16 millimetres. Far out with two kilograms, it needs 182. This is eleven times more.

## 7. Active stop also depends on speed  (30 s, until 3:28)

The stop also depends on the speed. So I turn the question around. The arm must stop within 50 millimetres, for example. How fast may it move? The map shows this as a speed limit. Dark means: the arm must move slowly. With two kilograms, it is 1.3 metres per second near the base, but only half a metre per second far out.

## 8. Related work: what is already studied?  (27 s, until 3:55)

Many parts are already studied. Berkeley Blue and AthenaZero are real QDD arms, but people designed them by hand. Other groups use an automatic search, but with a fixed load. I did not find a search that uses the stop distance together with payload and back-drivability. Our weak point is that we have no real arm yet.

## 9. How do other papers design a robot?  (32 s, until 4:27)

How do they search automatically? Every paper first defines a problem: what can change, what is the goal, and what is not allowed. Then an optimizer searches. Gradient methods follow the slope, but a list of motors has no slope. Evolution uses a group of designs, and needs only the score of each one. The newest papers use an AI agent. We use evolution, the last row.

## 10. Design as an optimization problem  (33 s, until 5:00)

This is our problem. The computer can change six motors and four link lengths. Each length has a limit.  The goals are more load, a shorter stop, and a lower price. On the right are the constraints. Three things are a future plan: the motor positions need a belt or a linkage, the wall thickness needs a strength analysis, and the controller should be searched together with the body.

## 11. How evolution finds a better arm  (29 s, until 5:29)

This is one step of the evolution. Parent one has a shorter upper arm. Parent two has lighter wrist motors. The child gets a mix of the two lengths, and the motors of parent two. It carries more and stops earlier than both parents, so we keep it. The program repeats this for 80 rounds, with 96 arms in each round.

## 12. Result: three choices  (43 s, until 6:12)

This is the result. There is no single best arm, so I show three choices. The first one has the same price. It carries 5 percent more, and stops 6 percent earlier. This is a small gain. So the reBot is already a good arm. The second one is strong. It carries 33 percent more, and stops 25 percent earlier, but it costs 541 dollars more. The third one is cheap. It does the same job, but with an empty hand it stops later. All of this is calculated.

## 13. What did the computer change?  (34 s, until 6:46)

What did the computer change to get this? The pale blue shadow is the reBot. In front is arm two, the strong one. Orange means a new motor type. There are two clear rules. The first wrist link is shorter in all three new arms. The next slide explains why. And the last motor is lighter, because it sits far out. The strong arm also gets a stronger shoulder motor.

## 14. Why is a longer wrist worse?  (42 s, until 7:28)

Why is a long wrist bad? Look at joint four. Its motor is small, only 14 newton metres. It holds everything in front of it. The distance to the load is the lever arm, r four. If the wrist is longer, the lever arm is longer. So the motor can hold less, and it brakes later. With a wrist that is 1.4 times longer, the whole arm carries 12 percent less. But the wrist cannot be as short as we want, because two motors must not touch.

## 15. Can we trust the numbers?  (29 s, until 7:57)

Can we trust these numbers? I checked the reBot in the simulator MuJoCo. In a simple simulation, the difference is less than two percent. Then I added friction, delay and a real type of controller. The loads change by three to four percent, and the stop by one percent. The weak points are the smallest force, and the load for hours.

## 16. Do we still need system identification?  (33 s, until 8:30)

Do we still need system identification? That means: we measure the real motor. Yes, we do. I changed the motor values randomly, 300 times. The strong arm still carried more in 96 percent of the tests, and stopped earlier in 99 percent. But the exact numbers change a lot. Ten percent less torque means half a kilogram less load. And the friction decides what the arm can feel.

## 17. Limits and next step  (37 s, until 9:07)

To finish: no new arm is built yet. When I compared my method with published robots, the payload was right in only three of eight cases. So first, we measure our own motor. Then we give the computer more freedom: motor positions, walls, and the controller. Then we build and test the arm. My message is: the computer can find better arms, and it shows us what each improvement costs. Thank you. I am happy to take questions.

# Eleven hard questions, with answers

The number is the slide to show.

**Where is the simulator in your loop, and where is the controller in your co-design?**  
Show slide 39, Co-design with a simulator in the loop.

The search uses equations: the model of the arm and the normal position controller. The simulator is not inside the loop. It checks the results. The controller is the same for all arms; it is not searched. So today this is body design. Real co-design is the next step.

**Are these three arms the best ones?**  
Show slide 37, The search, round by round.

No, I cannot prove this. Evolution finds good arms, not the perfect one. I ran the search three times, and I got similar groups. I also chose the three arms after I saw the results: no stop may be longer than on the reBot. The job and the budget decide which arm is right.

**Your payload is right for only 3 of 8 published robots. Why should I believe 33 percent more?**  
Show slide 16, Do we still need system identification?.

Do not trust the exact number. The comparison is safer, because both arms use the same model. With random errors in the motor data, the strong arm carried more in 96 percent of the tests, and the middle gain was 28 percent. But only a real test can show it.

**Is the shorter stop real in every position?**  
Show slide 12, Result: three choices.

No. The 25 percent is for the difficult positions: 90 percent of the positions are better than this value. In a typical position, it is only 53 and not 56 millimetres, so 4 percent. The gain is in the worst cases, and these are important for safety.

**Why does the same price give only a small gain?**  
Show slide 13, What did the computer change?.

Because the reBot is already a good arm. It has good motors for this price. We can only make some links shorter. For a large gain, we need stronger motors, or a new idea, for example another motor position.

**Why do you not move the motors or change the walls?**  
Show slide 38, Future plan: two more changes.

On the reBot, every motor sits at its joint. Another position needs a belt or a linkage. A thinner wall needs a strength analysis. I did not do this work yet, so it is not in the search. A first calculation shows that both can give more load. They are my next plan.

**Why can you not make the links as short as you want?**  
Show slide 29, Which lengths can change, and how far?.

Because the motors need room. Two motors in a row must not touch. So the shortest length is half of motor one, plus half of motor two, plus a small gap. On the reBot, the second wrist link is already at this limit.

**Why is a longer wrist worse? It gives more reach.**  
Show slide 14, Why is a longer wrist worse?.

The wrist motor is small, only 14 newton metres. A longer wrist gives the load a longer lever arm. So this motor can carry less, and it brakes later. With a wrist that is 1.4 times longer, the arm carries 12 percent less.

**If friction is your own guess, how can back-drivability be a limit in the search?**  
Show slide 31, How we use the makers' data.

It is a weak limit. For 9 of 17 motors, the friction is my estimate. If the friction is wrong, I cannot say which arm feels more. We must measure the friction first.

**What is new in your work? Automatic design already exists.**  
Show slide 9, How do other papers design a robot?.

The method is not new. Other papers use the same algorithm. New is the combination: the stop distance as a goal, together with load, reach and back-drivability, for a small QDD arm. I did not find this in other papers.

**Why the reBot, and not PAROL6 or another open arm?**  
Show slide 19, Other open-source arms.

PAROL6 is a good, small, printed arm. But it has normal stepper motors, and they do not measure their torque. So we cannot study how the arm feels a force. OpenArm has the right motors and it is stronger. But it has seven joints, so the first search is more difficult. It is a good second test.
