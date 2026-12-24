# A URDF with a linkage, a belt and a spring

Example: `examples/linkage_arm` (made by `tools/build_linkage_arm.py`). Code: `robotnode/src/robotnode/mechanism.py`. Tests: `robotnode/tests/test_mechanism.py`.

## Why the plain URDF is not enough

A URDF is a **tree**: every link has one parent. So it cannot state

- a **closed loop** (a linkage: base – crank – rod – forearm – upper arm – base);
- a **motor that turns two joints** (a belt or a linkage from a motor one link before);
- a **spring** (`<dynamics>` has only `damping` and `friction`).

| Part | What we write | Standard? | Who else reads it |
|---|---|---|---|
| joint without a motor (crank, rod, pulley) | `<mimic joint= multiplier= offset=>` | yes, URDF | most URDF tools |
| belt, linkage: which motor turns what | `<transmission>`, type `FourBarLinkageTransmission` | yes, ROS tag | ros2_control has this transmission; its own XML layout differs a little |
| spring | `<dynamics spring_stiffness= spring_reference=>` | names of SDFormat | not standard URDF: MuJoCo 4.1 ignored it in our test, without a message |
| balancer: a spring between two links | `<spring_link>` with two links and two points | no, ours | nobody else |
| the pin that closes the loop | `<loop_joint>` with two links and two points | no, ours | nobody else |

## 1. Linkage

Cut the loop at one pin. The rest is a tree again. Give the joints without a motor a `<mimic>`, so the tree alone already shows the right pose, and then
state the pin that was cut:

```xml
<!-- same axis as the shoulder; parallelogram: the crank stays parallel to the forearm, so its angle to the upper arm is the elbow's -->
<joint name="elbow_joint_crank" type="revolute"> <parent link="upper_arm"/> <child link="crank"/> ... <mimic joint="elbow_joint" multiplier="1"/> </joint>
<joint name="elbow_joint_rod"   type="revolute"> <parent link="crank"/>     <child link="rod"/>   ... <mimic joint="elbow_joint" multiplier="-1"/> </joint>
<loop_joint name="rod_pin"> <link1 link="rod" xyz="0 0.05 0.3"/> <link2 link="forearm" xyz="-0.08 0.05 0"/> </loop_joint>
```

`<mimic>` is linear, so it is exact only for a **parallelogram** (crank = lever, rod = upper arm). Any other four-bar has a varying ratio: not supported here.
A parallelogram must not become flat (crank in line with the upper arm, here at an elbow angle of ±90°): the example stops at ±1.1 rad (±63°).

**Naming rule.** Pinocchio needs the leader before the follower and reads joints in alphabetical order (measured: the order in the file and the links' names do
not matter). Begin a follower's joint name with its leader's: `elbow_joint`, `elbow_joint_crank`.

## 2. Belt, and the motor of the linkage

The motor of joint 2 sits before joint 1, so its shaft turns

    theta_2 = q_1 + n q_2          theta = G q,   tau = G^T u      (u: the motors' torques, tau: the joints')

```xml
<transmission name="wrist_belt">
  <type>transmission_interface/FourBarLinkageTransmission</type>
  <joint name="elbow_joint"><role>joint1</role> ... </joint>
  <joint name="wrist_pitch_joint_pulley"><role>joint2</role> ... </joint>     <!-- the small pulley; it follows the wrist, x 2 -->
  <actuator name="motor3_"><role>actuator1</role> ... </actuator> <actuator name="motor4"><role>actuator2</role> ... </actuator>
</transmission>
```

`joint2` may be the follower the motor really pulls at (the crank, the small pulley). The simulator then applies the torque there, and the rod carries it.
The motor's own gearbox is not written here but in the actuator file (`ratio`).
In the actuator file, all values of a coupled motor (gains, limits, armature, friction) belong to the **motor**, not to its joint.

## 3. Spring

```xml
<dynamics damping="0" friction="0" spring_stiffness="6.703" spring_reference="0"/>      <!-- tau = -k (q - q0), N m/rad and rad -->
```

How the example's k was chosen. With the parallelogram, the forearm's moment goes to motor 3. The shoulder motor then sees `G2 sin(q2)` for every elbow
angle, plus half of the wrist's moment (motor 4 sits on the upper arm, so its reaction acts there). A linear spring cannot follow a sine exactly;
`k = G2 sin(Q) / Q` is exact at `q2 = 0` and `q2 = ±Q`. Here G2 = 7.48 N m, Q = 0.8 rad, k = 6.70 N m/rad.

## 4. Balancer: a spring between two links

Example: `examples/rebot_balancer`, made by `tools/build_rebot_balancer.py`: the reBot B601-RS with a spring from a post on the turning base to the upper arm.

```xml
<spring_link name="shoulder" stiffness="1698" free_length="0">   <!-- N/m, m -->
  <link1 link="link1"     xyz="-0.0137 0.0572 0.1194"/>              <!-- the post -->
  <link2 link="link2"     xyz="-0.1 0 0.03"/>                        <!-- the point on the upper arm -->
</spring_link>
```

The spring pulls with `F = k (s - s0)`: `s` its length now, `s0` its free length. Shorter than `s0` it gives nothing (it cannot push).
With the two points at the distances `a` and `L` from the joint's axis, and the angle `theta` between them:

    tau = k (1 - s0/s) a L sin(theta)

`s0 = 0` follows a weight's sine exactly. To build one, hide the coil's own length behind a small roller and pull with a cable. A joint spring (section 3) is
simpler, but only follows a straight line.

How the numbers were chosen: `K = k a L` and the post's direction are fitted to the empty arm's shoulder torque over 3,000 random poses with the tool in front
of the arm. Result: K = 10.2 N m, the post tilted 35 degrees backwards. The shoulder's holding torque falls from 7.7 to 2.0 N m (RMS) and from 14.9 to 6.7 N m
(worst pose). The rest depends on the elbow, which one shoulder spring cannot follow. In some poses the spring adds torque instead.

Seen in the studio (`worldstudio/run.sh project examples/rebot_balancer`), the shoulder motor's torque while holding a pose:

| joint2, joint3, joint4 (rad) | plain reBot | with the balancer |
|---|---|---|
| 2.2, 1.6, 0.4 | -11.5 N m | -1.9 N m |
| 2.6, 2.0, 0.4 | -13.8 N m | -3.6 N m |

![The balancer arm in the studio: the orange coil at the shoulder](../examples/rebot_balancer/webui.jpg)

The 3D view shows it directly: the ring at each joint fills with the motor's torque as a share of its **rated** (continuous) torque, green below 50 %, orange
to 100 %, red above (the motor heats up and cannot hold it for long). The value is the RMS of the last half second; under 5 % the number is left out. With no
runner it is what holding the shown pose takes, by the model. The *Torque* button above the 3D view switches the rings off.

![The same pose with the spring (left, shoulder 33 %) and without (right, 125 %)](../examples/rebot_balancer/torque_rings.png)

The label on the coil gives the spring's pull now and the torque it gives its joint, e.g. `spring 167 N, -9.6 N m on J2` (from the model at the measured
pose). Motor torque plus spring torque is the plain arm's motor torque: -1.9 - 9.6 = -11.5 N m.

To compare the two arms under the same commands: *Control*, card *Robot*, **mirror to**. What is sent to one arm (teleop targets, hold, home, teleop and replay
tasks, control modes, disturbances, stop) then goes to the other too, each in its own base frame. Switching it on moves nothing; *Match pose* brings the other
arm to this one's joint angles. The table below it shows both arms and the difference: distance to the target, how far the last push moved the tool, every
motor's torque and load, the spring. Recordings, load tests and benchmarks are not mirrored.

**The spring's force in the 3D view** (with the Torque switch): the coil goes from blue (slack) through purple to pink (the most it pulls anywhere
in the joints' ranges), and an arrow at each end shows the force there, 0.5 mm a newton, pointing inward: the spring pulls its two ends together.

![The coil's colour and its two force arrows, and the spring table](../examples/rebot_balancer/spring_force.jpg)

**Change a spring:** Control tab, Setup page, Springs card (only where the URDF of a robot has one). Change the stiffness, the free length or the two mount points: the pull, the
torque on the joint and what the motor must hold follow at once, at the pose shown. *Save and restart* writes the URDF and restarts the runner and the
controller. A mount point is in mm from its link's origin, along the link's own axes. The coil in the 3D view follows at once, marked *new spring* until it is saved. The post and the pin are links of their own: they stay where they are, in the picture and in the mass, so move them in the URDF once the points are chosen.
`tools/build_rebot_balancer.py` writes the fitted spring (1698.3 N/m) back.

![Both arms under the same 15 N push](../examples/rebot_balancer/mirror.jpg)

The charts under the 3D view show both arms too (the chart button in the top bar opens and closes them). *Joints* draws the mirrored arm's joints in the
same colours, dashed; its table has a column for each arm, the spring's pull and torque included. A click on a joint's dot hides it.
*Tool* adds the mirrored tool (wide, underneath), *Error* shows its error on the same scale, and *Difference* how far apart the two tools are.

![The charts with both arms: joint torques and the difference](../examples/rebot_balancer/mirror_charts.jpg)

The spring takes load off the motor but hardly changes how the arm feels: at joints 1.2, 1.6, 0.4 rad a 15 N push moves the tool 34.74 mm with it and 34.91 mm
without (the same by calculation), because the drives' stiffness (450 N m/rad at the shoulder) is far above the spring's (at most 10 N m/rad).

On the very first start of a new model the runner scans 4,000 poses for the parts that can touch. This took about 90 s here. Until it is done the
Dashboard says "runner is down". The result is kept, so the next start is quick.

Not in the model: friction in the roller and guide (see `research/arm-codesign/4b-spring.md`: it decides how well the arm still feels a push), the spring's
swinging mass, and collisions with the spring. The post's 0.15 kg is an assumption. The pull, up to 272 N, loads the shoulder's bearing.

## What each part of the software does with it

| | linkage | belt | joint spring | balancer |
|---|---|---|---|---|
| Pinocchio (controller, IK, feed-forward) | followers as mimic joints: their mass counts | the same | torque added | torque added |
| MuJoCo runner | mimic removed, the pin held by a `connect` constraint: a real loop | mimic as a joint equality; the motor on a fixed tendon | joint stiffness | a spatial tendon that only pulls |
| studio, 3D view | followers drawn from `<mimic>` | the same; the belt's strands are only drawn, they do not run | not drawn | drawn as an orange coil |
| drive studies, load test, benchmark | **refused with a message** | refused | counted | counted |
| Isaac, hardware, link loads (Design tab) | **refused with a message** | refused | refused | refused |

## Limits

- Coupled motors: actuator kind `implicit` only; no `joint_controller`, no `encoder_bias`.
- The belt is stiff: no stretch, no slack, no friction of its own.
- The studio's torque plots and per-joint limits are the **joints'**. A coupled motor's torque is `u = G^-T tau`. The drive studies
  (drive architecture, push prediction, agreement, load test, benchmark) do not know the coupling, so they refuse this robot with a message. *Verify* does.
- The example's sizes, masses and motors are chosen, not measured on a real arm.

## Sources

[MuJoCo modeling](https://mujoco.readthedocs.io/en/stable/modeling.html) ·
[ros2_control FourBarLinkageTransmission](https://control.ros.org/rolling/doc/api/classtransmission__interface_1_1FourBarLinkageTransmission.html) ·
[Gazebo: kinematic loops](https://classic.gazebosim.org/tutorials?tut=kinematic_loop) ·
[joint springs in SDF](https://athackst.github.io/ignition_vs_gazebo/joint-spring/)
