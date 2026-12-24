# The three reBot arms with MIT motors

```
worldstudio/run.sh project examples/rebot_mit
```

The arms of `../rebot_balancer`: the reBot with a balancer spring, the B601-RS and the B601-DM. There the drives are plain position servos, so the
Control tab offers *Position* only. The real motors (RobStride, Damiao) take an **MIT command**: with every message a position, a speed, the two gains
kp and kd, and a feed-forward torque. Here the drives are modelled that way, so *Position*, *Joint MIT*, *Impedance* and *Force* all work.

| file | what |
|---|---|
| `rebot_balancer_mit.yaml`, `rebot_rs_mit.yaml`, `rebot_dm_mit.yaml` | the arms: the models of the other examples, the drives below, names of their own on the data link |
| `rebot_rs_mit_actuator.yaml` | RobStride RS06 (joints 1-3) and RS00 (joints 4-6) |
| `rebot_dm_mit_actuator.yaml` | Damiao DM-J4340P (joints 1-3) and DM-J4310 (joints 4-6) |

## Where the numbers come from

| numbers | source |
|---|---|
| torques, gearing | as in `../rebot_b601_rs` and `../rebot_b601_dm`: dealers' listings of the datasheets, the motors at 85 % of their peak current |
| ranges of kp, kd, torque (RobStride) | Seeed's table: RS06 kp 5000, kd 100; RS00 kp 500, kd 5 ([robstride_control](https://wiki.seeedstudio.com/robstride_control/)). Speed: the motors' top speed. Position: assumed |
| ranges of position, speed, torque (Damiao) | Seeed's table of defaults: 12.5 rad; 8 rad/s and 28 N m (J4340P), 30 rad/s and 10 N m (J4310) ([damiao_series](https://wiki.seeedstudio.com/damiao_series/)). kp 500, kd 5 and the bits: its example driver |
| armature (the rotor's inertia at the joint) | RobStride's specification; Seeed's table for Damiao, times the gear ratio squared |
| kp, kd | from the arms' inertia, so that the simulated loop is stable at its 1 ms step (`docs/explicit-pd-stability.md`). **Not the real arms' settings** |
| delays, current loop, damping, friction | **placeholders**: measure them on the arm |

A Damiao motor carries kd up to 5 only. The DM arm's shoulder and elbow are therefore less damped than the RS arms': after a push in position mode the
tool swings about a third too far before it settles.

## What the simulation gives

MuJoCo, each arm at its start pose, 8 N on the tool, down and then forward. "Expected" is the static formula (the stiffness alone).

| arm | mode | gives way down, mm (expected) | forward, mm (expected) |
|---|---|---|---|
| balancer | position | 7.2 (6.6) | 23.1 (23.5) |
| B601-RS | position | 7.3 (6.6) | 23.5 (23.5) |
| B601-DM | position | 28.1 (28.2) | 4.2 (4.3) |
| all three | impedance, 300 N/m | 25.0 to 25.6 (26.7) | 26.5 to 26.8 (26.7) |

The arms hold still in the first three modes. In *Force* with nothing to press against, the tool moves off, as it should: at -4 N it sank 12 to 23 cm in 2 s.
Before you try a gain or a force on a real arm, start low: these are simulated results.
