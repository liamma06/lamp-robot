# Robot limits for the code

From the CAD (Dec 24, 2026) and calculations. Nothing has been checked on the real lamp yet.
Angles are in degrees from the CAD pose, with the same signs as `sim/lamp.urdf`. S1 drives J1, S2 drives J2, and so on.

## Joint range

| Joint | Moves | Min | Max | Min, max (rad) |
|---|---|---|---|---|
| J1 | Base turn | -150 | 150 | -2.618, 2.618 |
| J2 | Shoulder, negative leans forward | -150, only with J3 folded (below) | 42 | -2.618, 0.733 |
| J3 | Elbow | -30, higher when J2 leans (below) | 140 | -0.524, 2.443 |
| J4 | Forearm roll | -170 | 170 | -2.967, 2.967 |
| J5 | Head up and down | -70 | 70 | -1.222, 1.222 |
| J6 | Head roll | -60 | 60 | -1.047, 1.047 |

These are in `sim/lamp.urdf`, and the robot code reads them from there.

- J6: the parts can turn 170, but past about 60 the yoke rubs the camera cable. The URDF limit is set to 60 for this
- J1 and J4: keep these within the range so the cables don't wind up. Never go through 180

### J3 has to fold when J2 leans forward

Smallest J3 that doesn't hit anything, with J4, J5 and J6 at 0. `robot/limits.py` has this table, adds 5 degrees, and `clamp` in `base.py` uses it on every pose.

| J2 | 0 or more | -20 | -40 | -60 | -80 | -90 | -100 | -110 | -120 | -130 | -140 | -150 |
|---|---|---|---|---|---|---|---|---|---|---|---|---|
| Min J3 | -30 | -24 | -14 | -4 | 2 | 4 | 24 | 46 | 66 | 86 | 104 | 122 |

At J2 above 30, J3 stops at 125.

## Keep-out rule
Keep the head center at least 160 mm above the bottom of the base. 4,000 random poses above that height had no collisions. Lower poses can hit the base or the table, so check those one by one. `safe_pose` in `robot/limits.py` stops the lamp before it goes lower, and before the head reaches past 27 cm.
This checks poses, not the path between two poses.

## Resting pose
The lamp looks asleep: the head points about 12 degrees down. Turning off (`rest` in `robot/motion.py`) goes to C, then to the resting pose, then cuts the torque. Turning on (`wake`) goes to C.

| | J1 | J2 | J3 | J4 | J5 | J6 |
|---|---|---|---|---|---|---|
| C, awake | 0 | -20 | 15 | 0 | 0 | 0 |
| Resting, torque cut here | 0 | 42 | -20 | 0 | 34 | 0 |

- The resting pose is inside the joint limits, with the head 168 mm up (the rule is 160)
- The arms are a bit open on purpose, or the wrist hits the turntable
- With the torque off, J3 should sink about 9 degrees, to around -29, until the wrist touches the turntable. J2 can sink about 4 degrees, until the lower arm touches the base

## Reach
Head center, forward from the middle of the base, with about 82 g of parts in the head.

| Load on S2 | Reach | J2, J3 there | Use for |
|---|---|---|---|
| 0.4 N·m | 17 cm | -45, 38 | Holding for hours |
| 0.6 N·m | 20 cm | -58, 50 | Holding for a while |
| 0.98 N·m (rated) | 27 cm | -85, 74 | Short moves |
| 1.4 N·m | 35 cm | -125, 111 | Avoid |

- Furthest reach is about 36 cm, but the head is then below the 160 mm height
- At full reach the balance point is 95 mm from the middle, and the lamp tips at 100 mm. With a 55 g camera it's nearly 100
- The head droops about 4 to 8 mm at full reach

## Torque
| Servo | Most it needs to hold still | Cap at startup | Share of the 2.94 N·m stall |
|---|---|---|---|
| S2 | 1.5 at full reach, about 1.0 at 27 cm | 1.5 | 51% |
| S3 | 0.65 | 1.0 | 34% |
| S5 | 0.1 | 0.3 | 10% |

- S5 matters most. At full torque it can break the yoke and roll bracket
- S3 is loaded in almost every pose, so watch its temperature

## Speed
- `safe_pose` caps every move at 1.5 rad/s. Start slower than that on the real lamp
- Servo top speed used in the sim: 4.5 rad/s

## Servo units
- 4096 ticks per turn, center 2048: `ticks = 2048 + sign * degrees * 4096 / 360 + offset`
- Set each servo to 2048 before its horn goes on, with the joint in the CAD pose. The sign and offset per joint come from calibration

## Joint positions
`sim/lamp.urdf` and `JOINTS` in `robot/kinematics.py` match the CAD from Dec 24 (60 mm base, head parts in). When the CAD changes, rebuild the URDF (see `sim/README.md`) and copy the new numbers into `JOINTS`.

## Check on the real lamp
- [ ] Weigh the finished head and base, then redo the reach and tipping numbers
- [ ] Move each joint by hand to its limits with the torque off
- [ ] Hold the head the first time `rest` cuts the torque. Check that the arms sink gently and S5 stays put
- [ ] Check where the cables pull tight, mostly at J1, J4 and J6
