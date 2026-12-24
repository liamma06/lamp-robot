# Robot limits for the code

From the CAD (Dec 24, 2026) and calculations. Nothing has been checked on the real lamp yet.
Angles are in degrees from the CAD pose, with the same signs as `sim/lamp.urdf`. S1 drives J1, S2 drives J2, and so on.

## Joint range

| Joint | Moves | Min | Max | Min, max (rad) | Now in the URDF |
|---|---|---|---|---|---|
| J1 | Base turn | -150 | 150 | -2.618, 2.618 | Same |
| J2 | Shoulder, negative leans forward | -150, only with J3 folded (below) | 42 | -2.618, 0.733 | -60 to 42 |
| J3 | Elbow | -30, higher when J2 leans (below) | 140 | -0.524, 2.443 | Same |
| J4 | Forearm roll | -170 | 170 | -2.967, 2.967 | Same |
| J5 | Head up and down | -70 | 70 | -1.222, 1.222 | Same |
| J6 | Head roll | -60 | 60 | -1.047, 1.047 | -170 to 170 |

- J6: the parts can turn 170, but past about 60 the yoke rubs the camera cable. `look.py` uses `ROLL_LIMIT` for both J4 and J6, so J6 needs its own limit
- J1 and J4: keep these within the range so the cables don't wind up. Never go through 180

### J3 has to fold when J2 leans forward

Smallest J3 that doesn't hit anything, with J4, J5 and J6 at 0. Add about 5 degrees and interpolate between rows.

| J2 | 0 or more | -20 | -40 | -60 | -80 | -90 | -100 | -110 | -120 | -130 | -140 | -150 |
|---|---|---|---|---|---|---|---|---|---|---|---|---|
| Min J3 | -30 | -24 | -14 | -4 | 2 | 4 | 24 | 46 | 66 | 86 | 104 | 122 |

At J2 above 30, keep J3 at 130 or less.

## Keep-out rule
Keep the head center at least 160 mm above the bottom of the base. 4,000 random poses above that height had no collisions. Lower poses can hit the base or the table, so check those one by one.
This checks poses, not the path between two poses.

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
- `motion.py` caps moves at 1.5 rad/s. Start slower than that on the real lamp
- Servo top speed used in the sim: 4.5 rad/s

## Servo units
- 4096 ticks per turn, center 2048: `ticks = 2048 + sign * degrees * 4096 / 360 + offset`
- Set each servo to 2048 before its horn goes on, with the joint in the CAD pose. The sign and offset per joint come from calibration

## New joint positions
The base got 10 mm taller and S4 to S6 moved a little, so `JOINTS` in `robot/kinematics.py` and the URDF are out of date. The axis directions didn't change. Offsets from the parent joint, in meters:

| Joint | x | y | z |
|---|---|---|---|
| J1 | -0.000005 | 0.000000 | 0.060450 |
| J2 | -0.000037 | 0.000000 | 0.040110 |
| J3 | -0.131208 | 0.000000 | 0.075750 |
| J4 | 0.100663 | 0.001868 | 0.045075 |
| J5 | 0.041819 | -0.001866 | 0.007376 |
| J6 | 0.052457 | 0.001960 | 0.007412 |

Change these together with the sim meshes, so the code and the sim keep matching.

## Check on the real lamp
- [ ] Weigh the finished head and base, then redo the reach and tipping numbers
- [ ] Move each joint by hand to its limits with the torque off
- [ ] Check where the cables pull tight, mostly at J1, J4 and J6
