# CAD changes, Dec 23-24, 2026

Fixes from checking the CAD against the STS3215 model. Not proven on a real print yet.
Servos are S1 (base) to S6 (head).

| Part | Change |
|---|---|
| Lower arm | Openings 37.25 mm, flush on both horns. 25 mm tall (was 21.5) |
| Upper arm | S3 and S4 pockets: about 0.25 mm of clearance |
| Roll bracket | S5 pocket clearance, plate 4.15 mm (was 2.65), M3 head recesses 6.0 mm wide |
| Yoke | S5 opening 37.25 mm, S6 pocket 25.23 mm wide, side walls 4 mm (was 2), S6 tabs joined to the ledges |
| Turntable | Plate 3.5 mm (was 2.5), M3 head recesses 2.5 mm deep |
| Base cover | 60 mm tall (was 50), 54 mm inside. 6 mm roof (was 15) with a ring around S1. 16 vent slots, 25 mm cable hole, 50 x 30 mm side window, 4 insert holes, S1 tabs joined to the end plate |
| Base plate | 4 M3 screw holes with head recesses |
| Lamp head | Back plate joined to the wall. Cable slot rounded, with a 20 mm notch for a USB plug. 3 posts for the carrier plate, 3 side holes for the cover |
| Carrier plate (new) | Holds the LED ring and camera on the head's 3 posts. Black |
| Camera clamp (new) | Presses the camera board into the carrier's box by its corners |
| Front cover (new) | White, 1.2 mm thick, 16 mm lens hole |
| Outside M2 counterbores | Removed on S1, S2, S3 and S5 |
| M3 holes | All 3.4 mm |

## Screws
Lengths under the head.

| Servo | M2 driven side | M2 rear side | M3 driven horn | M3 rear horn |
|---|---|---|---|---|
| S1 | x8 | x8 | | |
| S2 | x5 | x8 | x8 | x8 + 0.5 mm washer |
| S3 | x5 | x6 | x8 | x6 |
| S4 | x3 + 0.5 mm washer | x8 + 1 mm washers | | none |
| S5 | x8 + 1 mm washers | x8 | x8 | x6 |
| S6 | x3 low head | x8 + 1 mm washers | | none |

S4 and S6 use only the driven horn. Leave the rear horn off.

Lamp head: 3 x M3x8 (carrier plate to posts), 2 x M2x6 (camera clamp), 3 x M2x6 (front cover). They cut their own thread in the plastic.

## Build order
1. S1 into the base cover, from underneath
2. Turntable onto S1, before S2 covers the screws
3. S2, then the lower arm
4. S4 into the upper arm, before the roll bracket
5. Roll bracket onto S4, before S5
6. S6 into the yoke, before the yoke and head go on
7. Head onto S6
8. Feed the camera cable's USB end out through the notch
9. Ring, camera and clamp onto the carrier plate, then the plate onto the posts, then the front cover

## Limits to set in software
- S5 torque about 0.3 N·m. Full stall can break the yoke and roll bracket
- S2 about 1.5 N·m, S3 about 1.0 N·m
- Keep the head center at least 160 mm above the table
- S6 (head roll) within 60 degrees each way, or the yoke rubs the camera cable
- Head within 23 cm of the base center for long holds, 29 cm for short moves

The ring and camera sizes come from listings. Measure the real ones before printing the carrier plate and clamp.

The sim meshes and URDF still match the CAD from before these changes.
