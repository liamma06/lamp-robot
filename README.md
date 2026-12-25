# lamp-robot

A 6-axis expressive lamp robot. It notices people, tries to get their attention, and remembers objects it sees.

Work in progress.

![The lamp wakes up, waves back, gets a pat and lights a book](images/build/lamp-robot.gif)

*3D render from the CAD, not real footage.* [Watch with sound (mp4)](https://github.com/liamma06/lamp-robot/raw/main/images/build/lamp-robot.mp4)

- [Build journal](https://docs.google.com/document/d/1FafV6sYWJsIyEPJD50v6SspsQr1C0WBp2hjmtgFsbPM/edit?usp=sharing)
- [Bill of materials (BOM)](https://docs.google.com/spreadsheets/d/1V-kWyB_abHdd5QoXr_BD3az193OaC49rbLtoEylhK_0/edit?usp=sharing)
- [Build photos](images/build)
- [Schematic images](images/schematic)
- Link to the challenge brief: [REFERENCES.md](REFERENCES.md)
- License: [MIT](LICENSE)

## Repo layout

- `3D_assets/`: SolidWorks parts and assemblies (`main.SLDASM`), `external/` vendor models, `print/` print files
- `schematic/`: KiCad electronics, `lelamp-v2/` is the current wiring, `lelamp/` is the first version
- `sim/`: PyBullet simulation (see [sim/README.md](sim/README.md))
- `robot/`: motion, kinematics and look-at code
- `docs/`: [CAD changes](docs/cad-changes.md), [print plan](docs/print-plan.md) and [robot limits for the code](docs/robot-limits.md)
- `images/`: build photos, schematic images, demo GIF and video

## Next steps

- Print the fit test and check it with a real servo
- Design the electronics mounts in the base
- Print the rest of the parts
- Wire the servo bus, LED ring and audio, then bring up the Pi
- Write the servo driver, with calibration and torque limits
- Build the perception and behaviour code (face tracking, object memory)
