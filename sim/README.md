# Lamp sim (PyBullet)

## Setup
```
py -3.11 -m venv .venv
.\.venv\Scripts\Activate.ps1
pip install -r requirements.txt
```
Run everything from this `sim/` folder.

## Use it
- `python view_sim.py`: interactive 3D window with a slider per joint, live torque and collision warnings
- `python run_sim.py`: sweeps each joint through its limits, reports self-collisions
- `python torque_check.py`: worst-case holding torque per joint vs the STS3215 (12 V) limits
- `python talk.py`: type to the lamp and watch it live. `help` shows what it understands. The things it can look at come from `pretend_room.py`
- `python make_demos.py`: remakes the videos in `demos/poses/` and `demos/talk/`. Add names to remake only those, like `python make_demos.py nod track`
- `python record_look_at.py C`: remakes the look-at video and table for a posture (BC, C or Cup)

The video scripts need ffmpeg on PATH. `record.py` is what they share: it turns normal robot code into a video. It draws a simpler copy of the lamp (`lamp_video.urdf`), which it makes by itself and remakes when the model changes.

`lamp.urdf` is the robot description all the scripts load.

## Meshes
`meshes/` holds one STL per CAD part (exported from SolidWorks in assembly coordinates, metres): the main parts in `meshes/`, the servo internals in `meshes/servos/`. `build/gen_urdf.py` merges them per link into `meshes/links/` (visual mesh + convex-hull collision shape), which `lamp.urdf` loads. Re-export the STLs from SolidWorks whenever the CAD changes, then re-run `gen_urdf.py`.

## Rebuilding the model from CAD (`build/`)
1. Open `3D_assets/main.SLDASM` in SolidWorks (Windows, SolidWorks running).
2. `python build/extract_zero_pose.py` reads the assembly through the SolidWorks API and writes `build/zero_pose.json`. It temporarily edits angle mates in memory and restores them; it never saves.
3. `python build/gen_urdf.py` turns that JSON and the STLs into `lamp.urdf`. Servo mass, effort, joint limits and link grouping are set at the top of this file.

Zero pose = the CAD pose with mate angles J1 90, J2 60, J3 40, J4 90, J5 100, J6 0. Positive directions were measured by perturbing each mate. Limits are relative to zero; J2 is capped at +42 (the lower arm touches the base at +46.5, measured in CAD). Leaning forward it goes to -150, but only with J3 folded: that rule is in `robot/limits.py`, because a URDF can't hold it. J6 is capped at 60 for the camera cable.

Weights: printed parts come from `mass_report.py`, servos are 55 g. The LED ring, camera, wires and screws are estimates at the top of `gen_urdf.py`. The boards in the base are not included.

Dec 24, 2026: `zero_pose.json` was updated from a SolidWorks export of `main.SLDASM` instead of `extract_zero_pose.py`. The joint directions are from the first run, the axes didn't turn.
