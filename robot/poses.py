import numpy as np

# full poses, J1..J6
POSTURE = np.radians([0, -20, 15, 0, 0, 0]).tolist()          # awake (option C in demos/posture/posture_options.png)
# asleep: folded like the 3D build, head 145 mm up and 14 deg down, 2 mm of room at the wrist.
# below the normal 160 mm height rule, so only rest_steps() can go here
RESTING = np.radians([0, 42, -30, 0, 26, 0]).tolist()

# gestures: (degrees to add to the starting pose J1..J6, seconds to get there)
NOD = [
    ([0, 0, 0, 0,  15, 0], 0.35),   # J5 positive = head down
    ([0, 0, 0, 0, -10, 0], 0.5),
    ([0, 0, 0, 0,  15, 0], 0.5),
    ([0, 0, 0, 0,   0, 0], 0.4),
]
SHAKE = [
    ([ 12, 0, 0, 0, 0, 0], 0.35),   # J1: the head can't turn sideways on its own, so the whole lamp does
    ([-12, 0, 0, 0, 0, 0], 0.5),
    ([ 12, 0, 0, 0, 0, 0], 0.5),
    ([  0, 0, 0, 0, 0, 0], 0.4),
]
GESTURES = {"nod": NOD, "shake": SHAKE}  # names the controller (and later the AI) can play
