import numpy as np

# full poses, J1..J6
POSTURE = np.radians([0, -20, 15, 0, 0, 0]).tolist()          # awake (option C in demos/posture/posture_options.png)
# asleep: head about 12 deg down, inside the joint limits and above the 160 mm height rule.
# the arms are a bit open on purpose, or the wrist hits the turntable
RESTING = np.radians([0, 42, -20, 0, 34, 0]).tolist()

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
