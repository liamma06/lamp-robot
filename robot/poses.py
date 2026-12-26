import numpy as np

# full poses, J1..J6
POSTURE = np.radians([0, -20, 15, 0, 0, 0]).tolist()          # awake (option C in demos/posture/posture_options.png)
RESTING = np.radians([0, 45.4, -38.9, 0, -20, 0]).tolist()    # torque off, arms touching. just past the joint limits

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
