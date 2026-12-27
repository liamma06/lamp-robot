import numpy as np
from look_at import aim_error, glance, turn

STEP = 0.1               # part of the way to go each update: bigger = faster but less smooth
START = np.radians(3)    # start moving when the aim is off by more than this...
STOP = np.radians(1)     # ...stop when every joint is this close (two numbers, so it doesn't twitch)


class Tracker:
    """follows a moving target. call update() about 50 times a second"""

    def __init__(self, robot):
        self.robot = robot
        self.state = "hold"  # "hold", "glance" (head only) or "turn" (body too)

    def update(self, target) -> str:
        """one small step towards looking at target (x, y, z metres from the base). never waits"""
        robot = self.robot
        q = robot.last_q or robot.read_joints()  # last pose sent: a real servo always lags a bit behind it

        if self.state == "hold" and aim_error(q, target) < START:
            robot.write_joints(q)
            return self.state

        # once the body turns it finishes the turn, so it can't flip between the two
        pose = None if self.state == "turn" else glance(q, target, robot.limits)
        self.state = "glance" if pose else "turn"
        pose = robot.clamp(pose or turn(q, target, robot.limits))

        change = np.subtract(pose, q)
        if np.abs(change).max() < STOP:
            self.state = "hold"

        robot.write_joints((q + STEP * change).tolist())
        return self.state
