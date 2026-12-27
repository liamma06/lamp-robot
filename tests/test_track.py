"""Following a moving target, with a fake robot and a fake clock."""
import unittest
from unittest.mock import patch

import numpy as np

from test_rest import FakeClock, FakeRobot  # also puts robot/ on the path
import base
from look_at import aim_error
from poses import POSTURE
from track import Tracker


def ball(angle, up=0.25, far=0.55):
    """a target `angle` degrees to the left of straight ahead"""
    a = np.radians(angle)
    return [far * np.cos(a), far * np.sin(a), up]


class TestTrack(unittest.TestCase):
    def setUp(self):
        self.clock = FakeClock()
        p = patch.object(base, "time", self.clock)
        p.start()
        self.addCleanup(p.stop)
        self.robot = FakeRobot(POSTURE)
        self.tracker = Tracker(self.robot)

    def follow(self, targets):
        """one update per target, 50 a second. returns the states, aim errors (deg) and poses (deg)"""
        states, errors, poses = [], [], []
        for target in targets:
            states.append(self.tracker.update(target))
            self.clock.sleep(0.02)
            q = self.robot.read_joints()
            errors.append(np.degrees(aim_error(q, target)))
            poses.append(np.degrees(q))
        return states, np.array(errors), np.array(poses)

    def test_still_ball_aims_then_holds(self):
        for target in (ball(0, up=0.02), ball(15, up=0.6), ball(80), ball(-120)):
            states, errors, poses = self.follow([target] * 200)
            self.assertEqual(states[-1], "hold")
            self.assertLess(errors[-1], 3)
            self.assertLess(np.ptp(poses[-20:], axis=0).max(), 0.01)

    def test_keeps_up_with_a_moving_ball(self):
        self.follow([ball(-60)] * 200)
        _, errors, _ = self.follow([ball(a) for a in np.linspace(-60, 60, 300)])  # 20 deg/s
        self.assertLess(errors.max(), 10)

    def test_ignores_a_tiny_wobble(self):
        self.follow([ball(20)] * 200)
        _, _, poses = self.follow([ball(20 + 0.5 * np.sin(i / 3)) for i in range(200)])
        self.assertLess(np.ptp(poses, axis=0).max(), 0.01)

    def test_jump_to_the_side_turns_once(self):
        self.follow([ball(0)] * 200)
        states, _, poses = self.follow([ball(90, up=0.3)] * 100)
        changes = [s for i, s in enumerate(states) if i == 0 or s != states[i - 1]]
        self.assertEqual(changes, ["turn", "hold"])
        self.assertLess(np.abs(poses[:, [3, 5]]).max(), 5)  # the head stays level: J4 and J6 barely roll


if __name__ == "__main__":
    unittest.main()
