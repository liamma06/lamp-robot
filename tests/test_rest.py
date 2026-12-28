"""Turning the lamp on and off, and gestures, with a fake robot and a fake clock."""
import unittest
from unittest.mock import patch

import numpy as np

from test_limits import LIMITS  # also puts robot/ on the path
import base
import motion
from limits import MIN_HEIGHT, head_position
from motion import gesture_steps, move_steps, rest_steps, run, wake_steps
from poses import NOD, POSTURE, RESTING, SHAKE


class FakeClock:
    now = 0.0

    def monotonic(self):
        return self.now

    def sleep(self, dt):
        self.now += dt


class FakeRobot(base.Robot):
    def __init__(self, q):
        super().__init__(LIMITS)
        self.q, self.goal = list(q), list(q)
        self.torque, self.stuck = True, False

    def _send(self, q):
        self.goal = list(q)

    def read_joints(self):
        """lags like a real servo: each read is halfway closer to the goal"""
        if self.torque and not self.stuck:
            self.q = [(a + b) / 2 for a, b in zip(self.q, self.goal)]
        return list(self.q)

    def _send_light(self, colors):
        self.light = colors

    def set_torque(self, on):
        self.torque = on
        self.goal_at_switch, self.q_at_switch = self.goal, self.q


class TestRest(unittest.TestCase):
    def setUp(self):
        clock = FakeClock()
        for module in (base, motion):
            p = patch.object(module, "time", clock)
            p.start()
            self.addCleanup(p.stop)

    def test_wake_goes_to_posture(self):
        robot = FakeRobot(RESTING)
        robot.torque = False
        robot.goal = [0.0] * 6  # old goal, would make the lamp jump
        run(wake_steps(robot))
        self.assertTrue(robot.torque)
        np.testing.assert_allclose(robot.goal_at_switch, RESTING)
        np.testing.assert_allclose(robot.goal, POSTURE)

    def test_a_hiccup_doesnt_cut_a_move_short(self):
        for hiccup_at in (20, 80, 100, 140):  # ticks. it folds down from 50 to 150
            robot = FakeRobot(POSTURE)
            for tick, _ in enumerate(motion.rest_steps(robot)):
                motion.time.sleep(1 if tick == hiccup_at else 0.02)
                robot.read_joints()  # the fake servos move a bit on every read
            self.assertFalse(robot.torque)
            np.testing.assert_allclose(robot.goal_at_switch, RESTING, atol=0.01)

    def test_rest_reaches_resting_then_cuts_torque(self):
        robot = FakeRobot(POSTURE)
        run(rest_steps(robot))
        self.assertFalse(robot.torque)
        np.testing.assert_allclose(np.degrees(robot.q_at_switch), [0, 42, -30, 0, 26, 0], atol=0.5)  # had stopped

    def test_normal_move_stays_above_min_height(self):
        robot = FakeRobot(POSTURE)
        heights = []
        robot._send = lambda q: (heights.append(head_position(q)[0]), setattr(robot, "goal", q))
        run(move_steps(robot, RESTING, 2.0))
        self.assertGreaterEqual(min(heights), MIN_HEIGHT)
        self.assertLess(min(heights), MIN_HEIGHT + 0.01)  # it did go down, then got stopped

    def test_torque_stays_on_if_the_lamp_is_stuck(self):
        robot = FakeRobot(POSTURE)
        robot.stuck = True
        with self.assertRaises(RuntimeError):
            run(rest_steps(robot))
        self.assertTrue(robot.torque)

    def test_gestures_move_one_joint_and_come_back(self):
        for steps, joint in ((NOD, 4), (SHAKE, 0)):
            robot = FakeRobot(POSTURE)
            goals = []
            robot._send = lambda q: (goals.append(q), setattr(robot, "goal", q))
            run(gesture_steps(robot, steps))
            moved = np.degrees(np.ptp(goals, axis=0))
            self.assertGreater(moved[joint], 20)
            self.assertLess(np.delete(moved, joint).max(), 0.01)
            np.testing.assert_allclose(goals[-1], POSTURE, atol=1e-6)


if __name__ == "__main__":
    unittest.main()
