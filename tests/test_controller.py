"""The motion controller, with a fake robot. All but the last test also use a fake clock."""
import time
import unittest
from unittest.mock import patch

import numpy as np

from test_rest import FakeClock, FakeRobot  # also puts robot/ on the path
import base
import motion
from controller import MotionController
from look_at import aim_error
from poses import POSTURE, RESTING

DESK = np.radians([0, -20, 15, 0, 24, 0]).tolist()
FACE = (0.5, 0.2, 0.3)


class TestController(unittest.TestCase):
    def setUp(self):
        self.clock = FakeClock()
        for module in (base, motion):
            p = patch.object(module, "time", self.clock)
            p.start()
            self.addCleanup(p.stop)
        self.robot = FakeRobot(RESTING)
        self.robot.torque = False
        self.motion = MotionController(self.robot)
        self.did = []    # everything it did, in order
        self.goals = []  # every pose sent

    def run_for(self, seconds):
        for _ in range(round(seconds * 50)):
            self.motion.tick()
            self.clock.sleep(0.02)
            self.robot.read_joints()  # the fake servos move a bit on every read
            self.goals.append(self.robot.goal)
            if not self.did or self.did[-1] != self.motion.doing:
                self.did.append(self.motion.doing)

    def assert_no_jumps(self):
        biggest = np.degrees(np.abs(np.diff(self.goals, axis=0)).max())
        self.assertLess(biggest, 9)  # 1.5 rad/s for at most 0.1 s

    def test_starts_asleep_and_does_nothing(self):
        self.run_for(1)
        self.assertEqual(self.did, ["asleep"])
        self.assertFalse(self.robot.torque)

    def test_hold_wakes_and_stays(self):
        self.motion.hold(DESK)
        self.run_for(5)
        self.assertEqual(self.did, ["waking", "hold"])
        self.assertTrue(self.robot.torque)
        np.testing.assert_allclose(self.robot.goal, DESK, atol=1e-6)

    def test_nod_goes_back_to_the_same_light(self):
        self.motion.hold(DESK)
        self.run_for(5)
        self.motion.play("nod")
        self.assertTrue(self.motion.busy)
        self.run_for(4)
        self.assertFalse(self.motion.busy)
        self.assertEqual(self.did, ["waking", "hold", "nod", "hold"])
        np.testing.assert_allclose(self.robot.goal, DESK, atol=1e-6)

    def test_no_wait_after_a_nod(self):
        """hold is already where it should be, so the next command doesn't have to wait"""
        self.motion.hold(DESK)
        self.run_for(5)
        self.motion.play("nod")
        while self.motion.busy:
            self.run_for(0.02)
        self.run_for(0.1)
        self.assertTrue(self.motion.arrived)

    def test_switches_between_hold_and_follow(self):
        self.motion.hold(DESK)
        self.run_for(4)
        self.motion.follow(lambda: FACE)
        self.run_for(3)
        self.motion.hold(DESK)
        self.run_for(3)
        self.assertEqual(self.did, ["waking", "hold", "follow", "hold"])
        np.testing.assert_allclose(self.robot.goal, DESK, atol=1e-6)
        self.assert_no_jumps()

    def test_gestures_wait_their_turn_then_follow_again(self):
        self.motion.follow(lambda: FACE)
        self.run_for(4)
        self.motion.play("nod")
        self.motion.play("shake")
        self.run_for(6)
        self.assertEqual(self.did, ["waking", "follow", "nod", "shake", "follow"])
        self.assertLess(np.degrees(aim_error(self.robot.goal, FACE)), 3)
        self.assert_no_jumps()

    def test_sleep_interrupts_a_nod(self):
        self.motion.hold()
        self.run_for(4)
        self.motion.play("nod")
        self.motion.play("shake")
        self.run_for(0.5)
        self.motion.sleep()
        self.run_for(6)
        self.assertEqual(self.did, ["waking", "hold", "nod", "going to sleep", "asleep"])  # no shake
        self.assertFalse(self.robot.torque)
        np.testing.assert_allclose(self.robot.goal, RESTING, atol=1e-6)
        self.assert_no_jumps()

    def test_hold_while_going_to_sleep_wakes_again(self):
        self.motion.hold()
        self.run_for(4)
        self.motion.sleep()
        self.run_for(2.5)  # partly folded
        self.motion.hold(DESK)
        self.run_for(5)
        self.assertEqual(self.did, ["waking", "hold", "going to sleep", "waking", "hold"])
        self.assertTrue(self.robot.torque)
        self.assert_no_jumps()

    def test_stop_drops_gestures(self):
        self.motion.hold()
        self.motion.play("nod")
        self.motion.play("shake")
        self.run_for(3)
        self.assertEqual(self.motion.doing, "nod")
        self.motion.stop()
        self.run_for(0.1)  # straight away, not when the nod is over
        self.assertEqual(self.did, ["waking", "nod", "hold"])

    def test_stays_still_while_the_target_is_gone(self):
        self.target = FACE
        self.motion.follow(lambda: self.target)
        self.run_for(5)
        self.target = None
        before = self.robot.goal
        self.run_for(2)
        self.assertEqual(self.robot.goal, before)
        self.target = (0.5, -0.3, 0.3)
        self.run_for(3)
        self.assertLess(np.degrees(aim_error(self.robot.goal, self.target)), 3)
        self.assert_no_jumps()

    def test_bad_commands_raise(self):
        with self.assertRaises(RuntimeError):
            self.motion.play("nod")  # asleep
        self.motion.hold()
        with self.assertRaises(ValueError):
            self.motion.play("backflip")
        with self.assertRaises(ValueError):
            self.motion.hold([0, 90, 0, 0, 0, 0])  # degrees

    def test_a_crash_holds_still_and_can_recover(self):
        def broken():
            raise OSError("camera unplugged")

        self.motion.follow(broken)
        with self.assertLogs(level="ERROR"):
            self.run_for(4)
        self.assertEqual(self.motion.doing, "stopped")
        self.assertIsInstance(self.motion.error, OSError)
        self.assertTrue(self.robot.torque)
        self.motion.hold()
        self.run_for(4)
        self.assertEqual(self.motion.doing, "hold")

    def test_stuck_on_the_way_down_keeps_the_torque_on(self):
        self.motion.hold()
        self.run_for(4)
        self.robot.stuck = True
        self.motion.sleep()
        with self.assertLogs(level="ERROR"):
            self.run_for(8)
        self.assertEqual(self.motion.doing, "stopped")
        self.assertTrue(self.robot.torque)


class TestLoop(unittest.TestCase):
    def test_commands_return_while_the_loop_moves_the_lamp(self):
        robot = FakeRobot(POSTURE)
        controller = MotionController(robot)
        controller.start()
        self.addCleanup(controller.close)

        t0 = time.monotonic()
        controller.hold()
        controller.play("nod")
        self.assertLess(time.monotonic() - t0, 0.5)
        while controller.busy and time.monotonic() - t0 < 10:
            time.sleep(0.05)
        self.assertFalse(controller.busy)
        self.assertGreater(time.monotonic() - t0, 3)  # waking takes 2 s and a nod 1.75 s


if __name__ == "__main__":
    unittest.main()
