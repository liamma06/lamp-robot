"""The LED ring: on its own, then together with the motion controller."""
import unittest
from unittest.mock import patch

import numpy as np

from test_rest import FakeClock, FakeRobot  # also puts robot/ on the path
import base
import motion
from controller import MotionController
from light import SIGNS, Light
from limits import LED_AMPS, MAX_AMPS, safe_light
from poses import RESTING

LAMP = 12  # an LED at the bottom, far from the signs at the top


class TestLight(unittest.TestCase):
    def setUp(self):
        self.robot = FakeRobot(RESTING)
        self.light = Light(self.robot)
        self.light.on = True

    def show(self, seconds=2):
        """returns the ring at every step"""
        rings = []
        for _ in range(round(seconds * 50)):
            self.light.step()
            rings.append(self.robot.light)
        return np.array(rings)

    def test_fades_on_and_off_smoothly(self):
        on = self.show()
        self.light.on = False
        off = self.show()
        self.assertGreater(on[-1][LAMP].max(), 0.4)
        self.assertEqual(off[-1].max(), 0)  # really off
        self.assertLess(np.abs(np.diff(np.concatenate([on, off]), axis=0)).max(), 0.1)
        self.assertTrue(np.all(np.diff(on[:, LAMP], axis=0) >= 0))  # no flicker on the way

    def test_set_and_change_keep_the_other_one(self):
        self.light.set(warmth=1)
        self.assertEqual((self.light.brightness, self.light.warmth), (0.6, 1))
        self.light.change(brightness=-0.2)
        self.assertAlmostEqual(self.light.brightness, 0.4)
        self.assertEqual(self.light.warmth, 1)
        self.light.change(brightness=5)
        self.assertEqual(self.light.brightness, 1)

    def test_warm_is_more_orange(self):
        self.light.set(warmth=0)
        cool = self.show()[-1][LAMP]
        self.light.set(warmth=1)
        warm = self.show()[-1][LAMP]
        self.assertAlmostEqual(cool[0], cool[2])
        self.assertLess(warm[2], warm[0] / 2)

    def test_signs_leave_the_lamp_light_on(self):
        lit = {}
        for name in SIGNS:
            self.light.sign(name)
            ring = self.show()[-1]
            same = np.all(np.isclose(ring, ring[LAMP]), axis=1)
            lit[name] = 24 - same.sum()
            self.assertGreater(ring[LAMP].max(), 0.3)
        self.assertEqual(lit, {"dot": 1, "listening": 7})

    def test_unknown_sign_raises(self):
        with self.assertRaises(ValueError):
            self.light.sign("disco")

    def test_never_draws_too_much_current(self):
        self.assertAlmostEqual(safe_light(np.ones((24, 3))).sum() * LED_AMPS, MAX_AMPS)

    def test_listening_doesnt_make_the_lamp_light_flicker(self):
        self.light.sign("listening")
        for warmth in (0, 0.5, 1):
            self.light.set(brightness=1, warmth=warmth)
            self.show()
            self.assertLess(np.ptp(self.show()[:, LAMP], axis=0).max(), 0.001)

    def test_bad_colours_raise(self):
        for bad in (np.zeros((23, 3)), np.full((24, 3), np.nan)):
            with self.assertRaises(ValueError):
                safe_light(bad)


class TestLightWithMotion(unittest.TestCase):
    def setUp(self):
        self.clock = FakeClock()
        for module in (base, motion):
            p = patch.object(module, "time", self.clock)
            p.start()
            self.addCleanup(p.stop)
        self.robot = FakeRobot(RESTING)
        self.robot.torque = False
        self.motion = MotionController(self.robot)

    def run_for(self, seconds):
        """returns the lamp light and the pose at every tick"""
        lights, poses = [], []
        for _ in range(round(seconds * 50)):
            self.motion.tick()
            self.clock.sleep(0.02)
            self.robot.read_joints()  # the fake servos move a bit on every read
            lights.append(self.robot.light[LAMP].max())
            poses.append(self.robot.goal)
        return np.array(lights), np.degrees(poses)

    def test_on_when_awake_off_when_asleep(self):
        self.assertEqual(self.run_for(1)[0].max(), 0)
        self.motion.hold()
        self.assertGreater(self.run_for(4)[0][-1], 0.4)
        self.motion.sleep()
        self.assertEqual(self.run_for(6)[0][-1], 0)
        self.assertEqual(self.motion.doing, "asleep")

    def test_stays_steady_during_a_nod(self):
        self.motion.hold()
        self.run_for(5)
        self.motion.play("nod")
        lights, poses = self.run_for(2)
        self.assertGreater(np.ptp(poses[:, 4]), 20)  # it did nod
        self.assertLess(np.ptp(lights), 0.001)

    def test_light_fades_while_the_lamp_moves(self):
        self.motion.follow(lambda: (0.4, 0.4, 0.3))
        self.motion.light.set(brightness=0.2)
        lights, poses = self.run_for(2)
        self.assertLess(lights[-1], 0.2)
        self.assertGreater(lights[-1], 0.1)
        self.assertGreater(np.ptp(poses[:, 1]), 20)

    def test_stays_on_if_a_task_crashes(self):
        self.motion.follow(lambda: 1 / 0)
        with self.assertLogs(level="ERROR"):
            lights, _ = self.run_for(5)
        self.assertEqual(self.motion.doing, "stopped")
        self.assertGreater(lights[-1], 0.4)


if __name__ == "__main__":
    unittest.main()
