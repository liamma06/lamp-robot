"""Commands and typed words, with a fake robot and a fake clock."""
import json
import sys
import unittest
from pathlib import Path
from unittest.mock import patch

import numpy as np

from test_rest import FakeClock, FakeRobot  # also puts robot/ on the path
import base
import motion
from actions import Actions
from controller import MotionController
from kinematics import fk
from look_at import aim_error
from poses import GESTURES, NOD, RESTING
from words import PHRASES, understand

sys.path.insert(0, str(Path(__file__).parent.parent / "sim"))
from pretend_ai import REPLIES, answer  # noqa: E402
from pretend_room import pretend_room  # noqa: E402


class TestActions(unittest.TestCase):
    def setUp(self):
        self.clock = FakeClock()
        for module in (base, motion):
            p = patch.object(module, "time", self.clock)
            p.start()
            self.addCleanup(p.stop)
        self.robot = FakeRobot(RESTING)
        self.robot.torque = False
        self.motion = MotionController(self.robot)
        self.actions = Actions(self.motion, pretend_room(lambda: 1))
        self.did = []  # (what it was doing, where it was) each time that changed

    def tick(self):
        self.motion.tick()
        self.clock.sleep(0.02)
        self.robot.read_joints()  # the fake servos move a bit on every read
        if not self.did or self.did[-1][0] != self.motion.doing:
            self.did.append((self.motion.doing, self.robot.goal))

    def do(self, commands):
        for _ in self.actions.start(commands):
            self.tick()

    def type(self, text):
        self.do(understand(text, self.actions.state()))

    def looks(self):
        """(degrees to the left of the person, degrees up)"""
        x, y, z = fk(self.robot.goal)[5][1][:, 0]
        return np.degrees(np.arctan2(-y, x)), np.degrees(np.arcsin(z))

    # ---- typed words ----

    def test_every_phrase_is_a_valid_command(self):
        for text in PHRASES:
            self.actions.start(understand(text, self.actions.state()))

    def test_brighter_keeps_the_warmth(self):
        self.type("warm light")
        self.type("Brighter!")
        self.assertEqual((self.motion.light.brightness, self.motion.light.warmth), (0.8, 1))
        self.type("brighter and brighter")
        self.assertEqual(self.motion.light.brightness, 1)  # stops at the top

    def test_look_goes_the_right_way(self):
        for text, left, up in (("look left", 40, 0), ("look right", -40, 0), ("look up", 0, 25), ("look down", 0, -40)):
            self.type(text)
            np.testing.assert_allclose(self.looks(), (left, up), atol=7, err_msg=text)

    def off_by(self, point):
        return np.degrees(aim_error(self.robot.goal, point))

    def test_looks_at_every_target(self):
        for text, name in (("look at the window", "window"), ("look at me", "me"), ("light my desk", "desk")):
            self.type(text)
            self.assertLess(self.off_by(self.actions.targets[name]()), 4, name)

    def test_targets_can_change_while_running(self):
        """like the camera would: find something new, see it move, lose it"""
        self.assertIsNone(understand("look at my book", self.actions.state()))
        book = {"at": (0.4, 0.2, 0.1)}
        self.actions.targets["book"] = lambda: book["at"]
        self.type("look at my book")
        self.assertLess(self.off_by(book["at"]), 4)

        book["at"] = (0.4, -0.2, 0.2)
        for _ in range(150):
            self.tick()
        self.assertLess(self.off_by(book["at"]), 4)  # followed it, without a new command

        book["at"] = None
        before = self.robot.goal
        for _ in range(50):
            self.tick()
        self.assertEqual(self.robot.goal, before)  # out of sight: stay still

    def test_new_gestures_work_by_name(self):
        with patch.dict(GESTURES, {"wiggle": NOD}):
            self.type("wake up and wiggle")
        self.assertIn("wiggle", [d for d, _ in self.did])

    def test_unknown_words(self):
        for text in ("make me a sandwich", "nod and make me a sandwich", "", "!"):
            self.assertIsNone(understand(text, self.actions.state()))

    # ---- commands ----

    def test_runs_in_order(self):
        self.do([["look", {"at": "me"}], ["gesture", {"name": "nod"}], ["look", {"left": 40}], ["sleep", {}]])
        doing = [d for d, _ in self.did]
        self.assertEqual(doing, ["waking", "follow", "nod", "follow", "hold", "going to sleep", "asleep"])
        nodding_at = self.did[2][1]
        self.assertLess(np.degrees(aim_error(nodding_at, self.actions.targets["me"]())), 5)  # it looked first, then nodded

    def test_one_bad_command_stops_all_of_them(self):
        for bad in (["fly", {}], ["look", {"at": "mars"}], ["look", {}], ["look", {"at": "me", "left": 10}],
                    ["look", {"left": 170}], ["look", {"left": "far"}], ["light", {"brightness": 3}],
                    ["light", {"brightness": float("nan")}], ["light", {"colour": "red"}], ["gesture", {}],
                    ["gesture", {"name": "backflip"}]):
            with self.assertRaises(ValueError, msg=bad):
                self.actions.start([["light", {"brightness": 0.1}], ["look", {"at": "me"}], bad])
        self.assertEqual(self.motion.light.brightness, 0.6)
        self.assertEqual(self.motion.doing, "asleep")

    def test_cant_nod_while_asleep(self):
        with self.assertRaises(RuntimeError):
            self.type("nod")

    def test_do_nothing(self):
        self.type("look at the desk")
        before = (self.actions.state(), self.robot.goal)
        self.do([["do_nothing", {}]])
        self.assertEqual((self.actions.state(), self.robot.goal), before)

    # ---- pretend AI ----

    def test_pretend_answers_all_run(self):
        for text in REPLIES:
            commands = json.loads(json.dumps(answer(text)))  # plain data, so it can be saved or sent
            self.do(commands)
        self.assertEqual(self.motion.doing, "asleep")  # the last one is good night


if __name__ == "__main__":
    unittest.main()
