"""Safety rule tests, no sim or servos needed. Run from the repo root:  python -m unittest discover tests"""
import sys
import unittest
import xml.etree.ElementTree as ET
from pathlib import Path

import numpy as np

ROOT = Path(__file__).parent.parent
sys.path.insert(0, str(ROOT / "robot"))

from limits import MAX_REACH, MAX_SPEED, MIN_HEIGHT, clamp, head_position, safe_pose  # noqa: E402

LIMITS = [(float(l.get("lower")), float(l.get("upper"))) for l in ET.parse(ROOT / "sim" / "lamp.urdf").iter("limit")]
C = np.radians([0, -20, 15, 0, 0, 0]).tolist()
DT = 0.02


def move(target, start=C, steps=500):
    """send the same target many times, return every pose on the way"""
    poses = [start]
    for _ in range(steps):
        poses.append(safe_pose(target, poses[-1], DT, LIMITS))
    return poses


class TestLimits(unittest.TestCase):
    def test_rejects_bad_values(self):
        for bad in (float("nan"), float("inf")):
            for joint in range(6):
                q = list(C)
                q[joint] = bad
                with self.assertRaises(ValueError):
                    safe_pose(q, C, DT, LIMITS)

    def test_rejects_degrees(self):
        with self.assertRaises(ValueError):
            safe_pose([0, -20, 15, 0, 0, 0], C, DT, LIMITS)

    def test_j3_folds_when_j2_leans_forward(self):
        q = clamp(np.radians([0, -120, 0, 0, 0, 0]), LIMITS)
        self.assertGreaterEqual(np.degrees(q[2]), 66)  # table in docs/robot-limits.md

    def test_j3_opens_fully_when_leaning_back(self):
        q = clamp(np.radians([0, 42, -38.9, 0, 0, 0]), LIMITS)
        self.assertAlmostEqual(np.degrees(q[2]), -30, places=2)

    def test_speed_cap(self):
        q = safe_pose([2.6, -0.5, 0.5, 0, 0, 0], C, DT, LIMITS)
        self.assertLessEqual(np.abs(np.subtract(q, C)).max(), MAX_SPEED * DT + 1e-9)

    def test_reaches_a_safe_target(self):
        target = np.radians([40, -10, 30, 0, 20, 0])
        np.testing.assert_allclose(move(target)[-1], target)

    def test_head_never_too_low(self):
        target = np.radians([0, -90, 20, 0, 0, 0])
        self.assertLess(head_position(clamp(target, LIMITS))[0], MIN_HEIGHT)  # the target really is too low
        self.assertGreaterEqual(min(head_position(q)[0] for q in move(target)), MIN_HEIGHT)

    def test_head_never_too_far(self):
        target = np.radians([0, -100, 95, 0, 0, 0])
        self.assertGreater(head_position(clamp(target, LIMITS))[1], MAX_REACH)  # the target really is too far
        self.assertLessEqual(max(head_position(q)[1] for q in move(target)), MAX_REACH)

    def test_can_leave_a_low_pose(self):
        low = clamp(np.radians([0, -90, 20, 0, 0, 0]), LIMITS)
        np.testing.assert_allclose(move(C, start=low)[-1], C)


if __name__ == "__main__":
    unittest.main()
