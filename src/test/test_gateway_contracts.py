"""Tests for the gateway contracts + velocity filter (pure, PC-runnable)."""

import os
import sys
import unittest

sys.path.insert(0, os.path.abspath(os.path.join(os.path.dirname(__file__), "..", "..")))

from src.drone.velocity_filter import MovingAverageFilter
from src.mission.high_level_command import (CommandKind, HighLevelCommand, hover,
                                            land, move_body_velocity, servo_drop,
                                            takeoff)
from src.vision.api import TargetReport, TargetState


class MovingAverageFilterTests(unittest.TestCase):
    def test_empty_is_zero(self):
        self.assertEqual(MovingAverageFilter(3).value(), 0)

    def test_running_mean_and_maxlen(self):
        f = MovingAverageFilter(3)
        for v in (1, 2, 3, 4):  # window keeps last 3 -> mean(2,3,4)
            f.append(v)
        self.assertAlmostEqual(f.value(), 3.0)

    def test_clear(self):
        f = MovingAverageFilter(3)
        f.append(5)
        f.clear()
        self.assertEqual(f.value(), 0)


class HighLevelCommandTests(unittest.TestCase):
    def test_constructors_set_kind(self):
        self.assertEqual(takeoff(2.0).kind, CommandKind.TAKEOFF)
        self.assertEqual(land().kind, CommandKind.LAND)
        self.assertEqual(hover(1.0).kind, CommandKind.HOVER)
        self.assertEqual(servo_drop().kind, CommandKind.SERVO_DROP)

    def test_move_centering_flags(self):
        c = move_body_velocity(0.0, 0.0, target_centering=True, clear_history=True)
        self.assertEqual(c.kind, CommandKind.MOVE_BODY_VELOCITY)
        self.assertTrue(c.target_centering)
        self.assertTrue(c.clear_history)

    def test_frozen(self):
        c = takeoff(2.0)
        with self.assertRaises(Exception):
            c.altitude_m = 3.0


class TargetReportTests(unittest.TestCase):
    def test_frozen_dataclass(self):
        r = TargetReport(TargetState.TRACKING, 1.0, 2.0, "red", 1.0, 0.0, 0.0, True)
        with self.assertRaises(Exception):
            r.dx_percent = 9.0


if __name__ == "__main__":
    unittest.main()
