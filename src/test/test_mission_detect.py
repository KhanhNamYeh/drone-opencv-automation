"""End-to-end Mission-layer tests using fakes (no Pixhawk / picamera2).

Drives DetectMissionPlanner through FakeVisionAPI + FakeDroneAPI to prove the
gateway migration preserves the simple-mode flow: Mission A (threshold) ->
Mission B (search -> acquire -> center -> servo drop) -> Mission C (line ->
land). ``time.sleep`` is patched out so the loops run instantly.
"""

import os
import sys
import unittest
from unittest.mock import patch

sys.path.insert(0, os.path.abspath(os.path.join(os.path.dirname(__file__), "..", "..")))

from src.mission.detect_mission import DetectMissionPlanner
from src.mission.high_level_command import CommandKind
from src.vision.api import LineReport, TargetReport, TargetState, ThresholdReport
from src.test.fakes import FakeDroneAPI, FakeVisionAPI


def _centered_red():
    return TargetReport(TargetState.TRACKING, 1.0, 1.0, "red", 1.0, 0.0, 0.0, True)


class SimpleCycleTests(unittest.TestCase):
    def setUp(self):
        self._sleep = patch("time.sleep", lambda *a, **k: None)
        self._sleep.start()

    def tearDown(self):
        self._sleep.stop()

    def _planner(self, vision, drone):
        return DetectMissionPlanner(
            vision, drone, logger=None,
            mission_circle=["red"], land_trigger_percent={"red": 20.0},
            servo_drop_hover_s=0.0, use_line_guide=False, map_mode=False,
            centroid_dis=5.0,
        )

    def test_center_on_current_color_lands_when_centered(self):
        vision = FakeVisionAPI(target_reports=[_centered_red()])
        drone = FakeDroneAPI()
        planner = self._planner(vision, drone)
        self.assertTrue(planner._center_on_current_color("red"))
        # Centering issued at least one target-centering command + a stop.
        centering_cmds = [c for c in drone.commands
                          if c.kind == CommandKind.MOVE_BODY_VELOCITY and c.target_centering]
        self.assertTrue(centering_cmds)

    def test_single_color_cycle_acquires_and_centers(self):
        vision = FakeVisionAPI(target_reports=[_centered_red()])
        drone = FakeDroneAPI()
        planner = self._planner(vision, drone)
        self.assertTrue(planner._run_single_color_cycle("red", 1.0))

    def test_full_run_drops_servo_and_lands(self):
        vision = FakeVisionAPI(
            target_reports=[_centered_red()],
            threshold_reports=[ThresholdReport(True, (320, 320, 50, 10000, 0.9))],
            line_reports=[
                LineReport(True, 0.0, 100, 640),        # Mission C: line found
                LineReport(False, None, None, 640),     # then vanishes...
                LineReport(False, None, None, 640),
                LineReport(False, None, None, 640),
                LineReport(False, None, None, 640),
                LineReport(False, None, None, 640),
                LineReport(False, None, None, 640),
            ],
        )
        drone = FakeDroneAPI()
        planner = self._planner(vision, drone)
        planner.run(scale=1.0)

        self.assertEqual(planner.servo_drops_completed, 1)
        self.assertIn(CommandKind.SERVO_DROP, drone.command_kinds())
        self.assertIn(CommandKind.LAND, drone.command_kinds())
        self.assertFalse(drone.is_running())


if __name__ == "__main__":
    unittest.main()
