"""Pure centering-logic tests (run on any PC -- no hardware)."""

import os
import sys
import unittest

sys.path.insert(0, os.path.abspath(os.path.join(os.path.dirname(__file__), "..", "..")))

from src.mission import centering


class EvaluateCenteringStatusTests(unittest.TestCase):
    def test_no_target(self):
        s = centering.evaluate_centering_status(False, None, None)
        self.assertEqual(s["status"], "no_target")
        self.assertFalse(s["success"])

    def test_inside_threshold_counts_up(self):
        s = centering.evaluate_centering_status(True, 1.0, 1.0, threshold_percent=5.0,
                                                stable_frames_required=2, centered_frame_count=1)
        self.assertEqual(s["centered_frame_count"], 2)
        self.assertTrue(s["success"])

    def test_schmitt_hysteresis_holds_count(self):
        # Inside release band (>= threshold but < 1.5x) holds prior count.
        s = centering.evaluate_centering_status(True, 6.0, 0.0, threshold_percent=5.0,
                                                stable_frames_required=2, centered_frame_count=2)
        self.assertEqual(s["centered_frame_count"], 2)

    def test_outside_release_resets(self):
        s = centering.evaluate_centering_status(True, 50.0, 0.0, threshold_percent=5.0,
                                                stable_frames_required=2, centered_frame_count=2)
        self.assertEqual(s["centered_frame_count"], 0)


class ComputeCorrectionTests(unittest.TestCase):
    def test_deadband_zeroes_small_offset(self):
        cx, cy = centering.compute_correction(0.1, 0.1, threshold_percent=5.0)
        self.assertEqual((cx, cy), (0.0, 0.0))

    def test_sign_follows_offset(self):
        cx, _ = centering.compute_correction(50.0, 0.0, threshold_percent=5.0)
        self.assertGreater(cx, 0.0)
        cx2, _ = centering.compute_correction(-50.0, 0.0, threshold_percent=5.0)
        self.assertLess(cx2, 0.0)

    def test_clamped_to_input_limit(self):
        cx, _ = centering.compute_correction(100.0, 0.0, threshold_percent=5.0,
                                             pid_input_limit=2.0)
        self.assertLessEqual(abs(cx), 2.0)


class StreamingStepTests(unittest.TestCase):
    def test_lands_after_required_consecutive_fresh(self):
        state = {}
        d1 = centering.streaming_step(1.0, 1.0, False, 5.0, state, land_trigger_percent=20.0)
        self.assertEqual(d1["action"], centering.ACT_HOLD)  # 1st fresh in-zone
        d2 = centering.streaming_step(1.0, 1.0, False, 5.0, state, land_trigger_percent=20.0)
        self.assertEqual(d2["action"], centering.ACT_LAND)  # 2nd -> land

    def test_tracked_in_zone_holds_without_landing(self):
        state = {}
        for _ in range(5):
            d = centering.streaming_step(1.0, 1.0, True, 5.0, state, land_trigger_percent=20.0)
            self.assertEqual(d["action"], centering.ACT_HOLD)

    def test_outside_zone_corrects(self):
        d = centering.streaming_step(50.0, 0.0, False, 5.0, {}, land_trigger_percent=20.0)
        self.assertEqual(d["action"], centering.ACT_CORRECT)
        self.assertIn("command", d)

    def test_budget_exhaustion_aborts(self):
        from src.mission.config import (STRATEGY2_MAX_TICKS_PER_OUTER,
                                        STRATEGY2_EXTRA_TICKS)
        state = {"tick_count": STRATEGY2_MAX_TICKS_PER_OUTER + STRATEGY2_EXTRA_TICKS}
        d = centering.streaming_step(50.0, 0.0, False, 5.0, state, land_trigger_percent=20.0)
        self.assertEqual(d["action"], centering.ACT_ABORT_LAND)


if __name__ == "__main__":
    unittest.main()
