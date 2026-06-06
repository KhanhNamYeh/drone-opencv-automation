import os
import sys
import unittest

import cv2
import numpy as np

REPO_ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", ".."))
if REPO_ROOT not in sys.path:
    sys.path.insert(0, REPO_ROOT)

from src.vision.detectors.circle import CircleDetector


def make_frame(color_bgr, center=(320, 320), radius=80):
    frame = np.zeros((640, 640, 3), dtype=np.uint8)
    cv2.circle(frame, center, radius, color_bgr, -1)
    return frame


def make_ellipse_frame(color_bgr, center=(320, 320), axes=(80, 54)):
    frame = np.zeros((640, 640, 3), dtype=np.uint8)
    cv2.ellipse(frame, center, axes, 30, 0, 360, color_bgr, -1)
    return frame


class CircleDetectorTests(unittest.TestCase):
    def _assert_detects(self, color_name, color_bgr, target="any"):
        detector = CircleDetector()
        _frame, mask, dx, dy, circle, detected = detector.detect(make_frame(color_bgr), target)

        self.assertEqual(detected, color_name)
        self.assertIsNotNone(mask)
        self.assertIsNotNone(circle)
        self.assertAlmostEqual(dx, 0.0, delta=1.0)
        self.assertAlmostEqual(dy, 0.0, delta=1.0)

    def test_detects_supported_colors_in_any_mode(self):
        for name, bgr in (("red", (0, 0, 255)), ("blue", (255, 0, 0)), ("yellow", (0, 255, 255))):
            with self.subTest(color=name):
                self._assert_detects(name, bgr)

    def test_detects_red_when_targeted(self):
        self._assert_detects("red", (0, 0, 255), target="red")

    def test_targeted_color_ignores_other_colors(self):
        detector = CircleDetector()
        _frame, _mask, _dx, _dy, circle, detected = detector.detect(make_frame((0, 0, 255)), "blue")

        self.assertIsNone(circle)
        self.assertIsNone(detected)

    def test_current_detection_beats_stale_tracked_color(self):
        detector = CircleDetector()
        _frame, _mask, _dx, _dy, _circle, first = detector.detect(make_frame((255, 0, 0), radius=95))
        self.assertEqual(first, "blue")

        _frame, _mask, _dx, _dy, _circle, second = detector.detect(make_frame((0, 0, 255), radius=45))
        self.assertEqual(second, "red")
        self.assertFalse(detector.last_detection_meta["was_tracked"])

    def test_rejects_non_circular_region(self):
        detector = CircleDetector()
        frame = np.zeros((640, 640, 3), dtype=np.uint8)
        cv2.rectangle(frame, (180, 285), (460, 355), (0, 0, 255), -1)

        _frame, _mask, dx, dy, circle, detected = detector.detect(frame)

        self.assertIsNone(circle)
        self.assertIsNone(detected)
        self.assertIsNone(dx)
        self.assertIsNone(dy)

    def test_detects_tilted_circle(self):
        detector = CircleDetector()
        _frame, _mask, _dx, _dy, circle, detected = detector.detect(make_ellipse_frame((0, 0, 255)))

        self.assertEqual(detected, "red")
        self.assertIsNotNone(circle)

    def test_rejects_very_flat_ellipse(self):
        detector = CircleDetector()
        frame = make_ellipse_frame((0, 0, 255), axes=(80, 30))
        _frame, _mask, _dx, _dy, circle, detected = detector.detect(frame)

        self.assertIsNone(circle)
        self.assertIsNone(detected)


if __name__ == "__main__":
    unittest.main()
