import os
import sys
import threading
import types
import unittest
from unittest.mock import patch

import cv2
import numpy as np

REPO_ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", ".."))
if REPO_ROOT not in sys.path:
    sys.path.insert(0, REPO_ROOT)

if "picamera2" not in sys.modules:
    fake_picamera2 = types.ModuleType("picamera2")
    fake_picamera2.Picamera2 = object
    sys.modules["picamera2"] = fake_picamera2

from src.vision import camera as camera_manager_module
from src.vision.camera import CameraManager


class CameraStreamGeneratorTests(unittest.TestCase):
    def make_manager(self):
        manager = CameraManager.__new__(CameraManager)
        manager.running = True
        manager.processed_frame = None
        manager.hsv_mask_frame = None
        manager.masked_frame = None
        manager.web_stream_mode = camera_manager_module.WEB_STREAM_MODE_NORMAL
        manager._frame_lock = threading.Lock()
        manager.local_preview_thread = None
        manager.local_preview_running = False
        manager.local_preview_window_name = "test preview"
        return manager

    def test_processed_stream_yields_jpeg_without_mutating_shared_frame(self):
        manager = self.make_manager()
        frame = np.zeros((80, 120, 3), dtype=np.uint8)
        manager.processed_frame = frame

        chunk = next(manager.gen_processed_frames())

        self.assertIn(b"Content-Type: image/jpeg", chunk)
        self.assertEqual(int(frame.sum()), 0)

    def test_main_web_stream_fps_is_capped_in_requested_range(self):
        # MAIN_STREAM_FPS reduced from 30 to 15 to save CPU/bandwidth on Pi
        self.assertEqual(camera_manager_module.MAIN_STREAM_FPS, 15)
        self.assertGreaterEqual(camera_manager_module.MAIN_STREAM_FPS, 1)
        self.assertLessEqual(camera_manager_module.MAIN_STREAM_FPS, 30)

    def test_camera_stream_feeds_picamera_frame_directly_to_detector(self):
        manager = self.make_manager()
        captured = np.array([[[10, 20, 30]]], dtype=np.uint8)
        manager.picam2 = type(
            "FakePicam",
            (),
            {"capture_array": lambda _self: captured.copy()},
        )()
        manager.target_color = "red"
        manager.target_found = False
        manager.target_dx = None
        manager.target_dy = None
        manager.target_color_detected = None
        manager.target_detection_meta = {"ellipse_fallback": False, "was_tracked": False}
        manager.target_was_tracked = False
        manager.target_ellipse_fallback = False
        manager.centering_threshold_percent = 5.0
        manager.centering_stable_frames_required = 2
        manager._centering_centered_frames = 0
        manager.centering_status = {}

        class FakeDetector:
            last_detection_meta = {"ellipse_fallback": False, "was_tracked": False}

            def __init__(self):
                self.frame = None
                self.target = None

            def detect(self, frame, target_color):
                self.frame = frame.copy()
                self.target = target_color
                manager.running = False
                return frame.copy(), np.zeros(frame.shape[:2], dtype=np.uint8), None, None, None, None

        fake = FakeDetector()
        manager.detector = fake

        with patch.object(camera_manager_module.time, "sleep"):
            manager._camera_stream_loop()

        # No RGB<->BGR swap should happen between capture and detector.
        self.assertEqual(fake.frame[0, 0].tolist(), [10, 20, 30])
        self.assertEqual(fake.target, "red")

    def test_camera_stream_records_detector_color_label(self):
        manager = self.make_manager()
        frame = np.zeros((80, 80, 3), dtype=np.uint8)
        mask = np.zeros((80, 80), dtype=np.uint8)
        cv2.circle(mask, (40, 40), 12, 255, -1)
        frame[mask > 0] = [0, 0, 255]
        manager.picam2 = type(
            "FakePicam",
            (),
            {"capture_array": lambda _self: frame.copy()},
        )()
        manager.target_color = "any"
        manager.target_found = False
        manager.target_dx = None
        manager.target_dy = None
        manager.target_color_detected = None
        manager.target_detection_meta = {"ellipse_fallback": False, "was_tracked": False}
        manager.target_was_tracked = False
        manager.target_ellipse_fallback = False
        manager.centering_threshold_percent = 5.0
        manager.centering_stable_frames_required = 2
        manager._centering_centered_frames = 0
        manager.centering_status = {}
        manager._detect_log_frame_counter = camera_manager_module.DETECT_LOG_EVERY_N_FRAMES - 1

        class FakeDetector:
            last_detection_meta = {"ellipse_fallback": False, "was_tracked": False}

            def detect(self, frame, _target):
                manager.running = False
                return frame.copy(), mask.copy(), 0.0, 0.0, (40, 40, 12), "red"

        class FakeLogger:
            def __init__(self):
                self.rows = []

            def log(self, **kwargs):
                self.rows.append(kwargs)

        manager.detector = FakeDetector()
        manager._detect_logger = FakeLogger()

        with patch.object(camera_manager_module.time, "sleep"):
            manager._camera_stream_loop()

        self.assertEqual(manager.target_color_detected, "red")
        self.assertEqual(manager._detect_logger.rows[0]["color"], "red")

    def test_mask_stream_yields_waiting_frame_when_mask_is_missing(self):
        manager = self.make_manager()

        chunk = next(manager.gen_hsv_frames())

        self.assertIn(b"Content-Type: image/jpeg", chunk)

    def test_web_stream_uses_masked_frame_when_enabled(self):
        manager = self.make_manager()
        manager.processed_frame = np.zeros((8, 8, 3), dtype=np.uint8)
        manager.masked_frame = np.full((8, 8, 3), 255, dtype=np.uint8)
        captured_frames = []

        def fake_encode(frame):
            captured_frames.append(frame.copy())
            return True, np.array([1], dtype=np.uint8)

        manager._encode_jpeg = fake_encode
        manager.set_web_stream_mode("masked")

        chunk = next(manager.gen_web_frames())

        self.assertIn(b"Content-Type: image/jpeg", chunk)
        self.assertEqual(int(captured_frames[0].sum()), int(manager.masked_frame.sum()))

    def test_masked_display_draws_detected_circle_on_black_white_mask(self):
        manager = self.make_manager()
        manager.target_color = "red"
        manager.target_found = True
        manager.target_dx = 0.0
        manager.target_dy = 0.0
        manager.target_color_detected = "red"
        manager.centering_threshold_percent = 5.0
        manager.centering_stable_frames_required = 2
        manager._centering_centered_frames = 0
        manager.centering_status = {
            "status": "not_centered",
            "success": False,
            "dx": 0.0,
            "dy": 0.0,
            "color": "red",
            "centered_frame_count": 0,
            "stable_frames_required": 2,
            "threshold_percent": 5.0,
        }
        mask = np.zeros((80, 80), dtype=np.uint8)

        frame = manager._build_masked_display_frame(
            mask,
            circle=(40, 40, 10),
            color="red",
            dx=0.0,
            dy=0.0,
            frame_shape=(80, 80, 3),
        )

        unique_values = set(np.unique(frame).tolist())
        self.assertTrue(unique_values.issubset({0, 255}))
        self.assertGreater(int(frame.sum()), 0)

    def test_local_preview_loop_displays_resized_processed_frame(self):
        manager = self.make_manager()
        manager.local_preview_running = True
        manager.processed_frame = np.zeros((800, 1600, 3), dtype=np.uint8)
        displayed_shapes = []

        def fake_imshow(_window_name, frame):
            displayed_shapes.append(frame.shape)

        with patch.object(camera_manager_module.cv2, "namedWindow"):
            with patch.object(camera_manager_module.cv2, "imshow", side_effect=fake_imshow):
                with patch.object(camera_manager_module.cv2, "waitKey", return_value=ord("q")):
                    with patch.object(camera_manager_module.cv2, "destroyWindow"):
                        manager._local_preview_loop("test preview", 1280, 640, 30)

        self.assertEqual(displayed_shapes, [(640, 1280, 3)])
        self.assertFalse(manager.local_preview_running)

    def test_start_local_preview_returns_none_when_highgui_backend_missing(self):
        manager = self.make_manager()

        with patch.object(manager, "_local_preview_display_available", return_value=True):
            with patch.object(
                camera_manager_module.cv2,
                "namedWindow",
                side_effect=camera_manager_module.cv2.error("missing GUI backend"),
            ):
                with patch.object(camera_manager_module.cv2, "destroyWindow"):
                    with patch.object(camera_manager_module.threading, "Thread") as thread_class:
                        preview_thread = manager.start_local_preview("test preview")

        self.assertIsNone(preview_thread)
        self.assertFalse(manager.local_preview_running)
        thread_class.assert_not_called()


if __name__ == "__main__":
    unittest.main()
