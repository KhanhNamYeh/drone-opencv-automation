import logging
import os
import sys
import unittest
from unittest.mock import patch

REPO_ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", ".."))
if REPO_ROOT not in sys.path:
    sys.path.insert(0, REPO_ROOT)

from src.config.centering import DEFAULT_CENTERING_THRESHOLD_PERCENT
from src.ui.access_log_filters import (
    CenteringStatusAccessLogFilter,
    suppress_centering_status_access_logs,
)

from src.vision.api import VisionAPI

try:
    from src.ui.web_server import WebServer
    WEB_SERVER_IMPORT_ERROR = None
except ModuleNotFoundError as exc:
    WebServer = None
    WEB_SERVER_IMPORT_ERROR = exc


class AccessLogFilterTests(unittest.TestCase):
    def make_record(self, message):
        return logging.LogRecord(
            name="werkzeug",
            level=logging.INFO,
            pathname=__file__,
            lineno=1,
            msg=message,
            args=(),
            exc_info=None,
        )

    def test_centering_status_filter_suppresses_only_polling_route(self):
        log_filter = CenteringStatusAccessLogFilter()

        self.assertFalse(log_filter.filter(self.make_record("GET /centering_status HTTP/1.1")))
        self.assertTrue(log_filter.filter(self.make_record("GET /video_feed HTTP/1.1")))

    def test_suppress_centering_status_access_logs_is_idempotent(self):
        logger = logging.getLogger("werkzeug")
        original_filters = list(logger.filters)
        had_flag = hasattr(logger, "_centering_status_filter_installed")
        original_flag = getattr(logger, "_centering_status_filter_installed", None)

        try:
            if hasattr(logger, "_centering_status_filter_installed"):
                delattr(logger, "_centering_status_filter_installed")
            logger.filters = []

            suppress_centering_status_access_logs()
            suppress_centering_status_access_logs()

            installed_filters = [
                item for item in logger.filters
                if isinstance(item, CenteringStatusAccessLogFilter)
            ]
            self.assertEqual(len(installed_filters), 1)
        finally:
            logger.filters = original_filters
            if had_flag:
                logger._centering_status_filter_installed = original_flag
            elif hasattr(logger, "_centering_status_filter_installed"):
                delattr(logger, "_centering_status_filter_installed")


class FakeCameraManager:
    def __init__(self):
        self.target_colors = []
        self.thresholds = []
        self.status = {
            "status": "centered",
            "success": True,
            "dx": 1.0,
            "dy": -2.0,
            "color": "red",
            "centered_frame_count": 2,
            "stable_frames_required": 2,
            "threshold_percent": 5.0,
        }

    def set_centering_threshold(self, threshold_percent):
        self.thresholds.append(threshold_percent)

    def get_centering_status(self):
        return dict(self.status)

    def set_target_color(self, color):
        self.target_colors.append(color)

    def gen_processed_frames(self):
        yield b""

    def gen_hsv_frames(self):
        yield b""


class FakeDroneAPI:
    def __init__(self):
        self.commands = []

    def command(self, cmd):
        self.commands.append(cmd)
        return True


@unittest.skipIf(WebServer is None, f"Flask web dependencies unavailable: {WEB_SERVER_IMPORT_ERROR}")
class WebServerRoutesTests(unittest.TestCase):
    def make_server(self, camera_manager, drone_api=None):
        return WebServer(VisionAPI(camera_manager), drone_api)

    def test_centering_status_route_returns_camera_status(self):
        camera = FakeCameraManager()

        server = self.make_server(camera, FakeDroneAPI())
        response = server.app.test_client().get("/centering_status")

        self.assertEqual(response.status_code, 200)
        self.assertEqual(response.get_json(), camera.status)

    def test_centering_status_route_fallback_is_no_target(self):
        camera = object()

        server = self.make_server(camera)
        response = server.app.test_client().get("/centering_status")
        data = response.get_json()

        self.assertEqual(response.status_code, 200)
        self.assertEqual(data["status"], "no_target")
        self.assertFalse(data["success"])
        self.assertEqual(data["threshold_percent"], DEFAULT_CENTERING_THRESHOLD_PERCENT)

    def test_change_target_route_updates_camera_target_color(self):
        camera = FakeCameraManager()

        server = self.make_server(camera)
        response = server.app.test_client().get("/change_target/blue")

        self.assertEqual(response.status_code, 200)
        self.assertEqual(response.get_json(), {"status": "success", "new_color": "blue"})
        self.assertEqual(camera.target_colors, ["blue"])


if __name__ == "__main__":
    unittest.main()
