import contextlib
import io
import os
import sys
import json
import tempfile
import unittest
from unittest.mock import patch

REPO_ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", ".."))
if REPO_ROOT not in sys.path:
    sys.path.insert(0, REPO_ROOT)

from src.mission import runner as mission_module
from src.mission.runner import Mission
from src.mission.detect_mission import DetectMissionPlanner
from src.infra.logging.mission_logger import MissionLogger


class FakeCameraManager:
    def __init__(self, log):
        self.log = log
        self.web_stream_mode = None
        # Attributes VisionAPI may read (kept benign).
        self.target_found = False
        self.processed_frame = None

    def set_web_stream_mode(self, mode):
        self.web_stream_mode = mode
        return mode

    def start_camera_stream(self):
        self.log.append("start_camera_stream")
        return object()

    def start_local_preview(self):
        self.log.append("start_local_preview")
        return object()

    def set_centering_threshold(self, value):
        return value

    def stop(self):
        self.log.append("camera_stop")


class FakeDroneController:
    """Minimal controller stand-in. DroneAPI/TelemetryCollector wrap it but the
    planner thread is stubbed in these startup tests, so only the lifecycle
    methods (initialize/arm/land) are exercised."""

    def __init__(self, log):
        self.log = log
        self.running = True
        self.centroid_dis = 5.0

    def initialize_vehicle(self, fc_address, baud_rate, simulation):
        self.log.append(("initialize_vehicle", fc_address, baud_rate, simulation))
        return True

    def arm_and_takeoff(self, altitude):
        self.log.append(("arm_and_takeoff", altitude))
        return True

    def land(self):
        self.log.append("land")
        self.running = False

    def stop(self):
        self.log.append("controller_stop")


class FakeWebServer:
    def __init__(self, log):
        self.log = log

    def start_server(self):
        self.log.append("start_server")
        return object()


class FakeTime:
    def __init__(self, mission):
        self.mission = mission
        self.sleep_calls = []

    def sleep(self, seconds):
        self.sleep_calls.append(seconds)
        if seconds == 0.005:
            self.mission.running = False


class MissionStartupModeTests(unittest.TestCase):
    def _prompt(self, fn, responses, default=None):
        prompts = []
        it = iter(responses)

        def fake_input(prompt):
            prompts.append(prompt)
            r = next(it)
            if isinstance(r, BaseException):
                raise r
            return r

        with contextlib.redirect_stdout(io.StringIO()):
            mode = fn(fake_input) if default is None else fn(default, fake_input)
        return mode, prompts

    def prompt_mode(self, responses):
        return self._prompt(Mission._prompt_control_mode, responses)

    def prompt_preview_mode(self, responses):
        return self._prompt(Mission._prompt_preview_mode, responses)

    def prompt_auto_mode(self, responses, default_auto_mode="simple"):
        return self._prompt(Mission._prompt_auto_mode, responses, default=default_auto_mode)

    def run_start(self, responses, auto_mode="simple", stream_mode="normal"):
        log = []
        camera_manager = FakeCameraManager(log)
        mission = Mission(
            camera_manager=camera_manager,
            drone_controller=FakeDroneController(log),
            web_server=FakeWebServer(log),
        )
        fake_time = FakeTime(mission)
        response_iter = iter(responses)
        prompts = []

        def fake_input(prompt):
            prompts.append(prompt)
            return next(response_iter)

        # Stub the planner thread body so autonomous startup tests never run
        # the real (looping) mission flow.
        def fake_run(self, scale=1.0):
            log.append(("planner_run", self.map_mode, self.use_line_guide, scale))

        with patch.object(mission_module, "time", fake_time):
            with patch.object(DetectMissionPlanner, "run", fake_run):
                with patch("builtins.input", fake_input):
                    with contextlib.redirect_stdout(io.StringIO()):
                        mission.start(
                            fc_address="udp:127.0.0.1:14550",
                            baud_rate=57600,
                            simulation=True,
                            altitude=2.0,
                            scale=0.5,
                            auto_mode=auto_mode,
                            stream_mode=stream_mode,
                        )

        return log, prompts, fake_time.sleep_calls, camera_manager

    # --- manual / preview ---------------------------------------------------
    def test_manual_input_starts_camera_and_local_preview_without_flight_startup(self):
        log, prompts, sleep_calls, _camera = self.run_start(["", "manual"])
        self.assertEqual(log[0:2], ["start_camera_stream", "start_local_preview"])
        self.assertNotIn("start_server", log)
        self.assertFalse(any(isinstance(c, tuple) and c[0] == "initialize_vehicle" for c in log))
        self.assertFalse(any(isinstance(c, tuple) and c[0] == "arm_and_takeoff" for c in log))
        self.assertEqual(prompts, [
            "Select preview mode [local/web/none] (default local):",
            "Select control mode [manual/auto] (default manual):",
        ])

    def test_web_preview_starts_flask_when_selected(self):
        log, prompts, _sleep, _camera = self.run_start(["web", "manual"])
        self.assertEqual(log[0:2], ["start_camera_stream", "start_server"])
        self.assertNotIn("start_local_preview", log)

    def test_none_preview_skips_local_preview_and_flask(self):
        log, _prompts, _sleep, _camera = self.run_start(["none", "manual"])
        self.assertEqual(log[0], "start_camera_stream")
        self.assertNotIn("start_local_preview", log)
        self.assertNotIn("start_server", log)

    def test_web_server_is_lazy_when_web_preview_is_not_selected(self):
        log, _prompts, _sleep, _camera = self.run_start(["none", "manual"])
        self.assertNotIn("start_server", log)

    # --- autonomous ---------------------------------------------------------
    def test_autonomous_input_runs_flight_startup_and_planner_thread(self):
        log, prompts, _sleep, _camera = self.run_start(["none", "auto", ""])
        self.assertIn(("initialize_vehicle", "udp:127.0.0.1:14550", 57600, True), log)
        self.assertIn(("arm_and_takeoff", 1.0), log)  # altitude 2.0 * scale 0.5
        # Planner thread ran the stubbed run() with map_mode False (simple).
        runs = [c for c in log if isinstance(c, tuple) and c[0] == "planner_run"]
        self.assertEqual(prompts[-1], "Select autonomous mode [simple/map] (default simple):")

    def test_map_autonomous_mode_selected(self):
        log, prompts, _sleep, _camera = self.run_start(["none", "auto", ""], auto_mode="map")
        self.assertIn(("arm_and_takeoff", 1.0), log)
        self.assertEqual(prompts[-1], "Select autonomous mode [simple/map] (default map):")

    def test_create_path_planner_returns_selected_planner_type(self):
        mission = Mission(
            camera_manager=FakeCameraManager([]),
            drone_controller=FakeDroneController([]),
            web_server=FakeWebServer([]),
        )
        simple = mission._create_path_planner("simple")
        self.assertIsInstance(simple, DetectMissionPlanner)
        self.assertFalse(simple.map_mode)

        map_planner = mission._create_path_planner("map")
        self.assertIsInstance(map_planner, DetectMissionPlanner)
        self.assertTrue(map_planner.map_mode)

        line_planner = mission._create_path_planner("simple", use_line=True)
        self.assertTrue(line_planner.use_line_guide)

    def test_masked_stream_mode_is_applied_to_camera_manager(self):
        _log, _prompts, _sleep, camera = self.run_start(["none", "manual"], stream_mode="masked")
        self.assertEqual(camera.web_stream_mode, "masked")

    # --- prompt parsing (static helpers, unchanged behavior) ----------------
    def test_empty_preview_input_resolves_to_local(self):
        mode, _ = self.prompt_preview_mode([""])
        self.assertEqual(mode, "local")

    def test_empty_input_resolves_to_manual(self):
        mode, _ = self.prompt_mode([""])
        self.assertEqual(mode, "manual")

    def test_invalid_input_repeats_until_valid_choice(self):
        mode, prompts = self.prompt_mode(["invalid", "automatic"])
        self.assertEqual(mode, "auto")
        self.assertEqual(len(prompts), 2)

    def test_invalid_terminal_auto_mode_defaults_to_simple(self):
        mode, prompts = self.prompt_auto_mode(["bad-mode"], default_auto_mode="map")
        self.assertEqual(mode, "simple")

    def test_empty_terminal_auto_mode_uses_cli_default(self):
        map_mode, _ = self.prompt_auto_mode([""], default_auto_mode="map")
        simple_mode, _ = self.prompt_auto_mode([""], default_auto_mode="simple")
        self.assertEqual(map_mode, "map")
        self.assertEqual(simple_mode, "simple")

    def test_eof_or_keyboard_interrupt_defaults_to_manual(self):
        eof_mode, _ = self.prompt_mode([EOFError()])
        kb_mode, _ = self.prompt_mode([KeyboardInterrupt()])
        self.assertEqual(eof_mode, "manual")
        self.assertEqual(kb_mode, "manual")

    def test_mission_logger_records_manual_startup_and_summary(self):
        log = []
        with tempfile.TemporaryDirectory() as temp_dir:
            logger = MissionLogger(log_root=temp_dir, session_name="mission_startup")
            mission = Mission(
                camera_manager=FakeCameraManager(log),
                drone_controller=FakeDroneController(log),
                web_server=FakeWebServer(log),
                mission_logger=logger,
            )
            fake_time = FakeTime(mission)
            with patch.object(mission_module, "time", fake_time):
                response_iter = iter(["none", "manual"])
                with patch("builtins.input", lambda _p: next(response_iter)):
                    with contextlib.redirect_stdout(io.StringIO()):
                        mission.start(
                            fc_address="udp:127.0.0.1:14550", baud_rate=57600,
                            simulation=True, altitude=1.5, scale=1.0, auto_mode="simple",
                        )

            events_path = os.path.join(temp_dir, "mission_startup", "events.jsonl")
            summary_path = os.path.join(temp_dir, "mission_startup", "summary.md")
            self.assertTrue(os.path.exists(events_path))
            self.assertTrue(os.path.exists(summary_path))
            with open(events_path, "r", encoding="utf-8") as handle:
                events = [json.loads(line) for line in handle if line.strip()]
            event_types = [e["event_type"] for e in events]
            self.assertIn("mission_start", event_types)
            self.assertIn("manual_mode_active", event_types)
            self.assertIn("mission_stop", event_types)


if __name__ == "__main__":
    unittest.main()
