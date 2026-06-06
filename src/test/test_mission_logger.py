import json
import os
import tempfile
import unittest
import contextlib
import io
from datetime import datetime as RealDateTime, timezone
from types import SimpleNamespace
from unittest.mock import patch

import src.infra.logging.mission_logger as mission_logger_module
from src.infra.logging.mission_logger import MissionLogger


class FixedDateTime:
    fixed_now = RealDateTime(2026, 6, 18, 2, 54, 12, 345678, tzinfo=timezone.utc)

    @classmethod
    def now(cls, tz=None):
        if tz is None:
            return cls.fixed_now.replace(tzinfo=None)
        return cls.fixed_now.astimezone(tz)


class MissionLoggerTests(unittest.TestCase):
    def test_creates_jsonl_events_and_summary(self):
        with tempfile.TemporaryDirectory() as temp_dir:
            logger = MissionLogger(log_root=temp_dir, session_name="test_mission")
            logger.start_session({"mode": "simple", "altitude": 1.5})
            logger.event("planner_stage", "takeoff wait", data={"stage": "TAKEOFF_WAIT"})
            logger.finish_session("finished", "unit test complete")
            logger.close()

            events_path = os.path.join(temp_dir, "test_mission", "events.jsonl")
            summary_path = os.path.join(temp_dir, "test_mission", "summary.md")

            self.assertTrue(os.path.exists(events_path))
            self.assertTrue(os.path.exists(summary_path))
            self.assertEqual(os.path.basename(logger.session_dir), "test_mission")

            with open(events_path, "r", encoding="utf-8") as handle:
                events = [json.loads(line) for line in handle if line.strip()]

            self.assertGreaterEqual(len(events), 3)
            self.assertEqual(events[0]["event_type"], "session_start")
            self.assertEqual(events[0]["event_id"], 1)
            self.assertEqual(events[0]["event_label"], "event1")
            expected_event_ids = list(range(1, len(events) + 1))
            expected_event_labels = [f"event{idx}" for idx in expected_event_ids]
            self.assertEqual([event["event_id"] for event in events], expected_event_ids)
            self.assertEqual([event["event_label"] for event in events], expected_event_labels)
            # Per-event wall-clock timestamps were removed; only monotonic
            # elapsed_s should remain so events stay consistent if the Pi
            # clock drifts or NTP-syncs mid-mission.
            self.assertFalse(any("timestamp_utc" in event for event in events))
            self.assertFalse(any("timestamp_local" in event for event in events))
            self.assertIn("elapsed_s", events[0])
            self.assertEqual(events[1]["event_type"], "planner_stage")
            self.assertEqual(events[1]["data"]["stage"], "TAKEOFF_WAIT")

            with open(summary_path, "r", encoding="utf-8") as handle:
                summary = handle.read()
            self.assertIn("# Mission Summary", summary)
            self.assertIn("unit test complete", summary)
            self.assertIn("- event2 |", summary)

    def test_default_session_name_uses_local_date_mission_number_and_time(self):
        with tempfile.TemporaryDirectory() as temp_dir:
            with patch.object(mission_logger_module, "datetime", FixedDateTime):
                logger = MissionLogger(log_root=temp_dir)
                logger.start_session()
                logger.close()

            self.assertEqual(
                os.path.basename(logger.session_dir),
                "20260618_mission_1_0954",
            )
            self.assertTrue(os.path.exists(os.path.join(logger.session_dir, "events.jsonl")))

    def test_default_session_number_increments_for_same_local_date(self):
        with tempfile.TemporaryDirectory() as temp_dir:
            os.makedirs(os.path.join(temp_dir, "20260618_mission_1_0800"))
            os.makedirs(os.path.join(temp_dir, "20260618_mission_3_0900"))
            os.makedirs(os.path.join(temp_dir, "mission_20260618_070000"))
            os.makedirs(os.path.join(temp_dir, "20260617_mission_9_0954"))
            os.makedirs(os.path.join(temp_dir, "detect_20260618_095400"))

            with patch.object(mission_logger_module, "datetime", FixedDateTime):
                logger = MissionLogger(log_root=temp_dir)
                logger.start_session()
                logger.close()

            self.assertEqual(
                os.path.basename(logger.session_dir),
                "20260618_mission_4_0954",
            )

    def test_default_session_number_resets_for_new_local_date(self):
        with tempfile.TemporaryDirectory() as temp_dir:
            os.makedirs(os.path.join(temp_dir, "20260617_mission_9_0954"))
            os.makedirs(os.path.join(temp_dir, "mission_20260617_070000"))

            with patch.object(mission_logger_module, "datetime", FixedDateTime):
                logger = MissionLogger(log_root=temp_dir)
                logger.start_session()
                logger.close()

            self.assertEqual(
                os.path.basename(logger.session_dir),
                "20260618_mission_1_0954",
            )

    def test_rounds_event_numbers_and_uses_millisecond_timestamps(self):
        with tempfile.TemporaryDirectory() as temp_dir:
            with patch.object(mission_logger_module, "datetime", FixedDateTime):
                logger = MissionLogger(log_root=temp_dir, session_name="test_mission")
                logger.start_session({"altitude": 1.23456})
                logger.event(
                    "custom",
                    data={
                        "value": 123.45678,
                        "nested": {"negative": -2.98765},
                        "list": [0.3333333, True, 2],
                    },
                )
                logger.close()

            events_path = os.path.join(temp_dir, "test_mission", "events.jsonl")
            with open(events_path, "r", encoding="utf-8") as handle:
                events = [json.loads(line) for line in handle if line.strip()]

            start_event = next(event for event in events if event["event_type"] == "session_start")
            custom_event = next(event for event in events if event["event_type"] == "custom")

            self.assertEqual(start_event["data"]["metadata"]["altitude"], 1.235)
            self.assertEqual(custom_event["data"]["value"], 123.457)
            self.assertEqual(custom_event["data"]["nested"]["negative"], -2.988)
            self.assertEqual(custom_event["data"]["list"], [0.333, True, 2])
            self.assertNotIn("timestamp_utc", custom_event)
            self.assertNotIn("timestamp_local", custom_event)
            self.assertEqual(custom_event["elapsed_s"], round(custom_event["elapsed_s"], 3))

    def test_safely_stringifies_non_json_values(self):
        with tempfile.TemporaryDirectory() as temp_dir:
            logger = MissionLogger(log_root=temp_dir, session_name="test_mission")
            logger.start_session()
            logger.event("custom", data={"object": SimpleNamespace(value=1)})
            logger.close()

            events_path = os.path.join(temp_dir, "test_mission", "events.jsonl")
            with open(events_path, "r", encoding="utf-8") as handle:
                events = [json.loads(line) for line in handle if line.strip()]

            custom_event = next(event for event in events if event["event_type"] == "custom")
            self.assertIsInstance(custom_event["data"]["object"], str)

    def test_logging_failure_does_not_raise(self):
        with tempfile.NamedTemporaryFile() as temp_file:
            logger = MissionLogger(log_root=temp_file.name, session_name="blocked")
            with contextlib.redirect_stdout(io.StringIO()):
                logger.start_session({"mode": "simple"})
                logger.event("after_failure", "should not raise")
                logger.finish_session("failed", "blocked path")
                logger.close()

    def test_snapshot_captures_vehicle_controller_and_camera_fields(self):
        with tempfile.TemporaryDirectory() as temp_dir:
            logger = MissionLogger(log_root=temp_dir, session_name="test_mission")
            vehicle = SimpleNamespace(
                STATE="auto",
                current_action="search",
                vehicle=SimpleNamespace(armed=True, _ekf_predposhorizrel=True),
                _get_mode_name=lambda: "GUIDED",
                _get_system_status=lambda: "ACTIVE",
                _get_rangefinder_raw=lambda: 1.4,
                _get_global_relative_alt=lambda: 1.5,
                _get_global_alt=lambda: 10.0,
                _get_local_down=lambda: -1.5,
                _get_velocity=lambda: [0.1, 0.2, 0.0],
                _get_yaw_angle=lambda: 0.0,
                get_local_position_ned=lambda: {
                    "message_type": "LOCAL_POSITION_NED",
                    "time_boot_ms": 1000,
                    "vx": 0.3,
                    "vy": 0.4,
                    "age_s": 0.1,
                },
                get_planner_body_velocity=lambda: (0.2, 0.1),
                get_planner_velocity_source=lambda: "local_position_ned",
                _get_optical_flow_quality=lambda: 255,
                get_optical_flow_sample=lambda: {
                    "message_type": "OPTICAL_FLOW",
                    "quality": 255,
                    "flow_comp_m_x": 0.1,
                    "flow_comp_m_y": -0.1,
                    "age_s": 0.2,
                },
            )
            controller = SimpleNamespace(position_now=[0.1, 0.2], running=True, takeoff_target_height=1.5)
            camera = SimpleNamespace(
                target_found=True,
                target_dx=2.0,
                target_dy=-3.0,
                target_color="any",
                target_color_detected="red",
                width=640,
                height=640,
                processed_frame=object(),
            )

            logger.start_session()
            logger.snapshot("status_snapshot", vehicle=vehicle, controller=controller, camera_manager=camera)
            logger.close()

            events_path = os.path.join(temp_dir, "test_mission", "events.jsonl")
            with open(events_path, "r", encoding="utf-8") as handle:
                events = [json.loads(line) for line in handle if line.strip()]

            snapshot = next(event for event in events if event["event_type"] == "status_snapshot")
            self.assertEqual(snapshot["data"]["mode"], "GUIDED")
            self.assertEqual(snapshot["data"]["rangefinder"], 1.4)
            self.assertEqual(snapshot["data"]["local_position_ned"]["time_boot_ms"], 1000)
            self.assertEqual(snapshot["data"]["planner_velocity_source"], "local_position_ned")
            self.assertEqual(snapshot["data"]["optical_flow_sample"]["message_type"], "OPTICAL_FLOW")
            self.assertEqual(snapshot["data"]["planner_position"], [0.1, 0.2])
            self.assertEqual(snapshot["data"]["target_color_detected"], "red")


if __name__ == "__main__":
    unittest.main()
