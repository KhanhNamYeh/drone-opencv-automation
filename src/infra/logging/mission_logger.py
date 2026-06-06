import json
import os
import re
import threading
import time
from datetime import datetime, timedelta, timezone


DEFAULT_LOG_ROOT = "logs"
MAX_SUMMARY_TIMELINE_EVENTS = 200
GMT_PLUS_7 = timezone(timedelta(hours=7))
FLOAT_DECIMAL_PLACES = 3
MISSION_SESSION_PATTERN = re.compile(r"^(?P<date>\d{8})_mission_(?P<number>\d+)_(?P<time>\d{4})$")
LEGACY_MISSION_SESSION_PATTERN = re.compile(r"^mission_(?P<date>\d{8})_\d{6}$")


class MissionLogger:
    """Best-effort structured mission logger for post-flight diagnosis."""

    def __init__(self, log_root=DEFAULT_LOG_ROOT, session_name=None, enabled=True):
        self.log_root = log_root
        self.session_name = session_name
        self.enabled = enabled
        self.session_dir = None
        self.events_path = None
        self.summary_path = None
        self._event_file = None
        self._start_monotonic = None
        self._metadata = {}
        self._events = []
        self._event_count = 0
        self._closed = False
        self._warning_printed = False
        self._lock = threading.RLock()

    def start_session(self, metadata=None):
        if not self.enabled:
            return

        with self._lock:
            if self._event_file is not None:
                return

            try:
                self._start_monotonic = time.monotonic()
                self._event_count = 0
                session_name = self.session_name or self._default_session_name()
                self.session_name = session_name
                self.session_dir = os.path.abspath(os.path.join(self.log_root, session_name))
                os.makedirs(self.session_dir, exist_ok=True)
                self.events_path = os.path.join(self.session_dir, "events.jsonl")
                self.summary_path = os.path.join(self.session_dir, "summary.md")
                self._event_file = open(self.events_path, "a", encoding="utf-8")
                self._metadata = self._sanitize(metadata or {})
            except Exception as exc:
                self._handle_error("Unable to start mission log session", exc)
                self.enabled = False
                return

        self.event(
            "session_start",
            "Mission log session started",
            data={"metadata": self._metadata, "log_dir": self.session_dir},
        )

    def event(self, event_type, message="", severity="INFO", data=None):
        if not self.enabled or self._closed:
            return

        with self._lock:
            if self._event_file is None:
                self.start_session()
            if self._event_file is None:
                return

            record = self._build_record(event_type, message, severity, data or {})
            try:
                self._event_file.write(json.dumps(record, ensure_ascii=False, sort_keys=True) + "\n")
                self._event_file.flush()
                self._events.append(record)
            except Exception as exc:
                self._handle_error("Unable to write mission log event", exc)

    def snapshot(self, event_type, vehicle=None, controller=None, camera_manager=None, data=None, message="", severity="INFO"):
        snapshot_data = {}
        snapshot_data.update(self._vehicle_snapshot(vehicle))
        snapshot_data.update(self._controller_snapshot(controller))
        snapshot_data.update(self._camera_snapshot(camera_manager))
        if data:
            snapshot_data.update(data)
        self.event(event_type, message=message, severity=severity, data=snapshot_data)

    def finish_session(self, status, reason=""):
        if not self.enabled or self._closed:
            return

        self.event(
            "session_finish",
            reason or f"Mission log session finished with status {status}",
            data={"status": status, "reason": reason},
        )
        self._write_summary(status=status, reason=reason)

    def close(self):
        with self._lock:
            if self._closed:
                return
            self._closed = True

            try:
                if self._event_file is not None:
                    self._event_file.flush()
                    self._event_file.close()
            except Exception as exc:
                self._handle_error("Unable to close mission log event file", exc)

            self._event_file = None

    def _build_record(self, event_type, message, severity, data):
        self._event_count += 1
        event_id = self._event_count
        elapsed_s = None
        if self._start_monotonic is not None:
            elapsed_s = round(time.monotonic() - self._start_monotonic, 3)

        return {
            "event_id": event_id,
            "event_label": f"event{event_id}",
            "elapsed_s": elapsed_s,
            "event_type": str(event_type),
            "severity": str(severity or "INFO").upper(),
            "message": str(message or ""),
            "data": self._sanitize(data),
        }

    def _write_summary(self, status, reason=""):
        if self.summary_path is None:
            return

        try:
            warning_events = [
                event for event in self._events
                if event.get("severity") in {"WARN", "ERROR", "CRITICAL"}
            ]
            action_events = [
                event for event in self._events
                if event.get("event_type") in {
                    "action_change",
                    "planner_stage",
                    "takeoff_complete",
                    "landing_complete",
                    "planner_abort",
                    "failsafe_triggered",
                    "servo_drop_complete",
                    "session_finish",
                }
            ]
            timeline = action_events[-MAX_SUMMARY_TIMELINE_EVENTS:]

            lines = [
                "# Mission Summary",
                "",
                f"- Status: {status}",
                f"- Reason: {reason or 'not specified'}",
                f"- Log directory: {self.session_dir}",
                f"- Event count: {len(self._events)}",
                f"- Warning/error count: {len(warning_events)}",
                "",
                "## Metadata",
                "",
            ]

            for key, value in sorted((self._metadata or {}).items()):
                lines.append(f"- {key}: {value}")

            lines.extend(["", "## Key Timeline", ""])
            if not timeline:
                lines.append("- No key timeline events recorded.")
            else:
                for event in timeline:
                    lines.append(
                        "- {label} | {elapsed}s [{severity}] {event_type}: {message}".format(
                            label=self._summary_event_label(event),
                            elapsed=event.get("elapsed_s"),
                            severity=event.get("severity"),
                            event_type=event.get("event_type"),
                            message=event.get("message") or "",
                        )
                    )

            lines.extend(["", "## Warnings And Errors", ""])
            if not warning_events:
                lines.append("- None recorded.")
            else:
                for event in warning_events[-MAX_SUMMARY_TIMELINE_EVENTS:]:
                    lines.append(
                        "- {label} | {elapsed}s [{severity}] {event_type}: {message}".format(
                            label=self._summary_event_label(event),
                            elapsed=event.get("elapsed_s"),
                            severity=event.get("severity"),
                            event_type=event.get("event_type"),
                            message=event.get("message") or "",
                        )
                    )

            lines.extend([
                "",
                "## Troubleshooting Notes",
                "",
                "- Inspect `events.jsonl` for full structured event data.",
                "- Compare takeoff altitude, rangefinder, mode, armed state, and velocity command events before changing flight logic.",
                "",
            ])

            with open(self.summary_path, "w", encoding="utf-8") as handle:
                handle.write("\n".join(lines))
        except Exception as exc:
            self._handle_error("Unable to write mission summary", exc)

    def _summary_event_label(self, event):
        label = event.get("event_label")
        if label:
            return label

        event_id = event.get("event_id")
        if event_id is not None:
            return f"event{event_id}"

        return "event?"

    def _default_session_name(self):
        # Wall-clock is consulted exactly once, here, to label the on-disk
        # session directory. All in-flight records use monotonic elapsed time
        # so they remain consistent even if the Pi clock drifts or NTP-syncs
        # mid-mission.
        now_local = datetime.now(timezone.utc).astimezone(GMT_PLUS_7)
        date_text = now_local.strftime("%Y%m%d")
        time_text = now_local.strftime("%H%M")
        mission_number = self._next_mission_number_for_date(date_text)
        return f"{date_text}_mission_{mission_number}_{time_text}"

    def _next_mission_number_for_date(self, date_text):
        existing_numbers = []
        dated_session_count = 0

        try:
            entries = os.listdir(self.log_root)
        except FileNotFoundError:
            return 1
        except Exception:
            return 1

        for entry in entries:
            entry_path = os.path.join(self.log_root, entry)
            try:
                if not os.path.isdir(entry_path):
                    continue
            except Exception:
                continue

            match = MISSION_SESSION_PATTERN.match(entry)
            if match and match.group("date") == date_text:
                dated_session_count += 1
                try:
                    existing_numbers.append(int(match.group("number")))
                except (TypeError, ValueError):
                    pass
                continue

            legacy_match = LEGACY_MISSION_SESSION_PATTERN.match(entry)
            if legacy_match and legacy_match.group("date") == date_text:
                dated_session_count += 1

        highest_existing_number = max(existing_numbers) if existing_numbers else 0
        return max(highest_existing_number, dated_session_count) + 1

    def _vehicle_snapshot(self, vehicle):
        if vehicle is None:
            return {}

        return {
            "vehicle_state": self._safe_getattr(vehicle, "STATE"),
            "current_action": self._safe_getattr(vehicle, "current_action"),
            "mode": self._call_if_available(vehicle, "_get_mode_name"),
            "armed": self._safe_getattr(self._safe_getattr(vehicle, "vehicle"), "armed"),
            "system_status": self._call_if_available(vehicle, "_get_system_status"),
            "rangefinder": self._call_if_available(vehicle, "_get_rangefinder_raw"),
            "global_relative_alt": self._call_if_available(vehicle, "_get_global_relative_alt"),
            "global_alt": self._call_if_available(vehicle, "_get_global_alt"),
            "local_down": self._call_if_available(vehicle, "_get_local_down"),
            "local_position_ned": self._call_if_available(vehicle, "get_local_position_ned"),
            "velocity": self._call_if_available(vehicle, "_get_velocity"),
            "yaw": self._call_if_available(vehicle, "_get_yaw_angle"),
            "planner_body_velocity": self._call_if_available(vehicle, "get_planner_body_velocity"),
            "planner_velocity_source": self._call_if_available(vehicle, "get_planner_velocity_source"),
            "optical_quality": self._call_if_available(vehicle, "_get_optical_flow_quality"),
            "optical_flow_sample": self._call_if_available(vehicle, "get_optical_flow_sample"),
            "ekf_predposhorizrel": self._safe_getattr(self._safe_getattr(vehicle, "vehicle"), "_ekf_predposhorizrel"),
            "ekf_predposhorizabs": self._safe_getattr(self._safe_getattr(vehicle, "vehicle"), "_ekf_predposhorizabs"),
        }

    def _controller_snapshot(self, controller):
        if controller is None:
            return {}

        return {
            "controller_running": self._safe_getattr(controller, "running"),
            "planner_position": self._safe_getattr(controller, "position_now"),
            "current_mission_idx": self._safe_getattr(controller, "current_mission_idx"),
            "segment_start_y": self._safe_getattr(controller, "segment_start_y"),
            "takeoff_target_height": self._safe_getattr(controller, "takeoff_target_height"),
            "start_yaw_rad": self._safe_getattr(controller, "start_yaw_rad"),
            "delta_x_cam": self._safe_getattr(controller, "delta_x_cam"),
            "delta_y_cam": self._safe_getattr(controller, "delta_y_cam"),
            "centroid_dis": self._safe_getattr(controller, "centroid_dis"),
        }

    def _camera_snapshot(self, camera_manager):
        if camera_manager is None:
            return {}

        return {
            "target_found": self._safe_getattr(camera_manager, "target_found"),
            "target_dx": self._safe_getattr(camera_manager, "target_dx"),
            "target_dy": self._safe_getattr(camera_manager, "target_dy"),
            "target_color": self._safe_getattr(camera_manager, "target_color"),
            "target_color_detected": self._safe_getattr(camera_manager, "target_color_detected"),
            "frame_width": self._safe_getattr(camera_manager, "width"),
            "frame_height": self._safe_getattr(camera_manager, "height"),
            "has_processed_frame": self._safe_getattr(camera_manager, "processed_frame") is not None,
        }

    def _call_if_available(self, obj, method_name):
        try:
            method = getattr(obj, method_name, None)
            if callable(method):
                return method()
        except Exception as exc:
            return f"<error: {exc}>"
        return None

    def _safe_getattr(self, obj, attr, default=None):
        try:
            if obj is None:
                return default
            return getattr(obj, attr, default)
        except Exception as exc:
            return f"<error: {exc}>"

    def _sanitize(self, value):
        if value is None or isinstance(value, (str, bool, int)):
            return value
        if isinstance(value, float):
            return round(value, FLOAT_DECIMAL_PLACES)
        if isinstance(value, dict):
            return {str(key): self._sanitize(item) for key, item in value.items()}
        if isinstance(value, (list, tuple, set)):
            return [self._sanitize(item) for item in value]
        try:
            json.dumps(value)
            return value
        except (TypeError, ValueError):
            return str(value)

    def _handle_error(self, message, exc):
        if not self._warning_printed:
            self._warning_printed = True
            print(f"[MISSION_LOGGER] {message}: {exc}")
