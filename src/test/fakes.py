"""PC-side fakes for the 3-layer gateways.

These let the Mission layer (DetectMissionPlanner, centering, matrix_mission)
be unit-tested on a developer PC with no Pixhawk / picamera2 / GPIO -- the whole
point of the gateway refactor (markdown/ARCHITECTURE.md D). They mimic ``VisionAPI`` and
``DroneAPI`` exactly.
"""

import time

from src.drone.telemetry import Telemetry
from src.mission.high_level_command import CommandKind
from src.vision.api import LineReport, TargetReport, TargetState, ThresholdReport


class FakeVisionAPI:
    """Scriptable stand-in for VisionAPI.

    Provide ``target_reports`` / ``line_reports`` / ``threshold_reports`` as
    lists; each getter pops the next item (and repeats the last forever). All
    setter calls are recorded in ``self.calls``.
    """

    def __init__(self, target_reports=None, line_reports=None,
                 threshold_reports=None, frame_size=(640, 640)):
        self._targets = list(target_reports or [])
        self._lines = list(line_reports or [])
        self._thresholds = list(threshold_reports or [])
        self._frame_size = frame_size
        self.calls = []

    @staticmethod
    def _next(seq, default):
        if not seq:
            return default
        return seq.pop(0) if len(seq) > 1 else seq[0]

    def get_target_report(self):
        return self._next(self._targets, TargetReport(
            TargetState.ACQUIRING, None, None, None, 0.0, 0.0, time.monotonic(), False))

    def get_line_report(self):
        return self._next(self._lines, LineReport(False, None, None, self._frame_size[1]))

    def get_threshold_report(self):
        return self._next(self._thresholds, ThresholdReport(False, None))

    def get_processed_frame(self):
        return object()

    def has_frame(self):
        return True

    def get_frame_size(self):
        return self._frame_size

    def get_centering_status(self):
        return {"status": "no_target", "success": False}

    def set_target_color(self, color):
        self.calls.append(("set_target_color", color))

    def set_detection_mode(self, mode):
        self.calls.append(("set_detection_mode", mode))

    def set_web_stream_mode(self, mode):
        self.calls.append(("set_web_stream_mode", mode))

    def set_line_parallel_color_detect(self, enabled):
        self.calls.append(("set_line_parallel_color_detect", bool(enabled)))

    def reset_track(self):
        self.calls.append(("reset_track",))

    def log_centering_iteration(self, extra=None):
        self.calls.append(("log_centering_iteration", extra))

    def gen_web_frames(self):
        return iter(())

    def gen_hsv_frames(self):
        return iter(())


class FakeDroneAPI:
    """Scriptable stand-in for DroneAPI.

    Records every ``command(...)`` in ``self.commands`` (as HighLevelCommand
    objects). ``is_running()`` returns True until a LAND command (or an explicit
    ``stop()``). ``get_telemetry()`` returns ``self.telemetry`` (override per
    test). Logs go to ``self.logs``.
    """

    def __init__(self, telemetry=None, reject_kinds=None):
        self.commands = []
        self.logs = []
        self.running = True
        self.reject_kinds = set(reject_kinds or ())
        self.telemetry = telemetry or Telemetry(
            armed=True, mode="GUIDED", altitude_m=2.0,
            velocity_body=(0.0, 0.0, 0.0), velocity_speed_m_s=0.0,
            battery_percent=100.0, ready_for_horizontal=True,
            failsafe_triggered=False, last_mode_change_s=0.0,
            timestamp_s=0.0, position_now=(0.0, 0.0), readiness_reason="ready",
        )

    def command(self, cmd):
        self.commands.append(cmd)
        if cmd.kind in self.reject_kinds:
            return False
        if cmd.kind == CommandKind.LAND:
            self.running = False
        return True

    def get_telemetry(self):
        return self.telemetry

    def is_running(self):
        return self.running

    def stop(self):
        self.running = False

    def log(self, event_type, message="", severity="INFO", data=None, snapshot=False):
        self.logs.append((event_type, message, severity, data or {}, snapshot))

    # convenience for tests
    def command_kinds(self):
        return [c.kind for c in self.commands]
