"""Per-frame detection logger.

Writes one JSON line per successful circle detection to `detect.jsonl`,
sharing the mission session directory when available.
"""

import json
import os
import threading
import time


DEFAULT_LOG_ROOT = "logs"


class DetectLogger:
    """Best-effort JSONL logger for circle detections."""

    def __init__(self, log_root=DEFAULT_LOG_ROOT, enabled=True):
        self.log_root = log_root
        self.enabled = enabled
        self.log_path = None
        self._file = None
        self._lock = threading.RLock()
        self._count = 0
        self._start_monotonic = None
        self._closed = False
        self._warned = False

    def attach_to_session(self, session_dir):
        """Open `detect.jsonl` inside an existing mission session directory."""
        if not self.enabled or self._closed:
            return False
        with self._lock:
            if self._file is not None:
                return True
            try:
                os.makedirs(session_dir, exist_ok=True)
                self.log_path = os.path.join(session_dir, "detect.jsonl")
                self._file = open(self.log_path, "a", encoding="utf-8")
                self._start_monotonic = time.monotonic()
            except Exception as exc:
                self._warn(f"Unable to open detect log: {exc}")
                self.enabled = False
                return False
        return True

    def start_standalone(self, session_name):
        """Open a standalone log directory.

        ``session_name`` is required; callers pass the mission start-time slug
        so the directory name matches the mission session. Detect log entries
        themselves no longer carry a wall-clock timestamp.
        """
        if not self.enabled or self._closed:
            return False
        if not session_name:
            self._warn("start_standalone requires a session_name")
            return False
        session_dir = os.path.abspath(os.path.join(self.log_root, session_name))
        return self.attach_to_session(session_dir)

    def log(
        self,
        color,
        circle,
        dx,
        dy,
        ellipse_fallback=False,
        was_tracked=False,
        frame_size=None,
        extra=None,
    ):
        if not self.enabled or self._closed or self._file is None:
            return

        try:
            elapsed_s = None
            if self._start_monotonic is not None:
                elapsed_s = round(time.monotonic() - self._start_monotonic, 3)

            record = {
                "elapsed_s": elapsed_s,
                "color": color,
                "circle": {
                    "x": int(circle[0]) if circle is not None else None,
                    "y": int(circle[1]) if circle is not None else None,
                    "radius": int(circle[2]) if circle is not None else None,
                },
                "dx_percent": float(dx) if dx is not None else None,
                "dy_percent": float(dy) if dy is not None else None,
                "ellipse_fallback": bool(ellipse_fallback),
                "was_tracked": bool(was_tracked),
            }
            if frame_size is not None:
                record["frame_width"] = int(frame_size[0])
                record["frame_height"] = int(frame_size[1])
            if extra:
                record["extra"] = extra

            with self._lock:
                self._count += 1
                record["seq"] = self._count
                self._file.write(json.dumps(record, ensure_ascii=False, sort_keys=True) + "\n")
                self._file.flush()
        except Exception as exc:
            self._warn(f"Unable to write detect log entry: {exc}")

    def close(self):
        with self._lock:
            if self._closed:
                return
            self._closed = True
            if self._file is not None:
                try:
                    self._file.close()
                except Exception as exc:
                    self._warn(f"Unable to close detect log: {exc}")
                self._file = None

    def _warn(self, message):
        if not self._warned:
            self._warned = True
            print(f"[DETECT_LOGGER] {message}")
