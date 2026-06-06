"""Vision contract (Vision -> Mission gateway).

``VisionAPI`` is the ONLY surface Mission is allowed to touch on the vision
layer. It wraps a vision source (``VisionPipeline`` on the Pi, or the legacy
``CameraManager``; or a fake in tests) and exposes immutable report
dataclasses.

The doc (markdown/ARCHITECTURE.md E.1) models only the circle ``TargetReport``. The
real code also drives a white-line follower (Mission A/C) and a grayscale
threshold-circle / H-pad detector (Mission A default + Mission C landing), so
this contract is extended with ``LineReport`` and ``ThresholdReport`` plus
``set_detection_mode`` / ``set_web_stream_mode``. The four original methods
keep their signatures.
"""

from dataclasses import dataclass
from enum import Enum
from typing import Optional, Tuple


class TargetState(str, Enum):
    ACQUIRING = "ACQUIRING"   # never seen / just reset_track
    TRACKING = "TRACKING"     # current frame has a detection
    LOST = "LOST"             # had one but cache expired (reserved; no tracker yet)


@dataclass(frozen=True)
class TargetReport:
    state: TargetState
    dx_percent: Optional[float]   # >0 = target right of center
    dy_percent: Optional[float]   # >0 = target above center (body-frame convention)
    color: Optional[str]          # "red" | "yellow" | "blue" | None
    confidence: float             # placeholder 1.0 on PASS, 0.0 otherwise
    track_age_s: float            # placeholder 0.0 until a tracker exists
    frame_timestamp_s: float
    is_fresh: bool                # current-frame detection, not a cache hit
    was_tracked: bool = False     # detection came from the short-term cache


@dataclass(frozen=True)
class LineReport:
    found: bool
    dx_percent: Optional[float]
    mid_y_px: Optional[int]
    frame_height: Optional[int]


@dataclass(frozen=True)
class ThresholdReport:
    found: bool
    circle: Optional[Tuple]       # (x, y, r, area, circularity) or None


class VisionAPI:
    """Adapter over a vision source (pipeline / legacy CameraManager / fake).

    Reads only the public surface that already exists on ``CameraManager``,
    so wrapping it changes no behavior.
    """

    # Detection mode tokens forwarded to the source unchanged.
    MODE_CIRCLE = "circle"
    MODE_LINE = "line"
    MODE_THRESHOLD = "threshold"

    def __init__(self, source):
        self._src = source

    # --- Vision -> Mission -------------------------------------------------
    def get_target_report(self) -> TargetReport:
        import time
        src = self._src
        found = bool(getattr(src, "target_found", False))
        dx = getattr(src, "target_dx", None)
        dy = getattr(src, "target_dy", None)
        color = getattr(src, "target_color_detected", None)
        was_tracked = bool(getattr(src, "target_was_tracked", False))
        is_fresh = found and not was_tracked
        if found:
            state = TargetState.TRACKING
            confidence = 1.0
        else:
            state = TargetState.ACQUIRING
            confidence = 0.0
        return TargetReport(
            state=state,
            dx_percent=(None if dx is None else float(dx)),
            dy_percent=(None if dy is None else float(dy)),
            color=color,
            confidence=confidence,
            track_age_s=0.0,
            frame_timestamp_s=time.monotonic(),
            is_fresh=is_fresh,
            was_tracked=was_tracked,
        )

    def get_line_report(self) -> LineReport:
        src = self._src
        dx = getattr(src, "line_dx_percent", None)
        mid_y = getattr(src, "line_mid_y_px", None)
        height = getattr(src, "height", None)
        found = dx is not None
        return LineReport(
            found=found,
            dx_percent=(None if dx is None else float(dx)),
            mid_y_px=(None if mid_y is None else int(mid_y)),
            frame_height=(None if height is None else int(height)),
        )

    def get_threshold_report(self) -> ThresholdReport:
        src = self._src
        found = bool(getattr(src, "threshold_circle_found", False))
        circle = getattr(src, "threshold_circle", None)
        return ThresholdReport(found=found, circle=circle)

    def get_processed_frame(self):
        return getattr(self._src, "processed_frame", None)

    def has_frame(self) -> bool:
        return getattr(self._src, "processed_frame", None) is not None

    def get_frame_size(self):
        """Return (width, height) of the camera frame, or (0, 0)."""
        width = int(getattr(self._src, "width", 0) or 0)
        height = int(getattr(self._src, "height", 0) or 0)
        return (width, height)

    # --- Vision -> UI (MJPEG streams) -------------------------------------
    def gen_web_frames(self):
        gen = getattr(self._src, "gen_web_frames", None)
        if not callable(gen):
            gen = getattr(self._src, "gen_processed_frames", None)
        return gen() if callable(gen) else iter(())

    def gen_hsv_frames(self):
        gen = getattr(self._src, "gen_hsv_frames", None)
        return gen() if callable(gen) else iter(())

    def get_centering_status(self):
        getter = getattr(self._src, "get_centering_status", None)
        return getter() if callable(getter) else None

    # --- Mission -> Vision -------------------------------------------------
    def set_target_color(self, color) -> None:
        setter = getattr(self._src, "set_target_color", None)
        if callable(setter):
            setter(color)

    def set_detection_mode(self, mode) -> None:
        setter = getattr(self._src, "set_detection_mode", None)
        if callable(setter):
            setter(mode)

    def set_web_stream_mode(self, mode) -> None:
        setter = getattr(self._src, "set_web_stream_mode", None)
        if callable(setter):
            setter(mode)

    def set_line_parallel_color_detect(self, enabled) -> None:
        try:
            self._src.line_parallel_color_detect = bool(enabled)
        except Exception:
            pass

    def reset_track(self) -> None:
        # Reset the short-term detector cache; switching color already does
        # this on CameraManager, so re-applying the current color is the
        # behavior-preserving way to flush.
        resetter = getattr(self._src, "reset_track", None)
        if callable(resetter):
            resetter()

    def log_centering_iteration(self, extra=None) -> None:
        logger = getattr(self._src, "log_centering_iteration", None)
        if callable(logger):
            logger(extra=extra)
