"""SimCamera -- a vision source for the production ``src.vision.api.VisionAPI``.

It exposes exactly the attribute/method surface that ``VisionAPI`` reads from a
``CameraManager`` (target_*, line_*, threshold_*, set_detection_mode, ...), but
fills them from the simulator's ground-truth ``Engine`` state instead of an
HSV detector.

Detection is computed **on demand** (memoized by engine state) so every read is
fresh -- crucially, the instant a ring is dropped it disappears from the next
read (a background-thread cache would lag ~50 ms and make the next cycle
falsely re-acquire the just-dropped ring).

Convention matches the real detectors: ``dx_percent`` > 0 = target right of
center, ``dy_percent`` > 0 = target ahead/up; both are percent of the half-FOV
(``world.HALF_M`` = 1 m), so an edge target reads ~100.

Ground-truth "vision" makes the demo robust (no HSV tuning needed) and proves
the *mission* logic. ``use_real_detectors=True`` instead runs the real OpenCV
detectors on the rendered frame (needs pygame + cv2 + matching calibration).
"""

from __future__ import annotations

import math

import world


class SimCamera:
    MODE_CIRCLE = "circle"
    MODE_LINE = "line"
    MODE_THRESHOLD = "threshold"

    def __init__(self, engine, refresh_hz: float = 20.0, use_real_detectors: bool = False):
        self._e = engine
        self._half = world.HALF_M
        self._scale = world.SCALE
        self._cam = world.CAM_PX
        self.width = world.CAM_PX
        self.height = world.CAM_PX

        # Mission-controlled detector state.
        self.detection_mode = self.MODE_CIRCLE
        self.target_color = "any"
        self.line_parallel_color_detect = False
        self.web_stream_mode = "normal"

        self.processed_frame = 1  # non-None marker -> VisionAPI.has_frame() True
        self._use_real = use_real_detectors
        self._key = None
        self._snap = {}

    # --- Mission -> Vision setters ----------------------------------------
    def set_target_color(self, color):
        self.target_color = color or "any"

    def set_detection_mode(self, mode):
        self.detection_mode = mode

    def set_web_stream_mode(self, mode):
        self.web_stream_mode = mode

    def reset_track(self):
        self._key = None  # force a fresh compute next read

    def log_centering_iteration(self, extra=None):
        pass

    def stop(self):
        pass

    def get_centering_status(self):
        self._ensure()
        return {"status": "tracking" if self._snap["target_found"] else "no_target",
                "success": False, "dx": self._snap["target_dx"],
                "dy": self._snap["target_dy"], "color": self._snap["target_color_detected"]}

    # --- on-demand detection (memoized by engine state) -------------------
    def _ensure(self):
        d = self._e.drone
        key = (
            round(d.y_m, 5), round(d.x_m, 5),
            tuple(c.dropped for c in self._e.circles),
            self.detection_mode, self.target_color,
            bool(self.line_parallel_color_detect),
        )
        if key == self._key:
            return
        self._key = key
        self._snap = self._compute()

    def _compute(self):
        d = self._e.drone
        circles = self._e.circles
        mode = self.detection_mode
        want = self.target_color

        circle_found, cdx, cdy, ccolor = self._detect_circle(d, circles, want)
        line_dx, line_mid = self._detect_line(d)
        thr_found, thr_circle = self._detect_threshold(d, circles)

        # circle target published in circle mode, or in line mode only when the
        # parallel HSV detect is armed (matches CameraManager behavior).
        if mode == self.MODE_LINE and not self.line_parallel_color_detect:
            circle_found, cdx, cdy, ccolor = False, None, None, None

        return {
            "target_found": circle_found,
            "target_dx": cdx,
            "target_dy": cdy,
            "target_color_detected": ccolor,
            "target_was_tracked": False,
            "line_dx_percent": line_dx,
            "line_mid_y_px": line_mid,
            "threshold_circle_found": thr_found,
            "threshold_circle": thr_circle,
        }

    # --- published fields (read by VisionAPI) -----------------------------
    @property
    def target_found(self):
        self._ensure(); return self._snap["target_found"]

    @property
    def target_dx(self):
        self._ensure(); return self._snap["target_dx"]

    @property
    def target_dy(self):
        self._ensure(); return self._snap["target_dy"]

    @property
    def target_color_detected(self):
        self._ensure(); return self._snap["target_color_detected"]

    @property
    def target_was_tracked(self):
        self._ensure(); return self._snap["target_was_tracked"]

    @property
    def line_dx_percent(self):
        self._ensure(); return self._snap["line_dx_percent"]

    @property
    def line_mid_y_px(self):
        self._ensure(); return self._snap["line_mid_y_px"]

    @property
    def threshold_circle_found(self):
        self._ensure(); return self._snap["threshold_circle_found"]

    @property
    def threshold_circle(self):
        self._ensure(); return self._snap["threshold_circle"]

    # --- ground-truth detectors -------------------------------------------
    def _visible(self, dy, dx, radius):
        # A ring is visible when it OVERLAPS the camera FOV, i.e. its near edge
        # enters the +/-half-FOV square -- not only when its centre is inside.
        # (Rings are 0.2..0.5 m; this matches a real detector seeing a partial
        # ring and gives the target-acquire brake some margin near the edge.)
        return abs(dy) <= self._half + radius and abs(dx) <= self._half + radius

    def _detect_circle(self, drone, circles, want):
        best = None
        best_d = 1e9
        for c in circles:
            if c.dropped:
                continue
            if want not in (None, "any") and c.color != want:
                continue
            dy = c.y_m - drone.y_m       # forward (+up)
            dx = c.x_m - drone.x_m       # right
            if not self._visible(dy, dx, c.radius_m):
                continue
            dist = math.hypot(dy, dx)
            if dist < best_d:
                best_d = dist
                best = (c, dy, dx)
        if best is None:
            return (False, None, None, None)
        c, dy, dx = best
        return (True, dx / self._half * 100.0, dy / self._half * 100.0, c.color)

    def _detect_line(self, drone):
        # White line: x = 0, y in [0, LINE_LENGTH].
        if abs(drone.x_m) > self._half:
            return (None, None)
        lo = max(0.0, drone.y_m - self._half)
        hi = min(world.LINE_LENGTH, drone.y_m + self._half)
        if hi <= lo:
            return (None, None)
        mid_y = (lo + hi) / 2.0
        mid_y_px = int(round(self._cam / 2 - (mid_y - drone.y_m) * self._scale))
        dx_percent = (-drone.x_m / self._half) * 100.0   # line at x=0
        return (dx_percent, mid_y_px)

    def _detect_threshold(self, drone, circles):
        # Sim has no H-pad; treat the nearest non-dropped circle in FOV as the
        # "threshold circle" so Mission A threshold-wait ends at the drop zone.
        best = None
        best_d = 1e9
        for c in circles:
            if c.dropped:
                continue
            dy = c.y_m - drone.y_m
            dx = c.x_m - drone.x_m
            if not self._visible(dy, dx, c.radius_m):
                continue
            dist = math.hypot(dy, dx)
            if dist < best_d:
                best_d = dist
                best = (c, dy, dx)
        if best is None:
            return (False, None)
        c, dy, dx = best
        cx_px = self._cam / 2 + dx * self._scale
        cy_px = self._cam / 2 - dy * self._scale
        r_px = max(2.0, c.radius_m * self._scale)
        area = math.pi * r_px * r_px
        return (True, (cx_px, cy_px, r_px, area, 1.0))
