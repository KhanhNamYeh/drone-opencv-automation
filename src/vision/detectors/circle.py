"""Circle detector for red, blue, yellow targets on OpenCV BGR frames."""

import math
import time

import cv2
import numpy as np

from src.config.centering import load_expected_area_px
from src.config.colors import load_circle_draw_bgr, load_circle_hsv_ranges
from src.config.constants import ALPHA_ROTATE_DEG

_ALPHA_RAD = math.radians(ALPHA_ROTATE_DEG)
_ALPHA_COS = math.cos(_ALPHA_RAD)
_ALPHA_SIN = math.sin(_ALPHA_RAD)


# Per-color HSV mask ranges and overlay BGR tuples are the single source
# of truth in ``src/config/circle_colors.json`` (loaded via
# ``src/config/colors.py``). Per-color expected circle area (px^2) lives
# in ``src/config/centering.json`` (``expected_area_px``); min area and
# min radius are derived from it so the detector tolerates motion blur
# and mild tilt without letting noise blobs through.
MIN_AREA_RATIO = 0.7
MIN_RADIUS_MARGIN = 0.85  # radius floor relative to sqrt(min_area / pi)

MIN_TILT_ASPECT_RATIO = 0.67
SOFT_CIRCULARITY_FLOOR = 0.55
CIRCULARITY_THRESHOLD = 0.7
MAX_TRACKING_TIME = 1.2
MORPH_KERNEL = np.ones((5, 5), np.uint8)


def _derive_min_area(expected_area_px):
    return {
        color: int(area * MIN_AREA_RATIO)
        for color, area in expected_area_px.items()
    }


def _derive_min_radius(min_area_px):
    return {
        color: max(1, int(math.sqrt(area / math.pi) * MIN_RADIUS_MARGIN))
        for color, area in min_area_px.items()
    }


class CircleDetector:
    """Detect colored circles and report camera-center offsets.

    Input frames must be BGR (the convention used by OpenCV).
    """

    def __init__(self, debug=False, expected_area_px=None,
                 hsv_ranges=None, draw_bgr=None):
        self.debug = debug

        # All color tables (HSV masks + overlay BGR) live in
        # ``src/config/circle_colors.json`` via ``src.config.colors``.
        # Tests may inject overrides via kwargs.
        if hsv_ranges is None:
            hsv_ranges = load_circle_hsv_ranges()
        if draw_bgr is None:
            draw_bgr = load_circle_draw_bgr()
        self.color_ranges = dict(hsv_ranges)
        self.draw_color_bgr = dict(draw_bgr)

        self.last_detected_circle = {color: None for color in self.color_ranges}
        self.circle_timestamps = {color: 0.0 for color in self.color_ranges}
        self.last_detection_meta = {"ellipse_fallback": False, "was_tracked": False}

        # Build per-color min area / min radius gates from the supplied
        # expected-area map. centering.json is the single source of truth;
        # if the caller does not pass an override we read it here so direct
        # ``CircleDetector()`` instantiations (e.g. DroneController) stay
        # consistent with CameraManager.
        if expected_area_px is None:
            expected_area_px = load_expected_area_px()
        expected = {
            color: float(expected_area_px[color])
            for color in self.color_ranges
        }
        self.expected_area_px = expected
        self.min_circle_area = _derive_min_area(expected)
        self.min_circle_radius = _derive_min_radius(self.min_circle_area)

    def _build_mask(self, hsv_frame, color_name):
        mask = None
        for lower, upper in self.color_ranges[color_name]:
            current = cv2.inRange(hsv_frame, lower, upper)
            mask = current if mask is None else cv2.bitwise_or(mask, current)
        mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, MORPH_KERNEL)
        return cv2.morphologyEx(mask, cv2.MORPH_CLOSE, MORPH_KERNEL)

    def _find_largest_circle(self, mask, color_name):
        contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        best = None

        min_area = self.min_circle_area[color_name]
        min_radius = self.min_circle_radius[color_name]

        for contour in contours:
            area = cv2.contourArea(contour)
            if area < min_area:
                continue
            perimeter = cv2.arcLength(contour, True)
            if perimeter <= 0:
                continue
            circularity = 4 * np.pi * area / (perimeter * perimeter)

            ellipse_fallback = False
            if circularity >= CIRCULARITY_THRESHOLD:
                (x, y), radius = cv2.minEnclosingCircle(contour)
            elif circularity >= SOFT_CIRCULARITY_FLOOR and len(contour) >= 5:
                ellipse = cv2.fitEllipse(contour)
                (x, y), (ma, MA), _ = ellipse
                if max(ma, MA) <= 0:
                    continue
                if min(ma, MA) / max(ma, MA) < MIN_TILT_ASPECT_RATIO:
                    continue
                radius = max(ma, MA) / 2
                ellipse_fallback = True
            else:
                continue

            if radius < min_radius:
                continue

            if best is None or area > best["area"]:
                best = {
                    "area": area,
                    "circle": (int(x), int(y), int(radius)),
                    "ellipse_fallback": ellipse_fallback,
                    "contour": contour if ellipse_fallback else None,
                }

        return best

    def reset_cache(self, color=None):
        """Drop the last-seen tracking cache so a previous target color cannot
        be revived by the fallback loop in ``detect``. ``color=None`` clears
        every entry; pass a specific color to flush just that one.
        """
        if color is None:
            self.last_detected_circle = {c: None for c in self.color_ranges}
            self.circle_timestamps = {c: 0.0 for c in self.color_ranges}
            return
        if color in self.last_detected_circle:
            self.last_detected_circle[color] = None
            self.circle_timestamps[color] = 0.0

    def _offsets(self, circle, width, height):
        x, y, _ = circle
        dx = (x - width / 2) / (width / 2) * 100
        dy = (height / 2 - y) / (height / 2) * 100
        # Rotate (dx, dy) from camera pixel frame into drone body frame.
        # Undoes camera mount yaw misalignment so downstream PID sees the
        # body-frame error. With ALPHA_ROTATE_DEG=0 this is a no-op and
        # dx, dy pass through unchanged (positive convention: dx>0 =
        # target right of body axis, dy>0 = target ahead of body axis).
        dx_body = _ALPHA_COS * dx + _ALPHA_SIN * dy
        dy_body = -_ALPHA_SIN * dx + _ALPHA_COS * dy
        return dx_body, dy_body

    def _draw(self, frame, circle, color_name, dx, dy, is_tracked, ellipse_fallback, contour):
        x, y, radius = circle
        h, w = frame.shape[:2]
        cx, cy = w // 2, h // 2
        color_bgr = self.draw_color_bgr.get(color_name, (0, 255, 0))

        if ellipse_fallback and contour is not None and len(contour) >= 5:
            cv2.ellipse(frame, cv2.fitEllipse(contour), (0, 165, 255), 2)

        if is_tracked:
            for i in range(0, 16, 2):
                a0 = i * 2 * np.pi / 16
                a1 = (i + 1) * 2 * np.pi / 16
                p0 = (int(x + radius * np.cos(a0)), int(y + radius * np.sin(a0)))
                p1 = (int(x + radius * np.cos(a1)), int(y + radius * np.sin(a1)))
                cv2.line(frame, p0, p1, color_bgr, 2)
        else:
            cv2.circle(frame, (x, y), radius, color_bgr, 2)

        cv2.circle(frame, (x, y), 5, (0, 0, 255), -1)
        cv2.line(frame, (cx, cy), (x, y), (255, 0, 0), 2)
        cv2.line(frame, (cx - 10, cy), (cx + 10, cy), (0, 255, 255), 2)
        cv2.line(frame, (cx, cy - 10), (cx, cy + 10), (0, 255, 255), 2)

        tag = " (TRACKING)" if is_tracked else ""
        cv2.putText(
            frame,
            f"{color_name.upper()}{tag}: dX: {dx:.1f}%, dY: {dy:.1f}%",
            (10, 30),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.7,
            color_bgr,
            2,
        )

    def detect(self, frame, target_color="any"):
        """Detect a circle in a BGR frame.

        target_color: "any" to scan all colors and pick the largest;
        otherwise one of "red", "blue", "yellow".

        Returns: (result_frame, mask, dx, dy, circle, color)
        """
        try:
            height, width = frame.shape[:2]
            result = frame.copy()
            hsv = cv2.cvtColor(cv2.GaussianBlur(frame, (5, 5), 0), cv2.COLOR_BGR2HSV)
            now = time.time()

            colors = (target_color,) if target_color in self.color_ranges else tuple(self.color_ranges)

            best = None
            masks = {}
            for color_name in colors:
                mask = self._build_mask(hsv, color_name)
                masks[color_name] = mask
                found = self._find_largest_circle(mask, color_name)
                if found is None:
                    continue

                self.last_detected_circle[color_name] = found["circle"]
                self.circle_timestamps[color_name] = now

                if best is None or found["area"] > best["area"]:
                    best = {**found, "color": color_name, "mask": mask, "tracked": False}

            if best is None:
                for color_name in colors:
                    tracked = self.last_detected_circle[color_name]
                    if tracked is None:
                        continue
                    if now - self.circle_timestamps[color_name] >= MAX_TRACKING_TIME:
                        continue
                    _, _, radius = tracked
                    area = np.pi * radius * radius
                    if best is None or area > best["area"]:
                        best = {
                            "area": area,
                            "circle": tracked,
                            "ellipse_fallback": False,
                            "contour": None,
                            "color": color_name,
                            "mask": masks.get(color_name, np.zeros((height, width), dtype=np.uint8)),
                            "tracked": True,
                        }

            if best is None:
                self.last_detection_meta = {"ellipse_fallback": False, "was_tracked": False}
                return result, None, None, None, None, None

            dx, dy = self._offsets(best["circle"], width, height)
            self.last_detection_meta = {
                "ellipse_fallback": bool(best["ellipse_fallback"]),
                "was_tracked": bool(best["tracked"]),
            }
            self._draw(
                result,
                best["circle"],
                best["color"],
                dx,
                dy,
                best["tracked"],
                best["ellipse_fallback"],
                best["contour"],
            )
            return result, best["mask"], dx, dy, best["circle"], best["color"]

        except Exception as exc:
            print(f"Error in circle detection: {exc}")
            if self.debug:
                import traceback
                traceback.print_exc()
            return frame, None, None, None, None, None
