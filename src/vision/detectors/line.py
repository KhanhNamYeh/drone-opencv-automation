"""White line detector. Returns body-frame dx + midpoint Y in the same
convention as ``CircleDetector`` so Mission A can feed dx straight into the
existing centering / velocity stack.

Output convention (matches ``circle.py``):
    dx_percent = (x_mid - width/2) / (width/2) * 100
        positive  -> line is to the body-right of the camera center
        negative  -> line is to the body-left of the camera center
    mid_y_px is raw pixels from the top edge so the planner can compare
        against ``frame_height * LINE_UPPER_REGION_RATIO`` to decide when
        the line has "left the upper region of the screen".

Kept deliberately minimal vs. the legacy ``line.py`` — no Kalman, no
Hough fallback, no high-angle mode. Single white grayscale mask ->
largest contour with line-like aspect ratio -> minAreaRect midpoint.
"""

import math

import cv2
import numpy as np

from src.config.colors import load_line_white_gray_threshold
from src.config.constants import ALPHA_ROTATE_DEG

_ALPHA_RAD = math.radians(ALPHA_ROTATE_DEG)
_ALPHA_COS = math.cos(_ALPHA_RAD)
_ALPHA_SIN = math.sin(_ALPHA_RAD)

# Grayscale brightness threshold (0-255) for the white line mask. Single
# source of truth in ``src/config/circle_colors.json`` (loaded via
# ``src.config.colors``). Pixels with gray >= threshold are kept.

MIN_LINE_AREA = 500
MIN_LINE_ASPECT_RATIO = 3.0

MORPH_KERNEL = np.ones((5, 5), np.uint8)

DRAW_LINE_BGR = (255, 255, 255)
DRAW_MID_BGR = (0, 0, 255)
DRAW_AXIS_BGR = (255, 0, 0)
DRAW_CROSS_BGR = (0, 255, 255)


class LineDetector:
    """Detect the dominant white line and report camera-center dx + midpoint Y.

    Input frames must be BGR (the convention used by ``CircleDetector`` and
    the rest of the pipeline).
    """

    def __init__(
        self,
        min_area=MIN_LINE_AREA,
        min_aspect_ratio=MIN_LINE_ASPECT_RATIO,
        debug=False,
        gray_threshold=None,
    ):
        self.debug = bool(debug)
        self.min_area = int(min_area)
        self.min_aspect_ratio = float(min_aspect_ratio)
        if gray_threshold is None:
            gray_threshold = load_line_white_gray_threshold()
        self.gray_threshold = int(gray_threshold)
        self.last_detection_meta = {"aspect_ratio": 0.0}

    def _build_mask(self, frame_bgr):
        gray = cv2.cvtColor(frame_bgr, cv2.COLOR_BGR2GRAY)
        _, mask = cv2.threshold(gray, self.gray_threshold, 255, cv2.THRESH_BINARY)
        mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, MORPH_KERNEL)
        mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, MORPH_KERNEL)
        return mask

    def _find_dominant_line(self, mask):
        contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        best = None
        for contour in contours:
            area = cv2.contourArea(contour)
            if area < self.min_area:
                continue
            rect = cv2.minAreaRect(contour)
            (cx, cy), (w, h), _angle = rect
            short = min(w, h)
            long_ = max(w, h)
            if short <= 0:
                continue
            aspect = long_ / short
            if aspect < self.min_aspect_ratio:
                continue
            if best is None or area > best["area"]:
                best = {
                    "area": float(area),
                    "rect": rect,
                    "mid": (float(cx), float(cy)),
                    "aspect_ratio": float(aspect),
                }
        return best

    def _offsets(self, mid_point, width, height):
        x, y = mid_point
        dx = (x - width / 2.0) / (width / 2.0) * 100.0
        dy = (height / 2.0 - y) / (height / 2.0) * 100.0
        # Rotate (dx, dy) from camera pixel frame into drone body frame.
        # Matches CircleDetector._offsets. With ALPHA_ROTATE_DEG=0 this is
        # a no-op and dx passes through unchanged.
        dx_body = _ALPHA_COS * dx + _ALPHA_SIN * dy
        return dx_body

    def _draw(self, frame, rect, mid_point, dx_percent, mid_y_px):
        h, w = frame.shape[:2]
        cx_frame, cy_frame = w // 2, h // 2

        box = cv2.boxPoints(rect)
        box = np.intp(box)
        cv2.drawContours(frame, [box], 0, DRAW_LINE_BGR, 2)

        mx, my = int(round(mid_point[0])), int(round(mid_point[1]))
        cv2.circle(frame, (mx, my), 5, DRAW_MID_BGR, -1)
        cv2.line(frame, (cx_frame, cy_frame), (mx, my), DRAW_AXIS_BGR, 2)
        cv2.line(frame, (cx_frame - 10, cy_frame), (cx_frame + 10, cy_frame), DRAW_CROSS_BGR, 2)
        cv2.line(frame, (cx_frame, cy_frame - 10), (cx_frame, cy_frame + 10), DRAW_CROSS_BGR, 2)

        cv2.putText(
            frame,
            f"LINE: dx={dx_percent:.1f}% mid_y={mid_y_px}px",
            (10, 30),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.7,
            DRAW_LINE_BGR,
            2,
        )

    def detect(self, frame):
        """Detect the dominant white line in a BGR frame.

        Returns: ``(result_frame, mask, dx_percent, mid_y_px)``.
        When no line is found, dx and mid_y are ``None`` but the mask and
        an annotated copy of the input are still returned so the camera
        loop can keep updating the preview streams.
        """
        try:
            height, width = frame.shape[:2]
            result = frame.copy()
            mask = self._build_mask(frame)
            best = self._find_dominant_line(mask)

            if best is None:
                self.last_detection_meta = {"aspect_ratio": 0.0}
                return result, mask, None, None

            dx_percent = self._offsets(best["mid"], width, height)
            mid_y_px = int(round(best["mid"][1]))
            self.last_detection_meta = {"aspect_ratio": best["aspect_ratio"]}
            self._draw(result, best["rect"], best["mid"], dx_percent, mid_y_px)
            return result, mask, dx_percent, mid_y_px
        except Exception as exc:
            print(f"Error in line detection: {exc}")
            if self.debug:
                import traceback
                traceback.print_exc()
            return frame, None, None, None
