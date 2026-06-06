"""Frame overlay helpers that do not require camera hardware.

This module also carries the vision layer's OWN copy of
``evaluate_centering_status`` (display only). The canonical centering rule
used for mission *decisions* lives in ``src/mission/centering.py``; vision
keeps an independent copy so it never imports the mission layer (3-layer
boundary, markdown/ARCHITECTURE.md section B.1).
"""

import math

import cv2

from src.config.centering import (
    DEFAULT_CENTERING_THRESHOLD_PERCENT,
    normalize_centering_threshold_percent,
)
from src.vision.config import DEFAULT_CENTERING_STABLE_FRAMES_REQUIRED


def evaluate_centering_status(
    target_found,
    target_dx,
    target_dy,
    detected_color=None,
    threshold_percent=DEFAULT_CENTERING_THRESHOLD_PERCENT,
    stable_frames_required=DEFAULT_CENTERING_STABLE_FRAMES_REQUIRED,
    centered_frame_count=0,
    release_threshold_factor=1.5,
):
    """Display-side centering status (Schmitt-hysteresis count for the UI).

    Identical rule to ``mission.centering.evaluate_centering_status``; kept
    here so the vision layer stays independent of mission.
    """
    threshold = normalize_centering_threshold_percent(threshold_percent)

    try:
        required_count = int(stable_frames_required)
    except (TypeError, ValueError):
        required_count = DEFAULT_CENTERING_STABLE_FRAMES_REQUIRED
    required_count = max(1, required_count)

    try:
        prior_count = int(centered_frame_count)
    except (TypeError, ValueError):
        prior_count = 0
    prior_count = max(0, prior_count)

    no_target_status = {
        "status": "no_target",
        "success": False,
        "dx": None,
        "dy": None,
        "color": None,
        "centered_frame_count": 0,
        "stable_frames_required": required_count,
        "threshold_percent": threshold,
    }

    if not target_found or target_dx is None or target_dy is None:
        return no_target_status

    try:
        dx = float(target_dx)
        dy = float(target_dy)
    except (TypeError, ValueError):
        return no_target_status
    if not math.isfinite(dx) or not math.isfinite(dy):
        return no_target_status

    is_inside_threshold = abs(dx) < threshold and abs(dy) < threshold
    release_threshold = threshold * max(1.0, float(release_threshold_factor))
    is_outside_release = abs(dx) >= release_threshold or abs(dy) >= release_threshold

    if is_inside_threshold:
        current_count = prior_count + 1
    elif prior_count > 0 and not is_outside_release:
        current_count = prior_count
    else:
        current_count = 0

    success = current_count >= required_count

    return {
        "status": "centered" if success else "not_centered",
        "success": success,
        "dx": dx,
        "dy": dy,
        "color": detected_color,
        "centered_frame_count": current_count,
        "stable_frames_required": required_count,
        "threshold_percent": threshold,
    }


def draw_camera_center_marker(frame):
    """Draw a fixed, high-contrast marker at the image center."""
    height, width = frame.shape[:2]
    center_x = width // 2
    center_y = height // 2
    center = (center_x, center_y)
    marker_size = 18

    cv2.circle(frame, center, 7, (255, 255, 255), 2)
    cv2.circle(frame, center, 3, (0, 255, 255), -1)
    cv2.line(frame, (center_x - marker_size, center_y), (center_x + marker_size, center_y), (255, 255, 255), 3)
    cv2.line(frame, (center_x, center_y - marker_size), (center_x, center_y + marker_size), (255, 255, 255), 3)
    cv2.line(frame, (center_x - marker_size, center_y), (center_x + marker_size, center_y), (0, 255, 255), 1)
    cv2.line(frame, (center_x, center_y - marker_size), (center_x, center_y + marker_size), (0, 255, 255), 1)
    return frame
