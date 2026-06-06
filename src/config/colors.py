"""Loaders for ``src/config/circle_colors.json``.

Single source of truth for:
  - per-color HSV ranges used by ``CircleDetector`` to build masks,
  - per-color BGR tuples used to overlay detections on the preview,
  - the BGR/RGB range used by ``LineDetector`` to mask the white line.

No hardcoded fallback values: if the JSON is missing or malformed the
loader raises so the mission never runs with silently-wrong masks.
"""

import json
import os

import numpy as np


CIRCLE_COLORS_CONFIG_PATH = os.path.join(
    os.path.dirname(os.path.abspath(__file__)), "circle_colors.json"
)


def _read_config(path):
    with open(path, "r", encoding="utf-8") as handle:
        data = json.load(handle)
    if not isinstance(data, dict):
        raise ValueError(f"{path} must contain a JSON object at the top level")
    return data


def _as_uint8_triplet(value, where):
    if not isinstance(value, (list, tuple)) or len(value) != 3:
        raise ValueError(f"{where} must be a 3-element list, got {value!r}")
    try:
        arr = np.array([int(v) for v in value], dtype=np.uint8)
    except (TypeError, ValueError) as exc:
        raise ValueError(f"{where} must contain integers 0-255: {exc}") from exc
    return arr


def load_circle_hsv_ranges(path=CIRCLE_COLORS_CONFIG_PATH):
    """Return ``{color: [(lower, upper), ...]}`` with numpy uint8 arrays.

    Each color carries one or more HSV ranges (red wraps around hue 0 so
    it ships two).
    """
    data = _read_config(path)
    circles = data.get("circles")
    if not isinstance(circles, dict) or not circles:
        raise ValueError(f"{path}: 'circles' must be a non-empty object")

    result = {}
    for color, entry in circles.items():
        if not isinstance(entry, dict):
            raise ValueError(f"{path}: circles['{color}'] must be an object")
        ranges_raw = entry.get("hsv_ranges")
        if not isinstance(ranges_raw, list) or not ranges_raw:
            raise ValueError(
                f"{path}: circles['{color}'].hsv_ranges must be a non-empty list"
            )
        ranges = []
        for idx, pair in enumerate(ranges_raw):
            if not isinstance(pair, (list, tuple)) or len(pair) != 2:
                raise ValueError(
                    f"{path}: circles['{color}'].hsv_ranges[{idx}] must be [lower, upper]"
                )
            lower = _as_uint8_triplet(pair[0], f"circles['{color}'].hsv_ranges[{idx}].lower")
            upper = _as_uint8_triplet(pair[1], f"circles['{color}'].hsv_ranges[{idx}].upper")
            ranges.append((lower, upper))
        result[color] = ranges
    return result


def load_circle_draw_bgr(path=CIRCLE_COLORS_CONFIG_PATH):
    """Return ``{color: (B, G, R)}`` tuples for overlay drawing."""
    data = _read_config(path)
    circles = data.get("circles")
    if not isinstance(circles, dict) or not circles:
        raise ValueError(f"{path}: 'circles' must be a non-empty object")

    result = {}
    for color, entry in circles.items():
        if not isinstance(entry, dict):
            raise ValueError(f"{path}: circles['{color}'] must be an object")
        bgr = entry.get("draw_bgr")
        if not isinstance(bgr, (list, tuple)) or len(bgr) != 3:
            raise ValueError(
                f"{path}: circles['{color}'].draw_bgr must be a 3-element list"
            )
        try:
            result[color] = tuple(int(v) for v in bgr)
        except (TypeError, ValueError) as exc:
            raise ValueError(
                f"{path}: circles['{color}'].draw_bgr must contain integers: {exc}"
            ) from exc
    return result


def load_line_white_rgb_range(path=CIRCLE_COLORS_CONFIG_PATH):
    """Return ``(lower, upper)`` numpy uint8 triplets for the white line mask.

    Used by the legacy ``LineDetector`` in ``line.py`` (RGB-space mask).
    """
    data = _read_config(path)
    line = data.get("line")
    if not isinstance(line, dict):
        raise ValueError(f"{path}: 'line' must be an object")
    white = line.get("white")
    if not isinstance(white, dict):
        raise ValueError(f"{path}: line['white'] must be an object")
    lower = _as_uint8_triplet(white.get("rgb_lower"), f"{path}: line['white'].rgb_lower")
    upper = _as_uint8_triplet(white.get("rgb_upper"), f"{path}: line['white'].rgb_upper")
    return lower, upper


def load_line_white_gray_threshold(path=CIRCLE_COLORS_CONFIG_PATH):
    """Return the grayscale brightness threshold (0-255) used by
    ``line.LineDetector`` to mask the white line. Pixels with
    gray value >= threshold are kept.
    """
    data = _read_config(path)
    line = data.get("line")
    if not isinstance(line, dict):
        raise ValueError(f"{path}: 'line' must be an object")
    white = line.get("white")
    if not isinstance(white, dict):
        raise ValueError(f"{path}: line['white'] must be an object")
    raw = white.get("gray_threshold")
    try:
        threshold = int(raw)
    except (TypeError, ValueError) as exc:
        raise ValueError(
            f"{path}: line['white'].gray_threshold must be an integer 0-255"
        ) from exc
    if not 0 <= threshold <= 255:
        raise ValueError(
            f"{path}: line['white'].gray_threshold must be in [0, 255], got {threshold}"
        )
    return threshold
