"""Configuration helpers for camera target centering thresholds.

Source of truth for ``mission_circle``, ``expected_area_px``, and the
per-color ``land_trigger_percent`` is ``src/config/centering.json``. The
loaders here do NOT carry hardcoded fallbacks for those fields: if the
JSON is missing or invalid the loader raises so the mission never runs
with silently-wrong defaults.
"""

import json
import os


DEFAULT_CENTERING_THRESHOLD_PERCENT = 5.0
CENTERING_CONFIG_PATH = os.path.join(os.path.dirname(os.path.abspath(__file__)), "centering.json")

# Colors the mission pipeline supports. The JSON values are filtered
# against this set so a typo in centering.json cannot smuggle through
# an unsupported color.
SUPPORTED_MISSION_COLORS = ("red", "yellow", "blue")


def normalize_centering_threshold_percent(value, default=DEFAULT_CENTERING_THRESHOLD_PERCENT):
    try:
        threshold = float(value)
    except (TypeError, ValueError):
        threshold = float(default)
    return max(0.5, threshold)


def normalize_mission_circle(value):
    """Validate a mission_circle list. Keeps order, drops unsupported
    colors. Raises ``ValueError`` if the result would be empty so the
    caller cannot silently fall back to a default sequence."""
    if not isinstance(value, (list, tuple)):
        raise ValueError(
            "mission_circle must be a list of color strings in centering.json"
        )

    normalized = []
    for item in value:
        if not isinstance(item, str):
            continue
        color = item.strip().lower()
        if color in SUPPORTED_MISSION_COLORS:
            normalized.append(color)

    if not normalized:
        raise ValueError(
            "mission_circle in centering.json contains no supported colors "
            f"(supported: {SUPPORTED_MISSION_COLORS})"
        )
    return normalized


def _read_config(path):
    try:
        with open(path, "r", encoding="utf-8") as handle:
            values = json.load(handle)
    except FileNotFoundError:
        return None
    except Exception as e:
        print(f"[CONFIG] Unable to load centering config: {e}; using defaults")
        return None

    return values if isinstance(values, dict) else None


def load_centering_threshold_percent(path=CENTERING_CONFIG_PATH):
    values = _read_config(path)
    if values is None:
        return DEFAULT_CENTERING_THRESHOLD_PERCENT
    return normalize_centering_threshold_percent(values.get("threshold_percent"))


def load_mission_circle(path=CENTERING_CONFIG_PATH):
    values = _read_config(path)
    if values is None:
        raise FileNotFoundError(
            f"centering config not found at {path}; mission_circle has no fallback"
        )
    return normalize_mission_circle(values.get("mission_circle"))


def normalize_expected_area_px(value):
    """Validate an expected_area_px dict. Every supported color must
    appear with a positive numeric value; otherwise raise so the mission
    refuses to fly with silently-wrong detector gates."""
    if not isinstance(value, dict):
        raise ValueError(
            "expected_area_px must be a dict {color: px^2} in centering.json"
        )

    result = {}
    for color in SUPPORTED_MISSION_COLORS:
        raw = value.get(color)
        try:
            area = float(raw)
        except (TypeError, ValueError):
            raise ValueError(
                f"expected_area_px['{color}'] is missing or non-numeric in centering.json"
            )
        if area <= 0:
            raise ValueError(
                f"expected_area_px['{color}'] must be > 0 in centering.json (got {area})"
            )
        result[color] = area
    return result


def load_expected_area_px(path=CENTERING_CONFIG_PATH):
    values = _read_config(path)
    if values is None:
        raise FileNotFoundError(
            f"centering config not found at {path}; expected_area_px has no fallback"
        )
    return normalize_expected_area_px(values.get("expected_area_px"))


# ---------------------------------------------------------------------------
# Per-color LAND trigger window
# ---------------------------------------------------------------------------
# A color is considered "centered" when |dx| and |dy| are both inside the
# color's land_trigger_percent on STRATEGY2_CONSECUTIVE_REQUIRED fresh
# frames in a row. Per-color so a large target (red) can land with a
# loose window and a small target (blue) must center tightly. No
# hardcoded fallback: centering.json is the source of truth.


def normalize_land_trigger_percent(value):
    """Validate a land_trigger_percent dict. Every supported color must
    appear with a positive numeric value (interpreted as percent of half
    frame width/height, same convention as detector dx/dy)."""
    if not isinstance(value, dict):
        raise ValueError(
            "land_trigger_percent must be a dict {color: percent} in centering.json"
        )

    result = {}
    for color in SUPPORTED_MISSION_COLORS:
        raw = value.get(color)
        try:
            percent = float(raw)
        except (TypeError, ValueError):
            raise ValueError(
                f"land_trigger_percent['{color}'] is missing or non-numeric in centering.json"
            )
        if percent <= 0:
            raise ValueError(
                f"land_trigger_percent['{color}'] must be > 0 in centering.json (got {percent})"
            )
        result[color] = percent
    return result


def load_land_trigger_percent(path=CENTERING_CONFIG_PATH):
    values = _read_config(path)
    if values is None:
        raise FileNotFoundError(
            f"centering config not found at {path}; land_trigger_percent has no fallback"
        )
    return normalize_land_trigger_percent(values.get("land_trigger_percent"))


# ---------------------------------------------------------------------------
# Per-circle servo drop (simple / detect mission)
# ---------------------------------------------------------------------------
# ``DetectMissionPlanner`` fires the next servo
# (``controller.servo.run_next_servo()``) after every successful color
# centering. The mission_circle list is the source of truth: N entries ->
# N drops. Only ``servo_drop_hover_s`` (settle time before firing) is
# tunable.

DEFAULT_SERVO_DROP_HOVER_S = 0.6  # matches matrix planner's hover_before_servo_s


def normalize_servo_drop_hover_s(value, default=DEFAULT_SERVO_DROP_HOVER_S):
    try:
        hover = float(value)
    except (TypeError, ValueError):
        return float(default)
    return max(0.0, hover)


def load_servo_drop_hover_s(path=CENTERING_CONFIG_PATH):
    values = _read_config(path)
    if values is None:
        return DEFAULT_SERVO_DROP_HOVER_S
    return normalize_servo_drop_hover_s(values.get("servo_drop_hover_s"))
