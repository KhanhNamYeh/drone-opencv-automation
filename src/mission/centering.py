"""Centering math + decision (Mission layer, pure / drone-agnostic).

Ported from the old ``mission/path_planning.py`` helpers
(``evaluate_centering_status``, ``_scale_centering_axis``,
``_command_centering_correction`` shaping, and ``_centering_step_streaming``).

These functions take only numbers + plain state dicts and return numbers /
decisions -- no controller, no MAVLink, no camera. The mission loop turns a
decision into ``HighLevelCommand`` objects and issues them through
``DroneAPI``. This keeps the centering logic unit-testable on a PC.
"""

import math

from src.config.centering import (
    DEFAULT_CENTERING_THRESHOLD_PERCENT,
    normalize_centering_threshold_percent,
)
from src.mission.config import (
    CENTER_HOLD_EDGE_PERCENT,
    DEFAULT_CENTERING_CLAMP_PERCENT,
    DEFAULT_CENTERING_DEADBAND_RATIO,
    DEFAULT_CENTERING_PID_INPUT_LIMIT,
    DEFAULT_CENTERING_STABLE_FRAMES_REQUIRED,
    LAND_TRIGGER_PERCENT,
    SIMPLE_CENTERING_PID_INPUT_LIMIT,
    SIMPLE_CENTERING_PID_INPUT_LIMIT_NEAR,
    STRATEGY2_CONSECUTIVE_REQUIRED,
    STRATEGY2_EXTRA_CONSECUTIVE_REQUIRED,
    STRATEGY2_EXTRA_TICKS,
    STRATEGY2_EXTRA_TRIGGER_STEP_PERCENT,
    STRATEGY2_MAX_TICKS_PER_OUTER,
)

# Centering-step action tokens (returned by streaming_step()).
ACT_LAND = "LAND"
ACT_ABORT_LAND = "ABORT_LAND"
ACT_HOLD = "HOLD"        # inside trigger zone but not yet converged; hold + clear
ACT_CORRECT = "CORRECT"  # issue one centering velocity command (command field)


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
    """Evaluate detector offsets against the planner centering rule."""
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
        current_count = prior_count  # Schmitt trigger: hold count in hysteresis zone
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


# --- predicates (pure) -----------------------------------------------------
def is_centered(raw_x_percent, raw_y_percent, threshold_percent):
    return abs(raw_x_percent) < threshold_percent and abs(raw_y_percent) < threshold_percent


def is_inside_trigger_zone(dx, dy, trigger_percent=LAND_TRIGGER_PERCENT):
    return abs(dx) < trigger_percent and abs(dy) < trigger_percent


def is_inside_land_trigger(dx, dy, was_tracked, trigger_percent=LAND_TRIGGER_PERCENT):
    return not was_tracked and is_inside_trigger_zone(dx, dy, trigger_percent=trigger_percent)


def is_edge_target(dx, dy, edge_percent=CENTER_HOLD_EDGE_PERCENT):
    return abs(dx) >= edge_percent or abs(dy) >= edge_percent


def center_threshold_percent(centroid_dis):
    return max(0.5, float(centroid_dis))


# --- correction shaping (pure) ---------------------------------------------
def _scale_centering_axis(raw_percent, deadband_percent, clamp_percent, pid_input_limit):
    bounded = max(-clamp_percent, min(clamp_percent, raw_percent))
    if abs(bounded) < deadband_percent:
        return 0.0
    if clamp_percent <= 0:
        return 0.0
    scaled = (abs(bounded) / clamp_percent) * pid_input_limit
    return math.copysign(min(pid_input_limit, scaled), bounded)


def compute_correction(
    raw_x_percent,
    raw_y_percent,
    threshold_percent,
    clamp_percent=DEFAULT_CENTERING_CLAMP_PERCENT,
    deadband_ratio=DEFAULT_CENTERING_DEADBAND_RATIO,
    pid_input_limit=DEFAULT_CENTERING_PID_INPUT_LIMIT,
    pid_input_limit_near=1.0,
):
    """Return the shaped centering command (command_x, command_y).

    Faithful port of ``_command_centering_correction``'s shaping (deadband,
    clamp, near-center gain reduction) MINUS the controller side effects --
    the caller hands the result to ``DroneAPI`` as a centering velocity.
    """
    threshold = max(0.5, float(threshold_percent))
    deadband_percent = max(0.5, float(deadband_ratio) * threshold)
    clamp = max(0.5, float(clamp_percent))
    input_limit = max(0.1, float(pid_input_limit))

    near_threshold = 2.0 * threshold
    near_limit = max(0.1, float(pid_input_limit_near))
    if abs(float(raw_x_percent)) < near_threshold and abs(float(raw_y_percent)) < near_threshold:
        input_limit = min(input_limit, near_limit)

    command_x = _scale_centering_axis(float(raw_x_percent), deadband_percent, clamp, input_limit)
    command_y = _scale_centering_axis(float(raw_y_percent), deadband_percent, clamp, input_limit)
    return (command_x, command_y)


# --- streaming centering step (pure decision) ------------------------------
def streaming_step(
    dx,
    dy,
    was_tracked,
    threshold_percent,
    state,
    land_trigger_percent=LAND_TRIGGER_PERCENT,
):
    """One streaming centering tick -> a decision dict (no side effects).

    Faithful port of ``CameraTargetPathPlanner._centering_step_streaming``.
    Returns one of:
      {"action": "LAND"}
      {"action": "ABORT_LAND"}
      {"action": "HOLD"}                         # caller: stop(clear) + sleep(TICK)
      {"action": "CORRECT", "command": (vx, vy)} # caller: centering vel + sleep(TICK)
    The caller owns the tick sleep + command issuing through DroneAPI.
    """
    state["tick_count"] = state.get("tick_count", 0) + 1

    extra_tick = state["tick_count"] - STRATEGY2_MAX_TICKS_PER_OUTER
    if extra_tick > STRATEGY2_EXTRA_TICKS:
        return {"action": ACT_ABORT_LAND}

    if extra_tick > 0:
        effective_land_trigger = (
            land_trigger_percent + STRATEGY2_EXTRA_TRIGGER_STEP_PERCENT * extra_tick
        )
        consecutive_required = STRATEGY2_EXTRA_CONSECUTIVE_REQUIRED
    else:
        effective_land_trigger = land_trigger_percent
        consecutive_required = STRATEGY2_CONSECUTIVE_REQUIRED

    if is_inside_trigger_zone(dx, dy, trigger_percent=effective_land_trigger):
        if not was_tracked:
            state["consecutive_centered"] = state.get("consecutive_centered", 0) + 1
            if state["consecutive_centered"] >= consecutive_required:
                return {"action": ACT_LAND}
        # Tracked frames keep the count but never issue a stale correction.
        return {"action": ACT_HOLD}

    state["consecutive_centered"] = 0
    command = compute_correction(
        dx,
        dy,
        threshold_percent,
        pid_input_limit=SIMPLE_CENTERING_PID_INPUT_LIMIT,
        pid_input_limit_near=SIMPLE_CENTERING_PID_INPUT_LIMIT_NEAR,
    )
    return {"action": ACT_CORRECT, "command": command}
