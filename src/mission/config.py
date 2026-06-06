"""Mission-layer constants + config loaders (the decision layer's tunables).

Split out of the old ``src/config/constants.py`` (markdown/ARCHITECTURE.md section C).
All knobs that influence *mission decisions* (land trigger, search/acquire,
centering loop bounds, line-follow, Mission A/B/C, map hop, strategy) live
here. The JSON-backed loaders (``centering.json`` / ``map_mission.json``) are
re-exported so mission code has a single config import.
"""

# --- Re-exported config loaders (single import surface for mission code) ---
from src.config.centering import (  # noqa: F401
    DEFAULT_CENTERING_THRESHOLD_PERCENT,
    DEFAULT_SERVO_DROP_HOVER_S,
    SUPPORTED_MISSION_COLORS,
    load_centering_threshold_percent,
    load_expected_area_px,
    load_land_trigger_percent,
    load_mission_circle,
    load_servo_drop_hover_s,
    normalize_centering_threshold_percent,
    normalize_expected_area_px,
    normalize_land_trigger_percent,
    normalize_mission_circle,
    normalize_servo_drop_hover_s,
)
from src.config.map_mission import (  # noqa: F401
    MAP_HOP_OVERSHOOT_MARGIN_DEFAULT,
    load_map_mission_config,
    visit_plan_for_mission_circle,
)

# --- Landing trigger ---------------------------------------------------------
LAND_TRIGGER_PERCENT = 20.0
POST_CENTERING_HOLD_S = 5.0

# --- Search-forward stage ----------------------------------------------------
SEARCH_FORWARD_SPEED_M_S = 0.2
SEARCH_SEGMENT_DISTANCE_M = 10.0

# --- Target-acquire (stop + brake + settle before centering) ----------------
TARGET_ACQUIRE_SETTLE_S = 1.0
TARGET_ACQUIRE_BRAKE_S = 0.3
TARGET_ACQUIRE_BRAKE_GAIN = 0.6
TARGET_ACQUIRE_BRAKE_TICK_S = 0.02
TARGET_ACQUIRE_BRAKE_MIN_SPEED_M_S = 0.05

# --- Centering loop safety bounds -------------------------------------------
CENTER_HOLD_MAX_ATTEMPT_S = 40.0
CENTER_HOLD_LOST_RECOVERY_S = 4.0
CENTER_HOLD_EDGE_PERCENT = 60.0

# --- "Wait until stopped" helper --------------------------------------------
CENTERING_STOP_SPEED_M_S = 0.05
CENTERING_STOP_MAX_WAIT_S = 2.0
CENTERING_STOP_FALLBACK_SETTLE_S = 1.5

# --- Pre-detect velocity gate -----------------------------------------------
CENTERING_PREDETECT_SPEED_M_S = 0.05
CENTERING_PREDETECT_MAX_WAIT_S = 4.0

# --- Shared centering correction (PID input shaping) ------------------------
SIMPLE_CENTERING_PID_INPUT_LIMIT = 1.0
SIMPLE_CENTERING_PID_INPUT_LIMIT_NEAR = 1.0
DEFAULT_CENTERING_CLAMP_PERCENT = 70.0
DEFAULT_CENTERING_DEADBAND_RATIO = 0.5
DEFAULT_CENTERING_PID_INPUT_LIMIT = 2.0

# --- Centering status display ------------------------------------------------
DEFAULT_CENTERING_STABLE_FRAMES_REQUIRED = 2

# --- Movement-readiness watchdog --------------------------------------------
NO_MEASURED_MOVEMENT_TIMEOUT_S = 10.0

# --- Mission A: line follow (white line) -------------------------------------
LINE_DETECT_FPS = 15
LINE_FOLLOW_BETA = 0.003           # m/s per dx%; 100% dx -> 0.3 m/s vel_x
LINE_UPPER_REGION_RATIO = 0.8      # mid_y_px > height * ratio => line rời nửa trên
LINE_VANISH_CONSECUTIVE_FRAMES = 3
LINE_FOLLOW_WARMUP_S = 7.0
LINE_FOLLOW_FAR_THRESHOLD_PERCENT = 30.0
LINE_FOLLOW_FAR_BOOST = 2.0

# Mission A (line map only) — return-to-line-end + stabilize before Mission B.
LINE_END_RECENTER_RATIO = 0.5
MISSION_A_RETURN_MAX_DISTANCE_M = 0.5
MISSION_A_STABILIZE_MAX_WAIT_S = 5.0

# Mission B (map mode) first-station search-segment for line+map flow.
MISSION_B_LINE_MAP_FIRST_SEARCH_DISTANCE_M = 0.1
MISSION_B_F1_NO_MOVEMENT_TIMEOUT_S = 30.0

# --- Map mission (Mission B = matrix navigation) -----------------------------
# MAP_HOP_OVERSHOOT_MARGIN_DEFAULT re-exported from src.config.map_mission above.

# --- Mission A threshold-wait (default Mission A variant) --------------------
THRESHOLD_CIRCLE_MIN_AREA_PX = 10000
THRESHOLD_CIRCLE_CIRCULARITY = 0.6

# --- Mission C: backward → line follow → land --------------------------------
MISSION_C_BACKWARD_SPEED_M_S = SEARCH_FORWARD_SPEED_M_S
MISSION_C_SEARCH_DISTANCE_M = SEARCH_SEGMENT_DISTANCE_M
MISSION_C_LINE_VANISH_FRAMES = 5

# --- Mission C: H-landing pad (only for `python main.py line map`) -----------
H_LAND_CENTERING_TIMEOUT_S = 15.0
H_LAND_LAND_TRIGGER_PERCENT = 20.0

# --- Centering: streaming (continuous correction stream) ---------------------
STRATEGY2_TICK_S = 0.12
STRATEGY2_CONSECUTIVE_REQUIRED = 2
STRATEGY2_MAX_TICKS_PER_OUTER = 50
STRATEGY2_EXTRA_TICKS = 5
STRATEGY2_EXTRA_TRIGGER_STEP_PERCENT = 1.0
STRATEGY2_EXTRA_CONSECUTIVE_REQUIRED = 1

# Default centering strategy selector (only streaming exists today).
DEFAULT_CENTERING_STRATEGY = 2
