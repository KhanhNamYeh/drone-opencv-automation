"""Drone-layer constants: PID, speed/yaw limits, arm/takeoff/mode timeouts.

Split out of the old monolithic ``src/config/constants.py`` (markdown/ARCHITECTURE.md
section C). These belong to Layer 3 (flight control) only; Mission/Vision must
not import them.
"""

# PID Controller Settings
USE_PID_PITCH = True
USE_PID_ROLL = True

# Movement constraints
MAX_SPEED = 0.2    # m/s
MAX_YAW = 10       # deg/s

# PID coefficients
P_PITCH = 0.32
I_PITCH = 0.0
D_PITCH = 0.008

# Centering ("kéo tâm") pitch gain shaping.
CENTERING_P_PITCH_MIN_SCALE = 0.14
CENTERING_P_PITCH_MAX_SCALE = 1.0
CENTERING_NEAR_THRESHOLD_PERCENT = 5.0
CENTERING_FAR_THRESHOLD_PERCENT = 30.0

P_YAW = 0.015
I_YAW = 0
D_YAW = 0.008

P_ROLL = 0.3
I_ROLL = 0.0
D_ROLL = 0.08

# Timeouts and intervals
INITIALIZE_TIMEOUT = 60            # Initialization timeout in seconds
SWITCH_MODE_CHECK_TIME = 0.5       # Mode switching check time period in seconds
SWITCH_MODE_TIMEOUT = 4            # Mode switching timeout in seconds
ARM_CHECK_TIME = 0.5               # Arming check time in seconds
ARM_TIMEOUT = 2                    # Arming timeout in seconds
TAKEOFF_ALT_SCALER = 0.9           # Taking off target altitude threshold scaler
STD_CHECK_TIME = 1                 # Standard check time in seconds
FS_SLEEP_TIME = 10                 # Failsafe sleep time in seconds
LOITER_HOVER_THROTTLE = 1500       # Loiter hover throttle level

# Post-flight autopilot reboot dwell (see Vehicle.exit()).
AUTOPILOT_REBOOT_DWELL_S = 2.0

ALTITUDE_FAILSAFE_CHECK_TIME = 0.5  # Altitude failsafe check interval in seconds
FLIGHT_STATUS_PRINT_TIME = 1.0      # Flight telemetry terminal print interval in seconds

# Target altitude (m)
DEFAULT_ALTITUDE = 4.2

# Movement-readiness watchdog (telemetry-driven; used by mission via DroneAPI).
NO_MEASURED_MOVEMENT_TIMEOUT_S = 10.0
