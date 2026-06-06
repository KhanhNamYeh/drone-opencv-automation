"""Vision-layer constants: camera, detectors, stream/preview, frame rotation.

Split out of the old ``src/config/constants.py`` (markdown/ARCHITECTURE.md section C).
"""

# Camera mount yaw misalignment relative to drone body axes (degrees).
# Applied in the circle/line detector offsets to rotate (dx, dy) from camera
# frame into drone body frame so downstream centering sees body-frame error.
ALPHA_ROTATE_DEG = 27.0

# Camera / detector framerates
DEFAULT_CAMERA_WIDTH = 640
DEFAULT_CAMERA_HEIGHT = 640
DEFAULT_CAMERA_FPS = 50
DETECT_FPS = 15
LINE_DETECT_FPS = 15
MAIN_STREAM_FPS = 5
MASK_STREAM_FPS = 2
STREAM_JPEG_QUALITY = 5

# Local OpenCV preview window
LOCAL_PREVIEW_FPS = 1
LOCAL_PREVIEW_MAX_WIDTH = 120
LOCAL_PREVIEW_MAX_HEIGHT = 64
LOCAL_PREVIEW_WINDOW_NAME = "Drone processed camera preview"

# Detect logging throttle (1 record per N successful detections)
DETECT_LOG_EVERY_N_FRAMES = 18

# Centering-status overlay (display only; the mission decision rule lives in
# src/mission/centering.py). Vision keeps its own copy so it never imports the
# mission layer.
DEFAULT_CENTERING_STABLE_FRAMES_REQUIRED = 2

# Threshold-circle (grayscale H-pad / Mission A default) detection floors
THRESHOLD_CIRCLE_MIN_AREA_PX = 10000   # px^2; smaller blobs ignored as noise
THRESHOLD_CIRCLE_CIRCULARITY = 0.6     # 4*pi*area / perimeter^2 floor
