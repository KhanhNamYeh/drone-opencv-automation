# Debug Notes

## Current Known Risks

- Camera startup currently requires `Picamera2` and a working Pi camera. On non-Pi machines, `CameraManager` import or initialization may fail.
- Simulation mode still starts the real camera path before vehicle initialization, so `python main.py --simulation --mission cam` may fail without camera hardware.
- The current CLI accepts `--auto-mode simple` and `--auto-mode map` (plus the bare `line`/`map`/`video` keyword shortcuts and the `--use-line`/`--video`/`--stream-mode` flags); there is no active `--while` flag or `while` autonomous planner in the current code.
- Local processed-frame preview is now the default display path. It requires an OpenCV GUI-capable environment and a configured display such as the Pi desktop over RealVNC. If no display is available, startup should continue with camera processing but without a preview window.
- RealVNC still encodes the desktop screen, so live local preview has CPU/network cost. Keep the processed preview small and throttled rather than showing raw, processed, and mask views at once.
- Pixhawk connection defaults to `/dev/ttyAMA0` at `115200`; bench setups may need a different serial path or MAVProxy UDP address.
- Custom armability depends on rangefinder distance and either ALTHOLD/LOITER or EKF relative horizontal prediction from optical flow.
- `src/hardware/servo_state.json` is environment state. Both `simple` and `map` autonomous modes actuate GPIO servos via `controller.servo.run_next_servo()` after each successful target centering (one drop per item in the active color sequence), so bench-test servo state before running either mode on hardware. Simple mode reads its `mission_circle` sequence from `src/config/centering.json`; map mode reads its sequence and station cells from `src/config/map_mission.json`.
- Matrix mode is the current project-goal autonomous baseline. It scans known matrix geometry and discovers targets during flight; it does not use a preloaded occupied-cell map.
- Simple and matrix planner position tracking is now planner-side velocity integration from Pixhawk-reported velocity. It prefers fresh Pixhawk `LOCAL_POSITION_NED.vx/vy` from ArduPilot's fused local estimate and falls back to DroneKit `vehicle.velocity`. It is no longer command-count based, but it is still not a fully validated optical-flow position-estimation loop.
- Horizontal planner movement is gated on GUIDED/armed/non-critical/rangefinder altitude readiness and aborts to landing if no measured movement is observed for 3 seconds during commanded movement.
- Autonomous yaw lock uses zero-yaw-rate hold with body-frame velocity commands. A practical simple-mode test on 2026-05-13 showed that sending the captured yaw as a body-frame yaw target caused an unintended large yaw turn.
- The centering success threshold now defaults to `5.0` percent from `src/config/centering.json`. This is intentionally tighter than the old hard-coded value; if detector jitter or lighting prevents stable success, tune that JSON file during bench testing before changing control logic.
- The broad pipeline review identified possible future improvements, but those changes are not implemented unless represented in current code and tests.
- The web return-home event references `drone_controller.return_home`, which is currently a boolean controller attribute rather than a callable return-home method. The controller exposes `return_home_blind(...)` and `return_home_by_line(...)`; treat the web return-home command as a known integration issue before relying on it.
- `CameraManager.gen_hsv_frames()` now emits a waiting frame when no mask exists. Verify direct `/mask_feed` behavior during bench tests before demos.
- Generated `__pycache__/`, `*.pyc`, and local `logs/` output are currently present in the working tree after local runs. Treat them as generated artifacts, not source.
- Archived scripts may still be useful for manual hardware diagnosis, but they are not part of the active `cam` mission path.

## Cleanup Results

- Archived likely-unused code under `archive/unused_2026-05-07/`.
- Generated `__pycache__/` cleanup is not durable after local Python runs; ignore or remove generated cache files before sharing this tree.
- Translated active comments, docstrings, logs, CLI help, and UI labels to English without intentional control-logic changes.
- Renamed detector files to canonical names (2026-05-14): `target_detector.py` -> `single_color_circle_detector.py` (class `SingleColorCircleDetector`), `line_detector_v5_improve.py` -> `line_detector.py`, `triangle_detector_V3.py` -> `triangle_h_detector.py`. Original pre-rename files are archived under `archive/renamed_2026-05-14/`.
- Merged `SingleColorCircleDetector` into `CircleDetector` as a single unified detector with a `detect(frame, target_color="any")` method. Deleted `src/detectors/single_color_circle_detector.py` and the dead shim `src/detectors/target_detector.py`. HSV ranges, tracking state, and ellipse fallback live in one place. `CameraManager` now exposes just `self.detector`.
- Fixed red-circle-detected-as-blue bug: `Picamera2` with `format="RGB888"` returns BGR-ordered arrays, but `_camera_stream_loop` previously called `cv2.cvtColor(img, COLOR_RGB2BGR)` on the capture, swapping the channels and shifting red hues into the blue HSV band. The conversion has been removed; the capture array is fed directly to the detector and JPEG encoder, both of which expect BGR. The legacy RGB-pixel post-classifier (`_classify_masked_rgb_color`) is no longer needed and has been removed.
- Changed `CameraManager` default `target_color` from `"red"` to `"any"` so manual mode detects all supported circles immediately without waiting for planner to call `set_any_circle_detection()`.
- `CircleDetector`: added ellipse fallback for tilted circles (aspect ratio >= 0.67, `SOFT_CIRCULARITY_FLOOR = 0.55`); applies GaussianBlur(BGR, 5x5) before HSV conversion to reduce Hue jitter near 0/180; `MIN_CIRCLE_AREA = 900`, `MIN_CIRCLE_RADIUS = 10`, `CIRCULARITY_THRESHOLD = 0.7`, `MAX_TRACKING_TIME = 1.2 s`.
- Added Schmitt-trigger hysteresis to `evaluate_centering_status` (`release_threshold_factor=1.5`): count holds when offset is between threshold and release_threshold instead of resetting immediately. This affects only the camera_manager UI display path; the planner's own `_is_centered` counter is unchanged and still resets on any threshold breach.
- Added `pid_input_limit_near=1.0` in `_command_centering_correction`: when both raw offsets are within `2 * threshold` (10% zone at default 5%), the PID input limit drops from 2.0 -> 1.0, halving the correction command near center to prevent overshoot. Bench-test this behavior if centering feels sluggish close to center; remove the near-center limit by setting `pid_input_limit_near=2.0`.
- Simple planner centering rewritten as a discrete detect-nudge-stop-detect cycle (no cumulative hold timer, no simulated servo, no second forward segment). Each Strategy 1 correction issues one direct centering command without moving-average history, holds it for `STRATEGY1_COMMAND_HOLD_S` (0.3 s), sends a centering stop with history cleared, then blocks in `_wait_until_stopped` until measured speed drops below `CENTERING_STOP_SPEED_M_S` (0.05 m/s) or `CENTERING_STOP_MAX_WAIT_S` (2 s) elapses. If stop telemetry is missing or times out, Strategy 1 adds `CENTERING_STOP_FALLBACK_SETTLE_S` (1.5 s) before the next detector read. Landing still requires a fresh (non-tracked) detection inside `LAND_TRIGGER_PERCENT` (20%). Tracked-only or memory-recalled detections inside the trigger zone hold position and do not issue stale corrections; edge/lost/timeout failures land in place.
- Strategy 2 streaming centering now holds instead of correcting when a tracked or memory-recalled frame is inside the 20% land-trigger zone. Such frames preserve the current fresh-frame counter but cannot trigger landing. Strategy 2 also has a separate `STRATEGY2_MAX_EDGE_TICKS` budget for repeated edge corrections, while `STRATEGY2_MAX_TICKS_PER_OUTER` remains the total streaming safety bound.
- Fixed: `MIN_TILT_ASPECT_RATIO` and `SOFT_CIRCULARITY_FLOOR` were defined after the class body in `single_color_circle_detector.py`; moved to top of file (2026-05-14). Runtime behavior unchanged.
- Added `DetectLogger` (`src/utils/detect_logger.py`) writing one JSON line per successful circle detection to `detect.jsonl` in the active mission session directory when available. Fields: `seq`, `ts_utc/ts_local`, `color`, `circle.x/y/radius`, `dx_percent/dy_percent`, `ellipse_fallback`, `was_tracked`, `frame_width/height`. At 15 FPS detect this produces ~900 entries/minute; flushed per write. Camera manager attaches logger via `set_detect_logger(...)` from `Mission.start()`.
- Reduced web stream FPS: `MAIN_STREAM_FPS` 30 -> 15, `MASK_STREAM_FPS` 4 -> 2, `STREAM_JPEG_QUALITY` 70 -> 60. Added `DETECT_FPS=15` in `constants.py` and skip-frame logic in `_camera_stream_loop` so detection runs at <= 15 fps while Picamera2 still captures at full rate for preview smoothness.

## Mission Log Notes

- `logs/YYYYMMDD_mission_N_HHMM/events.jsonl` remains JSONL: one valid JSON object per line. `N` increments for each local GMT+7 date and resets on the next date. Each record includes sequential `event_id` and `event_label` values, millisecond `timestamp_utc` and fixed-GMT+7 `timestamp_local`, and numeric event values rounded to at most three decimal places.

## Bench Checklist Before Flight

- Camera stream starts and the local processed-frame preview updates smoothly. Select `web` only when browser access, web controls, or `/centering_status` debugging is needed. Open `/mask_feed` directly when mask debugging is needed.
- Pixhawk connects on the expected serial or UDP endpoint.
- Arm prevention/readiness behaves as expected when rangefinder or optical-flow readiness is missing.
- Rangefinder distance is visible and plausible.
- Optical-flow quality is visible and plausible.
- Simple `cam` autonomous mode centers the configured `mission_circle` sequence and fires one GPIO servo drop per successful centering. Run separate labeled hardware tests with servo state prepared before relying on servo actuation.
- Circle detection reports red, yellow, or blue targets through the camera manager's `any` mode.
- The processed video feed shows the camera-center marker, detected circle center, centering status line, and `/centering_status` panel. Confirm success appears only after the centers are visually close; expect display-only hysteresis near the threshold. Simple-mode autonomous centering completes only on fresh detections inside `LAND_TRIGGER_PERCENT` (20%) on both axes; tracked/memory frames in that zone should hold without nudging, so visually verify the drone is well inside the marker before takeoff scenarios that expect a centered landing.
- Landing command from mission and web UI works on a controlled bench setup.
- Failsafe transition to LAND/RTL is observed and documented.
- In map mode, servo state is reset or intentionally prepared before flight.
- In map mode, the configured stations can be navigated, centered, and dropped in a controlled props-off/GPIO bench run before flight.

## Test Log

- Passed: `python -m unittest src.test.test_mission_startup_mode`.
- Passed: `python -m unittest src.test.test_cli_auto_mode`.
- Passed: `python -m unittest src.test.test_camera_target_path_planner`.
- Passed: `python -m unittest src.test.test_cli_auto_mode src.test.test_mission_startup_mode src.test.test_camera_target_path_planner`.
- Passed: `python -m compileall main.py src`.
- Passed after centering-status and threshold updates: `python -m unittest src.test.test_cli_auto_mode src.test.test_mission_startup_mode src.test.test_camera_target_path_planner`.
- Passed after centering-status and threshold updates: `python -m compileall main.py src`.
- Passed after testing improvements: `python -m unittest discover -s src\test -p "test_*.py"` with 52 tests, 3 skipped because Flask is not installed.
- Passed after testing improvements: `python -m compileall main.py src`.
- Passed after takeoff and measured-motion upgrade: `python -m unittest src.test.test_camera_target_path_planner src.test.test_altitude_failsafe`.
- Passed after takeoff and measured-motion upgrade: `python -m compileall main.py src`.
- Passed after takeoff and measured-motion upgrade: `python -m unittest discover -s src\test -p "test_*.py"` with 64 tests, 3 skipped because Flask is not installed.
- Passed after mission logging integration: `python -m unittest src.test.test_mission_logger src.test.test_camera_target_path_planner src.test.test_altitude_failsafe src.test.test_mission_startup_mode`.
- Passed after mission logging integration: `python -m unittest discover -s src\test -p "test_*.py"` with 70 tests, 3 skipped because Flask is not installed.
- Passed after mission logging integration: `python -m compileall main.py src`.
- Passed after local preview mode implementation: `python -m unittest src.test.test_mission_startup_mode src.test.test_camera_stream_generators`.
- Passed after local preview mode implementation: `python -m unittest discover -s src/test -p "test_*.py"` with 77 tests, 3 skipped because Flask is not installed.
- Passed after local preview mode implementation: `python -m compileall main.py src`.
- Passed after autonomous yaw-lock update: `python -m unittest src.test.test_camera_target_path_planner`.
- Passed after autonomous yaw-lock update: `python -m unittest discover -s src/test -p "test_*.py"` with 79 tests, 3 skipped because Flask is not installed.
- Passed after autonomous yaw-lock update: `python -m compileall main.py src`.
- Passed after yaw-rate hold fix: `python -m unittest src.test.test_camera_target_path_planner`.
- Passed after yaw-rate hold fix: `python -m unittest src.test.test_altitude_failsafe`.
- Passed after yaw-rate hold fix: `python -m unittest discover -s src/test -p "test_*.py"` with 82 tests, 3 skipped because Flask is not installed.
- Passed after yaw-rate hold fix: `python -m compileall main.py src`.
- Passed after numbered GMT+7 mission logging update: `python -m unittest src.test.test_mission_logger`.
- Passed after numbered GMT+7 mission logging update: `python -m unittest discover -s src/test -p "test_*.py"` with 82 tests, 3 skipped because Flask is not installed.
- Passed after numbered GMT+7 mission logging update: `python -m compileall main.py src`.
- Passed after detect/centering/stream improvements (2026-05-14): `python -m unittest discover -s src/test -p "test_*.py"` with 98 tests, 3 skipped because Flask is not installed.
- Passed after detect/centering/stream improvements (2026-05-14): `python -m compileall main.py src`.
- Passed after optical-flow planner estimation upgrade: `python -m unittest src.test.test_altitude_failsafe src.test.test_mission_logger`.
- Passed after optical-flow planner estimation upgrade: `python -m unittest discover -s src/test -p "test_*.py"` with 85 tests, 3 skipped because Flask is not installed.
- Passed after optical-flow planner estimation upgrade: `python -m compileall main.py src`.
- Passed after shared stop-and-gentle-centering update: `python -m unittest src.test.test_camera_target_path_planner`.
- Passed after shared stop-and-gentle-centering update: `python -m unittest discover -s src/test -p "test_*.py"` with 87 tests, 3 skipped because Flask is not installed.
- Passed after shared stop-and-gentle-centering update: `python -m compileall main.py src`.
- Passed after HSV circle detector and current web stream update: `python -m unittest src.test.test_circle_detector src.test.test_camera_stream_generators`.
- Passed after HSV circle detector and current web stream update: `python -m unittest src.test.test_web_server_routes` with 3 skipped because Flask is not installed.
- Passed after HSV circle detector and current web stream update: `python -m unittest discover -s src/test -p "test_*.py"` with 93 tests, 3 skipped because Flask is not installed.
- Passed after HSV circle detector and current web stream update: `python -m compileall main.py src`.
- Added documentation summary: `CODEBASE_SUMMARY_7.txt`.
- Passed during documentation/code audit (2026-05-16): `python -m unittest discover -s src/test -p "test_*.py"` with 98 tests, 3 skipped because Flask web dependencies are unavailable in this environment. The run emitted ResourceWarnings for unclosed `detect.jsonl` files in mission-startup test paths.
- Passed after simple center-hold update (2026-05-16): `python -m unittest src.test.test_camera_target_path_planner`.
- Passed after simple center-hold update (2026-05-16): `python -m unittest discover -s src/test -p "test_*.py"` with 102 tests, 3 skipped because Flask web dependencies are unavailable in this environment. The run emitted the existing ResourceWarnings for unclosed `detect.jsonl` files in mission-startup test paths.
- Passed after simple center-hold update (2026-05-16): `python -m compileall main.py src`.
- Passed after Strategy 1/2 centering guard update (2026-05-21): `python -m unittest src.test.test_camera_target_path_planner` with 41 tests.
- Passed after Strategy 1/2 centering guard update (2026-05-21): `python -m unittest src.test.test_mission_startup_mode` with 18 tests.
- Passed after Strategy 1/2 centering guard update (2026-05-21): `python -m unittest src.test.test_circle_detector` with 7 tests.
- Passed after Strategy 1/2 centering guard update (2026-05-21): `python -m py_compile src/controllers/path_planning.py src/controllers/detect_planner.py src/config/constants.py src/test/test_camera_target_path_planner.py`.
- Known full-discovery failure after Strategy 1/2 centering guard update (2026-05-21): `python -m unittest discover -s src\test` stops in `test_pid_controller.VehicleTargetControlTests.test_target_control_calls_pitch_and_roll_pid_when_deltas_are_zero` because the test fake `RecordingPIDController` lacks `apply_centering_pitch_kp`, while `Vehicle.control_drone(target=True)` calls that method.
- Partial: active non-hardware imports reached detector imports, then stopped because `flask` is not installed in this environment.
- Blocked: `python main.py --simulation --mission cam` failed before startup because `picamera2` is not installed in this environment.
- Blocked: `python src/utils/test_auto_home_selection.py` failed because `matplotlib` is not installed in this environment.
- Blocked: `python src/test/pid_test.py` failed because `simple_pid` is not installed in this environment.
