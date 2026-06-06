# Repository Guidelines

## Project Structure & Module Organization
This repository contains a Python drone-control application with a Flask web UI.

The project is intended for autonomous Pi-to-Pixhawk drone control in GPS-denied or no-GPS environments. Optical flow supports horizontal position hold, the rangefinder is the primary altitude source, and the bottom-facing camera drives image-processing navigation for ground circles and lines. Treat image processing, automatic control, path planning, and sensor handling as mission-critical areas.

The codebase is a **3-layer architecture** (Vision / Mission / Drone) whose layers talk only through API gateways carrying immutable dataclasses — see [ARCHITECTURE.md](ARCHITECTURE.md) and [MISSION_FLOW.md](MISSION_FLOW.md). The Mission layer imports neither dronekit/picamera2 nor the controller/camera directly, so it is unit-testable on a PC with fakes.

- `main.py` is the CLI entry point for starting missions.
- `src/drone/` (Layer 3): `controller.py` (`DroneController` flight primitives), `vehicle.py` (`Vehicle`), `custom_vehicle.py` (non-GPS armability), `failsafe.py`, `pid.py`, `velocity_filter.py` (`MovingAverageFilter`), `telemetry.py` (`Telemetry` + `TelemetryCollector`), `vehicle_state.py`, `config.py` (PID/speed/timeout constants), and the gateway `api.py` (`DroneAPI`).
- `src/mission/` (Layer 2, decision): `runner.py` (`Mission` orchestration), `detect_mission.py` (`DetectMissionPlanner`), `matrix_mission.py` (map-mode Mission B), `centering.py` (centering math + streaming step), `state_machine.py`, `search_pattern.py`, `high_level_command.py` (`HighLevelCommand`/`CommandKind`), and `config.py` (planner tunables + config loaders).
- `src/vision/` (Layer 1): `camera.py` (`CameraManager`), `overlays.py`, `detectors/` (`circle.py` `CircleDetector`, `line.py` `LineDetector`), `config.py` (camera/detector constants), and the gateway `api.py` (`VisionAPI` + `TargetReport`/`LineReport`/`ThresholdReport`).
- `src/ui/` holds the optional Flask/Socket.IO web server: `web_server.py` (`WebServer`, a consumer of both gateways), `access_log_filters.py`, and `config.py` (`WEB_PORT`).
- `src/hardware/` manages GPIO servo integration; `servo.py` (`ServoController`), `servo_state.json`, and `config.py` (pins). Both `simple` and `map` autonomous modes fire a `SERVO_DROP` command after each successful target centering (one drop per item in the mission color sequence).
- `src/config/` holds the JSON runtime files (`centering.json`, `circle_colors.json`, `map_mission.json`) and their loaders. `constants.py` is now a backward-compat re-export shim; the actual constants live in the per-layer `*/config.py` modules.
- `src/infra/logging/` contains the loggers: `mission_logger.py` (`MissionLogger`) and `detect_logger.py` (`DetectLogger`).
- `src/test/` contains the unittest suite (planner, detector, logger, web-route, failsafe, and mission-startup tests).
- `templates/` and `static/` hold the web UI and vendored Bootstrap assets.
- `CODEBASE_SUMMARY_7.txt` provides a plain-language walkthrough of the active codebase for new contributors.

## Build, Test, and Development Commands
No dependency manifest is checked in. Use a virtual environment and install required packages as imports demand, such as `flask`, `flask-socketio`, `numpy`, `matplotlib`, and OpenCV-related packages.

```powershell
python -m venv .venv
.\.venv\Scripts\Activate.ps1
python main.py --simulation --mission cam
python main.py --simulation --mission cam --auto-mode map
python -m unittest discover -s src/test -p "test_*.py"
python -m unittest src.test.test_mission_startup_mode src.test.test_camera_target_path_planner
python -m unittest src.test.test_camera_target_path_planner
```

`python main.py --simulation --mission cam` starts the main mission flow without a real flight controller. The `unittest discover` command is the preferred simulation-safe automated test sequence. Some older scripts are direct Python scripts rather than a unified pytest suite.

The current `cam` mission default takeoff altitude is `DEFAULT_ALTITUDE = 2.0` m. An explicit `--altitude` value still overrides the default, and `--scale` is applied by mission startup.

The circle-centering success threshold is configured in `src/config/centering.json` and defaults to `5.0` percent. Mission startup loads this value into `DroneController.centroid_dis`; the planners and web UI centering status use the same threshold, while the UI/status helper adds display-only hysteresis to reduce flicker.

Autonomous mode selection is split into `simple` and `map`. Both run the same `DetectMissionPlanner` (in `src/mission/detect_mission.py`) as a three-phase Mission A -> B -> C flow; the `--auto-mode` value sets `map_mode` on the planner. Per the planner rules there is no landing between phases — phase failures are logged and skipped rather than aborting to land.

- `--auto-mode simple` is the default. Mission B searches forward up to `SEARCH_SEGMENT_DISTANCE_M * scale` meters for each color in `src/config/centering.json` `mission_circle`, centers with the selected Strategy 1/2/3 logic, and fires a servo drop after each successful centering. Landing-trigger detection requires a fresh (not tracked) in-trigger confirmation; tracked or memory-recalled in-trigger frames hold position and do not issue stale corrections.
- `--auto-mode map` (bare keyword `map` also works) reuses the same planner with `map_mode=True`: Mission B becomes matrix navigation between the known stations defined in `src/config/map_mission.json` (dead-reckon hop, then snap-localize after each centering success), firing one servo per station. Mission A and Mission C are unchanged.
- `--use-line` (bare keyword `line`) switches Mission A to the white-line follow variant; `--video` (bare keyword `video`) forces a web-preview/manual recording-only session that writes `camera.h264` and skips all image processing.
- Invalid CLI auto-mode values are rejected by argparse. Invalid terminal autonomous-mode responses default to `simple`.

## Coding Style & Naming Conventions
Use Python 3 with 4-space indentation. Keep module and function names in `snake_case`, class names in `PascalCase`, and constants in `UPPER_SNAKE_CASE`. Follow existing package imports from `src.*`. Keep configuration values in `src/config/` rather than hard-coding mission constants across controllers or detectors.

## Testing Guidelines
Add focused tests near the affected area: planner tests in `src/test/test_camera_target_path_planner.py`, detector tests in `src/test/test_circle_detector.py`, logger tests in `src/test/test_mission_logger.py`, and hardware or mission smoke scripts in `src/test/`. Prefer deterministic, simulation-safe tests for path optimization, PID behavior, detector math, and planner state transitions. Avoid tests that arm motors, connect to `/dev/ttyAMA0`, or require a live camera unless clearly labeled as hardware integration tests.

Keep the simple planner tests passing when modifying map-mode behavior. The simple planner tests cover: forward search progress driven by measured velocity, target-acquire stop/brake, the Strategy 1/2 centering behavior, the fresh-frame land trigger, tracked/memory in-trigger hold, edge correction budget, centering timeout, sustained target-loss recovery, search-segment exhaustion handling, and yaw-lock usage. Add map-mode tests for station visit order, dead-reckon hop and snap-after-center localization, target loss, per-station servo drops, and full-sequence completion.

Web route tests skip automatically when Flask dependencies are unavailable. Do not treat skipped Flask route tests as hardware failures; install Flask and Flask-SocketIO to run them.

## Commit & Pull Request Guidelines
Git history is not available in this working tree, so no project-specific commit convention can be inferred. Use concise imperative commit messages, for example `Add simulation guard for landing flow`. Pull requests should describe the mission or hardware scenario affected, list commands run, note required devices or calibration files, and include screenshots when changing `templates/` or `static/`.

## Security & Configuration Tips
Treat flight-controller addresses, calibration JSON, and hardware state files as environment-specific. Do not commit generated `__pycache__/` files, logs, camera captures, or local secrets. Test hardware-affecting changes in `--simulation` first, then on a controlled bench setup before flight.
