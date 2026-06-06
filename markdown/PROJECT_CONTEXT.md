# Project Context

## Current Production Path

This project is a Python drone-control application for the Raspberry Pi 5, Pixhawk, optical flow, rangefinder, camera image processing, a default local OpenCV preview, and an optional Flask/Socket.IO web UI.

The project goal is autonomous drone control in GPS-denied or no-GPS environments using a Raspberry Pi and Pixhawk. Position hold and navigation must be driven by onboard sensors and image processing rather than GPS.

The current final-goal mission is `map` autonomous mode. The matrix geometry, station cells, color sequence, and visit plan are defined up front in `src/config/map_mission.json`. Map mode dead-reckons between the known station cells, uses the camera to center over each target and snap-localize its position, triggers one servo per station, and proceeds into the line-based return phase through the existing controller flow.

Circle-centering success is configurable in `src/config/centering.json`. The current default threshold is `5.0` percent. That JSON also controls the simple-mode ordered circle sequence through `mission_circle`; map mode reads its color sequence from `map_mission.json` instead. Autonomous planners use a strict `< threshold` rule for tight centering status, while the land trigger uses the separate `LAND_TRIGGER_PERCENT` threshold. The CameraManager UI/status helper uses the same centering threshold with display-only Schmitt hysteresis to avoid flicker near the boundary.

For a plain-language walkthrough of how the active codebase works, read `CODEBASE_SUMMARY_7.txt`.

## Navigation and Perception Priorities

- Optical flow is the primary horizontal movement sensor. Treat it as critical for detecting drift, preventing unwanted motion, and holding position.
- The rangefinder is the primary altitude sensor, although other altitude sources may also be present.
- The bottom-facing camera points straight down and is used for image processing against ground targets, typically circles and lines.
- Image processing and automatic drone control are mission-critical. Changes to detectors, camera processing, path planning, PID/control loops, or sensor fusion should be treated as high priority and tested carefully in simulation before hardware use.

The supported mission flow is:

```powershell
python main.py --mission cam
python main.py --mission cam --auto-mode map
```

After the camera stream starts, the cam mission prompts for how to preview the processed camera frame:

```text
Select preview mode [local/web/none] (default local):
```

Empty input selects the direct local OpenCV preview window on the Pi. `web` starts the existing Flask/Socket.IO UI, and `none` keeps camera capture and detector processing active without a visual preview. The local preview shows the processed frame only, including the existing overlays for detected circles, camera center, dx/dy, color, and centering status.

After preview selection, the cam mission prompts:

```text
Select control mode [manual/auto] (default manual):
```

Empty input selects manual monitoring mode. Manual mode keeps camera streaming, detector processing, target switching, and the selected preview mode alive without Pixhawk initialization, arming, takeoff, or autonomous planner startup. Autonomous mode continues the existing flight startup and mission path.

Autonomous mode has a separate planner selection:

```text
Select autonomous mode [simple/map] (default simple):
```

`simple` is the default and preserves the per-color search-and-center behavior. `map` runs the same planner with `map_mode=True` (matrix navigation between the known stations in `map_mission.json`) and is the main project-goal mode. Invalid terminal autonomous-mode input falls back to `simple`; invalid CLI `--auto-mode` values are rejected by argparse.

Use simulation first when possible:

```powershell
python main.py --simulation --mission cam
python main.py --simulation --mission cam --auto-mode map
```

## Hardware Assumptions

- Compute: Raspberry Pi 5.
- Flight controller: Pixhawk connected by serial, default `/dev/ttyAMA0` at `115200`.
- Position readiness: optical flow and rangefinder are required by the custom DroneKit vehicle logic.
- Camera: Pi camera through `picamera2`, used for target detection and the web video stream.
- Actuation: GPIO servos are driven through `src/hardware/servo.py` (`ServoController`), and persistent state is stored in `src/hardware/servo_state.json`. Both `simple` and `map` autonomous modes call `controller.servo.run_next_servo()` after each successful centering (one drop per item in the active color sequence).

## Supported Mission

The `cam` mission is the active path. By default it takes off to `DEFAULT_ALTITUDE = 2.0` m unless `--altitude` is provided:

1. `main.py` parses CLI options.
2. `src/mission/runner.py` (`Mission`) starts the camera stream.
3. `src/mission/runner.py` starts the selected preview mode: local OpenCV by default, Flask/Socket.IO only when `web` is selected, or no preview when `none` is selected.
4. `src/drone/controller.py` (`DroneController`) initializes the vehicle, arms, takes off, and handles landing.
5. `src/mission/runner.py` builds the selected planner with the gateways (`DetectMissionPlanner(vision_api, drone_api, ...)`).
6. The runner starts the planner on a mission thread (`planner.run(scale)`). Both modes run `DetectMissionPlanner` from `src/mission/detect_mission.py`, reusing centering math from `src/mission/centering.py` (map mode delegates Mission B to `src/mission/matrix_mission.py`); `--auto-mode map` sets `map_mode=True`. The planner only calls `DroneAPI`/`VisionAPI`.

The planner runs a three-phase Mission A -> B -> C flow with a no-landing-between-phases rule (failed phases are logged and skipped, not aborted to land). Mission A flies forward until ready to center (white-line follow with `--use-line`, otherwise first-color circle wait). Mission C returns along the line.

Simple-mode Mission B: for each color in `mission_circle` fly forward up to `SEARCH_SEGMENT_DISTANCE_M * scale` meters while searching for that calibrated circle, stop/brake/settle when detected, and center using the selected strategy. Strategy 1 is a discrete detect -> direct nudge -> stop -> wait/settle -> detect cycle. Strategy 2 streams direct correction ticks and requires consecutive fresh in-trigger frames. A fresh detection inside `LAND_TRIGGER_PERCENT` (20%) completes centering; tracked-only and memory-recalled frames inside the trigger zone hold position and never trigger completion or stale correction. On centering timeout (`CENTER_HOLD_MAX_ATTEMPT_S = 60 s`), sustained target loss, edge recovery exhaustion, strategy budget exhaustion, or search-segment exhaustion, the color is skipped. After each successful centering, a servo is fired.

Map-mode Mission B: dead-reckon between the known station cells from `src/config/map_mission.json` in the resolved visit-plan order, center on each station's circle using the shared camera-delta command path, snap-localize `position_now` to the station's matrix coordinate after centering so drift does not accumulate, and fire one servo per station. Per-station failures are skipped, then the planner proceeds into Mission C.

The local preview is the default processed-frame display for Pi/VNC use. RealVNC still has to encode the screen, so keep the preview small and throttled. The optional web UI remains available for browser-based debugging, web landing controls, and `/centering_status`; polling `/centering_status` is filtered from Werkzeug access logs to avoid terminal spam.

The current map implementation is an active baseline, not a final validated flight solution. It uses classical computer vision and planner-side position tracking integrated from Pixhawk-reported velocity, preferring fresh Pixhawk `LOCAL_POSITION_NED.vx/vy` when ArduPilot forwards it and falling back to DroneKit `vehicle.velocity`; command count alone no longer advances planner distance. Future improvements should be proposed and tested separately before changing safety-critical flight behavior.

## Safety Priorities

Do not change safety-critical behavior without an explicit review step. This includes failsafe handling, arming, takeoff, landing, mode switching, MAVLink movement commands, Pixhawk connection behavior, rangefinder handling, optical-flow readiness, and emergency stop paths.

Translation and documentation cleanup are allowed as long as behavior stays unchanged.

## Current Assumptions

- `main.py --mission cam` is the primary supported flow.
- Local processed-frame preview is the default display path; Flask starts only when `web` is selected at the preview prompt.
- The simple `cam` autonomous mode uses `src/config/centering.json` `mission_circle` as the ordered target list; map mode reads its color sequence from `src/config/map_mission.json`. Both modes fire one GPIO servo drop per successful centering.
- Map autonomous mode navigates between the known station cells defined in `src/config/map_mission.json` (it does not blind-scan); the camera is used for fine centering and snap-localization at each station.
- Centering status and the camera-center overlay are observability features. The configured `centering.json` threshold intentionally feeds the existing planner success threshold through `DroneController.centroid_dis`; the UI/status hysteresis is display-only and does not change the planners' strict centering rule.
- The broad pipeline review identified possible future improvements, but those improvements have not been implemented unless they are already represented in code and tests.
- Older detector variants, direct hardware bench scripts, and duplicate controller code are archived before any permanent deletion. The previous `SingleColorCircleDetector` and `TargetDetector` shim have been merged into the unified `CircleDetector` (single `detect(frame, target_color)` API).
- `__pycache__/` and other generated files should not be committed.
- Comments, docstrings, CLI help, logs, and UI labels should be English.
