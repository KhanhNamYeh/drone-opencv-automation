# Architecture

## Entry Point

`main.py` is the CLI entry point. It parses `--mission`, `--fc`, `--baud`, `--simulation`, `--altitude`, `--scale`, `--auto-mode` (`simple`/`map`), `--stream-mode` (`normal`/`masked`), `--use-line`, and `--video`. Bare keyword positionals are accepted as shortcuts: `line` -> `--use-line`, `map` -> `--auto-mode map`, `video` -> `--video`. The only supported mission is `cam`.

New contributors should also read `CODEBASE_SUMMARY_7.txt` for a plain-language overview of this runtime flow.

## 3-Layer Architecture (Vision / Mission / Drone)

The code is organised into three layers that communicate **only through API
gateways carrying immutable dataclasses** — no cross-layer class imports. This
lets the Mission layer be unit-tested on a PC with fakes (no Pixhawk/camera).

- **Vision** (`src/vision/`): `camera.py` (`CameraManager` capture+detect),
  `detectors/` (`circle.py`, `line.py`), `overlays.py`, and the gateway
  `api.py` (`VisionAPI` + `TargetReport`/`LineReport`/`ThresholdReport`).
- **Mission** (`src/mission/`): the decision layer. `runner.py` (`Mission`
  orchestrator), `detect_mission.py` (`DetectMissionPlanner`),
  `matrix_mission.py` (map-mode Mission B), `centering.py` (centering math),
  `state_machine.py`, `search_pattern.py`, `high_level_command.py`
  (`HighLevelCommand` + `CommandKind`), and `config.py` (planner tunables +
  config loaders).
- **Drone** (`src/drone/`): `controller.py` (`DroneController` flight
  primitives), `vehicle.py`, `custom_vehicle.py`, `pid.py`, `failsafe.py`,
  `velocity_filter.py`, `telemetry.py` (`Telemetry` + `TelemetryCollector`),
  and the gateway `api.py` (`DroneAPI`).
- **Cross-cutting**: `src/hardware/` (servo), `src/infra/logging/`
  (mission/detect loggers), `src/ui/` (Flask web preview, a consumer of both
  gateways). Constants are split per layer into `*/config.py`;
  `src/config/` holds the JSON runtime files (and a back-compat
  `constants.py` re-export shim).

Gateways: `VisionAPI` (Vision→Mission reports + Mission→Vision detector
control), `DroneAPI.command(HighLevelCommand)` (Mission→Drone), and
`DroneAPI.get_telemetry() -> Telemetry` (Drone→Mission). See
[MISSION_FLOW.md](MISSION_FLOW.md) for the A→B→C mission behavior.

## Mission Startup

`src/mission/runner.py` (`Mission`) owns the top-level startup sequence:

1. Create `CameraManager` and `DroneController`; create `WebServer` lazily only if web preview is selected.
2. Start the camera stream (in `--video` recording-only sessions, image processing is bypassed).
3. Prompt for preview mode: `local`, `web`, or `none`, with `local` as the empty-input default.
4. Start the selected preview. Local preview uses OpenCV to display the processed frame; web preview starts the existing Flask/Socket.IO server; none keeps processing active without a display.
5. Prompt in the terminal for manual monitoring or autonomous control.
6. In manual mode, keep the camera stream, detector processing, target switching, and selected preview running without Pixhawk initialization, arming, takeoff, or autonomous planner startup.
7. In autonomous mode, prompt for `simple` or `map` autonomous planner mode, using the CLI `--auto-mode` value as the empty-input default.
8. Initialize the flight vehicle.
9. Arm and take off.
10. Build the selected planner with the gateways (`DetectMissionPlanner(vision_api, drone_api, ...)`).
11. Start the planner on a mission thread (`planner.run(scale)`).
12. On exit, stop components and request landing through the controller.

For default runtime construction, mission startup also creates a `MissionLogger` session under `logs/YYYYMMDD_mission_N_HHMM/`, for example `logs/20260618_mission_1_0954/`. The mission number increments for each local GMT+7 date and resets on the next date. The logger writes numbered `events.jsonl` records for structured troubleshooting and `summary.md` at shutdown. Each JSONL record stays one valid JSON object per line, includes `event_id` and `event_label`, keeps UTC timestamps, writes `timestamp_local` in fixed GMT+7 (`+07:00`), and rounds numeric event values to at most three decimal places. Logging is best-effort and must not change flight behavior.

When `Mission` creates a default `DroneController`, it loads the circle-centering success threshold from `src/config/centering.json` and passes it as `centroid_dis`.

## Camera Processing

`src/vision/camera.py` (`CameraManager`) configures `Picamera2`, captures frames, stores processed frames, and exposes throttled frame generators for the web UI. Frame overlays (camera-center marker, etc.) live in `src/vision/overlays.py`. A single `CircleDetector` instance handles both modes: `detector.detect(frame, "any")` scans all calibrated colors and picks the largest; `detector.detect(frame, "red"|"blue"|"yellow")` restricts to one color.

Important camera-byte-order note: `Picamera2` configured with `format="RGB888"` actually returns numpy arrays in **BGR** channel order (picamera2 quirk). The capture loop therefore feeds the captured array straight into the detector without any `cvtColor` swap. Adding an RGB→BGR conversion at capture time causes red circles to be detected as blue (hue 0/180 vs 100-140). Encode-to-JPEG also expects BGR, so no swap is needed on the stream path either.

The active perception pipeline is classical computer vision. It uses calibrated HSV color thresholds, morphology, contour filtering, circularity checks, ellipse fallback for tilted targets, short-term tracking, and camera-center offsets. It does not currently use ML detection or fiducial markers.

CameraManager also maintains display-only centering status from detector output, draws a compact centering line, and draws a fixed camera-center marker on processed frames. The status helper is pure and uses the same threshold as the planner, but it has display-only Schmitt hysteresis (`release_threshold_factor=1.5`) so the UI does not flicker near the boundary. The autonomous planners still use the strict `< threshold` rule for stable centering.

CameraManager also owns the optional local OpenCV preview window. It displays only the latest processed frame, resizes it to fit within the configured preview bounds, throttles display updates, and closes the preview window when `q` is pressed. If a GUI display is unavailable, it logs a warning and leaves camera processing running.

Active detector modules (under `src/vision/detectors/`):

- `circle.py` (`CircleDetector`) - unified HSV circle detector for red/yellow/blue with ellipse fallback for tilted targets and per-color short-term tracking. Single public method: `detect(frame, target_color="any")`.
- `line.py` (`LineDetector`) - white line detector using contour and Hough methods.

## Drone Control

`src/drone/controller.py` (`DroneController`) coordinates vehicle setup, image offsets, movement command helpers, yaw lock, return-home helpers, and landing calls.

It delegates vehicle-level operations to `src/drone/vehicle.py`.

The active command path is planner -> `DroneAPI.command(HighLevelCommand)` -> `DroneController` (`_control_drone_locked` / `apply_centering_velocity` / `_hover_locked` / `land` / `servo`) -> `Vehicle.control_drone(...)` -> `Vehicle.send_nav_velocity(...)` -> MAVLink local-NED velocity messages. The Mission layer only ever calls `DroneAPI`; it never touches `DroneController`/`Vehicle`/MAVLink directly.

Forward movement, map-mode hops, target-centering, and hover paths use the controller yaw-lock wrapper when the initial yaw is available. Because autonomous movement uses body-frame MAVLink velocity commands, the wrapper locks yaw by requesting zero yaw rate rather than sending the captured yaw as a body-frame yaw target. If initial yaw cannot be captured, controller wrappers fall back to the existing no-yaw command path.

## Path Planning

The active planner is `DetectMissionPlanner` in `src/mission/detect_mission.py`. Both `--auto-mode simple` and `--auto-mode map` instantiate this one class (the `map_mode` flag selects the Mission B variant); shared centering math, state helpers, and the canonical `CameraTargetPathPlanner` live in `src/mission/path_planning.py`. The planner runs a three-phase flow — **Mission A** (forward approach), **Mission B** (per-target centering and servo drops), **Mission C** (line-based return) — and follows a no-landing-between-phases rule: a failed phase is logged and skipped rather than aborting to land.

- **Mission A** flies forward until ready to start centering. With `--use-line` it follows the white line until the line leaves the upper region; otherwise it runs the first mission color's detector and exits when that circle is first seen.
- **Mission B (simple)** loops over `mission_circle` from `src/config/centering.json`: search forward up to `SEARCH_SEGMENT_DISTANCE_M * scale` meters, acquire/brake/settle, center with the configured strategy, then fire `controller.servo.run_next_servo()` on success. A failed color is skipped (no land).
- **Mission B (map)** reads the color sequence, station list, and visit plan from `src/config/map_mission.json`, dead-reckons hop-to-hop between known matrix stations, snap-localizes its position after each centering success, and fires one servo per station. Per-station failures are absorbed (skip station, continue).
- **Mission C** returns along the line.

The reusable `evaluate_centering_status(...)` helper reports `centered`, `not_centered`, or `no_target` for UI/status display. The default centering threshold is configured through `src/config/centering.json` and currently defaults to `5.0` percent.

Centering itself (shared by both modes) uses the streaming step in `mission/centering.py`. Strategy 1 is the default discrete cycle:
   - Read the latest detector frame (`dx`, `dy`, `was_tracked`).
   - If the detection is fresh (not from short-term tracking) and `|dx| < LAND_TRIGGER_PERCENT` and `|dy| < LAND_TRIGGER_PERCENT` (default 20%), log `centering_complete`.
   - If a tracked or memory-recalled frame is still inside the 20% trigger zone, hold position and clear centering history instead of issuing a stale correction; landing still waits for a fresh frame.
   - Otherwise issue one direct centering nudge through `_command_centering_correction(..., use_moving_average=False)`, hold the command for `STRATEGY1_COMMAND_HOLD_S` (0.3 s), send a centering stop with history cleared, then block in `_wait_until_stopped` until measured body speed drops below `CENTERING_STOP_SPEED_M_S` (0.05 m/s) or `CENTERING_STOP_MAX_WAIT_S` (2 s) elapses. If stop telemetry is missing or times out, add `CENTERING_STOP_FALLBACK_SETTLE_S` (1.5 s) to the normal `STRATEGY1_SETTLE_S` (0.5 s) hover before the next detector read.
6. Strategy 2 streams one direct correction per tick (`STRATEGY2_TICK_S = 0.1`). It lands after `STRATEGY2_CONSECUTIVE_REQUIRED` fresh in-trigger frames. Tracked or memory-recalled frames inside the trigger zone hold position and preserve the current consecutive count; they do not reset the counter or issue a correction. Strategy 2 also aborts after `STRATEGY2_MAX_TICKS_PER_OUTER` total ticks or `STRATEGY2_MAX_EDGE_TICKS` edge-correction ticks.
7. Abort the centering loop and land in place on: timeout after `CENTER_HOLD_MAX_ATTEMPT_S` (60 s), sustained target loss past `CENTER_HOLD_LOST_RECOVERY_S` (2 s), strategy budget exhaustion, or edge-target recovery exhaustion.
8. On each successful centering, send a centering stop, hover `servo_drop_hover_s`, and fire `controller.servo.run_next_servo()` (one drop per item in the sequence). After the final target, the planner proceeds into Mission C (line-based return) rather than landing in place.

Abort/skip conditions during a centering attempt include: timeout after `CENTER_HOLD_MAX_ATTEMPT_S` (60 s), sustained target loss past `CENTER_HOLD_LOST_RECOVERY_S`, strategy budget exhaustion, edge-target recovery exhaustion, or search-segment exhaustion without a detection. Under the no-landing-between-phases rule the planner logs the failure and skips to the next target instead of landing. Low-level arming, takeoff, landing, failsafe, yaw-lock wrappers, and MAVLink movement primitives remain owned by the controller and vehicle layers.

Forward segment distance advances only from Pixhawk-reported velocity converted into planner body-frame right/forward velocity. The vehicle wrapper prefers fresh Pixhawk `LOCAL_POSITION_NED.vx/vy` telemetry from ArduPilot's fused local estimate, then falls back to DroneKit `vehicle.velocity` when local-position telemetry is unavailable or stale. If no measured movement is observed for 3 seconds while horizontal commands are being sent, the planner aborts through the controller landing flow.

`_wait_until_stopped(...)` polls `controller.get_planner_body_velocity()` so the centering cycle re-detects only after the previous nudge has fully completed. If the controller cannot report a measured velocity, the helper returns `False`; Strategy 1 adds a conservative hover fallback before reading the next frame.

Map-mode Mission B (`--auto-mode map`) behavior, from `src/config/map_mission.json`:

1. Load and validate the config before takeoff (matrix size, `cell_size_m`, `entry_cell`, `mission_circle`, `stations`, and the `visit_plan_by_mission_circle` plan).
2. Resolve the ordered station visit plan for the configured color sequence.
3. For each station in the plan, dead-reckon a hop from the current known cell to the station cell (no scan; the station cells are known up front).
4. Center on the station's circle with the same `centering.streaming_step` strategy as simple mode, then snap-localize `position_now` to the station's matrix coordinate so drift does not accumulate across hops.
5. Fire `controller.servo.run_next_servo()` per station after stable centering and the configured hover.
6. Absorb per-station failures (skip and continue) and, when the plan is complete, proceed into Mission C.

The `Mission` runner builds the planner with the two gateways
(`DetectMissionPlanner(vision_api, drone_api, ...)`) and runs `planner.run(scale)`
on its own thread. Future algorithms should be implemented in
`src/mission/detect_mission.py` / `src/mission/matrix_mission.py` /
`src/mission/centering.py` with the same gateway-only contract — they must not
import the controller, vehicle, camera, dronekit, or MAVLink.

Map mode is the project-goal path. Unlike a blind scan, it navigates between *known* station cells from `map_mission.json` and uses camera centering only for fine alignment and snap-localization. Any future improvement to state estimation, target confidence, or camera health handling should preserve simple mode as the default test path.

## Vehicle Abstraction

`src/drone/vehicle.py` wraps DroneKit and MAVLink operations:

- Pixhawk connection.
- Arm and mode transitions.
- Takeoff and landing. Takeoff sends `simple_takeoff(target_height)` and requires rangefinder altitude to reach 90 percent of the target before the planner can start.
- Local/body-frame velocity commands.
- Yaw commands and hover behavior.
- PID-backed movement command mapping.
- Planner estimation helpers that expose read-only Pixhawk `LOCAL_POSITION_NED` and optical-flow telemetry snapshots.

`src/drone/custom_vehicle.py` (`Custom_DroneKit_Vehicle`) extends DroneKit vehicle behavior for indoor, non-GPS readiness using optical-flow EKF status and rangefinder distance.

## Mission Logging

`src/infra/logging/mission_logger.py` (`MissionLogger`) provides the integrated mission logger; per-frame detection logging lives in `src/infra/logging/detect_logger.py` (`DetectLogger`). Mission, controller, vehicle, failsafe, and planner code use it to record essential events such as startup, planner stages, takeoff/landing, failsafes, movement commands, target acquisition, centering outcomes, and servo drops. `events.jsonl` remains JSONL, with per-session event numbering, readable `eventN` labels, millisecond timestamps, and event numeric values rounded to at most three decimal places; mission summaries also show those labels in the key timeline. It uses only Python standard-library file I/O and catches its own errors.

## Failsafe

`src/drone/failsafe.py` (`FailsafeController`) runs as a monitoring thread. It watches vehicle state, unexpected disarm, LAND/RTL failsafe mode changes, and transition to manual control. Treat this file as safety-critical.

Current failsafe coverage also includes altitude disagreement between rangefinder and AHRS/barometer relative altitude. The pipeline review noted possible future improvements around camera/planner health and richer observability, but those are not implemented safety behavior today.

## Web UI

The Flask/Socket.IO server is optional and starts only when the operator selects `web` at the preview prompt. `src/ui/web_server.py` (`WebServer`) provides:

- `/` for `templates/index.html`.
- `/video_feed` for processed camera frames.
- `/mask_feed` for detector masks. This route remains available for direct debugging, but the normal UI does not auto-load it.
- `/change_target/<color>` to switch target color, including the camera manager's `any` circle mode.
- `/centering_status` for read-only browser polling of the latest centering status.
- Socket.IO events for connect, `land_drone`, and `return_home`. Both `land_drone` and `return_home` issue `DroneAPI.command(land())` (return-home is not implemented for the line/map mission — Mission C already flies the drone home along the line, so the button is treated as a safe land).

`WebServer` holds only the two gateways (`VisionAPI`, `DroneAPI`) — no `CameraManager`/`Vehicle`/`Mission` references. `templates/` and `static/` contain the UI and vendored Bootstrap assets. The browser shows a small centering panel with offsets, color, stable-frame count, and active threshold. Werkzeug access logs for `/centering_status` are filtered to avoid poll spam while leaving other route logs visible.

## Module Block Diagrams (OOP)

> The file/data-flow diagrams below are the in-context view. For the
> **class-level OOP block diagrams** (composition / `is-a` relationships and
> per-class methods) see the visual entry point [../architecture.md](../architecture.md).

### Overview — layers, gateways, data flow

```
                 set_target_color / set_detection_mode
   ┌───────────┐ ◀───────────────────────────────────────── ┌───────────────────────┐
   │  VISION   │                                              │       MISSION          │
   │           │ ── TargetReport / LineReport / ──────────▶   │  (decision layer)      │
   │ VisionAPI │      ThresholdReport (frozen dataclass)      │                        │
   └───────────┘                                              │  DetectMissionPlanner  │
                                                              │  + centering           │
   ┌───────────┐ ── Telemetry (frozen dataclass) ─────────▶   │  + matrix_mission      │
   │   DRONE   │                                              │  + state_machine       │
   │           │ ◀── HighLevelCommand (DroneAPI.command) ───  │  + search_pattern      │
   │ DroneAPI  │                                              └───────────────────────┘
   └───────────┘
        │ dispatch
        ▼
   DroneController ─▶ Vehicle ─▶ MAVLink ─▶ Pixhawk
```

Rules: the three layers never import each other's internal classes — only the
`*/api.py` gateways and the dataclasses. Payloads are immutable
(`@dataclass(frozen=True)`); raw frames/`Vehicle` handles are never passed across
a gateway. Mission *pulls* (`get_target_report()` + `get_telemetry()` at ~10 Hz)
and *commands*; Vision and Drone never call Mission.

### Vision module

```
src/vision/
  Camera frames (Picamera2, BGR)
        │
        ▼
  CameraManager ── CircleDetector.detect(frame, color) ─▶ target_dx/dy/color/was_tracked
   (camera.py)  ── LineDetector.detect(frame)          ─▶ line_dx_percent / mid_y_px
                └─ threshold mask                       ─▶ threshold_circle (H-pad)
        │  overlays.py: draw markers + centering status (display-only,
        │               own evaluate_centering_status copy — no mission import)
        ▼
  VisionAPI (api.py)  ──▶  TargetReport / LineReport / ThresholdReport
                       ◀─  set_target_color / set_detection_mode / set_web_stream_mode
   config.py: camera FPS, JPEG quality, ALPHA_ROTATE_DEG, threshold floors
```

### Mission module

```
src/mission/
  runner.py  Mission ── builds VisionAPI + DroneAPI, prompts, threads planner.run
        │
        ▼
  detect_mission.py  DetectMissionPlanner(vision, drone, logger)
        ├─ Mission A: line follow (_mission_a_line_follow) | threshold wait
        ├─ Mission B: simple per-color loop  |  matrix_mission.run_mission_b_map
        ├─ Mission C: backward line follow + optional H-pad centering -> land once
        └─ inner loop -> centering.streaming_step(...) -> HighLevelCommand
  centering.py     evaluate_centering_status · compute_correction · streaming_step (pure)
  state_machine.py MissionStage enum + transitions (pure)
  search_pattern.py forward / backward / hop velocity helpers (pure)
  high_level_command.py  CommandKind + HighLevelCommand + constructors
  config.py        planner tunables + centering.json / map_mission.json loaders
```

### Drone module

```
src/drone/
  api.py  DroneAPI.command(HighLevelCommand) ─┬─ TAKEOFF -> controller.arm_and_takeoff
          DroneAPI.get_telemetry() -> Telemetry │  HOVER/MOVE/centering -> controller._control_drone_locked /
          DroneAPI.is_running() / log()         │                         apply_centering_velocity/stop
                                                │  SERVO_DROP -> controller.servo.run_next_servo
                                                └─ LAND/ABORT -> controller.land
        │
        ▼
  controller.py  DroneController  (flight primitives + MovingAverageFilter centering)
  telemetry.py   TelemetryCollector.snapshot() -> Telemetry ; MeasuredMotionTracker
  vehicle.py     Vehicle: connect/arm/mode/takeoff/send_nav_velocity/hover  (DroneKit+MAVLink)
  custom_vehicle.py  Custom_DroneKit_Vehicle: EKF / rangefinder / optical-flow / LOCAL_POSITION_NED listeners
  pid.py         PIDController (ROLL/PITCH/YAW) + evaluate_centering_pitch_kp
  velocity_filter.py  MovingAverageFilter ;  failsafe.py  FailsafeController(thread)
  config.py      PID gains, MAX_SPEED/MAX_YAW, arm/takeoff/mode timeouts, DEFAULT_ALTITUDE
```

## Gateway Contracts

### Vision → Mission: `TargetReport` (`src/vision/api.py`)

| Field | Meaning |
|-------|---------|
| `state` | `TargetState.TRACKING` (detection this frame) / `ACQUIRING` (none yet) / `LOST` (reserved) |
| `dx_percent`, `dy_percent` | offset from center, −100..+100 (`>0` right / above); `None` when no target |
| `color` | `"red"`/`"yellow"`/`"blue"`/`None` |
| `confidence` | 1.0 on detection, 0.0 otherwise (placeholder until a tracker exists) |
| `track_age_s` | 0.0 placeholder (no tracker yet) |
| `is_fresh` | current-frame detection (not a cache hit) — the land trigger requires fresh |
| `was_tracked` | detection came from the short-term cache |

`LineReport(found, dx_percent, mid_y_px, frame_height)` and
`ThresholdReport(found, circle)` extend the contract for the line-follow and
H-pad paths. Mission→Vision is just `set_target_color` / `set_detection_mode` /
`set_web_stream_mode` / `reset_track`.

### Mission → Drone: `HighLevelCommand` (`src/mission/high_level_command.py`)

`CommandKind`: `TAKEOFF, LAND, HOVER, MOVE_BODY_VELOCITY, SET_HEADING,
SERVO_DROP, EMERGENCY_STOP, ABORT_MISSION`. Fields are interpreted per kind
(`altitude_m`, `duration_s`, `vx_m_s/vy_m_s/vz_m_s`, `yaw_rate_deg_s`, `yaw_rad`,
`servo_channel`, `reason`). Two fidelity flags on `MOVE_BODY_VELOCITY`:
`target_centering` (route through the PID + moving-average centering path) and
`clear_history` (flush centering deltas — the "stop" command). `DroneAPI.command`
returns `bool` (never raises); rejects (`False`) when not ready.

### Drone → Mission: `Telemetry` (`src/drone/telemetry.py`)

`armed, mode, altitude_m, velocity_body (vx,vy,vz), velocity_speed_m_s,
battery_percent, ready_for_horizontal, failsafe_triggered, last_mode_change_s,
timestamp_s, position_now, readiness_reason`. Immutable snapshot; Mission
re-pulls each tick. `failsafe_triggered=True` and
`velocity_speed_m_s < CENTERING_PREDETECT_SPEED_M_S` are the two gate signals the
centering loop reads.

### Example: one centering tick (Mission, ~100 ms)

```python
telem = drone.get_telemetry()
if telem.failsafe_triggered:
    drone.command(abort_mission("failsafe")); return
if telem.velocity_speed_m_s > CENTERING_PREDETECT_SPEED_M_S:
    drone.command(hover(0.1)); continue          # still drifting -> don't read detector
report = vision.get_target_report()
decision = centering.streaming_step(report.dx_percent, report.dy_percent,
                                    report.was_tracked, threshold, state, land_trigger)
if decision["action"] == "LAND":   drone.command(...stop...); return True
if decision["action"] == "CORRECT":
    vx, vy = decision["command"]
    drone.command(move_body_velocity(vx, vy, target_centering=True))
```

## Benefits of the 3-layer split

- **PC-testable mission logic**: `FakeVisionAPI` + `FakeDroneAPI` (see
  `src/test/fakes.py`) drive the planner with no Pixhawk/picamera2.
- **Swap vision** (OpenCV → ML): change `src/vision/` only.
- **Swap firmware** (ArduPilot → PX4): change `src/drone/vehicle.py` only.
- **Add a mission** (e.g. Aruco landing): add a file under `src/mission/`.
- **Multi-process option**: the three layers can run as separate processes
  because every payload is a serializable dataclass.

