# Architecture — OOP Block Diagrams

Visual map of the software modules (classes + how they compose). This is the
diagram companion to the detailed prose, gateway contracts, and per-stage
behavior in [markdown/ARCHITECTURE.md](markdown/ARCHITECTURE.md). Hardware
wiring is in [hardware.md](hardware.md) / [markdown/HARDWARE.md](markdown/HARDWARE.md).

Legend: `──▶` data/call direction · `◇──` "owns / composes" · `▷` "is-a".

## Overview — 3 layers + gateways

```
                         ┌──────────────────────────────────────────────┐
                         │                  MISSION                       │
                         │              (decision layer)                  │
                         │   pulls reports + telemetry, emits commands     │
                         └───▲───────────────▲──────────────────┬────────┘
       TargetReport /        │               │ Telemetry         │ HighLevelCommand
       LineReport /          │               │ (frozen)          │ (frozen)
       ThresholdReport       │               │                   ▼
        (frozen)             │        ┌───────┴────────┐  ┌──────────────┐
   ┌─────────────────┐       │        │   DroneAPI     │  │   DroneAPI   │
   │    VisionAPI    │───────┘        │ get_telemetry()│  │  command()   │
   │ get_target_*()  │◀── set_color / └───────▲────────┘  └──────┬───────┘
   │ get_processed() │    set_mode             │ TelemetryCollector│ dispatch
   └────────┬────────┘                         │                   ▼
            │ wraps                    ┌────────┴───────────────────────────┐
   ┌────────▼────────┐                 │            DroneController           │
   │  CameraManager  │                 │  (flight primitives + MA filter)     │
   │  + detectors    │                 │   ◇── Vehicle ◇── ServoController     │
   └─────────────────┘                 └────────┬─────────────────────────────┘
        VISION layer                             ▼  MAVLink (DroneKit)
                                              Pixhawk
   UI (web_server) ── consumes VisionAPI + DroneAPI only (not a flight layer)
   infra/logging ── injected into all layers
```

The three layers import only each other's `*/api.py` gateways + the frozen
dataclasses — never internal classes. See
[markdown/ARCHITECTURE.md#gateway-contracts](markdown/ARCHITECTURE.md) for the
field-level contracts.

## Vision module — `src/vision/`

```
┌───────────────────────────── vision/ ─────────────────────────────┐
│  Camera frames (Picamera2, BGR)                                    │
│        │                                                           │
│  ┌─────▼────────────┐  ◇── CircleDetector.detect(frame, color)     │
│  │  CameraManager   │  ◇── LineDetector.detect(frame)              │
│  │  (camera.py)     │      → target_dx/dy/color/was_tracked,        │
│  │                  │        line_dx/mid_y, threshold_circle        │
│  └─────┬────────────┘  uses overlays.draw_* + evaluate_centering_  │
│        │                     status (display copy, no mission import)│
│  ┌─────▼────────────┐                                              │
│  │    VisionAPI     │  get_target_report() ─▶ TargetReport         │
│  │    (api.py)      │  get_line_report()   ─▶ LineReport           │
│  │                  │  get_threshold_report()─▶ ThresholdReport    │
│  │                  │  set_target_color / set_detection_mode /      │
│  │                  │  set_web_stream_mode / reset_track            │
│  └──────────────────┘                                              │
│  config.py: camera FPS, JPEG quality, ALPHA_ROTATE_DEG, thresholds  │
└────────────────────────────────────────────────────────────────────┘
```
Detail: [markdown/ARCHITECTURE.md#camera-processing](markdown/ARCHITECTURE.md) ·
source: [camera.py](src/vision/camera.py), [api.py](src/vision/api.py),
[detectors/](src/vision/detectors/), [overlays.py](src/vision/overlays.py).

## Mission module — `src/mission/`

```
┌──────────────────────────── mission/ ─────────────────────────────┐
│  Mission (runner.py) ── builds VisionAPI+DroneAPI, prompts,         │
│        │                 threads planner.run(scale)                 │
│        ▼                                                            │
│  DetectMissionPlanner (detect_mission.py)                          │
│    ├─ _run_mission_a  → line-follow | threshold-wait                │
│    ├─ Mission B  simple: _run_single_color_cycle → servo drop       │
│    │             map:    matrix_mission.run_mission_b_map(self) ◇─┐ │
│    ├─ _run_mission_c → backward line-follow + H-pad → land once    │ │
│    └─ _center_on_current_color ──▶ centering.streaming_step ──┐    │ │
│         issues HighLevelCommand via DroneAPI ◀────────────────┘    │ │
│  centering.py   evaluate_centering_status · compute_correction ·   │ │
│                 streaming_step          (pure)                     │ │
│  matrix_mission.py  dead-reckon hops between known cells ◀─────────┘ │
│  state_machine.py (MissionStage) · search_pattern.py (vel helpers)  │
│  high_level_command.py  CommandKind + HighLevelCommand(+builders)   │
│  config.py  planner tunables + centering.json/map_mission.json load │
└────────────────────────────────────────────────────────────────────┘
```
Detail: [markdown/ARCHITECTURE.md#path-planning](markdown/ARCHITECTURE.md) +
[markdown/MISSION_FLOW.md](markdown/MISSION_FLOW.md) · source:
[detect_mission.py](src/mission/detect_mission.py),
[centering.py](src/mission/centering.py),
[matrix_mission.py](src/mission/matrix_mission.py),
[high_level_command.py](src/mission/high_level_command.py).

## Drone module — `src/drone/`

```
┌───────────────────────────── drone/ ──────────────────────────────┐
│  DroneAPI (api.py)                                                 │
│    command(HighLevelCommand) ─┬─ TAKEOFF → controller.arm_and_takeoff│
│    get_telemetry() → Telemetry │  HOVER/MOVE/centering →             │
│    is_running() · log()        │     controller._control_drone_locked│
│         ◇── TelemetryCollector │     / apply_centering_velocity/stop │
│                                │  SERVO_DROP → controller.servo      │
│                                └─ LAND/ABORT → controller.land       │
│        │                                                            │
│  ┌─────▼───────────┐  ◇── Vehicle ◇── ServoController               │
│  │ DroneController │  ◇── MovingAverageFilter ×3 (ROLL/PITCH/YAW)    │
│  └─────┬───────────┘                                                │
│        ▼                                                            │
│  Vehicle (vehicle.py)  connect/arm/mode/takeoff/send_nav_velocity    │
│     ◇── PIDController (pid.py: ROLL/PITCH/YAW + centering Kp shaping)│
│     ◇── FailsafeController (failsafe.py, thread)                    │
│  Custom_DroneKit_Vehicle ▷ dronekit.Vehicle                        │
│     listeners: EKF / DISTANCE_SENSOR / LOCAL_POSITION_NED / OPTICAL  │
│  telemetry.py  TelemetryCollector.snapshot() → Telemetry ;          │
│                MeasuredMotionTracker                                 │
│  config.py  PID gains, MAX_SPEED/MAX_YAW, arm/takeoff/mode timeouts  │
└────────────────────────────────────────────────────────────────────┘
```
Detail: [markdown/ARCHITECTURE.md#drone-control](markdown/ARCHITECTURE.md) ·
source: [api.py](src/drone/api.py), [controller.py](src/drone/controller.py),
[vehicle.py](src/drone/vehicle.py), [telemetry.py](src/drone/telemetry.py),
[pid.py](src/drone/pid.py), [failsafe.py](src/drone/failsafe.py).

## Cross-cutting — UI / infra / hardware / config

```
ui/        WebServer(vision_api, drone_api)  ── Flask + Socket.IO; consumer only
           routes: /video_feed /mask_feed /change_target /centering_status
           socket: land_drone / return_home → DroneAPI.command(land())
infra/logging/  MissionLogger (events.jsonl/summary.md) · DetectLogger (detect.jsonl)
hardware/  ServoController (5× GPIO PWM, servo_state.json)
config/    JSON runtime (centering.json, circle_colors.json, map_mission.json)
           + constants.py back-compat re-export shim (real consts in */config.py)
```
Detail: [markdown/ARCHITECTURE.md#web-ui](markdown/ARCHITECTURE.md) ·
hardware: [markdown/HARDWARE.md](markdown/HARDWARE.md).
