# TODO

## Safe Cleanup

- Review archived files under `archive/unused_2026-05-07/` after a bench run and delete only after confirming they are not needed.
- Add a dependency manifest once the Pi environment is stable.
- Add a `.gitignore` if this tree is put under Git; include `__pycache__/`, `*.pyc`, logs, captures, and local secrets.
- Continue trimming duplicate comments and dead debug helpers only when they are outside safety-critical behavior.
- Remove or ignore generated `__pycache__/`, `*.pyc`, and local log output before sharing this tree.

## Permission-Required Safety Work

- Review and intentionally approve any change to failsafe behavior, arming sequence, takeoff, landing, mode switching, MAVLink movement commands, Pixhawk connection, rangefinder handling, optical-flow readiness, or emergency stop paths.
- Propose safety changes with exact before/after behavior before editing code.
- Bench-test safety changes before any flight attempt.

## Tests

- Add import smoke checks for the active runtime modules.
- Keep deterministic PID and path-optimization tests runnable without hardware.
- Keep `python -m unittest src.test.test_centering src.test.test_mission_detect` passing for the current simple circle mission (`mission_circle` sequence, streaming centering guards, 20% fresh-frame land trigger, tracked/memory in-trigger hold, edge budget, search-segment exhaustion). These run on a PC with `FakeVisionAPI`/`FakeDroneAPI` (no Pixhawk/camera).
- Bench-test `--auto-mode map` with servo state reset and controlled props-off/GPIO setup before relying on station servo drops in flight.
- Add saved-frame or video regression tests for red, yellow, and blue circle detection in the current classical-CV pipeline.
- Add a smoke script that verifies the web UI camera feeds and documents the current return-home event behavior. Route-level tests now cover `/centering_status` and `/change_target/<color>` when Flask dependencies are installed.
- Fix the optional web return-home Socket.IO handler so it calls an intentional controller return-home method instead of the current non-callable `drone_controller.return_home` attribute.
- Close or mock `DetectLogger` cleanly in mission-startup tests so unittest discovery no longer emits ResourceWarnings for unclosed `detect.jsonl` files.
- Fix `test_pid_controller`'s `RecordingPIDController` fake or add a compatibility shim so full `python -m unittest discover -s src\test` covers the current `Vehicle.control_drone(target=True)` path that calls `apply_centering_pitch_kp`.
- Bench-test the default local OpenCV preview over RealVNC and record CPU load, display FPS, and whether the preview remains responsive at the configured size.
- Label camera, GPIO, Pixhawk, motor, and flight tests as hardware integration tests.
- Add a simulation-safe check for `main.py --simulation --mission cam` once camera initialization can be mocked or bypassed.
- Bench-test the rangefinder-gated takeoff, pre-horizontal movement gate, `LOCAL_POSITION_NED` measured-velocity planner integration, `vehicle.velocity` fallback, and 3-second no-movement abort with props off before flight.

## Future Improvements

- Move the simple-planner constants (`LAND_TRIGGER_PERCENT`, `STRATEGY1_COMMAND_HOLD_S`, `CENTERING_STOP_SPEED_M_S`, `CENTERING_STOP_MAX_WAIT_S`, `CENTERING_STOP_FALLBACK_SETTLE_S`, `STRATEGY1_SETTLE_S`, `CENTER_HOLD_MAX_ATTEMPT_S`, `STRATEGY2_MAX_EDGE_TICKS`, search-segment distance) into a config file similar to `src/config/centering.json` so the land trigger and cycle timing can be tuned without code edits.
- Bench-test the 20% land trigger and the Strategy 1/2 center-then-land cycles on a tilted floor target; if the airframe drifts during `STRATEGY1_SETTLE_S` or the stop fallback, tune the settle/wait constants before changing the cycle logic.
- Document the competition map and heliport coordinate system.
- Add a controlled camera fallback for development machines without `picamera2`.
- Add optional log rotation or compression after multiple bench runs if `logs/` grows too large.
- Bench-validate the Pixhawk/ArduPilot local-position estimator path before replacing planner-side velocity integration with a fuller target/local-position estimator.
- Keep `CODEBASE_SUMMARY_7.txt` updated when active runtime flow, mission modes, planner boundaries, or safety assumptions change.
- Review future pipeline improvements separately before implementation; do not treat the previous review proposal as implemented behavior.
- Bench-test ellipse fallback on real tilted-circle footage to tune `MIN_TILT_ASPECT_RATIO` and `SOFT_CIRCULARITY_FLOOR` constants.
- Validate the unified `CircleDetector.detect(frame, target_color)` on hardware after the BGR-capture fix: confirm red/yellow/blue circles all log the correct color label in `/centering_status` and in `detect.jsonl`.
- Consider adaptive JPEG quality for web stream when bandwidth is limited.
