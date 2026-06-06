# AI Rules

## Safety Gate

Ask before changing behavior in:

- Failsafe logic.
- Arming.
- Takeoff.
- Landing.
- Mode switching.
- MAVLink movement commands.
- Pixhawk connection.
- Rangefinder handling.
- Optical-flow readiness.
- Emergency stop paths.

Translation and documentation changes are allowed if code behavior remains unchanged.

## Cleanup Rules

- Archive uncertain code before deleting it.
- Preserve active `main.py --mission cam` runtime code.
- Preserve the current simple circle mission behavior unless the user explicitly asks to change it: `DEFAULT_ALTITUDE = 2.0` m default takeoff altitude, forward search up to `SEARCH_SEGMENT_DISTANCE_M * scale` m per color in `src/config/centering.json` `mission_circle`, Strategy 1/2/3 centering behavior, fresh-only `LAND_TRIGGER_PERCENT` (20%) completion, tracked/memory in-trigger hold without stale correction, the no-landing-between-phases rule (failed targets/phases are skipped, not aborted to land), and one `controller.servo.run_next_servo()` drop per successful centering.
- The circle-centering success threshold is configured in `src/config/centering.json` and currently defaults to `5.0` percent. That JSON controls the simple-mode `mission_circle` sequence; map mode reads its color sequence from `src/config/map_mission.json`. Changing either value affects autonomous behavior, so document and test threshold or sequence changes even though the lower-level movement command path stays unchanged.
- Preserve `--auto-mode simple` as the default autonomous behavior. Map work must remain selectable through `--auto-mode map` (or the bare `map` keyword) or the autonomous-mode terminal prompt.
- Servo actuation in both modes goes only through `DroneAPI.command(HighLevelCommand(kind=SERVO_DROP))` after stable target centering (the drone layer calls `controller.servo.run_next_servo()`). The Mission layer must never touch GPIO, the controller, the vehicle, or MAVLink directly — only `DroneAPI`/`VisionAPI`.
- Do not treat the pipeline review improvement plan as implemented context. It is advisory only until specific code and tests are added.
- Keep comments, docstrings, CLI help, logs, and UI text in English.
- Do not commit generated `__pycache__/`, `*.pyc`, logs, camera captures, or local secrets.
- Document uncertain removals in project notes or archive manifests.

## Test Rules

- Prefer simulation-safe tests first.
- Do not run tests that arm motors, connect to Pixhawk hardware, access GPIO, or require a live camera unless the user explicitly asks.
- Clearly label hardware integration steps and bench checks.
- For planner changes, keep simple-mode tests passing and add map-mode tests for station visit order, dead-reckon hop and snap-after-center localization, detection loss, per-station servo drops, and full-sequence completion.

## Documentation Rules

- Keep project notes current when assumptions change.
- Record unresolved hardware issues in `DEBUG_NOTES.md`.
- Document commands run and why a command could not be run.
- Keep `CODEBASE_SUMMARY_7.txt` current when the active runtime flow changes substantially.
