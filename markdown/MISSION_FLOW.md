# Mission Flow — A → B → C (line / map / auto)

This documents the actual three-phase mission flow implemented by
[DetectMissionPlanner](../src/mission/detect_mission.py). The planner is the
decision layer: it reads target/line/threshold reports from `VisionAPI` and
issues `HighLevelCommand`s through `DroneAPI` (it never touches the camera or
flight controller directly). Tunables live in
[mission/config.py](../src/mission/config.py); centering math in
[mission/centering.py](../src/mission/centering.py); map navigation in
[mission/matrix_mission.py](../src/mission/matrix_mission.py).

## Mode routing

| Flag (source) | Values | Effect |
|---------------|--------|--------|
| `--auto-mode` (`runner.py`) | `simple` \| `map` | sets `map_mode` (False / True) on the planner |
| `--use-line` / bare `line` | on/off | sets `use_line_guide` -> Mission A line-follow variant |
| color sequence | — | `simple`: `mission_circle` from `centering.json`; `map`: `mission_circle` + `stations` + visit plan from `map_mission.json` |

**Rule — no landing between phases.** A failed Mission A or a failed color/station
is logged and skipped (no land). The only authorised landing is at the end of
Mission C (or an explicit abort / failsafe). If the operator lands early
(web UI / Ctrl-C / failsafe), `DroneAPI.is_running()` flips False and the
planner skips the rest (never double-calls land).

Top-level order ([`run()`](../src/mission/detect_mission.py)):
`_hover_after_takeoff` → **Mission A** → **Mission B** (map: `matrix_mission.run_mission_b_map`; simple: per-color loop + servo drop) → **Mission C**.

## Mission A — forward approach

Variant chosen by `use_line_guide`:

- **Line-follow** (`--use-line`, `_mission_a_line_follow`): follow the white line
  forward. Straight (`vel_x=0`) during a `LINE_FOLLOW_WARMUP_S` (7 s) warm-up,
  then lateral `vel_x = line_follow_vel_x(dx)` (far-zone boost above
  `LINE_FOLLOW_FAR_THRESHOLD_PERCENT`). Exit when:
  - (non-map) the first `mission_circle` color circle is detected → hand off to Mission B; or
  - the line leaves the upper region (`mid_y > height * LINE_UPPER_REGION_RATIO`, 0.8) for `LINE_VANISH_CONSECUTIVE_FRAMES` (3) frames.
  - In **map** mode the planner follows the line to its end, then
    `_return_to_line_end_and_stabilize`: reverse to the line endpoint
    (`mid_y <= height * LINE_END_RECENTER_RATIO`, capped by
    `MISSION_A_RETURN_MAX_DISTANCE_M`), brake, wait until speed
    `< CENTERING_STOP_SPEED_M_S`, then switch to circle + masked stream.
- **Threshold-circle wait** (default, `_mission_a_threshold_circle_wait`): fly
  straight forward in grayscale-threshold mode until a circular blob appears
  (`THRESHOLD_CIRCLE_MIN_AREA_PX` / `THRESHOLD_CIRCLE_CIRCULARITY`), up to
  `SEARCH_SEGMENT_DISTANCE_M * scale`; then restore circle mode + first color.

## Mission B — centering + servo drops

- **Simple** (`map_mode=False`): for each `color` in `mission_circle`,
  `_run_single_color_cycle`:
  1. SEARCH_FORWARD up to `SEARCH_SEGMENT_DISTANCE_M * scale` until the color is seen (else skip color, no land).
  2. TARGET_ACQUIRE — brake against inertia + settle (`TARGET_ACQUIRE_SETTLE_S`).
  3. CENTERING — `_center_on_current_color` (see below).
  On success: stop, hover `servo_drop_hover_s`, fire one servo
  (`HighLevelCommand SERVO_DROP`). One drop per color.
- **Map** (`map_mode=True`, `matrix_mission.run_mission_b_map`): snap to
  `entry_cell`, then follow `visit_plan_by_mission_circle`. Per station:
  dead-reckon hop between known cells (overshoot `hop_overshoot_margin`; F1
  uses `MISSION_B_F1_NO_MOVEMENT_TIMEOUT_S`; the line+map flow runs
  `_first_station_search_forward` for F1), center, **snap `position_now` to the
  station's matrix cell** (drift reset), then servo drop. Per-station failures
  (hop miss / not ready / centering fail) snap to the cell and skip — never land.

### Centering inner loop (`_center_on_current_color`, shared)

Streaming "strategy 2" via `centering.streaming_step`:
- Gate each tick on `velocity_speed_m_s < CENTERING_PREDETECT_SPEED_M_S` (don't
  trust a frame while drifting).
- LAND after `STRATEGY2_CONSECUTIVE_REQUIRED` (2) **fresh** in-trigger frames
  (`|dx|,|dy| < LAND_TRIGGER_PERCENT`). Tracked / memory frames inside the zone
  HOLD position but never trigger landing or a stale correction.
- Outside the zone → one shaped correction (`compute_correction`) as a
  `MOVE_BODY_VELOCITY(target_centering=True)` command.
- Abort (skip color/station) on: timeout `CENTER_HOLD_MAX_ATTEMPT_S` (40 s),
  sustained loss `CENTER_HOLD_LOST_RECOVERY_S` (4 s), tracked edge target, or
  strategy budget exhaustion.

## Mission C — return + land (once)

`_run_mission_c`: hover `POST_CENTERING_HOLD_S`, then reverse
(`-MISSION_C_BACKWARD_SPEED_M_S`) searching for the line (up to
`MISSION_C_SEARCH_DISTANCE_M`). Follow the line backward until it vanishes
(`MISSION_C_LINE_VANISH_FRAMES`). In the **line+map** flow, if the H-pad
threshold circle is visible at/while line-vanish, `_center_on_threshold_circle`
streams centering onto it (`H_LAND_*`). Finally land — the single landing point
of the whole mission (skipped if the operator already landed).

> See [ARCHITECTURE.md](ARCHITECTURE.md) for the 3-layer (Vision / Mission /
> Drone) gateway structure and [PROJECT_CONTEXT.md](PROJECT_CONTEXT.md) for the
> mission goal.
