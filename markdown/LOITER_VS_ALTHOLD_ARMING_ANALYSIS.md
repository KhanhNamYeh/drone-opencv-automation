# Drone Arming Readiness: LOITER and ALTHOLD Mode Analysis

## Problem Summary

The repository uses custom non-GPS armability logic instead of relying only on DroneKit's default `is_armable` behavior. Current code accepts both ALTHOLD and LOITER as mode-based readiness paths when rangefinder data is valid. Other modes still need EKF relative horizontal prediction before the custom vehicle reports armable.

This note is about arming readiness only. It is separate from the current `cam` mission path and autonomous planner choice.

The current `cam` mission supports:

- `--auto-mode simple`: the default circle-search path. It runs `DetectMissionPlanner`, searches forward per color in `src/config/centering.json` `mission_circle`, centers with the selected Strategy 1/2/3 logic, and fires a servo drop after each successful centering.
- `--auto-mode map`: the project-goal path. It runs the same `DetectMissionPlanner` with `map_mode=True`, navigating between the known station cells in `src/config/map_mission.json`, centering and snap-localizing at each station, and firing one servo per station.

Both modes follow a three-phase Mission A -> B -> C flow with a no-landing-between-phases rule.

For a broader codebase walkthrough, read `CODEBASE_SUMMARY_7.txt`.

## Root Cause: Custom `is_armable` Property

The custom armability check is in `src/drone/custom_vehicle.py`.

Current code requires:

- The vehicle mode is not `INITIALISING`.
- Rangefinder distance is available.
- Either the mode is `ALTHOLD` or `LOITER`, or EKF relative horizontal prediction is available.

Simplified behavior:

```python
althold_or_loiter_or_ekf_ready = (
    mode_name in ("ALTHOLD", "LOITER") or
    self._ekf_predposhorizrel
)

return (
    mode_name != "INITIALISING"
    and rng is not None
    and althold_or_loiter_or_ekf_ready
)
```

## Why ALTHOLD or LOITER Can Allow Arming

When the vehicle is in ALTHOLD or LOITER mode:

- `mode_name in ("ALTHOLD", "LOITER")` is true.
- The EKF relative horizontal prediction flag is not required for this check.
- `is_armable` can become true as soon as rangefinder data is valid and the vehicle is no longer initializing.

The current code treats ALTHOLD and LOITER as acceptable startup modes for this indoor/non-GPS workflow once rangefinder data is available.

## Why Other Modes May Not Arm Without EKF

When the vehicle is in another mode, such as GUIDED before EKF readiness:

- `mode_name in ("ALTHOLD", "LOITER")` is false.
- The code requires `self._ekf_predposhorizrel` to be true.
- If EKF has not established relative horizontal prediction, `is_armable` remains false.

This preserves a custom readiness gate for modes that are not explicitly accepted by the repository's indoor startup logic.

## How EKF Status Is Updated

`src/drone/custom_vehicle.py` listens for `EKF_STATUS_REPORT` and updates `_ekf_predposhorizrel` when ArduPilot reports relative horizontal position prediction:

```python
@self.on_message("EKF_STATUS_REPORT")
def ekf_listener(self, name, m):
    self._ekf_predposhorizrel = (
        m.flags & ardupilotmega.EKF_PRED_POS_HORIZ_REL
    ) > 0

    self.notify_attribute_listeners(
        "is_armable", self.is_armable, cache=False
    )
```

## Initialization Sequence

`src/drone/vehicle.py` waits for `self.vehicle.is_armable` during initialization. If the mode requires EKF readiness and the EKF flag never arrives, initialization can time out.

## Arming Process

`src/drone/vehicle.py` arms in the current mode before switching to GUIDED:

```python
def arm_then_switch_guided(self):
    current_mode = self._get_mode_name()

    if current_mode != "GUIDED":
        if not self.arm_in_current_mode():
            return False

        if not self.switch_mode("GUIDED"):
            return False
```

If the vehicle starts in a non-accepted mode and EKF relative horizontal prediction is not ready, arming can fail before the code reaches GUIDED mode.

## Summary Table

| Aspect | ALTHOLD Mode | LOITER Mode | Other Modes |
| --- | --- | --- | --- |
| Initial armable status | Can become true without EKF relative horizontal prediction | Can become true without EKF relative horizontal prediction | Depends on EKF relative horizontal prediction |
| Requires EKF relative horizontal prediction | No, in the current custom check | No, in the current custom check | Yes |
| Likely arming result when rangefinder is ready | Succeeds | Succeeds if other Pixhawk checks allow it | Fails or waits until EKF is ready |
| Reason | Explicitly accepted by custom logic | Explicitly accepted by custom logic | Must satisfy EKF readiness path |

## Solution Options

1. Use ALTHOLD or LOITER before switching to GUIDED when rangefinder data is valid.
2. For other startup modes, explicitly wait for EKF relative horizontal prediction before arming.
3. Revisit the custom `is_armable` rule only after a safety review.
4. Add clearer startup logging for mode, rangefinder status, LOITER/ALTHOLD acceptance, and EKF readiness.

Any change to armability, mode switching, takeoff, landing, MAVLink movement, failsafe behavior, rangefinder handling, or optical-flow readiness is safety-critical and should be reviewed and bench-tested before flight.

## Related Code Files

- `src/drone/custom_vehicle.py`: custom armability and EKF listener.
- `src/drone/vehicle.py`: initialization, arming, mode switching, takeoff, landing, and movement primitives.
- `src/drone/failsafe.py`: failsafe monitoring.
- `src/drone/controller.py`: controller-level vehicle setup, yaw lock, centering command application, and landing flow (behind `src/drone/api.py` `DroneAPI`).
- `src/mission/detect_mission.py`, `src/mission/matrix_mission.py`, and `src/mission/centering.py`: simple and map autonomous planner behavior after takeoff (gateway-based).
