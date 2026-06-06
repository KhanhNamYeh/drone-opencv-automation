"""Telemetry contract (Drone -> Mission gateway).

``Telemetry`` is an immutable snapshot Mission pulls each tick via
``DroneAPI.get_telemetry()``. ``TelemetryCollector`` builds it from the
existing ``DroneController`` / ``Vehicle`` / ``FailsafeController`` surface
(no behavior change -- it only reads getters that already exist).

See markdown/ARCHITECTURE.md section E.4.
"""

import math
import time
from dataclasses import dataclass, field
from typing import Optional, Tuple


@dataclass(frozen=True)
class Telemetry:
    armed: bool
    mode: Optional[str]
    altitude_m: Optional[float]
    velocity_body: Tuple[float, float, float]   # (vx_right, vy_forward, vz_down) m/s
    velocity_speed_m_s: float                    # |horizontal velocity_body|
    battery_percent: Optional[float]
    ready_for_horizontal: bool
    failsafe_triggered: bool
    last_mode_change_s: float
    timestamp_s: float
    position_now: Tuple[float, float] = (0.0, 0.0)
    readiness_reason: str = ""


class TelemetryCollector:
    """Builds ``Telemetry`` snapshots from a ``DroneController``.

    Reads only existing controller/vehicle getters:
    ``check_horizontal_movement_ready()``, ``get_planner_body_velocity()``,
    ``position_now``, ``myCopter`` properties, and the failsafe flag.
    """

    def __init__(self, controller):
        self.controller = controller
        self._last_mode = None
        self._last_mode_change_s = time.monotonic()

    def _vehicle(self):
        return getattr(self.controller, "myCopter", None)

    def _mode(self, vehicle):
        if vehicle is None:
            return None
        getter = getattr(vehicle, "_get_mode_name", None)
        if callable(getter):
            try:
                return getter()
            except Exception:
                return None
        return None

    def _armed(self, vehicle):
        if vehicle is None:
            return False
        try:
            return bool(getattr(vehicle.vehicle, "armed", False))
        except Exception:
            return False

    def _altitude_m(self, vehicle):
        if vehicle is None:
            return None
        getter = getattr(vehicle, "get_altitude_failsafe_measurements", None)
        if callable(getter):
            try:
                return getter().get("rangefinder")
            except Exception:
                return None
        return None

    def _battery_percent(self, vehicle):
        if vehicle is None:
            return None
        try:
            return getattr(vehicle.battery, "level", None)
        except Exception:
            return None

    def _failsafe_triggered(self, vehicle):
        if vehicle is None:
            return False
        try:
            checker = getattr(vehicle, "_failsafe_triggered", None)
            if callable(checker):
                return bool(checker())
        except Exception:
            pass
        fs = getattr(vehicle, "fsController", None)
        return bool(getattr(fs, "triggered", False)) if fs is not None else False

    def snapshot(self) -> Telemetry:
        controller = self.controller
        vehicle = self._vehicle()

        mode = self._mode(vehicle)
        if mode != self._last_mode:
            self._last_mode = mode
            self._last_mode_change_s = time.monotonic()

        body = controller.get_planner_body_velocity()
        if body is not None and len(body) >= 2:
            vx, vy = float(body[0]), float(body[1])
        else:
            vx, vy = 0.0, 0.0
        speed = math.hypot(vx, vy) if math.isfinite(vx) and math.isfinite(vy) else 0.0

        ready, reason = controller.check_horizontal_movement_ready()

        pos = getattr(controller, "position_now", (0.0, 0.0))
        try:
            position_now = (float(pos[0]), float(pos[1]))
        except (TypeError, ValueError, IndexError):
            position_now = (0.0, 0.0)

        return Telemetry(
            armed=self._armed(vehicle),
            mode=mode,
            altitude_m=self._altitude_m(vehicle),
            velocity_body=(vx, vy, 0.0),
            velocity_speed_m_s=speed,
            battery_percent=self._battery_percent(vehicle),
            ready_for_horizontal=bool(ready),
            failsafe_triggered=self._failsafe_triggered(vehicle),
            last_mode_change_s=self._last_mode_change_s,
            timestamp_s=time.monotonic(),
            position_now=position_now,
            readiness_reason=str(reason),
        )


class MeasuredMotionTracker:
    """Integrates measured body velocity into ``position_now`` after a command.

    Moved out of ``mission/path_planning.py``; it is purely telemetry-driven
    (delegates to ``controller.integrate_measured_motion``) and also serves as
    the no-movement watchdog used by the mission search/hop loops.
    """

    def __init__(self, controller, timeout_s=None):
        self.controller = controller
        self.timeout_s = timeout_s
        self._last_time = None
        self._no_movement_elapsed = 0.0

    def reset(self):
        self._last_time = time.monotonic()
        self._no_movement_elapsed = 0.0

    def integrate_after_command(self, commanded_vel_x, commanded_vel_y):
        now = time.monotonic()
        if self._last_time is None:
            self._last_time = now
            return (True, None)
        elapsed = now - self._last_time
        self._last_time = now

        moved = self.controller.integrate_measured_motion(
            commanded_vel_x, commanded_vel_y, elapsed,
        )
        if moved:
            self._no_movement_elapsed = 0.0
            return (True, None)

        self._no_movement_elapsed += elapsed
        if self.timeout_s is not None and self._no_movement_elapsed >= self.timeout_s:
            return (False, "no_measured_movement_timeout")
        return (True, None)
