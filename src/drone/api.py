"""Drone-control contract (Mission <-> Drone gateway).

``DroneAPI`` is the ONLY surface Mission may touch on the drone layer. It
accepts ``HighLevelCommand`` objects and returns ``Telemetry`` snapshots,
hiding MAVLink / PID / dronekit entirely.

Dispatch maps each ``CommandKind`` onto the existing, proven
``DroneController`` / ``Vehicle`` / ``ServoController`` methods so flight
behavior is unchanged; only the call path (Mission -> gateway -> controller)
is new. See markdown/ARCHITECTURE.md sections E.3 / E.4.
"""

from src.mission.high_level_command import CommandKind, HighLevelCommand
from src.drone.telemetry import Telemetry, TelemetryCollector


class DroneAPI:
    def __init__(self, controller, telemetry_collector=None):
        self.controller = controller
        self.telemetry = telemetry_collector or TelemetryCollector(controller)

    # --- Mission -> Drone --------------------------------------------------
    def command(self, cmd: HighLevelCommand) -> bool:
        """Dispatch a HighLevelCommand. Returns False on reject; never raises."""
        try:
            kind = cmd.kind
            if kind == CommandKind.TAKEOFF:
                return bool(self.controller.arm_and_takeoff(cmd.altitude_m))

            if kind == CommandKind.LAND:
                self.controller.land()
                return True

            if kind == CommandKind.HOVER:
                duration = cmd.duration_s if cmd.duration_s is not None else 0.0
                result = self.controller._hover_locked(float(duration))
                return result is not False

            if kind == CommandKind.MOVE_BODY_VELOCITY:
                return self._move_body_velocity(cmd)

            if kind == CommandKind.SET_HEADING:
                return self._set_heading(cmd.yaw_rad)

            if kind == CommandKind.SERVO_DROP:
                servo = getattr(self.controller, "servo", None)
                if servo is None:
                    return False
                servo.run_next_servo()
                return True

            if kind in (CommandKind.ABORT_MISSION, CommandKind.EMERGENCY_STOP):
                self._abort(cmd.reason or kind.value)
                return True

            return False
        except Exception as e:
            print(f"DroneAPI -> command({getattr(cmd, 'kind', '?')}) error: {e}")
            return False

    def _move_body_velocity(self, cmd: HighLevelCommand) -> bool:
        vx = 0.0 if cmd.vx_m_s is None else float(cmd.vx_m_s)
        vy = 0.0 if cmd.vy_m_s is None else float(cmd.vy_m_s)
        controller = self.controller

        if cmd.target_centering:
            # Centering command path (legacy _command_centering_correction /
            # _send_centering_stop). clear_history + zero velocity == "stop".
            if cmd.clear_history and vx == 0.0 and vy == 0.0:
                applier = getattr(controller, "apply_centering_stop", None)
                if callable(applier):
                    applier(clear_history=True)
                    return True
            applier = getattr(controller, "apply_centering_velocity", None)
            if callable(applier):
                applier(vx, vy, clear_history=cmd.clear_history)
                return True
            # Fallback if controller lacks the helper.
            result = controller._control_drone_locked(target=True)
            return result is not False

        # Plain body-velocity command.
        kwargs = {"vel_x": vx, "vel_y": vy}
        if cmd.yaw_rate_deg_s is not None:
            kwargs["yaw_rate"] = float(cmd.yaw_rate_deg_s)
        result = controller._control_drone_locked(**kwargs)
        return result is not False

    def _set_heading(self, yaw_rad) -> bool:
        if yaw_rad is None:
            return False
        vehicle = getattr(self.controller, "myCopter", None)
        sender = getattr(vehicle, "send_yaw", None)
        if not callable(sender):
            return False
        sender(float(yaw_rad))
        return True

    def _abort(self, reason) -> None:
        controller = self.controller
        try:
            vehicle = getattr(controller, "myCopter", None)
            if vehicle is not None and hasattr(vehicle, "set_current_action"):
                vehicle.set_current_action(f"abort: {reason}")
        except Exception:
            pass
        log = getattr(controller, "log_event", None)
        if callable(log):
            log("planner_abort", str(reason), severity="ERROR",
                data={"reason": reason}, snapshot=True)
        controller.land()

    # --- Drone -> Mission --------------------------------------------------
    def get_telemetry(self) -> Telemetry:
        return self.telemetry.snapshot()

    def is_running(self) -> bool:
        """True while the controller's run flag is set.

        Flips False when LAND completes (mission-, web-, or failsafe-
        initiated), so Mission uses it as its loop guard exactly like the
        legacy ``controller.running``.
        """
        return bool(getattr(self.controller, "running", False))

    def log(self, event_type, message="", severity="INFO", data=None, snapshot=False) -> None:
        """Structured logging passthrough.

        Routes to ``controller.log_event`` so snapshot events still capture
        vehicle/controller/camera state without Mission holding those refs.
        """
        logger = getattr(self.controller, "log_event", None)
        if callable(logger):
            try:
                logger(event_type, message=message, severity=severity,
                       data=data or {}, snapshot=snapshot)
            except Exception as e:
                print(f"DroneAPI -> log error: {e}")
