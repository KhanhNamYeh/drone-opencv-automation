import time
import dronekit
from pymavlink import mavutil
import sys
import os
import math

sys.path.append(os.path.abspath(os.path.join(os.path.dirname(__file__), '../..')))

from src.drone.vehicle_state import VehicleState
from src.drone.custom_vehicle import Custom_DroneKit_Vehicle
from src.drone.failsafe import FailsafeController
from src.drone.pid import PIDController
from src.config.constants import (
    STD_CHECK_TIME, INITIALIZE_TIMEOUT,
    SWITCH_MODE_CHECK_TIME, SWITCH_MODE_TIMEOUT,
    ARM_CHECK_TIME, ARM_TIMEOUT, TAKEOFF_ALT_SCALER,
    LOITER_HOVER_THROTTLE, AUTOPILOT_REBOOT_DWELL_S,
)

TAKEOFF_TIMEOUT_S = 30.0
TAKEOFF_ALTITUDE_WARNING_DIFF_M = 0.50
CRITICAL_SYSTEM_STATUSES = {"CRITICAL", "EMERGENCY"}
ARMABLE_MODES = {"GUIDED", "LOITER", "ALTHOLD", "STABILIZE"}
VELOCITY_ONLY_TYPE_MASK = 0b0000111111000111
VELOCITY_WITH_YAW_TYPE_MASK = 2503
VELOCITY_WITH_YAW_RATE_TYPE_MASK = 1479
PLANNER_LOCAL_POSITION_MAX_AGE_S = 1.0


class Vehicle:
    def __init__(self, fc_address=None, baud_rate=115200, mission_logger=None):
        self.SITL = "127.0.0.1:5670"
        self.FC = fc_address
        self.BAUD = baud_rate
        self.mission_logger = mission_logger
        self.vehicle_state = VehicleState
        self.STATE = self.vehicle_state.preFlight
        self.vehicle = None
        self.fsController = None

        self.pid_controller = PIDController()

        self.input_value_velocity_y = 0
        self.input_value_velocity_x = 0
        self.input_value_yaw = 0
        self.movement_yaw_angle = 0
        self.movement_pitch_angle = 0
        self.movement_roll_angle = 0

        self.DEBUG_TROUBLESHOOT = True
        self.DEBUG_SKIP_SET_HOME = True
        self.DEBUG_TAKEOFF_STATUS_EVERY_N_LOOPS = 5
        self.current_action = "preflight"
        self._planner_velocity_source = "unavailable"

    @property
    def attitude(self):
        return self.vehicle.attitude

    @property
    def battery(self):
        return self.vehicle.battery

    @property
    def channels(self):
        return self.vehicle.channels

    @property
    def rangefinder(self):
        return self.vehicle.rangefinder

    def _get_mode_name(self):
        try:
            return getattr(self.vehicle.mode, "name", str(self.vehicle.mode))
        except Exception:
            return None

    def _get_system_status(self):
        try:
            return self.vehicle.system_status.state
        except Exception:
            return None

    def _get_global_relative_alt(self):
        try:
            return self.vehicle.location.global_relative_frame.alt
        except Exception:
            return None

    def _get_battery_voltage(self):
        try:
            battery = self.vehicle.battery
            return getattr(battery, "voltage", None)
        except Exception:
            return None

    def _get_global_alt(self):
        try:
            return self.vehicle.location.global_frame.alt
        except Exception:
            return None

    def _get_local_down(self):
        try:
            return getattr(self.vehicle.location.local_frame, "down", None)
        except Exception:
            return None

    def _get_velocity(self):
        try:
            return self.vehicle.velocity
        except Exception:
            return None

    def _copy_sample_with_age(self, sample):
        if not isinstance(sample, dict):
            return None

        result = dict(sample)
        age_s = self._sample_age_s(result)
        if age_s is not None:
            result["age_s"] = age_s
        return result

    def _sample_age_s(self, sample):
        if not isinstance(sample, dict):
            return None

        received_monotonic_s = sample.get("received_monotonic_s")
        if received_monotonic_s is not None:
            try:
                return max(0.0, time.monotonic() - float(received_monotonic_s))
            except (TypeError, ValueError):
                pass

        age_s = sample.get("age_s")
        if age_s is not None:
            try:
                return max(0.0, float(age_s))
            except (TypeError, ValueError):
                pass

        received_at_s = sample.get("received_at_s")
        if received_at_s is not None:
            try:
                return max(0.0, time.time() - float(received_at_s))
            except (TypeError, ValueError):
                pass

        return None

    def get_local_position_ned(self):
        """Return the latest Pixhawk LOCAL_POSITION_NED sample, if available."""
        for attribute_name in ("local_position_ned", "_local_position_ned"):
            try:
                sample = getattr(self.vehicle, attribute_name, None)
            except Exception:
                sample = None
            sample = self._copy_sample_with_age(sample)
            if sample is not None:
                return sample

        return None

    def get_optical_flow_sample(self):
        """Return the latest Pixhawk optical-flow sample, if available."""
        for attribute_name in ("optical_flow_sample", "_optical_flow_sample"):
            try:
                sample = getattr(self.vehicle, attribute_name, None)
            except Exception:
                sample = None
            sample = self._copy_sample_with_age(sample)
            if sample is not None:
                return sample

        return None

    def _get_local_frame_snapshot(self):
        try:
            local_frame = self.vehicle.location.local_frame
        except Exception:
            return None

        if local_frame is None:
            return None

        return {
            "north": getattr(local_frame, "north", None),
            "east": getattr(local_frame, "east", None),
            "down": getattr(local_frame, "down", None),
        }

    def _get_rangefinder_raw(self):
        try:
            raw = getattr(self.vehicle, "rangefinder_distance", None)
            if raw is not None:
                return raw
        except Exception:
            pass

        try:
            if self.vehicle.rangefinder is not None:
                return self.vehicle.rangefinder.distance
        except Exception:
            pass

        return None

    def _to_float(self, value):
        try:
            if value is None:
                return None
            return float(value)
        except (TypeError, ValueError):
            return None

    def _is_valid_number(self, value):
        value = self._to_float(value)
        return value is not None and math.isfinite(value)

    def _failsafe_triggered(self):
        try:
            return bool(self.fsController and self.fsController.triggered)
        except Exception:
            return False

    def _system_status_is_critical(self):
        status = self._get_system_status()
        if status is None:
            return False
        return str(status).upper() in CRITICAL_SYSTEM_STATUSES

    def _get_yaw_angle(self):
        try:
            return float(self.vehicle.attitude.yaw)
        except Exception:
            return None

    def get_yaw_angle(self):
        return self._get_yaw_angle()

    def _body_velocity_from_ned(self, north, east, yaw):
        north = self._to_float(north)
        east = self._to_float(east)
        if north is None or east is None:
            return None
        if not math.isfinite(north) or not math.isfinite(east) or not math.isfinite(yaw):
            return None

        forward_m_s = north * math.cos(yaw) + east * math.sin(yaw)
        right_m_s = -north * math.sin(yaw) + east * math.cos(yaw)
        return (right_m_s, forward_m_s)

    def _fresh_local_position_velocity_ned(self):
        sample = self.get_local_position_ned()
        if sample is None:
            return None

        age_s = self._sample_age_s(sample)
        if age_s is None or age_s > PLANNER_LOCAL_POSITION_MAX_AGE_S:
            return None

        north = self._to_float(sample.get("vx"))
        east = self._to_float(sample.get("vy"))
        if north is None or east is None:
            return None
        if not math.isfinite(north) or not math.isfinite(east):
            return None

        return (north, east)

    def _select_planner_body_velocity(self):
        """
        Return measured body-frame velocity and its source.

        Planner axes are body-right (x) and body-forward (y). Pixhawk local
        velocity is NED (north/east/down), so it must be rotated by current yaw.
        """
        yaw = self._get_yaw_angle()
        if yaw is None or not math.isfinite(yaw):
            self._planner_velocity_source = "unavailable"
            return (None, self._planner_velocity_source)

        local_velocity = self._fresh_local_position_velocity_ned()
        if local_velocity is not None:
            body_velocity = self._body_velocity_from_ned(local_velocity[0], local_velocity[1], yaw)
            if body_velocity is not None:
                self._planner_velocity_source = "local_position_ned"
                return (body_velocity, self._planner_velocity_source)

        velocity = self._get_velocity()
        if velocity is not None and len(velocity) >= 2:
            body_velocity = self._body_velocity_from_ned(velocity[0], velocity[1], yaw)
            if body_velocity is not None:
                self._planner_velocity_source = "vehicle.velocity"
                return (body_velocity, self._planner_velocity_source)

        self._planner_velocity_source = "unavailable"
        return (None, self._planner_velocity_source)

    def get_planner_body_velocity(self):
        """
        Return measured body-frame velocity as (right_m_s, forward_m_s).

        Prefer fresh Pixhawk LOCAL_POSITION_NED velocity from the EKF. Fall back
        to DroneKit vehicle.velocity to preserve the existing planner path when
        LOCAL_POSITION_NED is not forwarded to the companion computer.
        """
        body_velocity, _ = self._select_planner_body_velocity()
        return body_velocity

    def get_planner_velocity_source(self):
        """Return the telemetry source currently used for planner velocity."""
        _, source = self._select_planner_body_velocity()
        return source

    def horizontal_movement_readiness(self, target_height):
        if self._failsafe_triggered():
            self._log_event("horizontal_readiness_failed", "Python failsafe triggered", severity="ERROR", snapshot=True)
            return (False, "Python failsafe triggered")

        if not getattr(self.vehicle, "armed", False):
            self._log_event("horizontal_readiness_failed", "Vehicle disarmed", severity="ERROR", snapshot=True)
            return (False, "vehicle disarmed")

        mode_name = self._get_mode_name()
        if mode_name != "GUIDED":
            self._log_event("horizontal_readiness_failed", f"Mode is {mode_name}", severity="ERROR", snapshot=True)
            return (False, f"mode is {mode_name}")

        if self._system_status_is_critical():
            self._log_event("horizontal_readiness_failed", f"System status {self._get_system_status()}", severity="ERROR", snapshot=True)
            return (False, f"system status {self._get_system_status()}")

        _ = target_height
        return (True, "ready")

    def _get_optical_flow_quality(self):
        try:
            quality = getattr(self.vehicle, "optical_flow_quality", None)
            if quality is not None:
                return int(quality)
        except Exception:
            pass

        try:
            quality = getattr(self.vehicle, "_optical_flow_quality", None)
            if quality is not None:
                return int(quality)
        except Exception:
            pass

        return None

    def set_current_action(self, action):
        previous_action = self.current_action
        self.current_action = str(action)
        if self.current_action != previous_action:
            self._log_event(
                "action_change",
                self.current_action,
                data={"previous_action": previous_action, "current_action": self.current_action},
                snapshot=True,
            )

    def capture_altitude_reference_baselines(self):
        # AHRS / barometer baselines were removed; rangefinder alone gates
        # the altitude failsafe now. Keep the no-op for backwards
        # compatibility with existing call sites.
        return

    def get_altitude_failsafe_measurements(self):
        return {
            "rangefinder": self._to_float(self._get_rangefinder_raw()),
            "optical_quality": self._get_optical_flow_quality(),
        }

    def _format_status_value(self, value, unit="m"):
        if value is None:
            return "None"
        if unit:
            return f"{value:.2f}{unit}"
        return str(value)

    def _format_optional_float(self, value, precision=3):
        value = self._to_float(value)
        if value is None or not math.isfinite(value):
            return "None"
        return f"{value:.{precision}f}"

    def _format_local_position_velocity(self, local_position_ned):
        if not isinstance(local_position_ned, dict):
            return "None"

        return "vx={vx} vy={vy} vz={vz} age={age}s".format(
            vx=self._format_optional_float(local_position_ned.get("vx")),
            vy=self._format_optional_float(local_position_ned.get("vy")),
            vz=self._format_optional_float(local_position_ned.get("vz")),
            age=self._format_optional_float(local_position_ned.get("age_s")),
        )

    def _log_velocity_command_telemetry(
        self,
        requested_velocity,
        relative,
        coordinate_frame,
        type_mask,
        yaw_cmd,
        yaw_rate_cmd,
        send_result,
        requested_yaw=None,
        requested_yaw_rate=None,
    ):
        local_frame = self._get_local_frame_snapshot()
        local_position_ned = self.get_local_position_ned()
        optical_flow_sample = self.get_optical_flow_sample()
        planner_body_velocity, planner_velocity_source = self._select_planner_body_velocity()
        if local_frame is None:
            local_text = "None"
        else:
            local_text = (
                "north={north} east={east} down={down}"
            ).format(
                north=self._format_optional_float(local_frame.get("north")),
                east=self._format_optional_float(local_frame.get("east")),
                down=self._format_optional_float(local_frame.get("down")),
            )

        requested_x, requested_y, requested_z = requested_velocity
        print(
            "[NAV_VEL] "
            f"requested=({requested_x:.3f},{requested_y:.3f},{requested_z:.3f}) "
            f"relative={relative} send_result={send_result} "
            f"mode={self._get_mode_name()} armed={getattr(self.vehicle, 'armed', None)} "
            f"system_status={self._get_system_status()} local_frame=({local_text}) "
            f"local_position_ned_velocity=({self._format_local_position_velocity(local_position_ned)}) "
            f"planner_velocity_source={planner_velocity_source} planner_body_velocity={planner_body_velocity} "
            f"global_rel_alt={self._format_optional_float(self._get_global_relative_alt())} "
            f"rangefinder={self._format_optional_float(self._get_rangefinder_raw())} "
            f"velocity={self._get_velocity()} yaw={self._format_optional_float(self._get_yaw_angle())} "
            f"frame={coordinate_frame} type_mask={type_mask} "
            f"yaw_cmd={self._format_optional_float(yaw_cmd)} yaw_rate_cmd={self._format_optional_float(yaw_rate_cmd)} "
            f"ekf_predposhorizrel={getattr(self.vehicle, '_ekf_predposhorizrel', None)} "
            f"ekf_predposhorizabs={getattr(self.vehicle, '_ekf_predposhorizabs', None)} "
            f"optical_quality={self._get_optical_flow_quality()}"
        )
        self._log_event(
            "velocity_command",
            "Navigation velocity command sent",
            data={
                "requested_velocity": {
                    "x": requested_x,
                    "y": requested_y,
                    "z": requested_z,
                },
                "relative": relative,
                "coordinate_frame": coordinate_frame,
                "type_mask": type_mask,
                "send_result": send_result,
                "mode": self._get_mode_name(),
                "armed": getattr(self.vehicle, "armed", None),
                "system_status": self._get_system_status(),
                "local_frame": local_frame,
                "local_position_ned": local_position_ned,
                "global_relative_alt": self._to_float(self._get_global_relative_alt()),
                "rangefinder": self._to_float(self._get_rangefinder_raw()),
                "velocity": self._get_velocity(),
                "planner_body_velocity": planner_body_velocity,
                "planner_velocity_source": planner_velocity_source,
                "yaw": self._get_yaw_angle(),
                "requested_yaw": requested_yaw,
                "requested_yaw_rate": requested_yaw_rate,
                "yaw_cmd": yaw_cmd,
                "yaw_rate_cmd": yaw_rate_cmd,
                "ekf_predposhorizrel": getattr(self.vehicle, "_ekf_predposhorizrel", None),
                "ekf_predposhorizabs": getattr(self.vehicle, "_ekf_predposhorizabs", None),
                "optical_quality": self._get_optical_flow_quality(),
                "optical_flow_sample": optical_flow_sample,
            },
        )

    def _log_event(self, event_type, message="", severity="INFO", data=None, snapshot=False):
        logger = getattr(self, "mission_logger", None)
        if logger is None:
            return

        try:
            if snapshot:
                logger.snapshot(event_type, vehicle=self, data=data, message=message, severity=severity)
            else:
                logger.event(event_type, message=message, severity=severity, data=data or {})
        except Exception as e:
            print(f"[MISSION_LOGGER] Vehicle log error: {e}")

    def print_flight_status(self):
        measurements = self.get_altitude_failsafe_measurements()
        local_position_ned = self.get_local_position_ned()
        print(
            "STATUS "
            f"rangefinder={self._format_status_value(measurements['rangefinder'])} "
            f"optical_quality={self._format_status_value(measurements['optical_quality'], unit='')} "
            f"local_position_ned_velocity=({self._format_local_position_velocity(local_position_ned)}) "
            f"planner_velocity_source={self.get_planner_velocity_source()} "
            f"action={self.current_action}"
        )

    def _debug_print_snapshot(self, label="DEBUG"):
        if not self.DEBUG_TROUBLESHOOT:
            return

        print(f"[{label}] mode={self._get_mode_name()}")
        print(f"[{label}] armed={getattr(self.vehicle, 'armed', None)}")
        print(f"[{label}] system_status={self._get_system_status()}")
        print(f"[{label}] global_alt={self._get_global_alt()}")
        print(f"[{label}] global_rel_alt={self._get_global_relative_alt()}")
        print(f"[{label}] local_down={self._get_local_down()}")
        print(f"[{label}] local_position_ned={self.get_local_position_ned()}")
        print(f"[{label}] velocity={self._get_velocity()}")
        print(f"[{label}] rangefinder_raw={self._get_rangefinder_raw()}")
        print(f"[{label}] ekf_predposhorizrel={getattr(self.vehicle, '_ekf_predposhorizrel', None)}")
        print(f"[{label}] ekf_predposhorizabs={getattr(self.vehicle, '_ekf_predposhorizabs', 'N/A')}")
        print(f"[{label}] optical_flow_sample={self.get_optical_flow_sample()}")
        print(f"[{label}] custom_is_armable={getattr(self.vehicle, 'is_armable', None)}")

    def initialize(self, simulation=False):
        self._log_event(
            "vehicle_initialize_start",
            "Vehicle initialize called",
            data={"simulation": simulation, "fc_address": self.SITL if simulation else self.FC, "baud_rate": self.BAUD},
        )
        if not self.fsController:
            self.fsController = FailsafeController(self)
            self.fsController.start()

        if self.STATE != self.vehicle_state.preFlight:
            print(f"Err: Connection denied with vehicle state {self.STATE}.")
            self._log_event(
                "vehicle_initialize_denied",
                f"Connection denied with vehicle state {self.STATE}",
                severity="ERROR",
                snapshot=True,
            )
            return False

        connect_str = self.SITL if simulation else self.FC

        print(f"Connecting to the vehicle on {connect_str} with baud rate {self.BAUD}.")
        self.vehicle = dronekit.connect(
            connect_str,
            baud=self.BAUD,
            wait_ready=False,
            vehicle_class=Custom_DroneKit_Vehicle
        )

        if not self.vehicle:
            print("Err: Unable to connect to vehicle.")
            self._log_event("vehicle_connect_failed", "Unable to connect to vehicle", severity="ERROR")
            return False

        if self.DEBUG_TROUBLESHOOT:
            self._debug_print_snapshot("POST_CONNECT")
        self._log_event("vehicle_connected", "Connected to vehicle", snapshot=True)

        timeout_counter = 0
        while not self.vehicle.is_armable:
            print("Waiting for vehicle to initialize...")
            time.sleep(STD_CHECK_TIME)
            timeout_counter += 1

            if self.DEBUG_TROUBLESHOOT:
                self._debug_print_snapshot("INIT_WAIT")

            if timeout_counter >= (INITIALIZE_TIMEOUT / STD_CHECK_TIME):
                print("Vehicle initialization timeout.")
                self._log_event(
                    "vehicle_initialize_timeout",
                    "Vehicle initialization timeout",
                    severity="ERROR",
                    snapshot=True,
                )
                return False

        if self.DEBUG_SKIP_SET_HOME:
            print("[TROUBLESHOOT] Skipping set_home() for this test.")
        else:
            self.set_home()

        self.pid_controller.configure()

        if self.DEBUG_TROUBLESHOOT:
            self._debug_print_snapshot("INIT_DONE")

        print("Vehicle initialized successfully, ready for flight.")
        self._log_event("vehicle_initialize_complete", "Vehicle initialized successfully", snapshot=True)
        return True

    def switch_mode(self, target_mode="GUIDED"):
        if self.DEBUG_TROUBLESHOOT:
            print(f"[MODE] Requesting mode change to {target_mode} from {self._get_mode_name()}")
        self._log_event(
            "mode_change_requested",
            f"Requesting mode change to {target_mode}",
            data={"from_mode": self._get_mode_name(), "target_mode": target_mode},
            snapshot=True,
        )

        self.vehicle.mode = dronekit.VehicleMode(target_mode)
        timeout_counter = 0

        while self._get_mode_name() != target_mode:
            time.sleep(SWITCH_MODE_CHECK_TIME)
            timeout_counter += 1

            if self.DEBUG_TROUBLESHOOT:
                print(f"[MODE] Waiting... current mode={self._get_mode_name()} target={target_mode}")

            if timeout_counter >= (SWITCH_MODE_TIMEOUT / SWITCH_MODE_CHECK_TIME):
                print(f"Err: Mode switch timeout. Current mode={self._get_mode_name()}, target={target_mode}")
                self._log_event(
                    "mode_change_timeout",
                    "Mode switch timeout",
                    severity="ERROR",
                    data={"current_mode": self._get_mode_name(), "target_mode": target_mode},
                    snapshot=True,
                )
                return False

        if self.DEBUG_TROUBLESHOOT:
            print(f"[MODE] Mode switched successfully to {self._get_mode_name()}")

        self._log_event(
            "mode_change_complete",
            f"Mode switched successfully to {self._get_mode_name()}",
            data={"target_mode": target_mode},
            snapshot=True,
        )
        return True

    def arm(self, check_guided=True):
        if self.DEBUG_TROUBLESHOOT:
            self._debug_print_snapshot("PRE_ARM")
        self._log_event("arm_start", "Arm requested", data={"check_guided": check_guided}, snapshot=True)

        if check_guided and self._get_mode_name() != "GUIDED":
            if not self.switch_mode("GUIDED"):
                print("Err: Failed to switch to GUIDED before arming.")
                self._log_event("arm_failed", "Failed to switch to GUIDED before arming", severity="ERROR", snapshot=True)
                return False

        self.vehicle.armed = True
        timeout_counter = 0

        while not self.vehicle.armed:
            time.sleep(ARM_CHECK_TIME)
            timeout_counter += 1

            if self.DEBUG_TROUBLESHOOT:
                self._debug_print_snapshot("ARM_WAIT")

            if timeout_counter >= (ARM_TIMEOUT / ARM_CHECK_TIME):
                print("Err: Arm timeout.")
                self._log_event("arm_timeout", "Arm timeout", severity="ERROR", snapshot=True)
                return False

        if self.DEBUG_TROUBLESHOOT:
            self._debug_print_snapshot("ARM_DONE")

        self.STATE = self.vehicle_state.landed
        self._log_event("arm_complete", "Vehicle armed", snapshot=True)
        return True

    def arm_in_current_mode(self):
        if self.DEBUG_TROUBLESHOOT:
            self._debug_print_snapshot("PRE_ARM_CURRENT_MODE")
        self._log_event("arm_start", "Arm requested in current mode", snapshot=True)

        self.vehicle.armed = True
        timeout_counter = 0

        while not self.vehicle.armed:
            time.sleep(ARM_CHECK_TIME)
            timeout_counter += 1

            if self.DEBUG_TROUBLESHOOT:
                self._debug_print_snapshot("ARM_CURRENT_MODE_WAIT")

            if timeout_counter >= (ARM_TIMEOUT / ARM_CHECK_TIME):
                print("Err: Arm timeout in current mode.")
                self._log_event("arm_timeout", "Arm timeout in current mode", severity="ERROR", snapshot=True)
                return False

        if self.DEBUG_TROUBLESHOOT:
            self._debug_print_snapshot("ARM_CURRENT_MODE_DONE")

        self.STATE = self.vehicle_state.landed
        self._log_event("arm_complete", "Vehicle armed in current mode", snapshot=True)
        return True

    def arm_then_switch_guided(self):
        current_mode = self._get_mode_name()
        print(f"[ARM_SEQ] current_mode_before_arm={current_mode}")
        self._log_event(
            "arm_sequence_start",
            "Arm then switch GUIDED sequence started",
            data={"current_mode": current_mode},
            snapshot=True,
        )

        if current_mode not in ARMABLE_MODES:
            print(f"[ARM_SEQ] {current_mode} not armable, switching to GUIDED first")
            if not self.switch_mode("GUIDED"):
                self._log_event(
                    "arm_sequence_failed",
                    f"Cannot leave {current_mode}",
                    severity="ERROR",
                    snapshot=True,
                )
                return False
            current_mode = "GUIDED"

        if current_mode != "GUIDED":
            print(f"[ARM_SEQ] Arming first in current mode: {current_mode}")
            if not self.arm_in_current_mode():
                self._log_event("arm_sequence_failed", "Arm in current mode failed", severity="ERROR", snapshot=True)
                return False

            print("[ARM_SEQ] Armed successfully, switching to GUIDED")
            if not self.switch_mode("GUIDED"):
                print("Err: Failed to switch to GUIDED after arming.")
                self._log_event("arm_sequence_failed", "Failed to switch to GUIDED after arming", severity="ERROR", snapshot=True)
                return False

            if self.DEBUG_TROUBLESHOOT:
                self._debug_print_snapshot("POST_ARM_SWITCH_GUIDED")
            self._log_event("arm_sequence_complete", "Vehicle armed and switched to GUIDED", snapshot=True)
            return True

        return self.arm(check_guided=False)

    def disarm(self, force=False):
        if not force:
            if self.STATE != self.vehicle_state.landed:
                print(f"Err: Cannot disarm in {self.STATE} state.")
                return False

        self.vehicle.armed = False
        return True

    def takeoff(self, target_height, wait_ready=True, relative=True):
        if self.DEBUG_TROUBLESHOOT:
            self._debug_print_snapshot("PRE_TAKEOFF")
        self._log_event("takeoff_start", "Takeoff requested", data={"target_height": target_height}, snapshot=True)

        if self._failsafe_triggered():
            print("Err: Failsafe triggered before takeoff.")
            self._log_event("takeoff_aborted", "Failsafe triggered before takeoff", severity="ERROR", snapshot=True)
            return False

        if self.STATE != self.vehicle_state.landed:
            print(f"Err: Takeoff denied with vehicle state {self.STATE}.")
            self._log_event("takeoff_aborted", f"Takeoff denied with vehicle state {self.STATE}", severity="ERROR", snapshot=True)
            return False

        current_mode = self._get_mode_name()
        if current_mode != "GUIDED":
            print(f"[TAKEOFF] Vehicle not in GUIDED before takeoff, current mode={current_mode}")
            if not self.switch_mode("GUIDED"):
                print("Err: Failed to switch to GUIDED before takeoff.")
                self._log_event("takeoff_aborted", "Failed to switch to GUIDED before takeoff", severity="ERROR", snapshot=True)
                return False

        if self._system_status_is_critical():
            print(f"Err: System status {self._get_system_status()} before takeoff.")
            self._log_event("takeoff_aborted", f"System status {self._get_system_status()} before takeoff", severity="ERROR", snapshot=True)
            return False

        start_rangefinder = self._to_float(self._get_rangefinder_raw())
        if start_rangefinder is None or not math.isfinite(start_rangefinder):
            print("Err: Rangefinder unavailable before takeoff.")
            self._log_event("takeoff_aborted", "Rangefinder unavailable before takeoff", severity="ERROR", snapshot=True)
            return False

        start_height_global = self._get_global_relative_alt()
        target_height_relative = float(target_height)

        print(f"[TAKEOFF] start_height_global={start_height_global}")
        print(f"[TAKEOFF] start_rangefinder={start_rangefinder}")
        print(f"[TAKEOFF] target_height_relative={target_height_relative}")

        self.capture_altitude_reference_baselines()
        self.set_current_action("takeoff")
        self.STATE = self.vehicle_state.takeoff

        try:
            self.vehicle.simple_takeoff(target_height_relative)
            print("Vehicle is taking off!")
            self._log_event(
                "simple_takeoff_sent",
                "simple_takeoff command sent",
                data={"target_height": target_height_relative, "start_rangefinder": start_rangefinder},
                snapshot=True,
            )
        except Exception as e:
            print(f"Err: simple_takeoff failed: {e}")
            self.STATE = self.vehicle_state.landed
            self._log_event("takeoff_aborted", "simple_takeoff failed", severity="ERROR", data={"error": str(e)}, snapshot=True)
            return False

        takeoff_start_time = time.time()
        warned_altitude_disagreement = False
        while wait_ready:
            if self.STATE != self.vehicle_state.takeoff:
                print(f"Err: Takeoff terminated unexpectedly with state {self.STATE}.")
                self._log_event("takeoff_aborted", f"Takeoff terminated unexpectedly with state {self.STATE}", severity="ERROR", snapshot=True)
                return False

            if self._failsafe_triggered():
                print("Err: Failsafe triggered during takeoff.")
                self.STATE = self.vehicle_state.landed
                self._log_event("takeoff_aborted", "Failsafe triggered during takeoff", severity="ERROR", snapshot=True)
                return False

            if not self.vehicle.armed:
                print("Err: Vehicle became disarmed during takeoff.")
                if self.DEBUG_TROUBLESHOOT:
                    self._debug_print_snapshot("DISARMED_IN_TAKEOFF")
                self.STATE = self.vehicle_state.landed
                self._log_event("takeoff_aborted", "Vehicle became disarmed during takeoff", severity="ERROR", snapshot=True)
                return False

            if self._get_mode_name() != "GUIDED":
                print(f"Err: Vehicle mode changed during takeoff: {self._get_mode_name()}")
                self.STATE = self.vehicle_state.landed
                self._log_event("takeoff_aborted", f"Vehicle mode changed during takeoff: {self._get_mode_name()}", severity="ERROR", snapshot=True)
                return False

            if self._system_status_is_critical():
                print(f"Err: System status {self._get_system_status()} during takeoff.")
                self.STATE = self.vehicle_state.landed
                self._log_event("takeoff_aborted", f"System status {self._get_system_status()} during takeoff", severity="ERROR", snapshot=True)
                return False

            rangefinder_alt = self._to_float(self._get_rangefinder_raw())
            if rangefinder_alt is None or not math.isfinite(rangefinder_alt):
                print("Err: Rangefinder disappeared during takeoff.")
                self.STATE = self.vehicle_state.landed
                self._log_event("takeoff_aborted", "Rangefinder disappeared during takeoff", severity="ERROR", snapshot=True)
                return False

            current_global_alt = self._to_float(self._get_global_relative_alt())
            if current_global_alt is not None and math.isfinite(current_global_alt):
                diff = abs(current_global_alt - rangefinder_alt)
                if diff > TAKEOFF_ALTITUDE_WARNING_DIFF_M and not warned_altitude_disagreement:
                    warned_altitude_disagreement = True
                    print(
                        "Warn: global_relative_frame.alt differs from rangefinder "
                        f"by {diff:.2f}m "
                        f"(global_relative={current_global_alt:.2f}m, "
                        f"rangefinder={rangefinder_alt:.2f}m)"
                    )
                    self._log_event(
                        "altitude_disagreement_warning",
                        "global_relative_frame.alt differs from rangefinder",
                        severity="WARN",
                        data={
                            "diff_m": diff,
                            "global_relative_alt": current_global_alt,
                            "rangefinder_alt": rangefinder_alt,
                        },
                        snapshot=True,
                    )

            if (time.time() - takeoff_start_time) >= TAKEOFF_TIMEOUT_S:
                print(f"Err: Takeoff timeout after {TAKEOFF_TIMEOUT_S:.0f}s.")
                self.STATE = self.vehicle_state.landed
                self._log_event("takeoff_aborted", f"Takeoff timeout after {TAKEOFF_TIMEOUT_S:.0f}s", severity="ERROR", snapshot=True)
                return False

            if rangefinder_alt >= target_height_relative * TAKEOFF_ALT_SCALER:
                print("Reached target altitude")
                self.STATE = self.vehicle_state.auto
                self.set_current_action("hover")
                if self.DEBUG_TROUBLESHOOT:
                    self._debug_print_snapshot("TAKEOFF_DONE")
                self._log_event(
                    "takeoff_complete",
                    "Reached target altitude",
                    data={"rangefinder_alt": rangefinder_alt, "target_height": target_height_relative},
                    snapshot=True,
                )
                break

            time.sleep(STD_CHECK_TIME)

        return True

    def land(self, force=False):
        if not force:
            if self._failsafe_triggered():
                return False
            if (
                self.STATE == self.vehicle_state.preFlight or
                self.STATE == self.vehicle_state.landing or
                self.STATE == self.vehicle_state.landed
            ):
                print(f"Err: Land denied with vehicle state {self.STATE}.")
                return False

        last_state = self.STATE
        self.STATE = self.vehicle_state.landing
        self.set_current_action("landing")
        self._log_event("landing_start", "Landing requested", data={"force": force}, snapshot=True)

        if self.switch_mode("LAND"):
            print("Landing")
        else:
            print("Err: Failed to switch to LAND.")
            self.STATE = last_state
            self._log_event("landing_failed", "Failed to switch to LAND", severity="ERROR", snapshot=True)
            return False

        while self.vehicle.armed:
            time.sleep(STD_CHECK_TIME)

        print("Landed successfully.")
        self.STATE = self.vehicle_state.landed
        self.set_current_action("landed")
        self._log_event("landing_complete", "Vehicle landed successfully", snapshot=True)
        return True

    def goto(self, pos_x, pos_y, pos_z, relative=True):
        if self.fsController.triggered:
            return False
        if self.STATE != self.vehicle_state.auto:
            print(f"Err: Goto command denied with vehicle state {self.STATE}.")
            return False

        if relative:
            frame = mavutil.mavlink.MAV_FRAME_BODY_OFFSET_NED
        else:
            frame = mavutil.mavlink.MAV_FRAME_LOCAL_OFFSET_NED

        msg = self.vehicle.message_factory.set_position_target_local_ned_encode(
            0,
            0, 0,
            frame,
            0b0000111111111000,
            pos_x, pos_y, pos_z,
            0, 0, 0,
            0, 0, 0,
            0, 0
        )
        self.vehicle.send_mavlink(msg)
        self.vehicle.flush()
        return True

    def send_nav_velocity(self, velocity_x, velocity_y, velocity_z, relative=True, yaw=None, yaw_rate=None):
        """
        Send body/local-frame velocity command, optionally with yaw hold.

        Args:
            velocity_x: forward/north velocity (m/s)
            velocity_y: right/east velocity (m/s)
            velocity_z: down velocity (m/s)
            relative: body frame if True, local frame if False
            yaw: absolute yaw target in radians, or None to ignore yaw
            yaw_rate: yaw rate in rad/s, or None to ignore yaw rate
        """
        if self._failsafe_triggered():
            return False
        if self.STATE != self.vehicle_state.auto:
            print(f"Err: Velocity control denied with vehicle state {self.STATE}.")
            return False

        if relative:
            frame = mavutil.mavlink.MAV_FRAME_BODY_OFFSET_NED
        else:
            frame = mavutil.mavlink.MAV_FRAME_LOCAL_NED

        # type_mask bits:
        # 1-3 position, 4-6 velocity, 7-9 accel, 10 force, 11 yaw, 12 yaw_rate
        # 1 = ignore field, 0 = use field
        #
        # Keep old velocity-only commands unchanged.
        # Yaw target and yaw-rate commands use the documented ArduPilot masks
        # separately; enabling both fields together can produce unexpected yaw.
        if yaw is not None:
            type_mask = VELOCITY_WITH_YAW_TYPE_MASK
            yaw_cmd = yaw
            yaw_rate_cmd = 0
        elif yaw_rate is not None:
            type_mask = VELOCITY_WITH_YAW_RATE_TYPE_MASK
            yaw_cmd = 0
            yaw_rate_cmd = yaw_rate
        else:
            type_mask = VELOCITY_ONLY_TYPE_MASK
            yaw_cmd = 0
            yaw_rate_cmd = 0

        msg = self.vehicle.message_factory.set_position_target_local_ned_encode(
            0,
            0, 0,
            frame,
            type_mask,
            0, 0, 0,
            velocity_x, velocity_y, velocity_z,
            0, 0, 0,
            yaw_cmd, yaw_rate_cmd
        )
        send_result = self.vehicle.send_mavlink(msg)
        self.vehicle.flush()
        self._log_velocity_command_telemetry(
            (float(velocity_x), float(velocity_y), float(velocity_z)),
            relative,
            frame,
            type_mask,
            yaw_cmd,
            yaw_rate_cmd,
            send_result,
            requested_yaw=yaw,
            requested_yaw_rate=yaw_rate,
        )
        return True

    def send_yaw(self, yaw=0, yaw_rate=0, relative=True):
        if self.fsController.triggered:
            return False
        if self.STATE != self.vehicle_state.auto:
            print(f"Err: Velocity control denied with vehicle state {self.STATE}.")
            return False

        if relative:
            frame = mavutil.mavlink.MAV_FRAME_BODY_OFFSET_NED
        else:
            frame = mavutil.mavlink.MAV_FRAME_LOCAL_NED

        msg = self.vehicle.message_factory.set_position_target_local_ned_encode(
            0,
            0, 0,
            frame,
            0b0000011111000111,
            0, 0, 0,
            0, 0, 0,
            0, 0, 0,
            yaw, yaw_rate
        )
        for _ in range(0, 10):
            self.vehicle.send_mavlink(msg)
            time.sleep(0.1)
        self.vehicle.flush()
        return True

    def condition_yaw(self, heading, relative=True, clock_wise=True):
        if self.fsController.triggered:
            return False
        if self.STATE != self.vehicle_state.auto:
            print(f"Err: Yaw control denied with vehicle state {self.STATE}.")
            return False

        is_relative = 1 if relative else 0

        if clock_wise:
            direction = 1
        else:
            direction = -1
        if not relative:
            direction = 0

        msg = self.vehicle.message_factory.command_long_encode(
            0, 0,
            mavutil.mavlink.MAV_CMD_CONDITION_YAW,
            0,
            heading,
            0,
            direction,
            is_relative,
            0, 0, 0
        )
        self.vehicle.send_mavlink(msg)
        return True

    def hover(self, duration, yaw=None, yaw_rate=None):
        """
        Hover in place.

        Old behavior is preserved when yaw is None:
        - use LOITER_UNLIM + RC3 override

        New yaw-lock behavior when yaw or yaw_rate is provided:
        - keep GUIDED
        - stream zero-velocity commands with a yaw target or yaw-rate hold
        """
        if self.fsController.triggered:
            return False
        if self.STATE != self.vehicle_state.auto:
            print(f"Err: Hovering denied with vehicle state {self.STATE}.")
            return False

        # Preserve original behavior for old callers
        if yaw is None and yaw_rate is None:
            self.vehicle.channels.overrides['3'] = LOITER_HOVER_THROTTLE

            msg = self.vehicle.message_factory.command_long_encode(
                0, 0,
                mavutil.mavlink.MAV_CMD_NAV_LOITER_UNLIM,
                0,
                0, 0, 0, 0,
                0, 0, 0
            )
            self.vehicle.send_mavlink(msg)
            self.vehicle.flush()

            time.sleep(duration)

            if not self.fsController.triggered:
                self.switch_mode()

            return True

        # Yaw-lock hover path
        start_time = time.time()
        while (time.time() - start_time) < duration:
            ok = self.send_nav_velocity(
                0, 0, 0,
                relative=True,
                yaw=yaw,
                yaw_rate=yaw_rate
            )
            if not ok:
                return False
            time.sleep(0.1)

        return True

    def set_home(self, lng=0, lat=1, alt=0):
        if self.STATE != self.vehicle_state.preFlight:
            return False

        msg = self.vehicle.message_factory.command_long_encode(
            0, 0,
            mavutil.mavlink.MAV_CMD_DO_SET_HOME,
            0,
            0,
            0, 0, 0,
            lat,
            lng,
            alt
        )
        self.vehicle.send_mavlink(msg)
        self.vehicle.flush()
        return True

    def set_y_delta(self, y_delta):
        self.input_value_velocity_y = y_delta

    def set_x_delta(self, x_delta):
        self.input_value_velocity_x = x_delta

    def set_yaw_delta(self, yaw_delta):
        self.input_value_yaw = yaw_delta

    def control_drone(self, target=False, vel_x=0, vel_y=0, yaw=None, yaw_rate=None):
        """
        Main movement control.

        Backward compatible:
        - old calls without yaw still work
        - new calls can request yaw target or yaw-rate hold

        Note:
        DroneController passes:
            vel_y -> forward/back
            vel_x -> right/left
        and Vehicle maps them to:
            send_nav_velocity(forward, right, down)
        """
        if vel_x != 0 or vel_y != 0:
            self.send_nav_velocity(
                vel_y, vel_x, 0,
                yaw=yaw,
                yaw_rate=yaw_rate
            )
            self.input_value_velocity_x = 0
            self.input_value_velocity_y = 0
            return True

        if target is False:
            self.pid_controller.configure(MAX_SPEED=1)

        roll_command = 0
        pitch_command = 0

        if target is True:
            roll_delta = self.input_value_velocity_x
            pitch_delta = self.input_value_velocity_y

            roll_command = self.pid_controller.calculate_roll_output(roll_delta)

            # "Kéo tâm" gain shaping: gently halve (or less) the default
            # P_PITCH instead of always slamming on the full default value.
            try:
                pitch_abs_err = abs(float(pitch_delta)) if pitch_delta is not None else 0.0
            except (TypeError, ValueError):
                pitch_abs_err = 0.0
            self.pid_controller.apply_centering_pitch_kp(pitch_abs_err)

            pitch_command = self.pid_controller.calculate_pitch_output(pitch_delta)

            self.movement_roll_angle = roll_command
            self.movement_pitch_angle = pitch_command
            self.send_nav_velocity(
                pitch_command, roll_command, 0,
                yaw=yaw,
                yaw_rate=yaw_rate
            )
            return True

        if self.input_value_velocity_x == 0:
            roll_command = 0
        if self.input_value_velocity_y == 0:
            pitch_command = 0

        if self.input_value_velocity_x != 0 and self.input_value_velocity_y != 0:
            roll_command = self.pid_controller.calculate_roll_output(self.input_value_velocity_x)
            pitch_command = self.pid_controller.calculate_pitch_output(self.input_value_velocity_y)
            self.movement_roll_angle = roll_command
            self.movement_pitch_angle = pitch_command

            if vel_x == 0 and vel_y == 0:
                self.send_nav_velocity(
                    pitch_command, roll_command, 0,
                    yaw=yaw,
                    yaw_rate=yaw_rate
                )
            elif vel_x != 0 and vel_y != 0:
                self.send_nav_velocity(
                    vel_y, vel_x, 0,
                    yaw=yaw,
                    yaw_rate=yaw_rate
                )
            else:
                if vel_y != 0:
                    self.send_nav_velocity(
                        vel_y, roll_command, 0,
                        yaw=yaw,
                        yaw_rate=yaw_rate
                    )
                elif vel_x != 0:
                    self.send_nav_velocity(
                        pitch_command, vel_x, 0,
                        yaw=yaw,
                        yaw_rate=yaw_rate
                    )
            return True

        if self.input_value_velocity_x == 0 and self.input_value_velocity_y != 0:
            pitch_command = self.pid_controller.calculate_pitch_output(self.input_value_velocity_y)
            self.movement_pitch_angle = pitch_command

            if vel_y == 0:
                self.send_nav_velocity(
                    pitch_command, 0, 0,
                    yaw=yaw,
                    yaw_rate=yaw_rate
                )
            else:
                self.send_nav_velocity(
                    vel_y, 0, 0,
                    yaw=yaw,
                    yaw_rate=yaw_rate
                )
            return True

        elif self.input_value_velocity_x != 0 and self.input_value_velocity_y == 0:
            roll_command = self.pid_controller.calculate_roll_output(self.input_value_velocity_x)
            self.movement_roll_angle = roll_command

            if vel_x == 0:
                self.send_nav_velocity(
                    0, roll_command, 0,
                    yaw=yaw,
                    yaw_rate=yaw_rate
                )
            else:
                self.send_nav_velocity(
                    0, vel_x, 0,
                    yaw=yaw,
                    yaw_rate=yaw_rate
                )
            return True

        return True

    def reboot_autopilot(self):
        """Send MAV_CMD_PREFLIGHT_REBOOT_SHUTDOWN to reset Pixhawk EKF state.

        Called from ``exit()`` after a flight has fully completed so the next
        flight starts with a clean EKF estimate and no carried-over
        LOCAL_POSITION_NED / velocity values. Safety: only fires when the
        vehicle is disarmed; refuses otherwise so an aborted-mid-air exit
        path cannot trigger a reboot in flight.
        """
        if self.vehicle is None:
            return False

        try:
            armed = bool(getattr(self.vehicle, "armed", False))
        except Exception:
            armed = False
        if armed:
            print("[REBOOT] Refusing to reboot autopilot while armed")
            self._log_event(
                "autopilot_reboot_denied",
                "Vehicle still armed; refusing reboot",
                severity="WARN",
                snapshot=True,
            )
            return False

        try:
            msg = self.vehicle.message_factory.command_long_encode(
                0, 0,
                mavutil.mavlink.MAV_CMD_PREFLIGHT_REBOOT_SHUTDOWN,
                0,
                1,  # param1=1: reboot autopilot
                0, 0, 0, 0, 0, 0,
            )
            self.vehicle.send_mavlink(msg)
            self.vehicle.flush()
            print("[REBOOT] MAV_CMD_PREFLIGHT_REBOOT_SHUTDOWN sent (param1=1)")
            self._log_event(
                "autopilot_reboot_requested",
                "Autopilot reboot command sent",
                data={"dwell_s": AUTOPILOT_REBOOT_DWELL_S},
                snapshot=True,
            )
            time.sleep(AUTOPILOT_REBOOT_DWELL_S)
            return True
        except Exception as e:
            print(f"[REBOOT] Failed to send reboot command: {e}")
            self._log_event(
                "autopilot_reboot_exception",
                "Reboot command send failed",
                severity="ERROR",
                data={"error": str(e)},
            )
            return False

    def exit(self):
        if self.STATE != self.vehicle_state.landed and self.STATE != self.vehicle_state.preFlight:
            print("Err: cannot exit when still in the air! State %s." % self.STATE)
            return False

        self.fsController.join()
        # Reboot the autopilot so the next flight starts with a clean EKF.
        # Guarded internally to only fire when disarmed.
        self.reboot_autopilot()
        self.vehicle.close()

        return True
