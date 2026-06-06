"""
Drone controller (Layer 3 dispatcher).

Holds the ``Vehicle`` + ``ServoController`` and exposes the flight primitives
(initialize / arm+takeoff / velocity / hover / centering / land). It no longer
owns the camera, detectors, or the mission planner -- those live in the Vision
and Mission layers and reach the drone only through ``DroneAPI``. Flight
behavior is unchanged; only ownership moved.
"""

import time
import math
import sys
import os

sys.path.append(os.path.abspath(os.path.join(os.path.dirname(__file__), '../..')))

from src.drone.vehicle import Vehicle
from src.drone.config import DEFAULT_ALTITUDE
from src.drone.velocity_filter import MovingAverageFilter
from src.hardware.servo import ServoController


class DroneController:
    """Dispatcher for autonomous drone operations (flight primitives only)."""

    def __init__(self, camera_manager=None, socketio=None, centroid_dis=1, mission_logger=None):
        # camera_manager kept optional only for mission-logger snapshots; the
        # controller never reads detector state from it (Mission does that via
        # VisionAPI).
        self.camera_manager = camera_manager
        self.socketio = socketio
        self.mission_logger = mission_logger
        self.running = True
        self.myCopter = None

        self.current_target_id = None
        self.distance_to_target = None
        self.delta_x_cam = None
        self.delta_y_cam = None
        self.current_mission_idx = 0
        self.segment_start_y = 0.0

        self.position_now = (0, 0)

        self.centroid_dis = centroid_dis

        self.servo = ServoController()

        self.start_yaw_rad = None
        self.takeoff_target_height = DEFAULT_ALTITUDE

        # Moving-average filters for centering command smoothing (legacy
        # MA_ROLL/MA_PITCH/MA_YAW deques, now testable units).
        self.MA_ROLL = MovingAverageFilter(10)
        self.MA_PITCH = MovingAverageFilter(10)
        self.MA_YAW = MovingAverageFilter(10)

    def set_mission_logger(self, mission_logger):
        self.mission_logger = mission_logger
        if self.myCopter is not None and hasattr(self.myCopter, "mission_logger"):
            self.myCopter.mission_logger = mission_logger

    def log_event(self, event_type, message="", severity="INFO", data=None, snapshot=False):
        logger = getattr(self, "mission_logger", None)
        if logger is None:
            return

        try:
            if snapshot:
                logger.snapshot(
                    event_type,
                    vehicle=self.myCopter,
                    controller=self,
                    camera_manager=getattr(self, "camera_manager", None),
                    data=data,
                    message=message,
                    severity=severity,
                )
            else:
                logger.event(event_type, message=message, severity=severity, data=data or {})
        except Exception as e:
            print(f"DroneController -> Mission logger error: {e}")

    def initialize_vehicle(self, fc_address='/dev/ttyAMA0', baud_rate=115200, simulation=False):
        try:
            print("DroneController -> Initializing flight controller...")
            self.log_event(
                "vehicle_initialize_start",
                "Initializing flight controller",
                data={"fc_address": fc_address, "baud_rate": baud_rate, "simulation": simulation},
            )
            self.myCopter = Vehicle(
                fc_address=fc_address,
                baud_rate=baud_rate,
                mission_logger=self.mission_logger,
            )

            if not self.myCopter.initialize(simulation=simulation):
                print("DroneController -> Unable to initialize drone. Exiting drone control...")
                self.log_event(
                    "vehicle_initialize_failed",
                    "Vehicle initialization failed",
                    severity="ERROR",
                    snapshot=True,
                )
                return False

            self.log_event(
                "vehicle_initialize_complete",
                "Vehicle initialized successfully",
                snapshot=True,
            )
            return True
        except Exception as e:
            print(f"DroneController -> Error initializing vehicle: {e}")
            self.log_event(
                "vehicle_initialize_exception",
                "Vehicle initialization raised an exception",
                severity="ERROR",
                data={"error": str(e)},
            )
            return False

    def arm_and_takeoff(self, altitude=DEFAULT_ALTITUDE):
        if altitude is None:
            altitude = DEFAULT_ALTITUDE
        if self.myCopter is None:
            print("DroneController -> Vehicle has not been initialized")
            self.log_event(
                "takeoff_denied",
                "Vehicle has not been initialized",
                severity="ERROR",
            )
            return False

        print("DroneController -> Arming drone...")
        self.log_event("arm_start", "Arming drone", data={"altitude": altitude}, snapshot=True)
        timeoutCounter = 0
        while not self.myCopter.arm_then_switch_guided():
            timeoutCounter += 1
            self.log_event(
                "arm_attempt_failed",
                "Arm attempt failed",
                severity="WARN",
                data={"attempt": timeoutCounter},
                snapshot=True,
            )
            if timeoutCounter > 3:
                print("DroneController -> Unable to arm vehicle after 3 attempts.")
                self.log_event(
                    "arm_failed",
                    "Unable to arm vehicle after 3 attempts",
                    severity="ERROR",
                    snapshot=True,
                )
                return False

        time.sleep(1)
        self.log_event("arm_complete", "Drone armed", snapshot=True)

        self._capture_start_yaw()

        print("DroneController -> Taking off...")
        self.log_event("takeoff_start", "Taking off", data={"altitude": altitude}, snapshot=True)
        if not self.myCopter.takeoff(altitude):
            print("DroneController -> Unable to take off. Exiting drone control...")
            self.log_event(
                "takeoff_failed",
                "Vehicle takeoff failed",
                severity="ERROR",
                data={"altitude": altitude},
                snapshot=True,
            )
            return False

        self.takeoff_target_height = altitude
        print("DroneController -> Takeoff successful!")
        self.log_event(
            "takeoff_complete",
            "Takeoff successful",
            data={"altitude": altitude},
            snapshot=True,
        )
        return True

    def calculate_ma(self, ma_filter):
        """Backward-compat: mean of a MovingAverageFilter or iterable."""
        value = getattr(ma_filter, "value", None)
        if callable(value):
            return value()
        try:
            return sum(ma_filter) / len(ma_filter) if ma_filter else 0
        except TypeError:
            return 0

    def _capture_start_yaw(self):
        if self.myCopter is None:
            return
        try:
            if hasattr(self.myCopter, 'get_yaw_angle'):
                self.start_yaw_rad = float(self.myCopter.get_yaw_angle())
            else:
                self.start_yaw_rad = float(self.myCopter.attitude.yaw)
        except Exception as e:
            print(f'DroneController -> Unable to read initial yaw: {e}')
            self.start_yaw_rad = None

        if self.start_yaw_rad is not None:
            print(f'DroneController -> Initial yaw lock: {self.start_yaw_rad:.6f} rad')
            self.log_event(
                "yaw_lock_captured",
                "Initial yaw captured",
                data={"yaw_rad": self.start_yaw_rad},
            )
        else:
            self.log_event(
                "yaw_lock_unavailable",
                "Initial yaw could not be captured",
                severity="WARN",
            )

    def _control_drone_locked(self, use_yaw_lock=True, **kwargs):
        if self.myCopter is None:
            return False

        if use_yaw_lock and self.start_yaw_rad is not None and 'yaw' not in kwargs:
            kwargs.setdefault('yaw_rate', 0.0)

        try:
            return self.myCopter.control_drone(**kwargs)
        except TypeError:
            kwargs.pop('yaw', None)
            kwargs.pop('yaw_rate', None)
            return self.myCopter.control_drone(**kwargs)

    # --- Centering command application (called via DroneAPI MOVE_BODY_VELOCITY
    #     target_centering=True). Reproduces the legacy
    #     _command_centering_correction / _send_centering_stop pipeline. -------
    def apply_centering_velocity(self, command_x, command_y, clear_history=False):
        if self.myCopter is None:
            return False
        self.delta_x_cam = command_x
        self.delta_y_cam = command_y
        ma_x = self.MA_ROLL.append(command_x)
        ma_y = self.MA_PITCH.append(command_y)
        try:
            self.myCopter.set_x_delta(ma_x)
            self.myCopter.set_y_delta(ma_y)
        except Exception:
            pass
        return self._control_drone_locked(target=True)

    def apply_centering_stop(self, clear_history=True):
        if self.myCopter is None:
            return False
        try:
            self.myCopter.set_x_delta(0)
            self.myCopter.set_y_delta(0)
        except Exception:
            pass
        self.delta_x_cam = 0.0
        self.delta_y_cam = 0.0
        if clear_history:
            self.MA_ROLL.clear()
            self.MA_PITCH.clear()
        return self._control_drone_locked(target=True)

    def check_horizontal_movement_ready(self):
        if self.myCopter is None:
            return (False, "vehicle unavailable")

        readiness = getattr(self.myCopter, "horizontal_movement_readiness", None)
        if callable(readiness):
            return readiness(self.takeoff_target_height)

        return (False, "vehicle readiness helper unavailable")

    def get_planner_body_velocity(self):
        if self.myCopter is None:
            return None

        velocity_reader = getattr(self.myCopter, "get_planner_body_velocity", None)
        if not callable(velocity_reader):
            return None

        return velocity_reader()

    def integrate_measured_motion(
        self,
        commanded_vel_x,
        commanded_vel_y,
        elapsed_s,
        min_directional_speed_m_s=0.03,
    ):
        measured_velocity = self.get_planner_body_velocity()
        if measured_velocity is None or len(measured_velocity) < 2:
            return False

        try:
            measured_x = float(measured_velocity[0])
            measured_y = float(measured_velocity[1])
            commanded_x = float(commanded_vel_x)
            commanded_y = float(commanded_vel_y)
            elapsed = max(0.0, float(elapsed_s))
        except (TypeError, ValueError):
            return False

        if not (
            math.isfinite(measured_x)
            and math.isfinite(measured_y)
            and math.isfinite(commanded_x)
            and math.isfinite(commanded_y)
            and math.isfinite(elapsed)
        ):
            return False

        command_norm = math.hypot(commanded_x, commanded_y)
        if command_norm <= 1e-6:
            return False

        directional_speed = (
            measured_x * commanded_x + measured_y * commanded_y
        ) / command_norm
        if directional_speed <= float(min_directional_speed_m_s):
            return False

        if not isinstance(self.position_now, list):
            self.position_now = [float(self.position_now[0]), float(self.position_now[1])]

        self.position_now[0] += measured_x * elapsed
        self.position_now[1] += measured_y * elapsed
        return True

    def _hover_locked(self, duration_s: float):
        if self.myCopter is None:
            return False

        try:
            if self.start_yaw_rad is not None:
                return self.myCopter.hover(duration_s, yaw_rate=0.0)
            return self.myCopter.hover(duration_s)
        except TypeError:
            return self.myCopter.hover(duration_s)

    def land(self):
        if self.myCopter is None:
            self.log_event("landing_skipped", "Vehicle unavailable during land request", severity="WARN")
            self.running = False
            return

        try:
            print("DroneController -> Landing drone...")
            self.log_event("landing_start", "Landing drone", snapshot=True)
            try:
                self.myCopter.set_current_action("landing")
            except Exception:
                pass
            timeoutCounter = 0
            while not self.myCopter.land(force=True):
                timeoutCounter += 1
                self.log_event(
                    "landing_attempt_failed",
                    "Landing attempt failed",
                    severity="WARN",
                    data={"attempt": timeoutCounter},
                    snapshot=True,
                )
                if timeoutCounter > 3:
                    print("DroneController -> Critical error: unable to land vehicle after 3 attempts.")
                    self.log_event(
                        "landing_failed",
                        "Unable to land vehicle after 3 attempts",
                        severity="CRITICAL",
                        snapshot=True,
                    )
                    break
            self.myCopter.exit()
            self.log_event("landing_complete", "Landing flow completed", snapshot=True)
        except Exception as e:
            print(f"DroneController -> Error during landing: {e}")
            self.log_event(
                "landing_exception",
                "Landing raised an exception",
                severity="ERROR",
                data={"error": str(e)},
                snapshot=True,
            )
        finally:
            self.running = False
            print("DroneController -> Landing complete.")

    def stop(self):
        self.running = False
        self.log_event("controller_stop", "Stopping drone controller")
        self.land()
        print("DroneController -> Drone controller stopped")
