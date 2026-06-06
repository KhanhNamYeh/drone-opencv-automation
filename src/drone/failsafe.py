"""
Failsafe controller module.
Provides a thread for monitoring vehicle state and handling failsafe situations.
"""

"""
Failsafe controller module.
Provides a thread for monitoring vehicle state and handling failsafe situations.
"""

import math
import threading
import time
import sys
import os


sys.path.append(os.path.abspath(os.path.join(os.path.dirname(__file__), '../..')))

from src.config.constants import (
    ALTITUDE_FAILSAFE_CHECK_TIME,
    FLIGHT_STATUS_PRINT_TIME,
)

class FailsafeController(threading.Thread):
    """
    A failsafe thread handling failsafe exceptions.
    """
    """
    A failsafe thread that handles failsafe exceptions.
    """
    def __init__(self, ctrl_instance):
        """
        Initialize the failsafe controller.
        
        Args:
            ctrl_instance: The vehicle instance to monitor
        """

        """
        Initialize the failsafe controller.

        Args:
        ctrl_instance: Vehicle instance to monitor
        """
        self.instance = ctrl_instance
        self.stoprequest = threading.Event()
        self.triggered = False
        self._last_status_print_time = 0.0
        super(FailsafeController, self).__init__()

    def _active_flight_state(self):
        return (
            self.instance.STATE == self.instance.vehicle_state.auto or
            self.instance.STATE == self.instance.vehicle_state.takeoff
        )

    def _get_mode_name(self):
        try:
            mode = self.instance.vehicle.mode
            return getattr(mode, "name", str(mode))
        except Exception:
            return None

    def _to_float(self, value):
        try:
            if value is None:
                return None
            return float(value)
        except (TypeError, ValueError):
            return None

    def _altitude_disagreement_reason(self):
        try:
            measurements = self.instance.get_altitude_failsafe_measurements()
        except Exception:
            return None

        rangefinder = self._to_float(measurements.get("rangefinder"))
        if rangefinder is None or not math.isfinite(rangefinder):
            return "rangefinder unavailable"

        return None

    def _request_land_mode(self):
        try:
            if hasattr(self.instance, "switch_mode"):
                return self.instance.switch_mode("LAND")
            self.instance.vehicle.mode = "LAND"
            return True
        except Exception as e:
            print(f"Failsafe triggered but LAND mode request failed: {e}")
            return False

    def _trigger_landing(self, reason):
        if self.triggered:
            return

        self.triggered = True
        print(f"Failsafe triggered: {reason}. Landing automatically.")
        self._log_event(
            "failsafe_triggered",
            reason,
            severity="CRITICAL",
            data={"reason": reason},
        )

        try:
            self.instance.set_current_action(f"failsafe: {reason}")
        except Exception:
            pass

        if self.instance.vehicle.armed:
            self.instance.STATE = self.instance.vehicle_state.landing
            self._request_land_mode()
        else:
            self.instance.STATE = self.instance.vehicle_state.landed

    def _print_status_if_due(self):
        now = time.time()
        if now - self._last_status_print_time < FLIGHT_STATUS_PRINT_TIME:
            return

        self._last_status_print_time = now
        try:
            self.instance.print_flight_status()
        except Exception as e:
            print(f"Unable to print flight status: {e}")

    def _log_event(self, event_type, message="", severity="INFO", data=None):
        logger = getattr(self.instance, "mission_logger", None)
        if logger is None:
            return
        try:
            logger.snapshot(
                event_type,
                vehicle=self.instance,
                data=data,
                message=message,
                severity=severity,
            )
        except Exception as e:
            print(f"Failsafe logger error: {e}")
    
    def run(self):
        """
        Main thread execution loop. Monitors vehicle state and responds to failsafe conditions.
        """
        """
        Main thread loop. Monitors vehicle state and responds to failsafe conditions.
        """
        disarm_counter = 0
        while not self.stoprequest.is_set():
            if self._active_flight_state():
                self._print_status_if_due()

                reason = self._altitude_disagreement_reason()
                if reason is not None:
                    self._trigger_landing(reason)
                    time.sleep(ALTITUDE_FAILSAFE_CHECK_TIME)
                    continue

                # The vehicle is disarmed unexpectedly
                
                if not self.instance.vehicle.armed:
                    # Counter was added against latency in 'vehicle.armed'
                    
                    disarm_counter += 1
                    if disarm_counter >= 3:
                        print('Vehicle disarmed unexpectedly.')
                        self._log_event(
                            "unexpected_disarm",
                            "Vehicle disarmed unexpectedly",
                            severity="ERROR",
                            data={"disarm_counter": disarm_counter},
                        )
                        self.instance.STATE = self.instance.vehicle_state.landed
                else:
                    disarm_counter = 0
                # A failsafe error will trigger the aircraft to switch into LAND or RTL mode
                
                if self._get_mode_name() == 'LAND' or self._get_mode_name() == 'RTL':
                    self.triggered = True
                    # self.instance.vehicle.channels.overrides = None
                    # self.instance.vehicle.channels.overrides['3'] = None
                    if self.instance.vehicle.armed:
                        print('Failsafe triggered, now landing.')
                        self._log_event(
                            "pixhawk_failsafe_mode",
                            "Pixhawk entered LAND/RTL while armed",
                            severity="CRITICAL",
                            data={"mode": self._get_mode_name()},
                        )
                        try:
                            self.instance.set_current_action("failsafe: Pixhawk LAND/RTL")
                        except Exception:
                            pass
                        self.instance.STATE = self.instance.vehicle_state.landing
                    else:
                        print('Failsafe triggered, landed unexpectedly. Now exiting...')
                        self._log_event(
                            "pixhawk_failsafe_landed",
                            "Pixhawk LAND/RTL detected while disarmed",
                            severity="CRITICAL",
                            data={"mode": self._get_mode_name()},
                        )
                        self.instance.STATE = self.instance.vehicle_state.landed
                        os._exit(1)
                        
                # If not in GUIDED or AUTO mode, the vehicle is controlled manually
                
                elif (self.instance.STATE != self.instance.vehicle_state.manual and
                      self._get_mode_name() != 'GUIDED' and
                      self._get_mode_name() != 'AUTO' and 
                      self._get_mode_name() != 'LOITER'):
                    self._log_event(
                        "manual_control_detected",
                        "Vehicle mode changed away from autonomous modes",
                        severity="WARN",
                        data={"mode": self._get_mode_name()},
                    )
                    self.instance.STATE = self.instance.vehicle_state.manual
            
            if (self.triggered and 
                not self.instance.vehicle.armed and 
                self.instance.STATE == self.instance.vehicle_state.landing):
                print('Landed. Now exiting...')
                os._exit(1)

            time.sleep(ALTITUDE_FAILSAFE_CHECK_TIME)
        
    def join(self, timeout=None):
        """
        Stop the failsafe controller thread.
        
        Args:
            timeout: Optional timeout for joining the thread
        """
        """
        Stop the failsafe controller thread.

        Args:
        timeout: Optional timeout for joining the thread
        """
        self.stoprequest.set()
        super(FailsafeController, self).join(timeout)
