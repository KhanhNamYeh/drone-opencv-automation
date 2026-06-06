"""
PID Controller module.
Implements PID control functions for drone movement.
"""
"""
PID controller module.
Implements PID control functions for drone movement.
"""

from simple_pid import PID
import sys
import os


sys.path.append(os.path.abspath(os.path.join(os.path.dirname(__file__), '../..')))

from src.config.constants import (
    P_PITCH, I_PITCH, D_PITCH,
    P_ROLL, I_ROLL, D_ROLL,
    P_YAW, I_YAW, D_YAW,
    MAX_SPEED, MAX_YAW,
    CENTERING_P_PITCH_MAX_SCALE,
    CENTERING_P_PITCH_MIN_SCALE,
    CENTERING_NEAR_THRESHOLD_PERCENT,
    CENTERING_FAR_THRESHOLD_PERCENT,
)

def evaluate_centering_pitch_kp(
    default_kp,
    abs_error_percent,
    min_scale=CENTERING_P_PITCH_MIN_SCALE,
    max_scale=CENTERING_P_PITCH_MAX_SCALE,
    near_threshold=CENTERING_NEAR_THRESHOLD_PERCENT,
    far_threshold=CENTERING_FAR_THRESHOLD_PERCENT,
):
    """Compute the pitch Kp to use during centering.

    Cheap O(1) shaper safe to call every control frame on the Pi 5.
    Three zones so Kp flexes UP and DOWN with the magnitude of error:

      |err| <= near_threshold             -> min_scale * default_kp
      near < |err| < far                  -> linear interp min->max
      |err| >= far_threshold              -> max_scale * default_kp

    Returns:
        (effective_kp, scale_used)
    """
    try:
        err = abs(float(abs_error_percent))
    except (TypeError, ValueError):
        err = 0.0

    # Degenerate config: collapse to a single scale instead of dividing by zero.
    if far_threshold <= near_threshold:
        scale = max_scale if err >= near_threshold else min_scale
    elif err <= near_threshold:
        scale = min_scale
    elif err >= far_threshold:
        scale = max_scale
    else:
        ratio = (err - near_threshold) / (far_threshold - near_threshold)
        scale = min_scale + (max_scale - min_scale) * ratio

    return default_kp * scale, scale


class PIDController:
    """
    PID controller for managing drone movement in different axes.
    """
    """
    PID controller for managing drone movement across axes.
    """
    def __init__(self):
        """Initialize the PID controller with default settings."""
        self.pid_pitch = None
        self.pid_roll = None
        self.pid_yaw = None
        self.control_type = "unconfigured"
        
    def configure(self, control_type='PID',MAX_SPEED=MAX_SPEED):
        """
        Configure the PID controller based on the specified control type.
        
        Args:
            control_type: 'PID' for full PID control, anything else for P-only control
        """
        """
            Configure the PID controller for the selected control type.

            Args:
                control_type: 'PID' for full PID control; anything else for P-only control
        """
        print(f"Configuring {control_type} control")
        self.control_type = "PID" if control_type == "PID" else "P-only"
        
        if control_type == 'PID':
            self.pid_pitch = PID(P_PITCH, I_PITCH, D_PITCH, setpoint=0)
            self.pid_pitch.output_limits = (-MAX_SPEED, MAX_SPEED)
            
            self.pid_roll = PID(P_ROLL, I_ROLL, D_ROLL, setpoint=0)
            self.pid_roll.output_limits = (-MAX_SPEED, MAX_SPEED)
            
            self.pid_yaw = PID(P_YAW, I_YAW, D_YAW, setpoint=0)
            self.pid_yaw.output_limits = (-MAX_YAW, MAX_YAW)
            
            print("Configured with PID control")
        else:
            self.pid_pitch = PID(P_PITCH, 0, 0, setpoint=0)
            self.pid_pitch.output_limits = (-MAX_SPEED, MAX_SPEED)
            
            self.pid_roll = PID(P_ROLL, 0, 0, setpoint=0)
            self.pid_roll.output_limits = (-MAX_SPEED, MAX_SPEED)
            
            self.pid_yaw = PID(P_YAW, 0, 0, setpoint=0)
            self.pid_yaw.output_limits = (-MAX_YAW, MAX_YAW)
            
            print("Configured with P-only control")
    
    def apply_centering_pitch_kp(self, abs_error_percent, default_kp=P_PITCH):
        """Scale pitch Kp for the centering phase.

        Call right before calculate_pitch_output during "kéo tâm". Updates
        the live PID so the logged kp reflects the value actually used.
        Returns (effective_kp, scale_used) or (None, None) if pitch PID
        is not configured.
        """
        if self.pid_pitch is None:
            return None, None
        effective_kp, scale = evaluate_centering_pitch_kp(default_kp, abs_error_percent)
        self.pid_pitch.Kp = effective_kp
        return effective_kp, scale

    def calculate_pitch_output(self, delta):
        return self._calculate_output(self.pid_pitch, delta)

    def calculate_roll_output(self, delta):
        return self._calculate_output(self.pid_roll, delta)

    def calculate_yaw_output(self, delta):
        return self._calculate_output(self.pid_yaw, delta)

    def _calculate_output(self, pid, delta):
        if pid is None:
            return 0
        return -1 * pid(delta)
