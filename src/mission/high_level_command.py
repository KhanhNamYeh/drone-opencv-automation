"""High-level command contract (Mission -> Drone gateway).

Mission "owns" this enum + dataclass because Mission is the sender; the
Drone layer imports ``HighLevelCommand`` only to dispatch it. Mission must
never construct MAVLink / PID / dronekit objects -- every actuation request
is expressed as one immutable ``HighLevelCommand`` handed to
``DroneAPI.command(...)``.

See markdown/ARCHITECTURE.md section E.3 for the full I/O contract.
"""

from dataclasses import dataclass
from enum import Enum
from typing import Optional


class CommandKind(str, Enum):
    TAKEOFF = "TAKEOFF"
    LAND = "LAND"
    HOVER = "HOVER"
    MOVE_BODY_VELOCITY = "MOVE_BODY_VELOCITY"
    SET_HEADING = "SET_HEADING"
    SERVO_DROP = "SERVO_DROP"
    EMERGENCY_STOP = "EMERGENCY_STOP"
    ABORT_MISSION = "ABORT_MISSION"


@dataclass(frozen=True)
class HighLevelCommand:
    """Immutable actuation request from Mission to Drone Control.

    Fields are optional and interpreted per ``kind``:
      - TAKEOFF            -> altitude_m
      - LAND               -> (none)
      - HOVER              -> duration_s
      - MOVE_BODY_VELOCITY -> vx_m_s (>0 forward), vy_m_s (>0 right),
                              vz_m_s (>0 down), optional yaw_rate_deg_s;
                              target_centering / clear_history tune how the
                              Drone layer applies it (see below)
      - SET_HEADING        -> yaw_rad
      - SERVO_DROP         -> servo_channel
      - ABORT_MISSION      -> reason
    """

    kind: CommandKind
    altitude_m: Optional[float] = None
    duration_s: Optional[float] = None
    vx_m_s: Optional[float] = None
    vy_m_s: Optional[float] = None
    vz_m_s: Optional[float] = None
    yaw_rate_deg_s: Optional[float] = None
    yaw_rad: Optional[float] = None
    servo_channel: Optional[int] = None
    reason: Optional[str] = None

    # --- fidelity flags for MOVE_BODY_VELOCITY / stop ----------------------
    # target_centering=True reproduces the legacy ``_control_drone_locked(
    # target=True)`` path (PID + moving-average filtered centering command)
    # instead of a raw velocity send; clear_history=True asks the Drone layer
    # to flush its centering delta + MA history (legacy ``_send_centering_stop
    # (clear_history=...)``). These let Mission express intent without knowing
    # PID/MAVLink details.
    target_centering: bool = False
    clear_history: bool = False


# --- convenience constructors ---------------------------------------------
# Keep call sites readable: HighLevelCommand.takeoff(2.0) etc.

def takeoff(altitude_m: float) -> HighLevelCommand:
    return HighLevelCommand(kind=CommandKind.TAKEOFF, altitude_m=altitude_m)


def land() -> HighLevelCommand:
    return HighLevelCommand(kind=CommandKind.LAND)


def hover(duration_s: float) -> HighLevelCommand:
    return HighLevelCommand(kind=CommandKind.HOVER, duration_s=duration_s)


def move_body_velocity(vx_m_s=0.0, vy_m_s=0.0, vz_m_s=0.0,
                       yaw_rate_deg_s=None, target_centering=False,
                       clear_history=False) -> HighLevelCommand:
    return HighLevelCommand(
        kind=CommandKind.MOVE_BODY_VELOCITY,
        vx_m_s=vx_m_s, vy_m_s=vy_m_s, vz_m_s=vz_m_s,
        yaw_rate_deg_s=yaw_rate_deg_s,
        target_centering=target_centering,
        clear_history=clear_history,
    )


def set_heading(yaw_rad: float) -> HighLevelCommand:
    return HighLevelCommand(kind=CommandKind.SET_HEADING, yaw_rad=yaw_rad)


def servo_drop(servo_channel: Optional[int] = None) -> HighLevelCommand:
    return HighLevelCommand(kind=CommandKind.SERVO_DROP, servo_channel=servo_channel)


def abort_mission(reason: str) -> HighLevelCommand:
    return HighLevelCommand(kind=CommandKind.ABORT_MISSION, reason=reason)


def emergency_stop() -> HighLevelCommand:
    return HighLevelCommand(kind=CommandKind.EMERGENCY_STOP)
