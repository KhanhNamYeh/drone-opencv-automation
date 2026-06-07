"""
drone/api.py -- DroneAPI: cổng DUY NHẤT để Mission điều khiển drone.

Mission KHÔNG chạm Engine/Drone trực tiếp; chỉ:
  - command(HighLevelCommand) -> bool   (chấp nhận/được phép hay không; KHÔNG raise)
  - get_telemetry() -> Telemetry
  - plan_steps(dy, dx) -> [HighLevelCommand.MOVE...]   (chia offset >0.5m)
  - suggest_dropper() -> int|None       (tiện ích: dropper đang trên 1 vòng)
"""

from __future__ import annotations

from typing import List, Optional

from drone.engine import Engine
from drone.telemetry import Telemetry
from mission.command import CommandKind, HighLevelCommand


class DroneAPI:
    def __init__(self, engine: Engine):
        self._e = engine

    def command(self, cmd: HighLevelCommand) -> bool:
        if cmd.kind == CommandKind.MOVE:
            self._e.step_move(cmd.dy_m, cmd.dx_m)
            return True
        if cmd.kind == CommandKind.DROP:
            if not (0 <= cmd.dropper < len(self._e.drone.balls)):
                return False
            if not self._e.drone.balls[cmd.dropper]:
                return False     # hết bóng ở dropper này
            self._e.drop(cmd.dropper)
            return True
        # NONE
        return True

    def get_telemetry(self) -> Telemetry:
        d = self._e.drone
        return Telemetry(
            y_m=d.y_m, x_m=d.x_m,
            balls_left=d.balls_left(),
            dropped_count=self._e.dropped_count(),
        )

    def plan_steps(self, dy: float, dx: float) -> List[HighLevelCommand]:
        return [HighLevelCommand.move(sy, sx) for sy, sx in self._e.plan_steps(dy, dx)]

    def suggest_dropper(self) -> Optional[int]:
        return self._e.dropper_over_target()
