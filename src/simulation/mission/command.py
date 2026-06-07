"""
mission/command.py -- Hợp đồng Mission -> Drone.

HighLevelCommand do Mission "sở hữu" (bên gửi). Drone import dataclass này để
dispatch. Sim hiện chỉ có MOVE + DROP (+ NONE = đứng yên/kết thúc) — KHÔNG thêm
TAKEOFF/LAND/HOVER/SERVO/... vì sim chưa có.
"""

from __future__ import annotations

from dataclasses import dataclass
from enum import Enum


class CommandKind(str, Enum):
    MOVE = "MOVE"     # đi 1 bước (engine clamp <=0.5m và áp sai số hướng ẩn)
    DROP = "DROP"     # thả bóng từ dropper
    NONE = "NONE"     # đứng yên / kết thúc


@dataclass(frozen=True)
class HighLevelCommand:
    kind: CommandKind
    dy_m: float = 0.0      # MOVE: forward (+Y)
    dx_m: float = 0.0      # MOVE: phải  (+X)
    dropper: int = -1      # DROP: index 0..4

    @classmethod
    def move(cls, dy: float, dx: float) -> "HighLevelCommand":
        return cls(CommandKind.MOVE, dy_m=dy, dx_m=dx)

    @classmethod
    def drop(cls, i: int) -> "HighLevelCommand":
        return cls(CommandKind.DROP, dropper=i)

    @classmethod
    def none(cls) -> "HighLevelCommand":
        return cls(CommandKind.NONE)
