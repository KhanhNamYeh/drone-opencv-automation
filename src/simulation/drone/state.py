"""
drone/state.py -- Trạng thái drone + cụm 5 dropper ngũ giác.

Drone KHÔNG xoay yaw (display). Mang 5 bóng ở 5 dropper xếp ngũ giác đều quanh
tâm, lệch 0.1m, 1 đỉnh trùng hướng forward (+Y).

heading_bias_deg = sai số hướng ẩn (CHỈ engine dùng cho chuyển động; vị trí
dropper trả theo TỌA ĐỘ CHUẨN, không xoay).
"""

from __future__ import annotations

import math
from dataclasses import dataclass, field
from typing import List, Tuple

import world


def pentagon_offsets() -> List[Tuple[float, float]]:
    """5 offset (oy, ox) của dropper: đỉnh k ở góc k*72° quanh +Y, r=0.1m."""
    offs = []
    for k in range(world.N_DROPPERS):
        a = math.radians(k * 72.0)
        oy = world.DROPPER_OFFSET_M * math.cos(a)   # k=0 -> forward (+Y)
        ox = world.DROPPER_OFFSET_M * math.sin(a)
        offs.append((oy, ox))
    return offs


@dataclass
class Drone:
    y_m: float = 0.0
    x_m: float = 0.0
    balls: List[bool] = field(default_factory=lambda: [True] * world.N_DROPPERS)
    heading_bias_deg: float = 0.0       # SAI SỐ HƯỚNG ẨN - không hiển thị

    def balls_left(self) -> int:
        return sum(1 for b in self.balls if b)

    def dropper_pos(self, i: int) -> Tuple[float, float]:
        """Vị trí dropper i trong TỌA ĐỘ CHUẨN (ngũ giác cố định theo +Y)."""
        oy, ox = pentagon_offsets()[i]
        return self.y_m + oy, self.x_m + ox
