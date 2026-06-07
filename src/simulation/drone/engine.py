"""
drone/engine.py -- Lõi vật lý: giữ map (circles) + drone, thực thi chuyển động & thả bóng.

  - Nạp/đổi/reset map.
  - Sample sai số hướng ẩn lúc khởi tạo.
  - step_move: clamp <=0.5m rồi XOAY theo bias (sai số CHỈ tác động chuyển động).
  - drop: thả bóng từ 1 dropper, cập nhật trạng thái vòng.

KHÔNG biết pygame / UI / HighLevelCommand. (DroneAPI bọc engine cho Mission.)
"""

from __future__ import annotations

import math
import random
from typing import List, Optional, Tuple

import world
from drone.state import Drone


def _rotate_cmd(dy: float, dx: float, bias_deg: float) -> Tuple[float, float]:
    """Xoay lệnh body (dy=forward, dx=phải) đi bias_deg -> delta thật world."""
    b = math.radians(bias_deg)
    cos_b, sin_b = math.cos(b), math.sin(b)
    return dy * cos_b - dx * sin_b, dy * sin_b + dx * cos_b


def sample_heading_bias(rng: Optional[random.Random] = None) -> float:
    """Sai số hướng ẩn 1 lần lúc cất cánh: sign * uniform(5.00, 9.99) độ."""
    r = rng or random
    if r.random() > world.P_BIAS:
        return 0.0
    return r.choice((-1.0, 1.0)) * r.uniform(world.BIAS_MIN_DEG, world.BIAS_MAX_DEG)


class Engine:
    def __init__(self, map_idx: int = 1):
        self.map_idx = map_idx
        self.circles: List[world.Circle] = []
        self.drone = Drone()
        self.reset(load_saved=True)

    # ── Map / reset ───────────────────────────────────────────────────────────
    def reset(self, load_saved: bool = False) -> None:
        if load_saved:
            self.circles = world.load_map(self.map_idx)
        elif self.map_idx == 1:
            self.circles = world.map1_hardcoded()
        else:
            self.circles = world.random_map(random.Random())
        self.drone = Drone(y_m=0.0, x_m=0.0,
                           heading_bias_deg=sample_heading_bias(random.Random()))

    def next_map(self) -> None:
        self.map_idx = self.map_idx % world.NUM_MAPS + 1
        self.reset(load_saved=(self.map_idx == 1))

    @property
    def is_hardcoded_map(self) -> bool:
        return self.map_idx == 1

    # ── Chuyển động (áp sai số hướng ẩn) ───────────────────────────────────────
    def step_move(self, dy: float, dx: float) -> None:
        """1 bước nguyên tử. Clamp |(dy,dx)|<=0.5m rồi xoay theo bias."""
        dist = math.hypot(dy, dx)
        if dist > world.MAX_STEP_M and dist > 0:
            s = world.MAX_STEP_M / dist
            dy, dx = dy * s, dx * s
        tdy, tdx = _rotate_cmd(dy, dx, self.drone.heading_bias_deg)
        self.drone.y_m += tdy
        self.drone.x_m += tdx

    @staticmethod
    def plan_steps(dy: float, dx: float,
                   max_step: float = world.MAX_STEP_M) -> List[Tuple[float, float]]:
        """Chia offset lệnh thành chuỗi bước <=max_step."""
        dist = math.hypot(dy, dx)
        if dist <= 1e-9:
            return []
        n = max(1, math.ceil(dist / max_step))
        return [(dy / n, dx / n)] * n

    # ── Thả bóng ────────────────────────────────────────────────────────────
    def drop(self, i: int) -> Optional[str]:
        """Thả bóng từ dropper i. Trả cid vòng trúng (set dropped) hoặc None."""
        if not (0 <= i < world.N_DROPPERS) or not self.drone.balls[i]:
            return None
        self.drone.balls[i] = False
        ly, lx = self.drone.dropper_pos(i)
        for c in self.circles:
            if not c.dropped and math.hypot(ly - c.y_m, lx - c.x_m) <= c.radius_m:
                c.dropped = True
                return c.cid
        return None

    def dropper_over_target(self) -> Optional[int]:
        """Index dropper còn bóng đang nằm trên 1 vòng chưa thả, nếu có."""
        for i, has in enumerate(self.drone.balls):
            if not has:
                continue
            ly, lx = self.drone.dropper_pos(i)
            for c in self.circles:
                if not c.dropped and math.hypot(ly - c.y_m, lx - c.x_m) <= c.radius_m:
                    return i
        return None

    def dropped_count(self) -> int:
        return sum(1 for c in self.circles if c.dropped)
