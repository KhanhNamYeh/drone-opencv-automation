"""
drone/telemetry.py -- Hợp đồng Drone -> Mission.

Telemetry là snapshot immutable. Mission gọi DroneAPI.get_telemetry() để refresh,
không giữ reference dài hạn. KHÔNG expose heading_bias (sai số ẩn của môi trường).
"""

from __future__ import annotations

from dataclasses import dataclass


@dataclass(frozen=True)
class Telemetry:
    y_m: float            # odometry vị trí (sim ground-truth)
    x_m: float
    balls_left: int       # số bóng còn
    dropped_count: int    # số vòng đã trúng bóng
