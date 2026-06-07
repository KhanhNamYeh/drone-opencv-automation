"""
mission/loader.py -- Nạp & biểu diễn mission từ mission/mission.json.

Mission hiện tại: "straight_8m" = bay thẳng dọc line 8m rồi dừng.
auto.py load Mission này và phải tự hiện thực thuật toán để hoàn thành.

`is_complete`/`remaining_m` nhận bất kỳ object có .y_m/.x_m (Telemetry hoặc Drone).
"""

from __future__ import annotations

import json
import os
from dataclasses import dataclass
from typing import Any, Dict

_HERE = os.path.dirname(os.path.abspath(__file__))
MISSION_PATH = os.path.join(_HERE, "mission.json")


@dataclass
class Mission:
    name: str
    description: str
    start: Dict[str, float]
    objective: Dict[str, Any]
    stop_when: Dict[str, float]
    constraints: Dict[str, float]
    raw: Dict[str, Any]

    @classmethod
    def load(cls, path: str = MISSION_PATH) -> "Mission":
        with open(path, encoding="utf-8") as f:
            d = json.load(f)
        return cls(
            name=d.get("name", "unnamed"),
            description=d.get("description", ""),
            start=d.get("start", {"y_m": 0.0, "x_m": 0.0}),
            objective=d.get("objective", {}),
            stop_when=d.get("stop_when", {}),
            constraints=d.get("constraints", {}),
            raw=d,
        )

    @property
    def target_distance_m(self) -> float:
        return float(self.objective.get("distance_m", 0.0))

    @property
    def tolerance_m(self) -> float:
        return float(self.stop_when.get("tolerance_m", 0.1))

    def _pos(self, state) -> float:
        axis = self.objective.get("axis", "y")
        return state.y_m if axis == "y" else state.x_m

    def is_complete(self, state) -> bool:
        return self._pos(state) >= self.target_distance_m - self.tolerance_m

    def remaining_m(self, state) -> float:
        return self.target_distance_m - self._pos(state)
