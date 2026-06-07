"""
world.py -- Định nghĩa SÂN: hằng số, hệ tọa độ, màu, và 5 map.

Hệ tọa độ (tuple (y, x), mét):
  +Y = đi thẳng dọc line (forward)
  +X = đi sang PHẢI (right)

Sân (khớp bản đồ thực tế):
  - Line trắng: (0,0) -> (7.5,0)  (y: 0->7.5, x=0)
  - Đầu line (7.5) = mép GẦN của vòng đỏ F1 (r=0.5); tâm F1 ở y=8.0 nằm trên
    đường biên vùng thả => tâm vùng thả = (10.5, 0), bán kính 2.5 (KHÔNG vẽ).

5 map: MAP 1 = HARDCODE (đúng ảnh); MAP 2-5 = RANDOM (1 đỏ tâm + 4 vòng biên,
mỗi quadrant 1 vòng).
"""

from __future__ import annotations

import json
import math
import os
import random
from dataclasses import dataclass
from typing import List, Optional

# ── Hằng số sân (tuple (y, x), mét) ──────────────────────────────────────────
LINE_START = (0.0, 0.0)
LINE_END = (7.5, 0.0)
LINE_LENGTH = 7.5
AREA_CENTER = (10.5, 0.0)
AREA_RADIUS = 2.5

# ── Camera ───────────────────────────────────────────────────────────────────
CAM_PX = 640
CAM_M = 2.0
SCALE = CAM_PX / CAM_M          # 320 px/m
HALF_M = CAM_M / 2.0

# ── Di chuyển / payload / sai số hướng ───────────────────────────────────────
MAX_STEP_M = 0.5
N_DROPPERS = 5
DROPPER_OFFSET_M = 0.1
BIAS_MIN_DEG = 5.0
BIAS_MAX_DEG = 9.99
P_BIAS = 1.0

# ── Màu (RGB) ────────────────────────────────────────────────────────────────
C_GRASS = (45, 110, 45)
C_WHITE = (240, 240, 240)
C_GRAY = (110, 110, 110)
C_CYAN = (0, 200, 200)
C_RED = (210, 40, 40)
C_YELLOW = (235, 200, 30)
C_BLUE = (50, 100, 220)
COLOR_MAP = {"red": C_RED, "yellow": C_YELLOW, "blue": C_BLUE}

_HERE = os.path.dirname(os.path.abspath(__file__))
MAPS_DIR = os.path.join(_HERE, "maps")
NUM_MAPS = 5


@dataclass
class Circle:
    cid: str
    color: str
    radius_m: float
    y_m: float
    x_m: float
    dropped: bool = False


# ═════════════════════════════════════════════════════════════════════════════
# Định nghĩa 5 map
# ═════════════════════════════════════════════════════════════════════════════
# Góc biên (deg):  0=xa(+Y), 90=phải(+X), 180=gần(-Y), 270=trái(-X).
#   point = ( 10.5 + 2.5*cos(a) , 0 + 2.5*sin(a) )

# MAP 1 hardcode (đúng ảnh người dùng):
#   F2 đỏ tâm; F1 đỏ cạnh gần(180); F6 xanh cạnh xa(0); F4/F3 vàng hai bên(90/270)
MAP1_DEF = [
    ("F2", "red", 0.5, "center"),
    ("F1", "red", 0.5, 180),
    ("F6", "blue", 0.2, 0),
    ("F4", "yellow", 0.3, 90),
    ("F3", "yellow", 0.3, 270),
]

# Spec 4 vòng biên cho map RANDOM (màu/bán kính cố định, góc random theo quadrant)
_RANDOM_BORDER_SPECS = [
    ("F_red", "red", 0.5),
    ("F_y1", "yellow", 0.3),
    ("F_y2", "yellow", 0.3),
    ("F_blue", "blue", 0.2),
]


def _border_circle(cid: str, color: str, r: float, angle_deg: float) -> Circle:
    a = math.radians(angle_deg)
    cy = AREA_CENTER[0] + AREA_RADIUS * math.cos(a)
    cx = AREA_CENTER[1] + AREA_RADIUS * math.sin(a)
    return Circle(cid, color, r, cy, cx)


def _circle_from_def(cid: str, color: str, r: float, pos) -> Circle:
    if pos == "center":
        return Circle(cid, color, r, AREA_CENTER[0], AREA_CENTER[1])
    return _border_circle(cid, color, r, float(pos))


def map1_hardcoded() -> List[Circle]:
    return [_circle_from_def(*e) for e in MAP1_DEF]


def random_map(rng: Optional[random.Random] = None) -> List[Circle]:
    """1 vòng đỏ cố định ở tâm + 4 vòng biên random, mỗi quadrant đúng 1 vòng."""
    r = rng or random
    circles = [Circle("F_center", "red", 0.5, AREA_CENTER[0], AREA_CENTER[1])]
    quadrants = [0, 1, 2, 3]
    r.shuffle(quadrants)
    margin = 8.0
    for (cid, color, rad), q in zip(_RANDOM_BORDER_SPECS, quadrants):
        angle = r.uniform(q * 90.0 + margin, (q + 1) * 90.0 - margin)
        circles.append(_border_circle(cid, color, rad, angle))
    return circles


def get_map(idx: int = 1, rng: Optional[random.Random] = None) -> List[Circle]:
    """Map 1 -> hardcode; map 2..5 -> random."""
    if not (1 <= idx <= NUM_MAPS):
        raise ValueError(f"map idx phải trong [1, {NUM_MAPS}], nhận {idx}")
    return map1_hardcoded() if idx == 1 else random_map(rng)


# ═════════════════════════════════════════════════════════════════════════════
# Lưu / đọc map
# ═════════════════════════════════════════════════════════════════════════════

def _map_path(idx: int) -> str:
    return os.path.join(MAPS_DIR, f"map_{idx:02d}.json")


def save_map_state(circles: List[Circle], path: str) -> None:
    state = {
        "field": {
            "line_start": list(LINE_START),
            "line_end": list(LINE_END),
            "line_length_m": LINE_LENGTH,
            "area_center": list(AREA_CENTER),
            "area_radius_m": AREA_RADIUS,
            "coord_note": "(y, x): +Y=di thang doc line, +X=sang phai",
        },
        "camera": {"px": CAM_PX, "meters": CAM_M, "scale_px_per_m": SCALE},
        "circles": [
            {"id": c.cid, "color": c.color, "radius_m": c.radius_m,
             "y_m": round(c.y_m, 4), "x_m": round(c.x_m, 4)}
            for c in circles
        ],
    }
    with open(path, "w", encoding="utf-8") as f:
        json.dump(state, f, indent=2, ensure_ascii=False)


def save_all_maps(seed: Optional[int] = None) -> None:
    """Ghi 5 map ra maps/. Map 1 cố định; map 2-5 random (seed để tái lập)."""
    os.makedirs(MAPS_DIR, exist_ok=True)
    rng = random.Random(seed) if seed is not None else random.Random()
    for i in range(1, NUM_MAPS + 1):
        circles = map1_hardcoded() if i == 1 else random_map(rng)
        save_map_state(circles, _map_path(i))


def load_map_state(path: str) -> List[Circle]:
    with open(path, encoding="utf-8") as f:
        state = json.load(f)
    return [Circle(c["id"], c["color"], c["radius_m"], c["y_m"], c["x_m"])
            for c in state["circles"]]


def load_map(idx: int) -> List[Circle]:
    """Đọc map đã lưu nếu có; chưa có thì sinh (get_map)."""
    p = _map_path(idx)
    return load_map_state(p) if os.path.exists(p) else get_map(idx)


if __name__ == "__main__":
    import argparse
    ap = argparse.ArgumentParser()
    ap.add_argument("--seed", type=int, default=None)
    args = ap.parse_args()
    save_all_maps(seed=args.seed)
    print(f"Da ghi {NUM_MAPS} map -> {MAPS_DIR}")
    for i in range(1, NUM_MAPS + 1):
        kind = "HARDCODE (anh)" if i == 1 else "random"
        print(f"MAP {i} [{kind}]:")
        for c in load_map(i):
            d = math.hypot(c.y_m - AREA_CENTER[0], c.x_m - AREA_CENTER[1])
            tag = "TAM" if d < 1e-6 else f"bien d={d:.2f}"
            print(f"  {c.cid:9s} {c.color:6s} r={c.radius_m} "
                  f"(y={c.y_m:.3f}, x={c.x_m:.3f})  {tag}")
        print()
