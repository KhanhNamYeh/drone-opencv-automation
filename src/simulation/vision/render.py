"""
vision/render.py -- Vẽ frame camera 640x640 (pygame.Surface) = "camera quang học" mô phỏng.

Tọa độ CHUẨN (camera giữ hướng cố định, KHÔNG xoay theo sai số hướng):
  image-up = +Y (forward),  image-right = +X (phải).
=> line luôn thẳng đứng; sai số hướng chỉ làm drone trôi (thấy qua vị trí).
"""

from __future__ import annotations

from typing import List, Tuple

import world
from drone.state import Drone


def world_to_px(drone: Drone, wy: float, wx: float) -> Tuple[int, int]:
    ry = wy - drone.y_m
    rx = wx - drone.x_m
    px = int(round(world.CAM_PX / 2 + rx * world.SCALE))   # +X -> phải ảnh
    py = int(round(world.CAM_PX / 2 - ry * world.SCALE))   # +Y -> lên trên ảnh
    return px, py


def render_frame(circles: List[world.Circle], drone: Drone, surface=None):
    """Vẽ frame camera 640x640. Gọi lại mỗi khi drone đổi vị trí => frame 'sống'."""
    import pygame

    P = world.CAM_PX
    if surface is None:
        surface = pygame.Surface((P, P))
    surface.fill(world.C_GRASS)

    step_px = int(0.5 * world.SCALE)
    for g in range(0, P + 1, step_px):
        pygame.draw.line(surface, (38, 95, 38), (g, 0), (g, P), 1)
        pygame.draw.line(surface, (38, 95, 38), (0, g), (P, g), 1)

    n = 120
    pts = []
    for t in range(n + 1):
        wy = world.LINE_START[0] + (world.LINE_END[0] - world.LINE_START[0]) * t / n
        wx = world.LINE_START[1] + (world.LINE_END[1] - world.LINE_START[1]) * t / n
        pts.append(world_to_px(drone, wy, wx))
    vis = [p for p in pts if -20 <= p[0] <= P + 20 and -20 <= p[1] <= P + 20]
    if len(vis) >= 2:
        pygame.draw.lines(surface, world.C_WHITE, False, vis, 5)

    for c in sorted(circles, key=lambda c: c.radius_m, reverse=True):
        cx, cy = world_to_px(drone, c.y_m, c.x_m)
        r = max(2, int(round(c.radius_m * world.SCALE)))
        if cx < -r or cx > P + r or cy < -r or cy > P + r:
            continue
        if c.dropped:
            pygame.draw.circle(surface, world.C_GRAY, (cx, cy), r)
            pygame.draw.line(surface, (60, 60, 60), (cx - r, cy - r), (cx + r, cy + r), 2)
            pygame.draw.line(surface, (60, 60, 60), (cx + r, cy - r), (cx - r, cy + r), 2)
        else:
            pygame.draw.circle(surface, world.COLOR_MAP.get(c.color, world.C_GRAY), (cx, cy), r)
            pygame.draw.circle(surface, world.C_WHITE, (cx, cy), r, 2)

    dpx = [world_to_px(drone, *drone.dropper_pos(i)) for i in range(world.N_DROPPERS)]
    pygame.draw.polygon(surface, (200, 200, 200), dpx, 1)
    for i, (px, py) in enumerate(dpx):
        if drone.balls[i]:
            pygame.draw.circle(surface, (250, 250, 250), (px, py), 7)
            pygame.draw.circle(surface, (30, 30, 30), (px, py), 7, 1)
        else:
            pygame.draw.circle(surface, (90, 90, 90), (px, py), 7, 2)

    c0 = P // 2
    pygame.draw.line(surface, world.C_CYAN, (c0 - 14, c0), (c0 + 14, c0), 1)
    pygame.draw.line(surface, world.C_CYAN, (c0, c0 - 14), (c0, c0 + 14), 1)
    return surface
