"""Search-pattern velocity helpers (Mission layer, pure).

The detect mission currently only uses straight forward/backward search
segments and dead-reckoned map hops, so this module provides the small pure
helpers that compute the next body-velocity vector for those patterns
(markdown/ARCHITECTURE.md B.2). Lawnmower / zigzag generators can be added here later
without touching the planner.
"""

import math

from src.mission.config import SEARCH_FORWARD_SPEED_M_S


def forward_velocity(speed_m_s=SEARCH_FORWARD_SPEED_M_S):
    """Straight-forward search: (vx, vy) with vx=0."""
    return (0.0, float(speed_m_s))


def backward_velocity(speed_m_s=SEARCH_FORWARD_SPEED_M_S):
    """Straight-backward search: (vx, vy) with vx=0, vy<0."""
    return (0.0, -float(speed_m_s))


def hop_velocity(from_xy, to_xy, speed_m_s=SEARCH_FORWARD_SPEED_M_S):
    """Dead-reckon hop: unit vector from->to scaled to ``speed_m_s``.

    Returns ((vx, vy), hop_distance_m). When the points coincide, returns
    ((0, 0), 0.0).
    """
    dx = float(to_xy[0]) - float(from_xy[0])
    dy = float(to_xy[1]) - float(from_xy[1])
    dist = math.hypot(dx, dy)
    if dist <= 1e-6:
        return ((0.0, 0.0), 0.0)
    vx = float(speed_m_s) * dx / dist
    vy = float(speed_m_s) * dy / dist
    return ((vx, vy), dist)
