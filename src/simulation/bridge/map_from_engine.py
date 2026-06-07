"""Build a map_config (production map_mission schema) from the LIVE sim map.

Maps 2-5 are random, so a static ``ring_matrix.json`` cannot describe them. This
generates the station grid + visit plan from the actual rings in ``engine`` each
run, using the grid parameters (matrix_size / cell_size_m / entry_cell /
hop_overshoot_margin / mission_circle) from ``config/ring_matrix.json``.

Grid: the drop zone is a circle r=2.5 m around ``world.AREA_CENTER`` (10.5, 0);
a 5x5 grid with cell_size 1.25 m maps the centre ring to cell [2,2] and the
border rings to edge cells. Each ring -> nearest free cell. The visit plan
greedily routes through rings matching the mission colour order. The planner
navigates by RELATIVE cell deltas + camera centring, so the absolute origin
offset is irrelevant.
"""

from __future__ import annotations

import json

import world
from config.loader import RING_MATRIX_PATH


def _grid_params() -> dict:
    with open(RING_MATRIX_PATH, "r", encoding="utf-8") as f:
        raw = json.load(f) or {}
    raw.pop("_comment", None)
    return {
        "matrix_size": int(raw.get("matrix_size", 5)),
        "cell_size_m": float(raw.get("cell_size_m", 1.25)),
        "entry_cell": list(raw.get("entry_cell", [0, 2])),
        "hop_overshoot_margin": float(raw.get("hop_overshoot_margin", 0.30)),
        "mission_circle": list(raw.get("mission_circle", ["red", "red", "blue"])),
    }


def _to_cell(y, x, cy, cx, cell, size):
    half = size // 2
    row = round((y - cy) / cell) + half
    col = round((x - cx) / cell) + half
    row = max(0, min(size - 1, row))
    col = max(0, min(size - 1, col))
    return [row, col]


def _nearest_free(cell, used, size):
    if tuple(cell) not in used:
        return cell
    for radius in range(1, size + 1):
        for dr in range(-radius, radius + 1):
            for dc in range(-radius, radius + 1):
                r, c = cell[0] + dr, cell[1] + dc
                if 0 <= r < size and 0 <= c < size and (r, c) not in used:
                    return [r, c]
    return cell  # grid full (shouldn't happen for <=5 rings in 5x5)


def build_map_config(engine, mission_circle=None) -> dict:
    p = _grid_params()
    size = p["matrix_size"]
    cell = p["cell_size_m"]
    cy, cx = world.AREA_CENTER
    colors = list(mission_circle) if mission_circle else list(p["mission_circle"])

    # 1) Each ring -> a free grid cell.
    used = set()
    stations = {}
    for c in engine.circles:
        rc = _nearest_free(_to_cell(c.y_m, c.x_m, cy, cx, cell, size), used, size)
        used.add((rc[0], rc[1]))
        stations[c.cid] = {"row": rc[0], "col": rc[1], "color": c.color}

    # 2) Greedy route matching the mission colour order (nearest unused ring of
    #    the required colour from the current cell).
    entry = p["entry_cell"]
    cur = (entry[0], entry[1])
    remaining = set(stations.keys())
    plan = []
    for color in colors:
        best, best_d = None, 1e9
        for name in remaining:
            st = stations[name]
            if st["color"] != color:
                continue
            d = (st["row"] - cur[0]) ** 2 + (st["col"] - cur[1]) ** 2
            if d < best_d:
                best_d, best = d, name
        if best is None:
            continue  # no ring of this colour left; skip the step
        plan.append(best)
        remaining.discard(best)
        cur = (stations[best]["row"], stations[best]["col"])

    return {
        "matrix_size": size,
        "cell_size_m": cell,
        "entry_cell": (entry[0], entry[1]),
        "mission_circle": colors,
        "stations": stations,
        "visit_plan_by_mission_circle": {",".join(colors): plan},
        "hop_overshoot_margin": p["hop_overshoot_margin"],
    }
