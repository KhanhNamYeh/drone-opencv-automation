"""Loader for ``src/config/map_mission.json``.

Source of truth for the map-mode (Mission B = matrix navigation) planner:
    - matrix size (NxN), cell size in meters,
    - entry cell (where Mission A finishes),
    - station dictionary {name: {cell: [row, col], color: <supported color>}},
    - visit_plan_by_mission_circle mapping
      (key = "," joined mission_circle, value = list of station names),
    - hop overshoot margin (fraction of nominal hop distance).

No silent fallbacks: any structural error raises so the mission refuses to
take off rather than fly with a corrupt plan.
"""

import json
import os

from src.config.centering import SUPPORTED_MISSION_COLORS, normalize_mission_circle

# Map-hop overshoot margin (fraction of nominal hop distance). Defined here
# -- the canonical home for map config -- to avoid a circular import with the
# per-layer constant modules; ``src.mission.config`` re-exports it.
MAP_HOP_OVERSHOOT_MARGIN_DEFAULT = 0.30


MAP_MISSION_CONFIG_PATH = os.path.join(
    os.path.dirname(os.path.abspath(__file__)), "map_mission.json"
)


def _validate_cell(cell, matrix_size, where):
    if not isinstance(cell, (list, tuple)) or len(cell) != 2:
        raise ValueError(f"{where} must be a 2-element [row, col] list, got {cell!r}")
    try:
        row, col = int(cell[0]), int(cell[1])
    except (TypeError, ValueError) as exc:
        raise ValueError(f"{where} row/col must be integers: {exc}") from exc
    if not (0 <= row < matrix_size and 0 <= col < matrix_size):
        raise ValueError(
            f"{where} = [{row}, {col}] out of bounds for matrix_size={matrix_size}"
        )
    return (row, col)


def load_map_mission_config(path=MAP_MISSION_CONFIG_PATH):
    """Return a validated dict with keys:
        matrix_size:   int
        cell_size_m:   float
        entry_cell:    (row, col)
        mission_circle: [color, ...]   (active color sequence for map mode)
        stations:      {name: {"row": int, "col": int, "color": str}}
        visit_plan_by_mission_circle: {key: [station_name, ...]}
        hop_overshoot_margin: float (0..1)
    """
    if not os.path.exists(path):
        raise FileNotFoundError(
            f"map mission config not found at {path}; cannot run --auto-mode map"
        )
    with open(path, "r", encoding="utf-8") as handle:
        raw = json.load(handle)
    if not isinstance(raw, dict):
        raise ValueError(f"{path}: top-level must be a JSON object")

    # matrix_size
    try:
        matrix_size = int(raw["matrix_size"])
    except (KeyError, TypeError, ValueError) as exc:
        raise ValueError(f"{path}: 'matrix_size' must be a positive integer") from exc
    if matrix_size <= 0:
        raise ValueError(f"{path}: matrix_size must be > 0, got {matrix_size}")

    # cell_size_m
    try:
        cell_size_m = float(raw["cell_size_m"])
    except (KeyError, TypeError, ValueError) as exc:
        raise ValueError(f"{path}: 'cell_size_m' must be a positive float") from exc
    if cell_size_m <= 0:
        raise ValueError(f"{path}: cell_size_m must be > 0, got {cell_size_m}")

    # entry_cell
    entry_cell = _validate_cell(raw.get("entry_cell"), matrix_size, f"{path}: 'entry_cell'")

    # stations
    stations_raw = raw.get("stations")
    if not isinstance(stations_raw, dict) or not stations_raw:
        raise ValueError(f"{path}: 'stations' must be a non-empty object")
    stations = {}
    for name, entry in stations_raw.items():
        if not isinstance(entry, dict):
            raise ValueError(f"{path}: stations['{name}'] must be an object")
        row, col = _validate_cell(entry.get("cell"), matrix_size, f"{path}: stations['{name}'].cell")
        color = entry.get("color")
        if not isinstance(color, str) or color.strip().lower() not in SUPPORTED_MISSION_COLORS:
            raise ValueError(
                f"{path}: stations['{name}'].color must be one of "
                f"{SUPPORTED_MISSION_COLORS}, got {color!r}"
            )
        stations[name] = {"row": row, "col": col, "color": color.strip().lower()}

    # visit_plan_by_mission_circle
    plan_raw = raw.get("visit_plan_by_mission_circle")
    if not isinstance(plan_raw, dict) or not plan_raw:
        raise ValueError(f"{path}: 'visit_plan_by_mission_circle' must be a non-empty object")
    visit_plans = {}
    for key, plan in plan_raw.items():
        if not isinstance(plan, list) or not plan:
            raise ValueError(
                f"{path}: visit_plan_by_mission_circle['{key}'] must be a non-empty list"
            )
        # Each step must reference a known station and its color must match
        # the key's color sequence so the operator catches misalignments at
        # config-load time instead of mid-flight.
        try:
            key_colors = [c.strip().lower() for c in key.split(",")]
        except AttributeError:
            raise ValueError(
                f"{path}: visit_plan_by_mission_circle key must be a string of "
                f"comma-separated colors, got {key!r}"
            )
        if len(key_colors) != len(plan):
            raise ValueError(
                f"{path}: visit_plan_by_mission_circle['{key}'] has {len(plan)} "
                f"stations but key implies {len(key_colors)} drops"
            )
        for idx, station_name in enumerate(plan):
            if station_name not in stations:
                raise ValueError(
                    f"{path}: visit_plan_by_mission_circle['{key}'][{idx}] = "
                    f"'{station_name}' is not in stations"
                )
            expected_color = key_colors[idx]
            actual_color = stations[station_name]["color"]
            if actual_color != expected_color:
                raise ValueError(
                    f"{path}: visit_plan_by_mission_circle['{key}'][{idx}] = "
                    f"'{station_name}' has color '{actual_color}' but key step "
                    f"{idx} expects '{expected_color}'"
                )
        # Store under the canonical (stripped + lowercased, no spaces) key so
        # lookups via ",".join(normalize_mission_circle(...)) match regardless
        # of whitespace the operator left in the JSON key (e.g. "red, red").
        visit_plans[",".join(key_colors)] = list(plan)

    # mission_circle (active color sequence for map mode). Source of truth
    # for the map flow lives HERE now (moved out of centering.json) so the
    # color sequence and its visit plan stay in one file. Must resolve to a
    # configured visit_plan key, else the mission would have colors with no
    # navigation plan.
    if "mission_circle" not in raw:
        raise ValueError(
            f"{path}: 'mission_circle' is required (the active color sequence "
            f"for map mode); add e.g. \"mission_circle\": [\"red\", \"yellow\", ...]"
        )
    mission_circle = normalize_mission_circle(raw.get("mission_circle"))
    mission_circle_key = ",".join(mission_circle)
    if mission_circle_key not in visit_plans:
        raise ValueError(
            f"{path}: 'mission_circle' = {mission_circle} has no matching "
            f"visit_plan_by_mission_circle key '{mission_circle_key}'; "
            f"available keys: {sorted(visit_plans.keys())}"
        )

    # hop_overshoot_margin (optional, fallback to default)
    margin_raw = raw.get("hop_overshoot_margin", MAP_HOP_OVERSHOOT_MARGIN_DEFAULT)
    try:
        margin = float(margin_raw)
    except (TypeError, ValueError) as exc:
        raise ValueError(
            f"{path}: hop_overshoot_margin must be a non-negative float"
        ) from exc
    if margin < 0:
        raise ValueError(f"{path}: hop_overshoot_margin must be >= 0, got {margin}")

    return {
        "matrix_size": matrix_size,
        "cell_size_m": cell_size_m,
        "entry_cell": entry_cell,
        "mission_circle": mission_circle,
        "stations": stations,
        "visit_plan_by_mission_circle": visit_plans,
        "hop_overshoot_margin": margin,
    }


def visit_plan_for_mission_circle(config, mission_circle):
    """Lookup the visit plan list for a given mission_circle sequence.

    Returns the list of station names. Raises KeyError with the available
    keys if the sequence is not configured.
    """
    key = ",".join(mission_circle)
    plans = config["visit_plan_by_mission_circle"]
    if key not in plans:
        raise KeyError(
            f"mission_circle '{key}' has no visit_plan in map_mission.json; "
            f"available keys: {sorted(plans.keys())}"
        )
    return list(plans[key])
