"""Loaders for the simulator config folder.

  - ``drone_params.json``  : controller tuning + auto flags + centering + mission_color
  - ``ring_matrix.json``   : matrix map of the rings (production map_mission schema)

Kept tolerant (merge over defaults) so a partial/edited JSON never crashes the
sim; the ring matrix is validated by the production loader when map mode runs.
"""

from __future__ import annotations

import json
import os

_HERE = os.path.dirname(os.path.abspath(__file__))
DRONE_PARAMS_PATH = os.path.join(_HERE, "drone_params.json")
RING_MATRIX_PATH = os.path.join(_HERE, "ring_matrix.json")

_DEFAULTS = {
    "controller": {"speed": 3.0, "center_gain": 0.6, "hover_cap": 1.0,
                   "vel_decay": 0.12, "max_dt": 0.2},
    "auto": {"use_line": True, "map_mode": False, "real_detectors": False},
    "centering": {"land_trigger_percent": 20.0, "threshold_percent": 5.0,
                  "servo_drop_hover_s": 0.4},
    "mission_color": ["red", "red", "blue"],
}


def _merge(base: dict, override: dict) -> dict:
    out = dict(base)
    for k, v in (override or {}).items():
        if isinstance(v, dict) and isinstance(out.get(k), dict):
            out[k] = _merge(out[k], v)
        else:
            out[k] = v
    return out


def load_drone_params() -> dict:
    """Return drone params merged over defaults (missing keys filled in)."""
    raw = {}
    if os.path.exists(DRONE_PARAMS_PATH):
        try:
            with open(DRONE_PARAMS_PATH, "r", encoding="utf-8") as f:
                raw = json.load(f) or {}
        except (OSError, ValueError) as exc:
            print(f"[sim config] failed to read drone_params.json ({exc}); using defaults")
    raw.pop("_comment", None)
    return _merge(_DEFAULTS, raw)


def ring_matrix_path() -> str:
    """Path to the ring matrix JSON (loaded via the production map loader)."""
    return RING_MATRIX_PATH
