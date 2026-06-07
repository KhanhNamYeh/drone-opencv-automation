"""Glue: run the REAL ``src/`` mission planner on the simulator Engine.

Single source of truth shared by ``mission/auto.py`` (the sim's --mode auto)
and ``run_mission.py``. It imports the production planner + gateways from
``src/`` and drives the sim ``Engine`` through the bridge adapters, so the
auto solution is the actual flight code -- not a re-implementation.

All tunables come from ``src/simulation/config/``:
  - ``drone_params.json`` : controller tuning + auto flags + centering + mission_color
  - ``ring_matrix.json``  : matrix map of the rings (production map_mission schema)

The "line map" competition flow is ``use_line=True`` + ``map_mode=True``: map
mode now navigates the sim rings via ``config/ring_matrix.json`` (loaded with the
production map loader). ``map_mode=False`` uses simple per-color forward search,
which lands drops on the on-axis rings (``red,red,blue``).
"""

from __future__ import annotations

import os
import sys
import threading
import time

# Make ``import src.*`` work even when launched via ``python src/simulation/app.py``
# (whose sys.path[0] is src/simulation, not the repo root).
_REPO_ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", "..", ".."))
if _REPO_ROOT not in sys.path:
    sys.path.insert(0, _REPO_ROOT)

from bridge.sim_camera import SimCamera
from bridge.sim_controller import SimController
from bridge.map_from_engine import build_map_config
from config.loader import load_drone_params, ring_matrix_path
from src.vision.api import VisionAPI
from src.drone.api import DroneAPI
from src.mission.detect_mission import DetectMissionPlanner
from src.config.map_mission import load_map_mission_config


def _truthy(value: str) -> bool:
    return str(value).strip().lower() in ("1", "true", "yes", "on")


def env_overrides() -> dict:
    """Return only the auto options explicitly set via env (else absent).

    SIM_COLORS=red,red,blue  SIM_USE_LINE=1  SIM_MAP_MODE=0  SIM_REAL_DETECTORS=0
    These override config/drone_params.json's ``auto`` block + ``mission_color``.
    """
    out = {}
    if "SIM_COLORS" in os.environ:
        out["colors"] = [c.strip() for c in os.environ["SIM_COLORS"].split(",") if c.strip()]
    if "SIM_USE_LINE" in os.environ:
        out["use_line"] = _truthy(os.environ["SIM_USE_LINE"])
    if "SIM_MAP_MODE" in os.environ:
        out["map_mode"] = _truthy(os.environ["SIM_MAP_MODE"])
    if "SIM_REAL_DETECTORS" in os.environ:
        out["real_detectors"] = _truthy(os.environ["SIM_REAL_DETECTORS"])
    return out


def _disable_detector_alpha() -> None:
    # Sim frames have no camera-mount rotation -> report body-frame offsets.
    import src.vision.detectors.circle as _c
    import src.vision.detectors.line as _l
    _c.ALPHA_ROTATE_DEG = 0.0
    _l.ALPHA_ROTATE_DEG = 0.0


class RealPlannerSession:
    """Owns the bridge + production planner thread for one Engine.

    Any constructor arg left None is filled from ``config/drone_params.json``.
    """

    def __init__(self, engine, colors=None, use_line=None, map_mode=None,
                 real_detectors=None):
        cfg = load_drone_params()
        self.engine = engine
        self._ctrl_params = cfg["controller"]
        self._centering = cfg["centering"]
        self._mission_color = list(colors) if colors else list(cfg["mission_color"])
        self._colors_overridden = colors is not None

        auto = cfg["auto"]
        self.use_line = auto["use_line"] if use_line is None else bool(use_line)
        self.map_mode = auto["map_mode"] if map_mode is None else bool(map_mode)
        self.real_detectors = auto["real_detectors"] if real_detectors is None else bool(real_detectors)

        self.cam = None
        self.ctrl = None
        self.vision_api = None
        self.drone_api = None
        self.planner = None
        self.thread = None
        self.colors = list(self._mission_color)

    def start(self) -> "RealPlannerSession":
        if self.real_detectors:
            _disable_detector_alpha()

        # Map mode: navigate the rings as a matrix. Map 1 is the fixed
        # competition layout -> use config/ring_matrix.json directly. Maps 2-5
        # are random -> generate the station grid from the live map so the
        # mission runs correctly on EVERY map.
        map_config = None
        if self.map_mode:
            map_idx = getattr(self.engine, "map_idx", 1)
            override = self._mission_color if self._colors_overridden else None
            if map_idx == 1 and not self._colors_overridden:
                map_config = load_map_mission_config(ring_matrix_path())
            else:
                map_config = build_map_config(self.engine, mission_circle=override)
            self.colors = list(map_config["mission_circle"])
        else:
            self.colors = list(self._mission_color)

        self.cam = SimCamera(self.engine, use_real_detectors=self.real_detectors)
        self.ctrl = SimController(self.engine, **self._ctrl_params)
        self.vision_api = VisionAPI(self.cam)
        self.drone_api = DroneAPI(self.ctrl)

        lt = self._centering["land_trigger_percent"]
        land_trigger = {c: lt for c in set(self.colors + ["red", "yellow", "blue"])}
        self.planner = DetectMissionPlanner(
            self.vision_api, self.drone_api, logger=None,
            mission_circle=self.colors,
            land_trigger_percent=land_trigger,
            servo_drop_hover_s=self._centering["servo_drop_hover_s"],
            use_line_guide=self.use_line,
            map_mode=self.map_mode,
            map_config=map_config,
            centroid_dis=self._centering["threshold_percent"],
        )
        self.thread = threading.Thread(
            target=self.planner.run, kwargs={"scale": 1.0}, daemon=True)
        self.thread.start()
        return self

    def stop(self) -> None:
        if self.ctrl is not None:
            self.ctrl.running = False        # planner loop guard -> exits
        if self.cam is not None:
            self.cam.stop()

    def restart(self) -> None:
        self.stop()
        time.sleep(0.08)
        self.start()

    def is_alive(self) -> bool:
        return bool(self.thread and self.thread.is_alive())
