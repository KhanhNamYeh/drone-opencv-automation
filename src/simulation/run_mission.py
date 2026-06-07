"""Run the REAL production mission planner inside the Pygame simulator.

    python src/simulation/run_mission.py --map 1
    python src/simulation/run_mission.py --map 1 --colors red,red,blue
    python src/simulation/run_mission.py --map 1 --no-line          # Mission A = threshold wait
    python src/simulation/run_mission.py --map 1 --real-detectors    # run real OpenCV detectors

This wires the simulator's ``Engine`` to the production gateways via the bridge,
so ``src.mission.detect_mission.DetectMissionPlanner`` (the actual flight code)
flies the sim with no changes:

    Engine ─┬─ SimCamera  ─▶ src.vision.api.VisionAPI ─┐
            └─ SimController▶ src.drone.api.DroneAPI  ──┴─▶ DetectMissionPlanner.run()

The planner runs on a background thread; the main thread renders the Pygame
window (camera + HUD + minimap) reading the same Engine.

Default scenario (map 1): the on-line rings are F1 red (y=8), F2 red (y=10.5),
F6 blue (y=13) at x=0, so the line+simple flow handles ``red,red,blue``. The two
yellow rings sit off-axis (x=±2.5) and need lateral search (map/scan), which the
simple forward search does not do -- adjust ``--colors`` / mode to taste.
"""

from __future__ import annotations

import argparse
import os
import sys

# script dir (src/simulation) is sys.path[0]; add repo root for `import src...`
_REPO_ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", ".."))
if _REPO_ROOT not in sys.path:
    sys.path.insert(0, _REPO_ROOT)

# Simulator modules (resolved via sys.path[0] = src/simulation)
from drone.engine import Engine
from drone.api import DroneAPI as SimDroneAPI
from vision.api import VisionAPI as SimVisionAPI
from mission.controller import Controller
from ui.runner import Runner

# Shared bridge glue (same code path the sim's --mode auto uses).
from bridge.real_planner import RealPlannerSession


class _DisplayController(Controller):
    """No-op controller for the Runner; the real planner drives the engine."""

    name = "auto (real planner)"

    def __init__(self, engine, session):
        super().__init__()
        self._e = engine
        self._session = session
        self.message = "src DetectMissionPlanner running (line map via bridge)"

    def on_environment_reset(self):
        self._session.restart()

    def status_lines(self):
        d = self._e.drone
        return [
            "REAL src/ planner via bridge",
            f"pos  y={d.y_m:5.2f}  x={d.x_m:5.2f}",
            ("running..." if self._session.is_alive() else ">> finished <<"),
        ]


def main():
    ap = argparse.ArgumentParser(description="Run the production planner in the sim")
    ap.add_argument("--map", type=int, default=1, help="1=hardcode, 2..5=random")
    ap.add_argument("--colors", default=None,
                    help="mission_circle (comma-separated); default = config/drone_params.json")
    ap.add_argument("--no-line", action="store_true",
                    help="Mission A = threshold wait (default: line follow)")
    ap.add_argument("--map-mode", action="store_true",
                    help="use Mission B matrix navigation (map_mission.json)")
    ap.add_argument("--real-detectors", action="store_true",
                    help="run the real OpenCV detectors on rendered frames")
    args = ap.parse_args()

    engine = Engine(map_idx=args.map)
    colors = ([c.strip() for c in args.colors.split(",") if c.strip()]
              if args.colors else None)   # None -> use config mission_color
    session = RealPlannerSession(
        engine, colors=colors, use_line=not args.no_line,
        map_mode=args.map_mode, real_detectors=args.real_detectors,
    ).start()

    # Display loop (reads the SAME engine through the sim's own gateways).
    Runner(engine, SimVisionAPI(engine), SimDroneAPI(engine),
           _DisplayController(engine, session)).run()


if __name__ == "__main__":
    main()
