"""
mission/auto.py -- Chế độ TỰ ĐỘNG = chạy CHÍNH planner thật của ``src/``.

Thay vì tự code lại thuật toán, AutoController nối simulator Engine vào các
gateway production qua ``bridge/`` rồi chạy ``src.mission.detect_mission.
DetectMissionPlanner`` (đúng code bay "line map"):

    Engine ─┬─ SimCamera   ─▶ src.vision.api.VisionAPI ─┐
            └─ SimController ▶ src.drone.api.DroneAPI  ──┴─▶ DetectMissionPlanner.run()

Planner chạy trên thread nền (tự lái Engine qua DroneAPI); UI vẫn vẽ bằng các
gateway của sim. Tùy chỉnh qua biến môi trường:
    SIM_COLORS=red,red,blue  SIM_USE_LINE=1  SIM_MAP_MODE=0  SIM_REAL_DETECTORS=0

Sai số hướng ẩn vẫn được engine áp -> planner phải bù bằng camera như bay thật.
(Bản mẫu "đi thẳng" cũ đã bỏ; muốn tự thử nghiệm policy riêng vẫn có thể chạy
``run_mission.py`` hoặc viết controller khác.)
"""

from __future__ import annotations

from typing import List

from drone.api import DroneAPI
from mission.controller import Controller
from vision.api import VisionAPI


class AutoController(Controller):
    name = "auto (src line-map)"
    prompt = "[AUTO] "

    def __init__(self, vision: VisionAPI, drone: DroneAPI):
        super().__init__()
        # The sim gateways carry the shared Engine; reach it to wire the bridge.
        engine = getattr(drone, "_e", None) or getattr(vision, "_e", None)
        if engine is None:
            raise RuntimeError("AutoController could not reach the sim Engine")

        from bridge.real_planner import RealPlannerSession, env_overrides

        self._engine = engine
        # Config (config/drone_params.json) provides defaults; SIM_* env vars override.
        self._session = RealPlannerSession(engine, **env_overrides()).start()
        s = self._session
        self.message = (
            f"src DetectMissionPlanner | line={s.use_line} "
            f"map={s.map_mode} colors={','.join(s.colors)}"
        )

    def update(self) -> None:
        # The real planner drives the Engine on its own thread; nothing to do.
        pass

    def on_environment_reset(self) -> None:
        # New map / new hidden bias -> restart the planner from scratch.
        self._session.restart()

    def status_lines(self) -> List[str]:
        d = self._engine.drone
        s = self._session
        return [
            "REAL src/ planner via bridge",
            f"  pos  y={d.y_m:5.2f} x={d.x_m:5.2f}",
            f"  line={s.use_line} map={s.map_mode}",
            ("  running..." if s.is_alive() else "  >> finished <<"),
        ]
