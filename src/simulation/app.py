"""
app.py -- Điểm vào duy nhất. CHỈ parse args + wire 3 layer rồi chạy.

    python app.py --mode user --map 1     # nhập tay (mặc định)
    python app.py --mode auto --map 1     # tự động (logic ở mission/auto.py)

--mode user : mission/user.py (UserController)
--mode auto : mission/auto.py (AutoController -- file bạn tự code)
--map  1..5 : 1 = hardcode (đúng ảnh), 2..5 = random

Kiến trúc 3 layer (Vision -> Mission -> Drone), giao tiếp qua gateway:
    vision/   VisionAPI.read()                 -> frame ảnh cho detect
    mission/  HighLevelCommand                 -> lệnh quyết định (user/auto)
    drone/    DroneAPI.command()/get_telemetry -> thực thi + telemetry
    world.py  môi trường/cấu hình dùng chung;  ui/runner.py cửa sổ Pygame
"""

from __future__ import annotations

import argparse

from drone.api import DroneAPI
from drone.engine import Engine
from mission.controller import Controller
from ui.runner import Runner
from vision.api import VisionAPI


def build_controller(mode: str, vision: VisionAPI, drone: DroneAPI) -> Controller:
    if mode == "auto":
        from mission.auto import AutoController
        return AutoController(vision, drone)
    from mission.user import UserController
    return UserController(drone)


def main() -> None:
    parser = argparse.ArgumentParser(description="Drone drop sim (1 camera top-down)")
    parser.add_argument("--mode", choices=["user", "auto"], default="user")
    parser.add_argument("--map", type=int, default=1, help="1=hardcode, 2..5=random")
    args = parser.parse_args()

    engine = Engine(map_idx=args.map)
    vision = VisionAPI(engine)
    drone = DroneAPI(engine)
    controller = build_controller(args.mode, vision, drone)
    Runner(engine, vision, drone, controller).run()


if __name__ == "__main__":
    main()
