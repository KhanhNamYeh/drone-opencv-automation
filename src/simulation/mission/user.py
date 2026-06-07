"""
mission/user.py -- Chế độ NGƯỜI DÙNG (nhập tay). Chỉ chạm DroneAPI.

Ô nhập (gõ rồi Enter):
  - "dy dx"  (vd: 2 0.5)  -> di chuyển: forward dy(+Y), phải dx(+X). Tự chia
                            thành các bước <=0.5m (DroneAPI.plan_steps) và animate.
  - "d"                   -> thả bóng từ dropper đang nằm trên 1 vòng (auto chọn)
  - "d1".."d5"            -> thả bóng từ dropper cụ thể
"""

from __future__ import annotations

from typing import List

import pygame

import world
from drone.api import DroneAPI
from mission.command import HighLevelCommand
from mission.controller import Controller


class UserController(Controller):
    name = "user"
    prompt = "dy dx > "

    def __init__(self, drone: DroneAPI):
        super().__init__()
        self.drone = drone
        self.queue: List[HighLevelCommand] = []
        self.message = "Go 'dy dx' de di, 'd'/'d1-d5' de tha bong."

    # ── Bàn phím ──────────────────────────────────────────────────────────────
    def handle_event(self, event) -> None:
        if event.type != pygame.KEYDOWN:
            return
        if event.key in (pygame.K_RETURN, pygame.K_KP_ENTER):
            self._submit()
            return
        if event.key == pygame.K_BACKSPACE:
            self.input_text = self.input_text[:-1]
            return
        ch = event.unicode
        if ch and (ch.isdigit() or ch in ".- dD"):
            self.input_text += ch

    def _submit(self) -> None:
        raw = self.input_text.strip().lower()
        self.input_text = ""
        if not raw:
            return
        if raw[0] == "d":
            rest = raw[1:].strip()
            if rest == "":
                self._auto_drop()
            elif rest.isdigit() and 1 <= int(rest) <= world.N_DROPPERS:
                self._drop(int(rest) - 1)
            else:
                self.message = "Tha bong: 'd' (auto) hoac 'd1'..'d5'"
            return
        parts = raw.replace(",", " ").split()
        if len(parts) != 2:
            self.message = "Nhap 'dy dx' (vd 2 0.5) hoac 'd3' de tha."
            return
        try:
            dy, dx = float(parts[0]), float(parts[1])
        except ValueError:
            self.message = "Khong doc duoc so."
            return
        self.queue = self.drone.plan_steps(dy, dx)
        self.message = f"Di chuyen (dy={dy:g}, dx={dx:g}) qua {len(self.queue)} buoc"

    def _drop(self, i: int) -> None:
        before = self.drone.get_telemetry().dropped_count
        accepted = self.drone.command(HighLevelCommand.drop(i))
        if not accepted:
            self.message = f"Dropper {i+1} het bong."
            return
        hit = self.drone.get_telemetry().dropped_count > before
        self.message = f"Dropper {i+1} -> {'TRUNG!' if hit else 'truot.'}"

    def _auto_drop(self) -> None:
        i = self.drone.suggest_dropper()
        if i is not None:
            self._drop(i)
        elif self.drone.get_telemetry().balls_left == 0:
            self.message = "Het bong."
        else:
            self.message = "Chua co dropper nao nam tren vong -> chua tha."

    # ── Tick: animate hàng đợi ────────────────────────────────────────────────
    def update(self) -> None:
        if self.queue:
            self.drone.command(self.queue.pop(0))

    def on_environment_reset(self) -> None:
        self.queue.clear()
        self.input_text = ""

    def status_lines(self) -> List[str]:
        return ["Lenh:", "  'dy dx'+Enter: di", "  'd' / d1..d5 : tha"]
