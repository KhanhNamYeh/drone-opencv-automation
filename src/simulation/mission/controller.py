"""
mission/controller.py -- Lớp Controller cơ sở cho 2 chế độ điều khiển.

Controller chỉ chạm DroneAPI / VisionAPI (không chạm Engine).
Runner gọi:
  - handle_event(event)        : mỗi sự kiện pygame (chủ yếu USER)
  - update()                   : mỗi tick (AUTO / animate USER)
  - status_lines()             : list dòng text panel
  - on_environment_reset()     : khi đổi/reset map (M/R)
  - input_text / prompt        : để Runner vẽ ô nhập
"""

from __future__ import annotations

from typing import List


class Controller:
    name = "base"
    prompt = "> "

    def __init__(self):
        self.message = ""
        self.input_text = ""

    def handle_event(self, event) -> None:
        """Xử lý 1 sự kiện pygame (override ở USER)."""

    def update(self) -> None:
        """Cập nhật mỗi tick (override ở AUTO / animate USER)."""

    def status_lines(self) -> List[str]:
        return []

    def on_environment_reset(self) -> None:
        """Map đổi/reset -> dọn trạng thái nội bộ (override nếu cần)."""
