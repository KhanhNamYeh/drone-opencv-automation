"""
vision/api.py -- VisionAPI: cổng Vision -> Mission/UI.

Sim chưa có detector ⇒ Vision chỉ cấp FRAME ảnh (không có TargetReport/
set_target_color). Người làm phần nhận diện đọc frame và tự detect:

    vision = VisionAPI(engine)
    img = vision.read()        # ndarray (640,640,3) RGB uint8, tâm = vị trí drone

Tỉ lệ 320 px/m (640px <-> 2m). +Y(forward)=lên, +X(phải)=phải.
"""

from __future__ import annotations

import numpy as np

import vision.render as render


class VisionAPI:
    def __init__(self, engine):
        self._e = engine
        self._surf = None

    def read_surface(self):
        """pygame.Surface 640x640 của frame hiện tại (cho UI)."""
        self._surf = render.render_frame(self._e.circles, self._e.drone, self._surf)
        return self._surf

    def read(self) -> np.ndarray:
        """ndarray (H, W, 3) RGB uint8 của frame hiện tại (cho cv2/AI).

        cv2 dùng BGR -> nếu cần: cv2.cvtColor(img, cv2.COLOR_RGB2BGR).
        """
        import pygame
        surf = self.read_surface()
        arr = pygame.surfarray.array3d(surf)        # (W, H, 3)
        return np.transpose(arr, (1, 0, 2)).copy()  # (H, W, 3)
