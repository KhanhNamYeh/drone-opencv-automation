"""
ui/runner.py -- Cửa sổ Pygame + vòng lặp chính (HUD, minimap, camera).

Runner là CONSUMER, không phải layer. Nó:
  - lấy frame qua VisionAPI.read_surface()
  - lấy telemetry qua DroneAPI.get_telemetry()
  - giữ Engine để điều khiển MÔI TRƯỜNG harness (đổi/reset map) + vẽ minimap.

Phím chung: M = đổi map, R = reset map (bias mới), ESC = thoát.
Các phím khác chuyển cho controller (user gõ lệnh; auto bỏ qua).
"""

from __future__ import annotations

import pygame

import world
from drone.api import DroneAPI
from drone.engine import Engine
from mission.controller import Controller
from vision.api import VisionAPI

# ── Layout ───────────────────────────────────────────────────────────────────
CAM = world.CAM_PX               # 640
PANEL_W = 360
INPUT_H = 50
WIN_W = CAM + PANEL_W            # 1000
WIN_H = CAM + INPUT_H            # 690
FPS = 30

PANEL_BG = (24, 26, 30)
INPUT_BG = (16, 17, 20)
TXT = (210, 210, 210)
TXT_DIM = (140, 140, 140)
ACCENT = (0, 220, 255)
OK = (0, 230, 120)
WARN = (255, 170, 60)

# ── Minimap ──────────────────────────────────────────────────────────────────
MINI_MS = 19
MINI_YTOP_M = 13.5
MINI_X = CAM + (PANEL_W - 6 * MINI_MS) // 2
MINI_Y = 40
MINI_W = int(6 * MINI_MS)
MINI_H = int(MINI_YTOP_M * MINI_MS)


def mini_px(y: float, x: float):
    px = MINI_X + MINI_W // 2 + int(x * MINI_MS)        # +X -> phải
    py = MINI_Y + int((MINI_YTOP_M - y) * MINI_MS)      # +Y -> lên
    return px, py


class Runner:
    def __init__(self, engine: Engine, vision: VisionAPI,
                 drone: DroneAPI, controller: Controller):
        pygame.init()
        pygame.display.set_caption(f"Drone drop sim -- {controller.name}")
        self.screen = pygame.display.set_mode((WIN_W, WIN_H))
        self.clock = pygame.time.Clock()
        self.font = pygame.font.SysFont("consolas", 16)
        self.font_s = pygame.font.SysFont("consolas", 13)
        self.font_b = pygame.font.SysFont("consolas", 20, bold=True)

        self.engine = engine
        self.vision = vision
        self.drone = drone
        self.controller = controller

    # ── Vòng lặp ──────────────────────────────────────────────────────────────
    def run(self) -> None:
        running = True
        while running:
            for e in pygame.event.get():
                if e.type == pygame.QUIT:
                    running = False
                elif e.type == pygame.KEYDOWN and e.key == pygame.K_ESCAPE:
                    running = False
                elif e.type == pygame.KEYDOWN and e.key == pygame.K_m:
                    self.engine.next_map()
                    self.controller.on_environment_reset()
                    self.controller.message = f"MAP {self.engine.map_idx}"
                elif e.type == pygame.KEYDOWN and e.key == pygame.K_r:
                    self.engine.reset(load_saved=self.engine.is_hardcoded_map)
                    self.controller.on_environment_reset()
                    self.controller.message = f"Reset MAP {self.engine.map_idx} (bias moi)"
                else:
                    self.controller.handle_event(e)

            self.controller.update()
            self._draw()
            self.clock.tick(FPS)
        pygame.quit()

    # ── Vẽ ────────────────────────────────────────────────────────────────────
    def _draw(self) -> None:
        self.screen.blit(self.vision.read_surface(), (0, 0))
        self._draw_panel()
        self._draw_input()
        pygame.display.flip()

    def _draw_panel(self) -> None:
        pygame.draw.rect(self.screen, PANEL_BG, (CAM, 0, PANEL_W, WIN_H))
        x0 = CAM + 14
        kind = "hardcode" if self.engine.is_hardcoded_map else "random"
        telem = self.drone.get_telemetry()
        self.screen.blit(self.font_b.render(f"MODE: {self.controller.name.upper()}",
                                            True, ACCENT), (x0, 8))
        self.screen.blit(self.font_s.render(f"MAP {self.engine.map_idx}/{world.NUM_MAPS} ({kind})",
                                            True, TXT_DIM), (x0 + 150, 14))

        self._draw_minimap()

        y = MINI_Y + MINI_H + 16
        rows = [
            (f"Balls : {telem.balls_left}/5", TXT),
            (f"Dropped circles: {telem.dropped_count}/5",
             OK if telem.dropped_count == 5 else TXT),
            ("", TXT),
        ]
        for txt in self.controller.status_lines():
            rows.append((txt, TXT_DIM))
        rows += [
            ("", TXT),
            ("  M : doi map   R : reset", TXT_DIM),
            ("  ESC: thoat", TXT_DIM),
        ]
        for txt, col in rows:
            if txt:
                self.screen.blit(self.font_s.render(txt, True, col), (x0, y))
            y += 17

        y += 4
        self.screen.blit(self.font_s.render("Dropper:", True, TXT_DIM), (x0, y))
        y += 17
        for i, b in enumerate(self.engine.drone.balls):
            col = OK if b else (90, 90, 90)
            self.screen.blit(self.font_s.render(f"  {i+1}: {'BONG' if b else '----'}",
                                                True, col), (x0, y))
            y += 15

        msg = self.font_s.render(self.controller.message[:46], True, WARN)
        self.screen.blit(msg, (x0, WIN_H - 22))

    def _draw_minimap(self) -> None:
        pygame.draw.rect(self.screen, (12, 14, 16),
                         (MINI_X - 4, MINI_Y - 4, MINI_W + 8, MINI_H + 8))
        pygame.draw.circle(self.screen, (70, 70, 60), mini_px(*world.AREA_CENTER),
                           int(world.AREA_RADIUS * MINI_MS), 1)
        pygame.draw.line(self.screen, TXT, mini_px(*world.LINE_START),
                         mini_px(*world.LINE_END), 3)
        for c in self.engine.circles:
            p = mini_px(c.y_m, c.x_m)
            r = max(2, int(c.radius_m * MINI_MS))
            col = world.C_GRAY if c.dropped else world.COLOR_MAP.get(c.color, world.C_GRAY)
            pygame.draw.circle(self.screen, col, p, r)
        d = self.engine.drone
        dp = mini_px(d.y_m, d.x_m)
        pygame.draw.circle(self.screen, ACCENT, dp, 5)
        pygame.draw.circle(self.screen, (255, 255, 255), dp, 5, 1)

    def _draw_input(self) -> None:
        pygame.draw.rect(self.screen, INPUT_BG, (0, CAM, CAM, INPUT_H))
        caret = "_" if (pygame.time.get_ticks() // 400) % 2 == 0 and self.controller.input_text != "" else ""
        txt = self.font.render(self.controller.prompt + self.controller.input_text + caret,
                               True, TXT)
        self.screen.blit(txt, (12, CAM + 15))
