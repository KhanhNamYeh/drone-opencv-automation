# Drone Drop Sim — Testcases

Trình mô phỏng (Pygame) cho bài toán drone thả bóng với **1 camera top-down**. Dùng để
luyện/viết thuật toán điều khiển tự động (`mission/auto.py`) mà **không cần phần cứng thật**.

Drone bay dọc một line trắng vào vùng thả bóng, nhìn xuống bằng 1 camera 90°, mang 5 quả bóng ở
5 bộ phận thả (dropper). Môi trường có **sai số hướng ẩn** mô phỏng sai lệch thực tế.

---

## 1. Cài đặt & chạy

```bash
pip install pygame numpy

# (tùy chọn) sinh lại 5 map
python src/simulation/world.py --seed 7

# chế độ người dùng (nhập tay) — mặc định
python src/simulation/app.py --mode user --map 1

# chế độ tự động (logic ở mission/auto.py)
python src/simulation/app.py --mode auto --map 1
```

- `--map 1` = map **cố định** (đúng bản đồ thi đấu). `--map 2..5` = map **random**.
- Chạy từ máy có màn hình (cửa sổ Pygame). Trái = camera 640×640, phải = HUD + minimap.

### Điều khiển (mode user)
Gõ vào ô nhập rồi **Enter**:
- `dy dx`  → đi: `dy` tiến (+Y), `dx` sang phải (+X). VD `2 0.5`. Tự chia bước ≤ 0.5 m và chạy dần.
- `d`        → thả bóng từ dropper đang nằm trên 1 vòng (tự chọn).
- `d1`..`d5` → thả bóng từ dropper cụ thể.

Phím chung: **M** đổi map · **R** reset map (sai số mới) · **ESC** thoát.

---

## 2. Hệ tọa độ & sân

Tọa độ ghi dạng **(y, x)**, đơn vị mét:
- **+Y** = đi thẳng dọc line (forward) → **lên trên** trong ảnh camera.
- **+X** = sang **phải** → sang phải trong ảnh camera.

Sân (theo bản đồ thi đấu):
- Line trắng: `(0,0) → (7.5,0)`.
- Đầu line (7.5) = mép gần vòng đỏ trung tâm-cạnh; tâm vùng thả `(10.5, 0)`, bán kính `2.5 m`
  (vùng tròn này **không vẽ** trên camera).
- **5 vòng tròn:** 1 đỏ ở tâm + 4 vòng tâm nằm trên đường biên r=2.5 (mỗi 1/4 cung tối đa 1 vòng):
  đỏ r=0.5, vàng r=0.3 ×2, xanh r=0.2.

Camera: 640×640 px ↔ 2×2 m thực (**320 px/m**), tâm ảnh = vị trí drone.

### Sai số hướng ẩn (quan trọng)
Lúc khởi tạo, drone bị lệch hướng ngẫu nhiên **±5.00°–9.99°** (không hiển thị ở đâu). **Bản đồ/camera
vẫn hiển thị tọa độ chuẩn** (line thẳng) — sai số **chỉ** tác động lên **chuyển động**: ra lệnh
"đi thẳng" thì drone sẽ **trôi lệch** dần. Thuật toán phải tự phát hiện và bù qua hình ảnh.

---

## 3. Kiến trúc 3 layer

```
VISION ──Target(frame)──▶ MISSION ──HighLevelCommand──▶ DRONE ──▶ (engine vật lý)
  ▲ frame ảnh                 │  quyết định                 │ thực thi + sai số ẩn
  └───────────────── Telemetry ◀───────────────────────────┘
```

| Thư mục | Vai trò | Cổng giao tiếp |
|---|---|---|
| `vision/` | Cấp **frame ảnh** camera (sensor) | `VisionAPI.read()` → ndarray (640,640,3) RGB |
| `mission/` | **Quyết định** (user/auto) | phát `HighLevelCommand` (MOVE / DROP / NONE) |
| `drone/` | **Thực thi**: di chuyển (+ sai số ẩn), thả bóng | `DroneAPI.command()` , `get_telemetry()` |
| `world.py` | Môi trường/cấu hình dùng chung (map, tọa độ, hằng số) | — |
| `ui/runner.py` | Cửa sổ Pygame + HUD/minimap | — |

Các layer **chỉ chạm nhau qua API**, payload là dataclass:
- `Telemetry(y_m, x_m, balls_left, dropped_count)` — **không** lộ sai số hướng.
- `HighLevelCommand.move(dy, dx)` / `.drop(i)` / `.none()`.

### Cây file
```
simulation/
├── app.py            entry: parse args + wire 3 layer
├── world.py          map, tọa độ, màu, hằng số (dùng chung)
├── maps/             map_01..05.json
├── vision/   render.py · api.py(VisionAPI)
├── drone/    state.py(Drone) · engine.py · telemetry.py · api.py(DroneAPI)
├── mission/  command.py · loader.py · mission.json · controller.py · user.py · auto.py
└── ui/       runner.py
```

---

## 4. NHIỆM VỤ CẦN LÀM — viết `mission/auto.py`

Hiện `mission/auto.py` chỉ có **bản mẫu ngây thơ** (đi thẳng). Nhiệm vụ của bạn là hoàn thiện hàm
`policy()` để hoàn thành **mission** trong `mission/mission.json`.

Mission hiện tại — **`straight_8m`**: bay thẳng dọc line **8 m** rồi **dừng**.

### Bạn được dùng (chỉ 3 thứ)
```python
frame = self.vision.read()              # ndarray (640,640,3) RGB — ảnh camera hiện tại
telem = self.drone.get_telemetry()      # y_m, x_m, balls_left, dropped_count
self.drone.command(HighLevelCommand.move(dy, dx) | .drop(i) | .none())
```

### Hàm cần sửa
```python
# mission/auto.py
def policy(self, telemetry, frame) -> HighLevelCommand:
    # TODO: detect line trắng từ `frame` -> tính độ lệch ngang -> bù vào dx
    #       để drone bám line dù có sai số hướng ẩn.
    ...
```

### Thử thách cốt lõi
Vì có **sai số hướng ẩn**, nếu chỉ `move(dy, 0)` thì drone trôi khỏi line. Bạn phải:
1. **Đọc `frame`** và **detect line trắng** (OpenCV/AI…), tính độ lệch ngang của line so với tâm ảnh.
2. **Bù `dx`** ngược chiều lệch để giữ drone trên line.
3. Dừng (`HighLevelCommand.none()`) khi đạt mục tiêu.

> **Không được** đọc `engine.drone.heading_bias_deg` — đó là sai số môi trường giấu, phải suy ra từ ảnh.

### Quy ước
- `move(dy, dx)`: 1 bước, engine tự giới hạn ≤ 0.5 m và áp sai số ẩn. Gọi lại mỗi tick.
- `drop(i)`: thả bóng dropper `i` (0..4). Trúng vòng → `telemetry.dropped_count` tăng.
- Trả `none()` để kết thúc.

### Kiểm tra
```bash
python src/simulation/app.py --mode auto --map 1
```
Quan sát minimap: nếu drone trôi khỏi line → thuật toán bám line chưa đủ tốt. Đổi map bằng **M**
(map 2–5 random + sai số mới) để kiểm tra độ bền.

---

## 5. Chạy PLANNER THẬT của `src/` trong sim (bridge)

Ngoài `mission/auto.py` (sandbox riêng), bạn có thể chạy **chính code bay thật**
(`src/mission/detect_mission.py` — `DetectMissionPlanner`) ngay trong simulator,
qua lớp cầu nối `bridge/`:

```bash
python src/simulation/run_mission.py --map 1
python src/simulation/run_mission.py --map 1 --colors red,red,blue
python src/simulation/run_mission.py --map 1 --no-line        # Mission A = threshold wait
python src/simulation/run_mission.py --map 1 --real-detectors # chạy detector OpenCV thật trên frame
```

Cách hoạt động:

```
Engine ─┬─ SimCamera  ─▶ src.vision.api.VisionAPI ─┐
        └─ SimController▶ src.drone.api.DroneAPI  ──┴─▶ DetectMissionPlanner.run()
```

- `bridge/sim_camera.py` (`SimCamera`): cấp đúng bề mặt mà `VisionAPI` cần
  (`target_*`, `line_*`, `threshold_*`, `set_detection_mode`...). Mặc định dùng
  **ground-truth** từ `Engine` (không cần tinh chỉnh HSV) để kiểm chứng *logic
  mission*; `--real-detectors` để chạy detector HSV thật trên frame render.
- `bridge/sim_controller.py` (`SimController`): nhận `HighLevelCommand` thật,
  đổi vận tốc body (m/s) thành `engine.step_move` (engine vẫn áp **sai số hướng
  ẩn** → "đi thẳng" vẫn trôi, planner phải bù bằng camera như bay thật);
  `SERVO_DROP` → thả bóng ở dropper đang trên 1 vòng.
- `run_mission.py`: chạy planner thật trên 1 thread nền, thread chính vẽ cửa sổ
  Pygame (camera + HUD + minimap) đọc cùng `Engine`.

`--mode auto` của `app.py` cũng chạy chính planner này (qua `mission/auto.py`).
Nhấn **M/R** trong cửa sổ để đổi/reset map — planner tự khởi động lại với sai số
mới.

## 6. Cấu hình tham số — `config/`

Mọi giá trị điều chỉnh nằm trong `config/` (không phải sửa code):

| File | Nội dung |
|---|---|
| `config/drone_params.json` | `controller` (speed, center_gain, hover_cap, vel_decay, max_dt) · `auto` (use_line, map_mode, real_detectors) · `centering` (land_trigger_percent, threshold_percent, servo_drop_hover_s) · **`mission_color`** (chuỗi màu cho simple mode) |
| `config/ring_matrix.json` | **Matrix map các vòng tròn 5×5** (đúng schema `src/config/map_mission.json`): `matrix_size=5`, `cell_size_m=1.25`, `entry_cell`, `stations` (ô + màu, cho MAP 1), `visit_plan_by_mission_circle`, `mission_circle` (cho map mode) |

Thứ tự ưu tiên: biến môi trường `SIM_COLORS`/`SIM_USE_LINE`/`SIM_MAP_MODE`/
`SIM_REAL_DETECTORS` **ghi đè** `config/drone_params.json`. Đổi **màu nhiệm vụ**:
sửa `mission_color` (simple) hoặc `mission_circle` + `visit_plan_by_mission_circle`
(map) trong `config/`.

> `SPEED` (mặc định 3.0): tăng → đi xa hơn mỗi giây thực nên có thể vượt các pha
> tính theo THỜI GIAN (warmup line 7s, hold sau centering). Nếu thấy planner
> "lố" qua mục tiêu, giảm `controller.speed` về `1.0` (chậm nhưng khớp thời gian).

**Chạy đúng với từng map.** Vùng thả là hình tròn r=2.5 m quanh tâm (10.5,0); lưới
**5×5** (cell 1.25 m) phủ vừa: vòng tâm → ô [2,2], 4 vòng biên → ô cạnh. MAP 1 là
layout thi đấu cố định nên dùng thẳng `stations` trong `ring_matrix.json`
(F1 đỏ[0,2] F2 đỏ[2,2 tâm] F3 vàng[2,0] F4 vàng[2,4] F6 xanh[4,2] — hình chữ
thập). **MAP 2–5 random** → bridge TỰ SINH lưới trạm từ map thực
(`bridge/map_from_engine.py`) theo tham số lưới + `mission_circle`, nên map mode
chạy đúng cho **mọi** map. Planner đi theo **delta ô tương đối** + căn tâm bằng
camera (không cần toạ độ tuyệt đối khớp world). `map_mode=false` (simple, tiến
thẳng) chỉ với tới các vòng trên trục `x=0`.

