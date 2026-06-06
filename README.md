# Drone tự hành Camera — Raspberry Pi 5 + Pixhawk

Hệ thống điều khiển drone tự hành bay trong môi trường **không GPS / GPS-denied**, dùng camera hướng xuống để dò vòng tròn màu / line trắng / pad chữ H, căn tâm mục tiêu và thả bóng bằng servo.

- **Pi 5** chạy toàn bộ logic Python; **Pixhawk/ArduPilot** lo bay (qua DroneKit + MAVLink).
- **Optical flow** là nguồn sẵn-sàng-di-chuyển ngang; **rangefinder** là nguồn độ cao.
- Camera **Picamera2** (hướng xuống) + OpenCV cho thị giác.
- **Flask + Socket.IO** cho web UI tùy chọn. 
- **GPIO servo** để thả bóng.

> Code chạy trên Pi 5. Trên máy dev (không có picamera2/Pixhawk) chỉ nên chạy unit test logic, không chạy `main.py` thật.

---

## Chạy nhanh

Nhánh chính (bám line → điều hướng ma trận → quay về hạ cánh):

```bash
python main.py line map
```

Sau đó trả lời 3 prompt:

```
1. Select preview mode [local/web/none] (default local):
2. Select control mode [manual/auto]   (default manual):
3. (chỉ khi auto) Select autonomous mode [simple/map] (default map):
```

- **preview**: `local` = cửa sổ OpenCV trên Pi · `web` = mở Flask/Socket.IO · `none` = không hiển thị.
- **control**: `manual` = chỉ camera + detector + preview (KHÔNG init Pixhawk/arm/takeoff) · `auto` = bay tự hành.
- **auto-mode**: `simple` hoặc `map` (mặc định lấy theo CLI).

### Các lệnh ví dụ

```bash
python main.py                 # cam mission, auto-mode simple
python main.py map             # auto-mode map (điều hướng ma trận)
python main.py line            # Mission A bám line trắng
python main.py line map        # bám line + điều hướng ma trận + hạ cánh trên pad H
python main.py masked          # web stream xem mask đen/trắng
python main.py video           # phiên QUAY VIDEO (ép web+manual, ghi camera.h264, không xử lý ảnh)
python main.py --simulation    # chạy SITL (127.0.0.1:5670)
```

### Shortcut & cờ

Từ khóa rời được tự nâng thành cờ: `line → --use-line`, `map → --auto-mode map`,
`video → --video`, positional `normal|masked → --stream-mode`.

| Cờ | Mặc định | Ý nghĩa |
|---|---|---|
| `--mission` | `cam` | Loại mission (chỉ hỗ trợ `cam`) |
| `--auto-mode {simple,map}` | `simple` | Chọn planner |
| `--use-line` | off | Mission A bám line trắng (thay vì chờ vòng tròn trong mask threshold) |
| `--video` | off | Quay video, bỏ toàn bộ xử lý ảnh |
| `--stream-mode {normal,masked}` | `normal` | `/video_feed` hiển thị ảnh thường hay mask |
| `--simulation` | off | Bay SITL |
| `--fc` / `--baud` | `/dev/ttyAMA0` / `115200` | Kết nối Pixhawk |
| `--altitude` | `4.2` (m) | Độ cao cất cánh (× scale) |
| `--scale` | `1.0` | Co giãn quãng đường / độ cao / tốc độ |

---

## Luồng nhiệm vụ (Mission A → B → C)

Cả chuyến bay là **một chuỗi A → B → C**. Quy tắc cứng: **không hạ cánh giữa nhiệm vụ** — chỉ land 1 lần ở cuối Mission C (hoặc do người dùng / failsafe). Lệnh di chuyển theo body-frame (`vel_y>0` tiến, `vel_x>0` sang phải), yaw khóa.

**Mission A — ra điểm xuất phát**
- `--use-line`: bám line trắng (warmup 7s bay thẳng → `vel_x = β·dx%` kéo ngang về line) cho tới khi line rời nửa trên khung. Ở chế độ `map` còn lùi lại đúng điểm cuối line + ổn định trước khi sang B.
- Mặc định (không line): camera ở chế độ **threshold** (mask xám), bay tới đến khi thấy contour tròn rồi chuyển sang dò màu.

**Mission B — căn tâm & thả bóng**
- `simple`: lần lượt từng màu trong `mission_circle` (centering.json) — bay tới tìm vòng tròn màu, căn tâm, thả 1 servo / màu.
- `map`: điều hướng giữa các **trạm đã biết** trong `map_mission.json`. Dead-reckon theo toạ độ ô; camera thấy đúng màu thì căn tâm; căn xong **snap toạ độ về ô lý thuyết** (xóa trôi) rồi thả 1 servo. Bay quá ngưỡng mà không thấy màu → bỏ trạm (không land).

**Mission C — quay về & hạ cánh** (điểm land DUY NHẤT)
- Lùi tìm line trắng → bám line lùi về.
- Với `line map`: nếu thấy pad **H** thì căn tâm lên H rồi hạ cánh; không thấy thì hạ cánh tại chỗ.

**An toàn xuyên suốt**: cổng readiness (armed + GUIDED + failsafe sạch + rangefinder ≥ 85% độ cao) trước mọi lệnh di chuyển; cổng pre-detect (chờ tốc độ < 0.05 m/s mới đọc frame để căn tâm); watchdog "đứng yên" 10s (trạm F1 map: 30s) → bỏ chặng.

Centering dùng **một chính sách duy nhất: streaming** — phát lệnh hiệu chỉnh liên tục, hạ/thả sau N frame "fresh" nằm trong ngưỡng. Ngưỡng thả theo màu (mặc định: red 30% / yellow 15% / blue 5%).

---

## Thay đổi tiến trình nhiệm vụ

Từ dễ → khó, chọn mức thấp nhất đủ dùng:

**1. Đổi chuỗi màu / số bóng / thứ tự ghé — chỉ sửa JSON, KHÔNG đụng code:**
- `simple`: `src/config/centering.json` → `mission_circle`. Mỗi phần tử = 1 lần *tìm → căn tâm → thả 1 servo*. Ví dụ `["red"]` (1 bóng) hay `["yellow","yellow","blue","red","red","red"]` (6 bóng). Kèm `land_trigger_percent` (ngưỡng thả theo màu), `expected_area_px`, `servo_drop_hover_s`, `threshold_percent`.
- `map`: `src/config/map_mission.json` → `stations` (ô + màu), `visit_plan_by_mission_circle` (thứ tự ghé trạm theo từng chuỗi màu), `mission_circle`, `entry_cell`, `cell_size_m`, `hop_overshoot_margin`.

**2. Đổi biến thể pha — bằng CLI / prompt (không sửa code):**
- Mission A: `--use-line` (bám line trắng) ↔ mặc định (chờ vòng tròn trong mask threshold).
- Mission B: `--auto-mode simple|map` — hoặc chọn ở prompt `Select autonomous mode` lúc chạy.

**3. Tinh chỉnh hành vi (tốc độ / quãng / timeout / centering) — `src/mission/config.py`:**
`SEARCH_FORWARD_SPEED_M_S`, `SEARCH_SEGMENT_DISTANCE_M`, `POST_CENTERING_HOLD_S`, `CENTER_HOLD_MAX_ATTEMPT_S`/`_LOST_RECOVERY_S`, `CENTERING_PREDETECT_SPEED_M_S`, `STRATEGY2_*` (số frame "fresh" để thả + ngân sách tick), `LINE_*` (β, warmup, vùng vanish), `MISSION_A/B/C_*` (quãng lùi, vanish frames, F1 timeout). (PID/giới hạn tốc độ ở `src/drone/config.py`; camera/FPS ở `src/vision/config.py`.)

**4. Sửa logic pha — đổi thứ tự, thêm/bớt pha — `src/mission/`:**
- Trình tự A → B → C nằm trong `DetectMissionPlanner.run()` ([detect_mission.py](src/mission/detect_mission.py)).
- Mỗi pha là một method: `_run_mission_a`, `_run_single_color_cycle` (simple) / `matrix_mission.run_mission_b_map` (map), `_run_mission_c`.
- Lớp Mission **chỉ** gọi `self.drone.command(HighLevelCommand(...))` và `self.vision.get_*_report()` — không đụng controller / vehicle / MAVLink. Muốn thêm pha mới: viết method/module mới trong `src/mission/` rồi gọi trong `run()`.
- Giữ **quy tắc cứng**: không land giữa pha (pha lỗi → log + skip, đừng gọi land); chỉ land 1 lần ở cuối Mission C.

**5. Luôn test trên PC trước khi bay:** sau khi sửa (mục 3–4), chạy
`python -m unittest src.test.test_mission_detect src.test.test_centering` (dùng `FakeVisionAPI`/`FakeDroneAPI`) để kiểm chứng logic, rồi mới bench-test props-off trên Pi.

---

## Cấu trúc mã nguồn

Kiến trúc **3 lớp** (Vision / Mission / Drone) chỉ giao tiếp qua **API gateway + dataclass bất biến** — nhờ vậy lớp Mission test được trên PC bằng fake (không cần Pixhawk/camera). Chi tiết: `architecture.md` / `markdown/ARCHITECTURE.md`.

```
main.py                     # entry: parse CLI -> Mission.start()
src/
├── vision/                 # Lớp 1 — thị giác
│   ├── camera.py           # CameraManager: capture + chế độ circle/line/threshold
│   ├── detectors/          # circle.py (CircleDetector), line.py (LineDetector)
│   ├── overlays.py         # vẽ marker + centering status (bản hiển thị)
│   ├── api.py              # VisionAPI + TargetReport / LineReport / ThresholdReport
│   └── config.py           # hằng số camera/detector (FPS, JPEG, ALPHA_ROTATE_DEG...)
├── mission/                # Lớp 2 — quyết định (chỉ gọi VisionAPI/DroneAPI)
│   ├── runner.py           # Mission: prompt, wiring gateway, vòng lặp chính
│   ├── detect_mission.py   # DetectMissionPlanner: Mission A/B/C
│   ├── matrix_mission.py   # Mission B map (điều hướng ma trận giữa các trạm)
│   ├── centering.py        # evaluate_centering_status, compute_correction, streaming_step
│   ├── state_machine.py    # MissionStage; search_pattern.py: vel helper
│   ├── high_level_command.py # HighLevelCommand + CommandKind (lệnh gửi Drone)
│   └── config.py           # tunables planner + loader centering.json / map_mission.json
├── drone/                  # Lớp 3 — điều khiển
│   ├── api.py              # DroneAPI: command(HighLevelCommand), get_telemetry(), is_running()
│   ├── controller.py       # DroneController: arm/takeoff/land + áp lệnh centering
│   ├── vehicle.py          # Vehicle: DroneKit/MAVLink wrapper
│   ├── custom_vehicle.py   # listener EKF / rangefinder / optical flow / LOCAL_POSITION_NED
│   ├── telemetry.py        # Telemetry (snapshot) + TelemetryCollector + MeasuredMotionTracker
│   ├── pid.py              # PIDController (roll/pitch/yaw); velocity_filter.py: MovingAverageFilter
│   ├── failsafe.py         # FailsafeController (thread giám sát); vehicle_state.py
│   └── config.py           # PID, MAX_SPEED/MAX_YAW, timeout arm/takeoff/mode, DEFAULT_ALTITUDE
├── hardware/               # servo.py (ServoController, GPIO PWM) + config.py (chân GPIO)
├── infra/logging/          # MissionLogger (JSONL+Markdown), DetectLogger (JSONL)
├── ui/                     # web_server.py (Flask+SocketIO, consumer 2 gateway), config.py
└── config/                 # JSON runtime (centering/circle_colors/map_mission) + loader
    └── constants.py        # shim re-export (hằng số THẬT nằm ở */config.py từng lớp)
```

---

## Cấu hình

| File | Vai trò |
|---|---|
| `src/drone/config.py` | Hằng số lớp Drone: PID, `MAX_SPEED`/`MAX_YAW`, timeout arm/takeoff/mode, `DEFAULT_ALTITUDE`. |
| `src/vision/config.py` | Hằng số lớp Vision: FPS camera/detector, JPEG quality, `ALPHA_ROTATE_DEG` (xoay camera→body), ngưỡng threshold-circle. |
| `src/mission/config.py` | Tunables lớp Mission: ngưỡng/tham số Mission A/B/C, centering streaming, `LAND_TRIGGER_PERCENT`, + re-export loader của `centering.json`/`map_mission.json`. |
| `src/config/constants.py` | **Shim** re-export ngược (tương thích import cũ). Hằng số thật đã tách về `*/config.py` từng lớp. |
| `src/config/centering.json` | `threshold_percent`, `mission_circle` (chuỗi màu cho simple), `land_trigger_percent` theo màu, `expected_area_px`, `servo_drop_hover_s`. |
| `src/config/map_mission.json` | Cấu hình map mode: kích thước lưới, `cell_size_m`, `entry_cell`, các `stations` {ô + màu}, `visit_plan_by_mission_circle`, `hop_overshoot_margin`. |
| `src/config/circle_colors.json` | Dải màu HSV/RGB cho dò vòng tròn và ngưỡng xám cho line/threshold. |

---

## Web UI (tùy chọn)

Chọn preview `web` → mở `http://<pi-ip>:5000`. Route: `/`, `/video_feed`, `/mask_feed`, `/change_target/<color>`, `/centering_status`. Sự kiện Socket.IO: `land_drone`, `return_home` (hiện gọi `land()`).

---

## Logging

Mỗi phiên ghi vào `logs/YYYYMMDD_mission_N_HHMM/`:
- `events.jsonl` — sự kiện có cấu trúc (1 JSON/dòng, mốc thời gian GMT+7).
- `summary.md` — tóm tắt cho người đọc.
- `detect.jsonl` — mỗi lần dò thành công + mỗi vòng centering.

Lỗi logger chỉ in cảnh báo, **không** ảnh hưởng bay.

---

## Kiểm thử

Nhờ kiến trúc gateway, logic Mission test được **trên PC** bằng `FakeVisionAPI`/`FakeDroneAPI` (`src/test/fakes.py`) — không cần Pixhawk/camera.

Chạy được trên máy dev (PC):

```bash
python -m unittest src.test.test_centering          # toán centering thuần
python -m unittest src.test.test_mission_detect       # Mission A/B/C chạy qua fakes
python -m unittest src.test.test_gateway_contracts    # dataclass + MovingAverageFilter
python -m unittest src.test.test_mission_startup_mode  # prompt + wiring runner
python -m unittest src.test.test_mission_logger
python -m unittest src.test.test_web_server_routes     # tự skip nếu thiếu Flask
python -m compileall main.py src                       # kiểm tra cú pháp/​import toàn cây
```

Cần phần cứng/thư viện của Pi (**chỉ chạy trên Pi 5**):

```bash
python -m unittest src.test.test_circle_detector          # cần cv2/numpy
python -m unittest src.test.test_altitude_failsafe        # cần stub dronekit
python -m unittest src.test.test_camera_stream_generators # khởi tạo camera
```

> Đừng chạy `unittest discover` toàn bộ trên PC: `test_camera_stream_generators` cần camera thật nên sẽ treo. Chạy các test PC ở trên là đủ để kiểm chứng logic Mission.

---

## An toàn

Failsafe, arming, takeoff, landing, chuyển mode, lệnh MAVLink, rangefinder, optical-flow readiness và emergency stop là **safety-critical**. Không sửa nếu chưa review và bench-test. Trước khi bay thật: kiểm tra cấu hình battery monitor / `BATT_MONITOR` / failsafe pin và khôi phục `ARMING_CHECK` trên Pixhawk.

---

## Tài liệu liên quan

- `architecture.md` (+ detailed `markdown/ARCHITECTURE.md`) — 3-layer architecture (Vision / Mission / Drone Control): OOP block diagrams, per-module class blocks, and the API gateway contracts.
- `hardware.md` (+ detailed `markdown/HARDWARE.md`) — hardware wiring and Pi5 ↔ Pixhawk MAVLink communication.
- `markdown/MISSION_FLOW.md` — the Mission A → B → C flow (line / map / auto).
- `CODEBASE_SUMMARY_7.txt` — mô tả chi tiết code hiện tại.
- `NEXT_THREAD_PROMPT.txt` — ghi chú onboarding cho phiên làm việc tiếp theo.
