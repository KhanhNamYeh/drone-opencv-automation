# Drone tự hành thả bóng — Raspberry Pi 5 + Pixhawk

Drone tự hành bay trong môi trường **không GPS (GPS-denied)**: camera hướng xuống bám line trắng, dò và căn tâm các vòng tròn màu, thả bóng bằng servo rồi quay về hạ cánh — kèm web UI giám sát và một **bộ mô phỏng PC chạy đúng code bay thật**.

- **Pi 5** chạy toàn bộ logic Python; **Pixhawk/ArduPilot** lo ổn định bay (qua DroneKit + MAVLink).
- Định vị không GPS: **optical flow** (vận tốc ngang) + **rangefinder** (độ cao) + **camera** (căn mục tiêu).

> Chi tiết phần cứng/giao tiếp xem [hardware.md](hardware.md); kiến trúc phần mềm xem [architecture.md](architecture.md); luồng nhiệm vụ A→B→C xem [markdown/MISSION_FLOW.md](markdown/MISSION_FLOW.md). README này chỉ tóm tắt giá trị và cách chạy.

---

## Dự án này mang lại gì

- **Bay tự hành hoàn chỉnh** theo chuỗi nhiệm vụ A → B → C (ra điểm xuất phát → căn tâm & thả bóng theo màu → quay về hạ cánh), chỉ dựa thị giác + optical flow + rangefinder, **không cần GPS**.
- **Thị giác máy cổ điển (OpenCV)**: bám line trắng, dò vòng tròn đỏ/vàng/xanh (HSV + ellipse fallback cho vòng nghiêng), pad chữ H để hạ cánh.
- **Tự bù sai số hướng bằng hình ảnh** — "đi thẳng" bị trôi vẫn được camera kéo lại, không phụ thuộc la bàn/GPS chính xác.
- **Kiến trúc 3 lớp (Vision / Mission / Drone)** giao tiếp qua API gateway: đổi thị giác, đổi nhiệm vụ, hay đổi firmware mà không phá phần còn lại — và **kiểm thử logic bay ngay trên PC** bằng fake/simulator (không cần Pixhawk/camera).
- **Web UI (Flask/Socket.IO)**: xem luồng camera/mask, đổi màu mục tiêu, ra lệnh hạ cánh từ trình duyệt.
- **Log có cấu trúc + quay video** chuyến bay để phân tích sau.
- **Bộ mô phỏng (Pygame)** chạy **chính planner thật** trong `src/` để phát triển và thử thuật toán mà không cần drone — xem [src/simulation/README.md](src/simulation/README.md).

---

## Các chế độ khi chạy

Chạy: `python main.py [shortcut]` rồi trả lời prompt (preview → điều khiển → auto-mode). Các trục chế độ:

| Trục | Lựa chọn | Khi chạy bạn có |
|---|---|---|
| **Điều khiển** | `manual` | Chỉ camera + detector + preview; **không** init Pixhawk/arm/cất cánh (giám sát an toàn) |
| | `auto` | Bay tự hành đầy đủ A → B → C |
| **Auto-mode** | `simple` | Lần lượt từng màu: bay thẳng tìm vòng → căn tâm → thả 1 bóng |
| | `map` | Điều hướng ma trận giữa các vị trí vòng đã biết (phủ cả vòng lệch trục) |
| **Mission A** | mặc định | Bay thẳng tới khi thấy vòng tròn (mask threshold) rồi vào căn tâm |
| | `--use-line` (`line`) | Bám line trắng vào vùng thả |
| **Preview** | `local` / `web` / `none` | Cửa sổ OpenCV trên Pi / Web UI `:5000` / không hiển thị |
| **Khác** | `--video` (`video`) | Phiên **quay video** (ghi `camera.h264`, bỏ xử lý ảnh) |

Ví dụ:

```bash
python main.py                 # cam mission, auto-mode simple (chọn manual/auto ở prompt)
python main.py line map        # bám line + điều hướng ma trận + hạ cánh trên pad H
python main.py map             # điều hướng ma trận
python main.py --simulation    # bay SITL (không cần Pixhawk thật)
python main.py video           # quay video chuyến bay
```

Cờ thường dùng: `--altitude` (độ cao cất cánh), `--scale` (co giãn quãng/tốc), `--fc`/`--baud` (cổng Pixhawk), `--stream-mode normal|masked`.

---

## Mô phỏng trên PC (không cần phần cứng)

`src/simulation/` là bộ mô phỏng Pygame top-down. Nó chạy được **chính `DetectMissionPlanner` của `src/`** qua một lớp cầu nối, nên bạn phát triển/kiểm thử thuật toán bay ngay trên máy tính. Tham số (tốc độ, ma trận vòng tròn, màu nhiệm vụ) nằm trong `src/simulation/config/`.

→ Hướng dẫn đầy đủ: **[src/simulation/README.md](src/simulation/README.md)**

```bash
pip install pygame numpy
python src/simulation/app.py --mode auto --map 1          # chạy planner thật trong sim
```

---

## Cài đặt (trên Pi)

Chưa có file manifest. Thư viện chính: `dronekit, pymavlink, opencv-python, numpy, simple-pid, picamera2, flask, flask-socketio` (+ thư viện GPIO của Pi). Cần camera Pi; preview `local` cần màn hình (vd. qua RealVNC).

> Code bay thật chỉ chạy trên Pi 5. Trên máy dev (không có picamera2/Pixhawk) hãy dùng **simulator** và unit test.

---

## An toàn

Failsafe, arming, cất/hạ cánh, chuyển mode, lệnh MAVLink, rangefinder/optical-flow readiness là **safety-critical** — không sửa nếu chưa review + bench-test. Trước khi bay thật: kiểm tra battery monitor / `BATT_MONITOR` / failsafe pin và `ARMING_CHECK` trên Pixhawk; chạy thử **tháo cánh** trước.

---

## Tài liệu

- **[hardware.md](hardware.md)** (chi tiết: [markdown/HARDWARE.md](markdown/HARDWARE.md)) — phần cứng & giao tiếp Pi5 ↔ Pixhawk (MAVLink).
- **[architecture.md](architecture.md)** (chi tiết: [markdown/ARCHITECTURE.md](markdown/ARCHITECTURE.md)) — kiến trúc 3 lớp + sơ đồ khối OOP + hợp đồng API.
- **[markdown/MISSION_FLOW.md](markdown/MISSION_FLOW.md)** — luồng nhiệm vụ A → B → C (line / map / auto).
- **[src/simulation/README.md](src/simulation/README.md)** — bộ mô phỏng PC.
