# Nhật ký dự án: cánh tay robot eye-in-hand gắp vật

Ghi lại từng buổi đã làm: làm gì, lệnh nào, vì sao, và lỗi gặp phải.
Repo: `esp32-eye-in-hand-arm-ros2-humble` · Laptop: Ubuntu 22.04 + VS Code · Hạn: 31/12/2026.

Mục lục: [Buổi 0](#buổi-0--1712-nghiên-cứu-và-dựng-khung-code) · [Buổi 1](#buổi-1--1819-đấu-nối-cài-đặt-nạp-firmware) · [Buổi 2](#buổi-2--2021-calibrate-3-servo-mg90s) · [Buổi 3](#buổi-3--2112-calibrate-3-servo-mg996r) · [Buổi 4](#buổi-4--2112-build-ros-2-và-moveit-mock) · [Buổi 5](#buổi-5--2112-moveit-điều-khiển-tay-thật) · [Buổi 6](#buổi-6--2112-jog-bằng-bàn-phím-ghi-tư-thế) · [Lỗi đã gặp](#bảng-lỗi-đã-gặp-và-cách-sửa) · [Số liệu hiện tại](#số-liệu-hiện-tại) · [Việc tiếp theo](#việc-tiếp-theo)

---

## Buổi 0 — 17/12: nghiên cứu và dựng khung code

**Mục tiêu:** hiểu paper tham chiếu, chốt kiến trúc, tạo repo.

- Paper: *Manipulator Control Using CSRT Algorithm in Image-Based Visual Servoing Technique and ROS 2 Tools* (Journal of Robotics 2026). Arm 5 khớp, 3 × MG996R + 3 × servo nhỏ, ESP32, sonar, ROS 2 Humble, MoveIt Servo, gắp thành công 80 %. Tóm tắt đầy đủ: [research.md](research.md).
- Khác paper: **YOLO + ByteTrack** thay CSRT (tự phát hiện vật), camera USB thay ESP32-CAM, ESP32 nối laptop qua **cáp USB (serial)** thay Wi-Fi.
- Kiến trúc:
  ```
  Camera → YOLO+ByteTrack → vị trí vật (u,v) ┐
  HC-SR04 → ESP32 → khoảng cách Z ───────────┤→ IBVS → MoveIt Servo → ros2_control → ESP32 → 6 servo
  ```
- Code dựng sẵn: firmware ESP32, URDF, plugin ros2_control, cấu hình MoveIt, node YOLO, node IBVS, tool `arm_cli`. CI trên GitHub tự build mỗi lần push.
- Quyết định phần cứng: **bỏ PCA9685**, servo cắm thẳng chân GPIO của ESP32.

---

## Buổi 1 — 18–19/12: đấu nối, cài đặt, nạp firmware

### Đấu nối (board mở rộng ESP32)
| Thiết bị | Chân | Ghi chú |
|---|---|---|
| J1 đế (MG996R) | D13 | dây nâu → G, đỏ → V, cam → S |
| J2 vai (MG996R) | D14 | |
| J3 khuỷu (MG996R) | D27 | |
| J4 xoay cổ tay (MG90S) | D26 | |
| J5 gập cổ tay (MG90S) | D25 | |
| Kẹp (MG90S) | D33 | |
| HC-SR04 Trig | D4 | |
| HC-SR04 Echo | D18 | qua cầu chia áp 1 kΩ + 2 kΩ (Echo ra 5 V, ESP32 chỉ chịu 3.3 V) |
| Nguồn tổ ong 5 V | cột G / cột V | **jumper vàng phải ở 5V–V**, nếu ở 3V thì 5 V đi vào đường 3.3 V → cháy ESP32 |

- Đo nguồn tổ ong: 5.1 V.
- Khi chỉ test servo nhỏ (MG90S) dùng nguồn USB laptop; MG996R bắt buộc dùng nguồn tổ ong.
- Cắm cả USB laptop (truyền dữ liệu) và nguồn tổ ong (cấp điện servo) cùng lúc là được.

### Cài đặt (chỉ làm 1 lần)
```bash
sudo usermod -aG dialout $USER     # cho phép dùng cổng USB của ESP32
sudo apt remove -y brltty          # Ubuntu 22.04: brltty hay chiếm cổng chip USB CH340
sudo apt install -y git python3-serial
# khởi động lại máy
```
- VS Code → Extensions → cài **PlatformIO IDE**.
- Lấy code: Source Control → **Clone Repository** → dán link repo → mở file `arm.code-workspace`.

### Nạp firmware
- Thanh dưới VS Code: **✓ Build** → **→ Upload**. Lần đầu mất 5–10 phút để tải công cụ ESP32.
- Nếu đứng ở `Connecting.....` thì giữ nút **BOOT** trên ESP32.

### Test bằng `arm_cli`
- Terminal → Run Task → **Arm: test servo + HC-SR04 (arm_cli)** → chọn cổng.
- Thấy `state: [...]` là ESP32 đã nói chuyện được với laptop.
- Lệnh:
  | Lệnh | Ý nghĩa |
  |---|---|
  | `zero` | mọi khớp về 0 |
  | `<i> <độ>` | khớp i tới vị trí (độ), ví dụ `4 30`. **Số là vị trí tuyệt đối**, không cộng dồn |
  | `sweep <i>` | quay qua lại −30…+30° |
  | `r` / `s` | đọc khoảng cách HC-SR04 / trạng thái |
  | `q` | thoát (phải thoát trước khi Upload) |

---

## Buổi 2 — 20–21/12: calibrate 3 servo MG90S

### Khái niệm
- **Tư thế 0**: tay dựng thẳng đứng, hướng ra trước, 2 ngón kẹp nằm trái–phải, kẹp mở (hình [zero_pose.png](zero_pose.png)).
- **Chiều +**: J2, J3, J5 gập **về phía trước**; J1 và J4 quay **ngược chiều kim đồng hồ** (J1 nhìn từ trên xuống, J4 nhìn vào mặt kẹp).
- Firmware tính: `góc servo = zero + dir × góc khớp`, rồi kẹp trong `[min, max]`.

### Lệnh calibrate (ghi thẳng vào `config.h`, **phải Upload mới có tác dụng**)
| Lệnh | Làm gì |
|---|---|
| `setzero <i>` | vị trí hiện tại của khớp i thành tư thế 0 |
| `flip <i>` | đảo chiều + của khớp i |
| `widen <i>` | mở giới hạn 0–180° để dò |
| `open` / `close` | kẹp: đánh dấu mở hết / vừa khép (gõ trong cùng 1 lần chạy tool) |
| `show` | xem bảng cấu hình |

### Quy trình cho mỗi khớp
1. Dò từng bước nhỏ tới tư thế 0, nhớ số X → `setzero <i>`.
2. Gõ `X + 20`, nếu khớp quay ngược chiều quy ước → `flip <i>`.
3. `q` → **Upload**.

### Chuyện đã xảy ra
- **Thứ tự khớp khác paper**: sau khuỷu là **xoay cổ tay (J4)** rồi mới **gập cổ tay (J5)**. Đã sửa URDF.
- **J5 báo `zero = 180`** (sát mép tầm servo) → **lắp lại tay đòn** (cách B): đặt servo về 90°, tháo ốc, xoay khớp thẳng rồi lắp lại. Kết quả zero 140, `flip` thành dir −1.
- **Servo kẹp kêu rè và nóng**: cơ cấu kẹp chặn trước góc mặc định → servo bị kẹt. Rút ra, để calibrate sau bằng `widen 6` + `open`/`close`.

---

## Buổi 3 — 21/12: calibrate 3 servo MG996R

- Cấp nguồn tổ ong, **luôn đỡ cánh tay** khi test J2/J3.
- J1: zero 88. J2: zero 80, `flip` (dir −1). J3: lúc đầu gõ tới −100 vẫn chưa thẳng vì firmware chặn ở 10° → **lắp lại tay đòn**, zero 105.
- Upload, cắm 5 servo → tay tự đứng thẳng, không servo nào kêu.
- Giới hạn khớp trong URDF đặt theo số calibrate (chừa 5°). J2/J3 chỉ gập về trước được ~65°/60° do vị trí tay đòn — đủ cho việc gắp.

---

## Buổi 4 — 21/12: build ROS 2 và MoveIt mock

```bash
source /opt/ros/humble/setup.bash
cd ~/esp32-eye-in-hand-arm-ros2-humble/ros2_ws
rosdep install --from-paths src --ignore-src -y --rosdistro humble   # cài gói ROS còn thiếu
colcon build --symlink-install                                       # build 6 package
```
Terminal 1 (robot giả):
```bash
source install/setup.bash
ros2 launch arm_bringup robot.launch.py use_mock_hardware:=true
```
Terminal 2 (MoveIt + RViz):
```bash
source install/setup.bash
ros2 launch arm_moveit_config moveit.launch.py
```
- RViz → MotionPlanning → Planning → Goal State `search` / `home` / `<random valid>` → **Plan & Execute**.
- Ý nghĩa: kiểm tra cả chuỗi phần mềm (URDF, MoveIt, controller) mà chưa cần robot thật.
- Giải thích giao diện RViz: Planning (Plan/Execute, Goal State, Velocity Scaling), Joints (thanh trượt từng khớp, **phải là "goal state"**), Displays (MotionPlanning, TF: đỏ = X = phía trước).

---

## Buổi 5 — 21/12: MoveIt điều khiển tay thật

Terminal 1 (thay robot giả bằng ESP32 thật):
```bash
ros2 launch arm_bringup robot.launch.py serial_port:=/dev/ttyUSB0
```
Terminal 2: `ros2 launch arm_moveit_config moveit.launch.py` (giữ nguyên).

- Velocity / Accel. Scaling = **0.1**. Tay để gần phích 220V (dừng khẩn).
- Test: tab Joints kéo từng khớp +0.3 rad (~17°) → Plan & Execute → so với RViz. Sau đó `search`, `home`.
- Sửa: nới sai số thực thi của MoveIt (servo không có cảm biến vị trí nên góc báo về hơi lệch).
- Camera + HC-SR04 (tấm xanh) gắn **trên đỉnh khớp 5**, camera **ở phía trên** khi tay vươn ra trước → sửa URDF (`cam_side = −1`), chỉnh lại tư thế `search` = `[0, 0.6, 1.0, 0, 1.2]` để IBVS với tới vật (kiểm tra bằng mô phỏng).

---

## Buổi 6 — 21/12: jog bằng bàn phím, ghi tư thế

```bash
ros2 run arm_ibvs arm_teleop
```
| Phím | Tác dụng |
|---|---|
| `1`–`5` | chọn khớp |
| giữ `w` / `s` | quay + / − |
| `+` / `-` | tăng / giảm tốc độ |
| `o` / `c` | mở / đóng kẹp |
| `p` | in góc các khớp |

- Tư thế thả vật ghi được: `[-1.339, 0.564, 0.709, 0.0, 1.346]` → lưu vào `ibvs.yaml` (`place_pose`) và SRDF (`place`).

---

## Bảng lỗi đã gặp và cách sửa

| Hiện tượng | Nguyên nhân | Cách sửa |
|---|---|---|
| `could not open port /dev/ttyUSB0` | ESP32 đổi tên cổng sau khi cắm lại | `ls /dev/ttyUSB*`, chọn đúng cổng (hay là ttyUSB1) |
| `state: None`, `no 'S,' lines` | mở nhầm cổng | chọn cổng PlatformIO đang hiện ở thanh dưới |
| Gõ góc mà servo không nhúc nhích | góc nằm ngoài `min/max` | `widen` rồi Upload |
| `setzero` rồi `0` vẫn về chỗ cũ | chưa Upload | `q` → Upload |
| Tool báo `close to the end…` | tay đòn lắp lệch | lắp lại tay đòn (servo ở 90°) |
| Servo kêu rè, nóng | bị chặn cơ khí | rút điện ngay, dò lại hoặc lắp lại tay đòn |
| `platformio.ini` có chữ `b` thừa / "Failed to save" | file bị sửa ngoài ý muốn | Discard Changes, đóng tab chọn Don't Save, không bấm Overwrite |
| Commit báo `Author identity unknown` | chưa đặt tên Git | không cần commit lúc này |
| Task "colcon build" báo `No such file or directory` | task VS Code thiếu `-c` | chạy lệnh trực tiếp trong terminal |
| RViz báo panel MotionPlanning không load được | file `.rviz` khai báo thừa | đã sửa trong repo |
| Joints tab ghi "start state" | đang sửa tư thế bắt đầu | Displays → MotionPlanning → Planning Request: tick Query Goal State |
| Khớp 2 không chạy sau khớp 1 | MoveIt chê sai số vị trí | đã nới `allowed_start_tolerance` |

---

## Buổi 22–23/12 (đêm): camera cổ tay + YOLO

**Mục tiêu**: camera robot lên hình, calibrate, YOLO chạy mượt.

| Bước | Lệnh | Giải thích |
|---|---|---|
| Cài YOLO | `./scripts/install_yolo.sh` | ultralytics + lap (ByteTrack); ghim `numpy<2`, `setuptools<80`, `packaging>=24.2` để colcon không lỗi |
| Build | `./scripts/build.sh` | build 6 package |
| Bật camera | `./scripts/camera.sh` | tự tìm webcam Sonix theo tên by-id (không nhầm cam laptop), MJPEG 640x480 30 Hz |
| Xem ảnh | `./scripts/view_camera.sh camera` | xem ảnh nén JPEG (nhẹ, không lag) |
| Calibrate | `./scripts/calib_camera.sh` rồi `./scripts/save_calib.sh` | lắc bàn cờ 8x6 ô 25 mm đến khi X/Y/Size/Skew xanh → CALIBRATE → SAVE; kết quả fx=fy≈764, cx 319.5, cy 239.5 |
| Kiểm tra tốc độ | `./scripts/check.sh` | in RMW + tốc độ topic ảnh |
| YOLO | `./scripts/vision.sh` + `./scripts/view_camera.sh yolo` | phát hiện + bám vật, ảnh debug có khung |

**Kết quả**: camera ~18.5 Hz, YOLO 18.5 FPS, 13 ms/khung (GPU).

**Lỗi gặp & cách sửa**
| Lỗi | Nguyên nhân | Sửa |
|---|---|---|
| colcon lỗi sau khi cài YOLO | setuptools 84 / packaging cũ | ghim phiên bản, xóa `build/ install/` rồi build lại |
| Hiện cam laptop | `/dev/videoN` đổi số | camera.sh dùng tên by-id + `readlink -f` |
| `throwing char*` | chạy 2 camera cùng lúc | chỉ chạy 1 ô camera |
| Calib lệch (cx 469, cy 34) | thiếu mẫu, ước lượng tự do | calib lại với `--fix-principal-point` |
| Lag, YOLO nhận chậm | DDS gửi ảnh thô nặng, xử lý dồn hàng | CycloneDDS + topic `compressed` + chỉ xử lý khung mới nhất |
| Camera chỉ 3 Hz | YUYV không nén vượt băng thông USB của webcam | chuyển sang MJPEG 30 Hz (`PIX=yuyv2rgb` để quay lại) |

---

## Buổi 23/12 (rạng sáng): khối 10–12

### Khối 10: YOLO + ByteTrack khóa vật
| Việc | Kết quả / cách làm |
|---|---|
| Vật gắp | chai Probi **nằm** (đứng thì camera nhìn từ trên chỉ thấy nắp, YOLO không nhận) |
| ID nhảy liên tục | do **2 node `yolo_tracker`** chạy cùng lúc → `vision.sh`/`camera.sh` giờ chặn chạy lần 2 |
| Nhấc chai sang chỗ khác | ByteTrack cấp ID mới (bình thường); luật khóa: ID mới gần chỗ cũ hoặc ID mới duy nhất → khóa ngay |
| 2 chai, khung đỏ nhảy sang chai kia | luật mới: vật từng xuất hiện **cùng lúc** với vật đích không bao giờ được thay chỗ |
| Khung xám lộn xộn | ảnh debug chỉ vẽ vật gắp được (`draw_all: false`) |
| Mô hình | `yolov8s`, `conf 0.15`, `bytetrack_arm.yaml` (giữ ID ~5 s) |

### Khối 11: HC-SR04
| Vấn đề | Sửa |
|---|---|
| Luôn ra −1 | VCC đang ở 3V3 + cầu chia áp → Echo chỉ ~2.2 V; dùng 3V3 thì **nối Echo thẳng D18, bỏ điện trở** |
| Sketch test riêng chạy, firmware arm ra −1 | firmware đổi từ ngắt (interrupt) sang `pulseIn` giống sketch test |

### Khối 12: đo kích thước, tư thế search
| Việc | Kết quả |
|---|---|
| Đo | vai→khuỷu 12 cm, khuỷu→trục 5 13 cm, trục 5→đầu ngón 10 cm, bàn→trục vai 9.25 cm |
| Vùng gắp | kẹp chĩa thẳng xuống chạm bàn khi vật cách tâm đế ~20–25 cm |
| Teleop không chạy | MoveIt Servo chặn khi khớp sát giới hạn (`joint_limit_margin` 0.1 → 0.03) |
| Search | dò bằng teleop: `[0, -0.183, 1.0, 0, 1.44]` |
| `arm_cli` gõ `zero` không chạy | firmware đang HOLD sau khi tắt `robot_real.sh` → `arm_cli` tự gửi `E` |
| Trục 1 quay mạnh khi mở cổng | ESP32 khởi động lại khi mở cổng serial → firmware lưu tư thế cuối vào flash, khởi động lại tiếp tục từ đó |

---

## Buổi 23/12 (ngày): khối 13–14, gắp được chai

**Kết quả: robot tự tìm, căn, hạ xuống và kẹp được chai Probi nằm.** Quả cam đã nhận và gắp thử, còn hơi lệch, chỉnh sau.

| Lỗi gặp | Nguyên nhân | Cách sửa |
|---|---|---|
| RViz và tay thật lệch góc | servo quay nhiều hơn lệnh (khớp 2 ×1.13, khớp 3 ×1.17) | lệnh `scale` trong `arm_cli` |
| ESP32 tự khởi động lại (`BROWNOUT`) | servo và ESP32 chung đường 5 V, servo kéo dòng làm sụt áp | rút jumper, tổ ong → cột V/G cho servo, ESP32 lấy điện USB |
| APPROACH lệch dần | HC-SR04 nhìn xiên, số nhảy 0.19 → 1.1 m | tính độ sâu bằng động học + mặt bàn |
| REACH dừng giữa chừng | tính quãng đường theo thời gian, tay thật đi chậm hơn lệnh | đo quãng đường bằng động học |
| Kẹp đập bàn | khớp vai võng, lệch 2° là thấp 8 mm | `min_tool_z`, đi chậm dần 3 cm cuối |
| Robot khóa vào ngón kẹp của chính nó ("cup") | ngón kẹp luôn nằm ở góc ảnh | `ignore_boxes`, chỉ khóa loại vật cần gắp |
| Khớp 3 gập không đủ | điểm 0 servo ở 105° | gắn lại horn, điểm 0 về 35° |
| Kẹp vào cổ chai | điểm gắp lệch về phía trước | `grasp_back` |
| Trục 1 xoay vọt | gửi lệnh "đứng yên" khi MoveIt Servo đang rảnh, Servo kéo về vị trí cũ | không gửi lệnh đó; search/place đi bằng quỹ đạo mượt |
| Chạy chậm (mô phỏng ~90 s/vòng) | Servo chỉ đi ~1/4 tốc độ được lệnh | quỹ đạo + `jog_scale` → ~30 s/vòng (mô phỏng) |

---

## Số liệu hiện tại

**Calibrate servo (`config.h`)**
| Khớp | Chân | zero | dir | min–max | Tầm quay khớp |
|---|---|---|---|---|---|
| J1 đế | D13 | 88 | +1 | 0–180 | −88° … +92° |
| J2 vai | D14 | 80 | −1 | 10–170 | −90° … +70° |
| J3 khuỷu | D27 | 35 | +1 | 0–180 | −35° … +145° (URDF: −31° … +89°, gắn lại horn 23/12) |
| J4 xoay cổ tay | D26 | 85 | +1 | 0–180 | −85° … +95° |
| J5 gập cổ tay | D25 | 140 | −1 | 0–180 | −40° … +140° |
| Kẹp | D33 | 90 | −1 | 20–90 | 0° (mở) … 70° (đóng) |

**Tư thế đã lưu**: `home` = thẳng đứng · `search` = `[0, 0, 1.38, 0, 1.45]` (dò bằng teleop 23/12, sau khi gắn lại horn khớp 3) · `place` = `[-1.339, 0.639, 0.827, 0, 1.346]`.

**Kích thước đo thật (23/12)**: bàn → trục vai 92.5 mm · vai → khuỷu 120 · khuỷu → trục J5 130 · trục J5 → đầu ngón 100 · đáy tấm xanh cao hơn trục J5 9 mm · trục kẹp → camera ~45 (ước từ ảnh) · camera → tâm HC-SR04 20 mm. Vùng gắp thẳng đứng: cách đế 20–25 cm.

---

## Việc tiếp theo
1. Calibrate servo kẹp (`widen 6`, `open`, `close`).
2. ~~Camera + calibrate + YOLO~~ ✅
3. ~~HC-SR04~~ ✅ · ~~đo kích thước~~ ✅
3. HC-SR04: VCC 5 V, Echo qua 1 kΩ + 2 kΩ, kiểm tra 5–30 cm.
4. Đo các kích thước còn thiếu → sửa URDF.
5. Ghép: IBVS căn vật → tiến lại → gắp → thả → thí nghiệm → báo cáo.
