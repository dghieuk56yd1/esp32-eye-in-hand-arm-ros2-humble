# Kế hoạch theo buổi (cập nhật 20/12/2026)

Dự án chia 2 phần làm song song, ghép lại ở cuối:

| Phần | Nội dung | Cần camera trên tay? |
|---|---|---|
| **A. Cánh tay** | servo, calibrate, URDF, ros2_control, MoveIt, MoveIt Servo, gắp theo tư thế đặt sẵn | Không |
| **B. Camera + độ sâu** | camera USB, calibrate camera, YOLO + ByteTrack, HC-SR04 | Không (test trên bàn trước) |
| **C. Ghép** | gắn camera + HC-SR04 lên tay, IBVS, gắp tự động, thí nghiệm | Có |

## Tăng tốc 22–23/12 (cập nhật)

Phần A (cánh tay) đã xong 21/12. Hai ngày này làm phần B + C:

| Khối | Ngày | Việc | Script | Xong khi |
|---|---|---|---|---|
| 7 | 22/12 | Cài YOLO (chạy nền) + build | `install_yolo.sh`, `build.sh` | `ultralytics ... numpy 1.x` |
| 8 | 22/12 | Calibrate servo kẹp | task `arm_cli`: `widen 6`, `open`, `close` | `gripper saved` |
| 9 | 22/12 | Camera + calibrate bàn cờ | `camera.sh`, `view_camera.sh`, `calib_camera.sh`, `save_calib.sh` | có `wrist_camera.yaml` thật |
| 10 | 22/12 | YOLO + ByteTrack | `vision.sh`, `view_camera.sh /vision/debug_image` | khung đỏ bám đúng vật, ≥ 10 FPS |
| 11 | 22/12 | HC-SR04 (5 V + chia áp) | `robot_real.sh`, `range.sh` | đo đúng 5–30 cm |
| 12 | 22/12 | Đo kích thước → URDF | — | gửi 6 số đo |
| 13 | 23/12 | IBVS ALIGN | `ALIGN_ONLY=1 ibvs.sh` | vật về tâm ảnh, không dao động |
| 14 | 23/12 | APPROACH + gắp | `ibvs.sh` | gắp ≥ 6/10 |
| 15 | 23/12 | Pick & place đầy đủ + quay video | `ibvs.sh` | 5 vòng liên tục |

Sau 23/12: thí nghiệm (24–26), báo cáo + slide (27–29), dự phòng (30–31).

| Mốc | Ngày | Phần | Mục tiêu |
|---|---|---|---|
| A1 | 20/12 | A | Calibrate 6 servo (vị trí 0, chiều +, tầm kẹp) bằng `arm_cli` |
| A2 | 20–21/12 | A | colcon build, MoveIt mock, RViz khớp robot thật |
| A3 | 21–22/12 | A | MoveIt plan/execute + MoveIt Servo jog trên robot thật; chọn search/place pose |
| A4 | 23/12 | A | Gắp theo tư thế đặt sẵn (không camera) — demo dự phòng |
| B1 | song song | B | Camera USB trên bàn: usb_cam, calibrate bằng bàn cờ (`docs/checkerboard_8x6_25mm.svg`) |
| B2 | song song | B | YOLO + ByteTrack trên ảnh camera, chọn vật COCO |
| B3 | song song | B | HC-SR04: sửa nguồn 5 V + chia áp, đo 5–30 cm |
| C1 | 24/12 | C | Gắn camera + HC-SR04 lên tay, đo offset → URDF |
| C2 | 25–26/12 | C | IBVS ALIGN → APPROACH → gắp |
| C3 | 27/12 | C | Pick & place đầy đủ |
| C4 | 28/12 | C | Thí nghiệm, số liệu |
| — | 29–31/12 | | Báo cáo, video, dự phòng |

Chi tiết từng bước của các buổi cũ bên dưới vẫn dùng được (B1–B4 ≈ phần A, B5–B6 ≈ phần B, B7–B10 ≈ phần C).

---|---|---|
| B1 | 18/12 | Đấu nối, nạp firmware, set zero servo |
| B2 | 19/12 | Calibrate servo + đo link → URDF khớp robot thật |
| B3 | 20/12 | ros2_control + MoveIt plan/execute trên robot thật |
| B4 | 21/12 | MoveIt Servo: jog, chọn search/place pose |
| B5 | 22/12 | Camera + HC-SR04 trên gripper, calibrate camera |
| B6 | 23/12 | YOLO + ByteTrack (+ fine-tune nếu cần) |
| B7 | 24/12 | IBVS bước ALIGN (căn tâm) |
| B8 | 25–26/12 | APPROACH + REACH + gắp |
| B9 | 27/12 | Vòng pick & place đầy đủ, xử lý lỗi |
| B10 | 28/12 | Thí nghiệm, lấy số liệu |
| B11 | 29/12 | Báo cáo + video |
| B12 | 30–31/12 | Dự phòng, slide, chốt repo |

---

## B1 — Đấu nối + firmware
- [ ] Đo điện áp SMPS (4.8–6 V), cắm 5 V vào rail servo; tụ 470–1000 µF; GND chung.
- [ ] Đấu 6 MG90S: GPIO 13/14/27/26/25/33. HC-SR04: TRIG 4, ECHO 18 qua chia áp 1k/2k.
- [ ] **Tháo horn servo**, `pio run -d firmware/esp32_arm_controller -t upload`.
- [ ] `pio device monitor -b 115200`: thấy `S,...` và `R,...`; đưa tay trước HC-SR04 thấy số thay đổi.
- [ ] Gửi `J,0,0,0,0,0,0` → lắp horn sao cho tay **thẳng đứng**.

**Xong:** tay đứng thẳng ở lệnh 0, ESP32 không reset khi tất cả servo chạy.

## B2 — Calibrate servo + URDF
- [ ] Từng khớp: `J,0.3,...` → quay đúng chiều RViz? sai thì `dir = -1`.
- [ ] Tìm `min_deg/max_deg` không va chạm; gripper: góc mở / kẹp → `gripper_open/closed`.
- [ ] Chỉnh `zero_deg` nếu tay chưa thẳng tuyệt đối.
- [ ] Đo (mm): base→shoulder, shoulder→elbow, elbow→wrist, wrist pitch→wrist roll, wrist→đầu ngón; vị trí camera & HC-SR04 so với link5 → sửa `arm.urdf.xacro`.
- [ ] `ros2 launch arm_description display.launch.py` — kéo slider, so sánh với tay thật.

**Xong:** robot ảo và robot thật cùng tư thế ở ≥ 3 cấu hình.

## B3 — ros2_control + MoveIt
- [ ] Chạy mock trước: `robot.launch.py use_mock_hardware:=true` + `moveit.launch.py`, plan/execute trong RViz.
- [ ] Robot thật: `robot.launch.py serial_port:=/dev/ttyUSB0` (`sudo usermod -aG dialout $USER`).
- [ ] `ros2 control list_controllers` → 3 controller `active`.
- [ ] Plan/execute vài goal nhỏ, velocity scaling 0.1–0.3.
- [ ] Gripper: `ros2 topic pub --once /gripper_controller/commands std_msgs/msg/Float64MultiArray "{data: [1.0]}"`.

**Xong:** MoveIt điều khiển robot thật, không giật, không va chạm.

## B4 — MoveIt Servo
- [ ] `ros2 service call /servo_node/start_servo std_srvs/srv/Trigger`.
- [ ] Jog từng khớp bằng `JointJog` (xem README); xem `/servo_node/status`.
- [ ] Tune `scale.joint`, `max_speed_dps` (firmware) cho mượt, không rung.
- [ ] Chọn và ghi `search_pose` (camera nhìn xuống bàn, wrist không thẳng hàng) và `place_pose` vào `ibvs.yaml`.

**Xong:** jog mượt, có 2 pose đã kiểm chứng.

## B5 — Camera + HC-SR04
- [ ] Gắn camera + HC-SR04 chắc chắn trên gripper, cùng hướng ngón kẹp; cập nhật `cam_x`, `cam_z` trong URDF.
- [ ] `ros2 launch arm_bringup camera.launch.py`, `rqt_image_view`.
- [ ] Calibrate: `ros2 run camera_calibration cameracalibrator --size 8x6 --square 0.025 image:=/camera/image_raw camera:=/camera` → `wrist_camera.yaml`.
- [ ] RViz: hiển thị `/ultrasonic/range`; đo thước so với giá trị (sai < 1 cm ở 5–30 cm).

**Xong:** có intrinsics thật, range đúng.

## B6 — YOLO + ByteTrack
- [ ] `pip install -r requirements.txt`, chạy `yolo_tracker`, xem `/vision/debug_image`.
- [ ] Chọn vật gắp (nhẹ < 50 g, cỡ vừa ngón). Nếu là class COCO → đặt `target_classes`.
- [ ] Nếu không có trong COCO: chụp ~200 ảnh từ camera tay, label (Roboflow/CVAT), `yolo train model=yolov8n.pt data=... epochs=50 imgsz=640` → `model: best.pt`.
- [ ] Kiểm tra: FPS ≥ 10, ID không đổi khi di chuyển vật / che một phần.

**Xong:** `/vision/target` ổn định.

## B7 — IBVS ALIGN
- [ ] Chạy `full_system.launch.py`, giữ ở ALIGN: `ros2 param set /ibvs_node align_cycles 100000`.
- [ ] Di chuyển vật bằng tay → tay robot bám, vật về tâm ảnh.
- [ ] Tune `gain` (0.3 → 1.0), `damping`, `max_joint_vel`; dao động → giảm gain.
- [ ] `ros2 topic echo /ibvs/state`.

**Xong:** căn tâm < 3 s, sai số < `align_tol`, không dao động.

## B8 — APPROACH + gắp
- [ ] Trả `align_cycles: 10`. Đặt vật đứng yên trên bàn.
- [ ] Đo `grasp_depth` (HC-SR04 khi vật nằm ngay trước ngón) và `target_offset_px` (pixel tâm vật khi nằm giữa 2 ngón).
- [ ] Tune `reach_distance`, `reach_speed`, `gripper_closed`.
- [ ] Test 10 lần gắp, ghi lỗi.

**Xong:** gắp được ≥ 6/10.

## B9 — Pick & place đầy đủ
- [ ] LIFT → PLACE → RELEASE → quay lại SEARCH.
- [ ] Mất target giữa chừng, 2 vật cùng lúc, đổi ánh sáng.
- [ ] Đặt vật ở nhiều vị trí khác nhau trong vùng làm việc.

**Xong:** chạy liên tục 5 vòng không can thiệp.

## B10 — Thí nghiệm
- [ ] 4 loại vật (vd. khối hộp, trụ, cầu, vật không đều) × 10 lần.
- [ ] Ghi: thành công/thất bại, thời gian mỗi lần, sai số pixel cuối ALIGN, FPS.
- [ ] `ros2 bag record /vision/target /ibvs/state /joint_states /ultrasonic/range` → vẽ đồ thị sai số hội tụ.

**Xong:** bảng kết quả + 2–3 đồ thị.

## B11 — Báo cáo + video
- [ ] Kiến trúc, phần cứng, IBVS (công thức, Jacobian), so sánh với paper (CSRT vs YOLO+ByteTrack).
- [ ] Kết quả, hạn chế (MG90S yếu, servo không feedback, HC-SR04 nhiễu), hướng phát triển.
- [ ] Quay video demo (màn hình RViz + robot thật).

## B12 — Dự phòng / chốt
- [ ] Bù phần trễ, slide, cập nhật README + số liệu, tag `v1.0`.
