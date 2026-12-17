# Robot arm eye-in-hand gắp vật — Research & Plan

Deadline: **31/12/2026** (còn ~14 ngày từ 17/12).

## 1. Paper tham chiếu

- **Title:** *Manipulator Control Using CSRT Algorithm in Image-Based Visual Servoing Technique and ROS 2 Tools* — Khan, Nahiyan, Rahman, Anik, Islam — Journal of Robotics, 2026. DOI `10.1155/joro/9230273` (open access).
- **Đã xác nhận (từ abstract/snippet):**
  - IBVS (Image-Based Visual Servoing), camera gắn trên tay (eye-in-hand).
  - Tracker: **OpenCV CSRT** → định vị object trong ảnh.
  - **ROS 2 + MoveIt Servo** cho Cartesian control realtime.
  - Thí nghiệm với cube, cylinder, sphere, irregular object; tracker giữ lock khi đổi sáng vừa phải và bị che khuất.
- **Từ bản PDF đầy đủ (đã đọc 17/12):**
  - Arm 5-DOF in 3D PLA; **MG996R** cho 3 khớp dưới, **SG90** cho cổ tay + gripper; ESP32 phát PWM; nguồn DC ổn áp.
  - Camera: **ESP32-CAM** (IP camera qua Wi-Fi); ESP32 nhận joint state qua Wi-Fi (web server, JSON/TCP). Đề tài này dùng USB camera + serial.
  - DH (Table 1): d1 = 92.5 mm (đế 60 + 32.5), a2 = 112.5, a3 = 88, d4 = 25.5 (α4 = π/2), d5 = 61; tầm với ~280 mm. Camera/sonar lệch 30 mm khỏi trục kẹp.
  - IBVS: s = (u, v), Z lấy từ sonar, v_c = −λ L_s⁺(u, v, Z) e, q̇ = J⁻¹ v_c qua MoveIt Servo; joystick (joy) để chỉnh tay.
  - Sonar đặt sau ngón kẹp 7–10 cm; kẹp khi Z ≈ 10–12 cm. Sai số sonar trung bình 1.2 cm ở 5–30 cm, RMSE ~1.5 cm ở 5–15 cm; nhiễu khi < 5 cm.
  - Tracker: so sánh CSRT/KCF/MOSSE/MedianFlow, vật quay 30 rpm; CSRT giữ track 100 %, ~21 FPS.
  - Latency: camera 20 ms, tracking 27.5 ms, ROS 2 7.3 ms → ~36 Hz.
  - Kết quả: 40 lần gắp, **80 %** (cube 9/10, trụ 8/10, cầu 8/10, vật không đều 7/10); rise time 4.5 s, settling 5.3 s, sai số xác lập ≈ 0.
  - Vật thử: 3–5 cm. Hạn chế: vật quay > 30 rpm, che khuất nhiều, mặt bóng/phẳng làm sonar sai.

### Khác biệt đề tài này so với paper
| | Paper | Đề tài |
|---|---|---|
| Detect / track | CSRT (phải chọn ROI tay) | **YOLO + ByteTrack** (tự detect, ID ổn định) |
| Control | IBVS + MoveIt Servo | giữ nguyên |
| Depth | (kiểm tra trong PDF) | **HC-SR04** đo Z |

## 2. Phần cứng (từ ảnh)

| Thành phần | Nhận định | Ghi chú |
|---|---|---|
| MCU | ESP32 DevKit (WROOM) + expansion board | micro-ROS hoặc serial |
| Servo driver | **Không dùng PCA9685** — PWM trực tiếp từ GPIO ESP32 (LEDC) | GPIO 13,14,27,26,25,33 |
| Servo | 5 khớp + gripper: **3 × MG996R** (đế, vai, khuỷu) + **3 × MG90S** (gập cổ tay, xoay cổ tay, kẹp) — giống paper | không có feedback vị trí |
| Camera | USB camera module (wide/fisheye) | đang gắn trên tấm bìa, **chưa gắn lên end-effector** |
| Depth | HC-SR04 ultrasonic | Echo 5V → **chia áp xuống 3.3V** trước khi vào ESP32 |
| Nguồn | SMPS ~240W, 5 V | cấp thẳng rail 5 V của board ESP32 cho servo; **GND chung** |

Cần kiểm tra:
- Arm **5 khớp** → không đặt được pose 6D tuỳ ý; MoveIt Servo TwistStamped 6D sẽ hay báo singularity/drift → dùng **JointJog** hoặc chỉ ra lệnh các trục mà arm làm được (xem mục 4). Gripper là joint/controller riêng (`gripper_controller`), không nằm trong planning group `arm`.
- Điện áp SMPS (5V/6V hợp với MG996R; 12V **không** được cấp thẳng cho servo).
- Đo chiều dài link (mm) để viết URDF.

## 3. Kiến trúc đề xuất (ROS 2 Humble)

```
[USB cam] → usb_cam / v4l2_camera → /image_raw
                    │
          yolo_bytetrack_node (ultralytics: model.track(tracker="bytetrack.yaml"))
                    │  /target (u, v, bbox, id)
          ibvs_node  ← /ultrasonic/range (Z)
                    │  TwistStamped hoặc JointJog
          MoveIt Servo (servo_node)
                    │  /arm_controller/joint_trajectory hoặc forward_position_controller
          ros2_control  ── hardware_interface (serial/micro-ROS) ──► ESP32 ──GPIO PWM──► servos
                                                                  ESP32 ──► HC-SR04 → /ultrasonic/range
          RViz2: robot model + camera image + target marker
```

Hai lựa chọn link PC ↔ ESP32:
1. **micro-ROS (khuyên dùng nếu đã quen, như repo AMR):** ESP32 subscribe `/joint_commands` (Float64MultiArray), publish `/ultrasonic/range` (sensor_msgs/Range). PC dùng `topic_based_ros2_control` hoặc tự viết hardware interface đọc/ghi topic.
2. **Serial custom:** `hardware_interface::SystemInterface` gửi chuỗi `J,a1,a2,...\n`. Đơn giản, latency thấp, dễ debug.

Servo không có encoder → hardware interface **echo lệnh làm state** (state = command).

## 4. Thuật toán

### Detect + track
- `yolov8n`/`yolo11n` (CPU vẫn ~15–30 FPS ở 640px; fine-tune trên vật cần gắp nếu class COCO không có).
- ByteTrack có sẵn trong ultralytics → chọn track ID mục tiêu (ID đầu tiên/gần tâm nhất), giữ lock khi detect rớt vài frame.

### IBVS (point feature)
- Error: `e = (u - u*, v - v*)` (u*, v* = tâm ảnh hoặc offset gripper).
- Control: `v_c = -λ · L⁺ · e`, với L là interaction matrix của điểm, cần `Z` (ultrasonic) và intrinsics (fx, fy, cx, cy từ `camera_calibration`).
- Bản đơn giản hoá, phù hợp arm 4–5 DOF và hạn deadline:
  - `Δbase_yaw  ∝ -(u - u*)`
  - `Δwrist/shoulder pitch ∝ -(v - v*)`
  - Khi |e| < ngưỡng → tiến theo trục camera Z đến khi `Z_ultrasonic < d_grip` → đóng gripper → nâng → đặt vào vị trí drop.
  - Với 5 khớp: gửi **JointJog** tới MoveIt Servo (base yaw theo lỗi u; shoulder/elbow/wrist pitch theo lỗi v và Z), MoveIt Servo vẫn lo collision check, joint limit, smoothing.
  - Phương án 2: TwistStamped nhưng chỉ dùng (vx, vy, vz) trong `base_link` + giữ gripper hướng xuống bằng wrist pitch (bài toán 4D: x, y, z, pitch — giống arm kiểu 5-DOF top-down grasp). MoveIt cần IK solver hỗ trợ position-only (vd. `bio_ik` / `pick_ik` với `position_only_ik`) cho bước plan đến pre-grasp.

### State machine
`SEARCH (quét base) → TRACK/ALIGN (IBVS) → APPROACH (Z giảm) → GRASP → LIFT → PLACE → HOME`

### Calibration
- Camera intrinsics: `ros2 run camera_calibration cameracalibrator` với checkerboard.
- Hand-eye (camera → tool0): đo từ thiết kế/đo tay rồi đưa vào URDF làm static joint; nâng cao: `easy_handeye2` + ArUco.
- Servo: map góc ↔ pulse (thường 500–2500 µs), offset zero từng joint, giới hạn góc trong URDF.

## 5. Package ROS 2 cần

`moveit` (setup assistant, moveit_servo), `ros2_control`, `ros2_controllers`, `usb_cam` hoặc `v4l2_camera`, `camera_calibration`, `cv_bridge`, `vision_msgs`, `ultralytics` (pip), `micro_ros_agent` (nếu dùng micro-ROS).

## 6. Kế hoạch 14 ngày

| Ngày | Việc |
|---|---|
| 17–18/12 | Đọc full paper; đếm DOF, đo link; gắn camera + HC-SR04 lên gripper; nối dây, GND chung |
| 19–20/12 | URDF + RViz; MoveIt Setup Assistant; firmware ESP32 (servo PWM + HC-SR04) |
| 21–22/12 | hardware_interface + ros2_control; chạy MoveIt plan/execute trên robot thật |
| 23/12 | Bật MoveIt Servo, test jog bằng keyboard/joystick |
| 24–25/12 | Camera calibration; node YOLO + ByteTrack, publish /target |
| 26–28/12 | ibvs_node + state machine; tune λ, ngưỡng; gắp vật thật |
| 29–30/12 | Thí nghiệm (cube/cylinder/…: success rate, error pixel, thời gian), quay video |
| 31/12 | Báo cáo, README, slide |

## 7. Rủi ro chính
- Arm 5 khớp → TwistStamped 6D không khả thi → dùng JointJog hoặc twist 3D + position-only IK (`pick_ik`); KDL mặc định sẽ fail với 5-DOF khi yêu cầu full pose.
- HC-SR04 nhiễu, vùng mù < 2 cm, chùm rộng → lọc median, chỉ tin khi target ở gần tâm ảnh.
- Servo hobby rung/deadband → giảm gain, rate limit, lọc lệnh.
- Sụt áp khi nhiều servo tải → tụ lớn ở rail 5 V servo, dây nguồn đủ tiết diện.
- Camera fisheye → bắt buộc calibration/undistort.

## Nguồn tham khảo
- Paper: https://onlinelibrary.wiley.com/doi/10.1155/joro/9230273
- MoveIt Servo: https://index.ros.org/p/moveit_servo
- PCA9685 ros2_control (Raspberry Pi, tham khảo cấu trúc): https://discourse.openrobotics.org/t/ros2-control-hardware-interface-for-adafruit-16-channel-pwm-servo-bonnet-for-raspberry-pi-pca9685/31772
- micro-ROS + ESP32 + PCA9685 (Foxy): https://github.com/MaxPett/Micro-ROS_Servo
- Serial hardware interface Humble: https://github.com/grzesiek2201/servobot_pico_driver
- Ví dụ arm ESP32 + PCA9685 + wrist cam + YOLO: https://github.com/eyadali05/AEC-robotic-arm
- IBVS ROS 2 4-DOF dùng YOLO (thesis): https://academica-e.unavarra.es/entities/publication/479d375e-4d16-4dad-a374-ea9b477269ec
