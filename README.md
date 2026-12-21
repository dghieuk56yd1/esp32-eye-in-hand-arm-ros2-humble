# esp32-eye-in-hand-arm-ros2-humble

Cánh tay robot **5 khớp + gripper**, camera **eye-in-hand**, gắp vật bằng **IBVS** (Image-Based Visual Servoing).
ROS 2 Humble · MoveIt 2 + **MoveIt Servo** · RViz2 · **YOLO + ByteTrack** · ESP32 (PWM trực tiếp, không PCA9685) · HC-SR04.

Tham chiếu: *Manipulator Control Using CSRT Algorithm in Image-Based Visual Servoing Technique and ROS 2 Tools*,
Journal of Robotics 2026, DOI [10.1155/joro/9230273](https://onlinelibrary.wiley.com/doi/10.1155/joro/9230273).
Khác paper: thay CSRT bằng YOLO + ByteTrack (tự detect, giữ track ID); dùng HC-SR04 để đo độ sâu Z.
Chi tiết nghiên cứu: [docs/research.md](docs/research.md) · Kế hoạch theo buổi: [docs/plan.md](docs/plan.md) · Nhật ký: [docs/nhat_ky.md](docs/nhat_ky.md).

## Kiến trúc

```
USB cam ─► usb_cam ─► /camera/image_raw ─► arm_vision/yolo_tracker (YOLO + ByteTrack)
                                              │ /vision/target (Detection2D, id = track id)
HC-SR04 ─► ESP32 ─serial─► arm_hardware ─► /ultrasonic/range
                                              ▼
                               arm_ibvs/ibvs_node  (IBVS + state machine)
                                              │ control_msgs/JointJog
                                              ▼
                               moveit_servo/servo_node ─► /arm_controller/joint_trajectory
                                              ▼
              ros2_control: JointTrajectoryController + ForwardCommandController (gripper)
                                              ▼
              arm_hardware/ArmSerialHardware ─serial "J,q1..q6"─► ESP32 ─GPIO PWM─► 6 servo
```

| Package | Nội dung |
|---|---|
| `firmware/esp32_arm_controller` | PlatformIO: servo PWM trực tiếp từ GPIO (ESP32Servo/LEDC, rate limit), HC-SR04 (interrupt, median 3), giao thức serial ASCII |
| `arm_description` | URDF/xacro 5 khớp + gripper, camera + ultrasonic gắn trên tay, `ros2_control` (real / mock) |
| `arm_hardware` | Plugin `hardware_interface::SystemInterface` qua serial; publish `/ultrasonic/range` |
| `arm_bringup` | `controllers.yaml`, launch robot / camera / full system |
| `arm_moveit_config` | SRDF, `pick_ik` position-only, OMPL, `servo.yaml`, RViz config |
| `arm_vision` | Node YOLO + ByteTrack (ultralytics), khoá 1 target theo track ID |
| `arm_ibvs` | IBVS điểm + độ sâu, Jacobian camera từ URDF, state machine gắp/thả |

### Tại sao JointJog chứ không phải Twist 6D
Arm chỉ có 5 khớp nên không bám được twist 6D tuỳ ý (Servo sẽ báo singularity/drift).
`arm_ibvs` tự tính:

```
s = [x, y, Z]   e = s - s*
q̇ = -λ (W · L(s) · J_cam)⁺ · W · e      (pseudo-inverse có damping)
```
- `L`: interaction matrix của điểm (Chaumette & Hutchinson) + hàng độ sâu.
- `J_cam`: Jacobian của `camera_optical_frame` (tính từ `/robot_description`).
- `W = diag(1,1,0)` khi ALIGN, `diag(1,1,1)` khi APPROACH.
- Kết quả gửi vào MoveIt Servo dạng **JointJog** ⇒ vẫn có collision check, joint limit, smoothing.

Test `arm_ibvs/test/test_ibvs.py` mô phỏng vòng kín và kiểm tra hội tụ.

State machine: `SEARCH_GOTO → SEARCH_SWEEP → ALIGN → APPROACH → REACH → GRASP → LIFT → PLACE → RELEASE → SEARCH_GOTO`.

## Phần cứng & nối dây

| ESP32 | Tới |
|---|---|
| GPIO13 | servo J1 base yaw (signal) |
| GPIO14 | servo J2 shoulder |
| GPIO27 | servo J3 elbow |
| GPIO26 | servo J4 wrist pitch |
| GPIO25 | servo J5 wrist roll |
| GPIO33 | servo gripper |
| GPIO4 | HC-SR04 TRIG |
| GPIO18 | HC-SR04 ECHO **qua cầu chia áp** (1 kΩ / 2 kΩ) |
| USB | PC (`/dev/ttyUSB0`) |

- Không dùng PCA9685: dây tín hiệu servo cắm thẳng GPIO, đổi chân trong `firmware/.../include/config.h`.
- Nguồn 5 V (SMPS) cấp vào hàng V/G của board mở rộng ESP32 → nuôi cả servo và ESP32 (qua VIN/5V). **Không** cấp servo từ cổng USB hoặc chân 3V3.
- Servo: **3 × MG996R** (J1 đế, J2 vai, J3 khuỷu) + **3 × MG90S** (J4, J5, gripper). Dây nâu = GND, đỏ = 5V, cam = signal. Dòng kẹt: MG996R ~2.5 A/con, MG90S ~0.7 A/con → đỉnh ~10 A: dùng nguồn tổ ong 5 V ≥ 10 A, **không chạy MG996R bằng USB laptop**; dây nguồn to hoặc 2 dây dupont song song cho mỗi cực → dây nguồn to, đi thẳng từ SMPS vào rail servo; tụ ≥ 1000 µF sát rail; nếu ESP32 reset (brownout) khi servo chạy thì tách nguồn ESP32 (USB) khỏi rail servo, chỉ giữ **GND chung**.
- Tín hiệu 3.3 V từ ESP32 đủ cho hầu hết servo hobby.
- Camera + HC-SR04 gắn trên gripper, cùng hướng với ngón kẹp.

## Cài đặt (Ubuntu 22.04 + ROS 2 Humble)

```bash
git clone https://github.com/duonghieuk56yd1-ai/esp32-eye-in-hand-arm-ros2-humble.git
cd esp32-eye-in-hand-arm-ros2-humble
pip install -r requirements.txt

cd ros2_ws
rosdep install --from-paths src --ignore-src -y
colcon build --symlink-install
source install/setup.bash
```

Firmware:
```bash
pip install platformio
pio run -d firmware/esp32_arm_controller -t upload
pio device monitor -b 115200     # thấy dòng "S,..." và "R,..." là OK; gõ "J,0,0,0,0,0,0" để test
```

## Chạy

```bash
# 1) Thử không có phần cứng (mock) — kiểm tra URDF, MoveIt, Servo
ros2 launch arm_bringup robot.launch.py use_mock_hardware:=true
ros2 launch arm_moveit_config moveit.launch.py

# 2) Robot thật
ros2 launch arm_bringup robot.launch.py serial_port:=/dev/ttyUSB0
ros2 launch arm_moveit_config moveit.launch.py

# 3) Toàn bộ hệ thống (robot + MoveIt + camera + YOLO + IBVS)
ros2 launch arm_bringup full_system.launch.py serial_port:=/dev/ttyUSB0
```

Lệnh hữu ích:
```bash
ros2 service call /servo_node/start_servo std_srvs/srv/Trigger
ros2 topic pub -r 30 /servo_node/delta_joint_cmds control_msgs/msg/JointJog \
  "{joint_names: [joint1], velocities: [0.3]}"           # jog thử base
ros2 topic pub --once /gripper_controller/commands std_msgs/msg/Float64MultiArray "{data: [1.0]}"
ros2 service call /ibvs_node/stop std_srvs/srv/Trigger
ros2 service call /ibvs_node/start std_srvs/srv/Trigger
ros2 service call /yolo_tracker/reset_lock std_srvs/srv/Trigger
ros2 topic echo /ibvs/state
```

## Calibration (bắt buộc trước khi gắp thật)

1. **Kích thước link** — đo và sửa các `xacro:property` trong `arm_description/urdf/arm.urdf.xacro`.
2. **Servo** — mỗi khớp: chỉnh `zero_deg` (góc servo khi khớp = 0 rad, tư thế tay thẳng đứng), `dir`, `min/max_deg` trong `config.h`. Kiểm tra trong RViz rằng robot ảo và robot thật cùng tư thế.
3. **Camera intrinsics** —
   `ros2 run camera_calibration cameracalibrator --size 8x6 --square 0.025 image:=/camera/image_raw camera:=/camera`
   rồi chép kết quả vào `arm_bringup/config/wrist_camera.yaml`.
4. **Hand-eye** — đo offset camera so với `link5` (`cam_x`, `cam_z`) trong URDF. Nâng cao: `easy_handeye2` + ArUco.
5. **IBVS** — `target_offset_px` (vị trí pixel của vật khi nằm giữa 2 ngón), `grasp_depth`, `reach_distance`, `search_pose`, `place_pose` trong `arm_ibvs/config/ibvs.yaml`.

## Việc còn lại
- [ ] Đo link thật, cập nhật URDF (hiện là số giả định)
- [ ] Calibrate servo, camera
- [ ] Fine-tune YOLO cho vật cần gắp (nếu không có trong COCO)
- [ ] Tune gain IBVS trên robot thật; đo success rate / sai số cho báo cáo
