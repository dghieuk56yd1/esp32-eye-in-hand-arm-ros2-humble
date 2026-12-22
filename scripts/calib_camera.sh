#!/bin/bash
# Camera intrinsics with the printed checkerboard (9x7 squares = 8x6 inner corners, 25 mm).
# Move the board around until X, Y, Size, Skew bars are green -> CALIBRATE -> SAVE -> COMMIT.
# Result: /tmp/calibrationdata.tar.gz (ost.yaml inside) -> copy to ros2_ws/src/arm_bringup/config/wrist_camera.yaml
source "$(dirname "$0")/_env.sh"
ros2 run camera_calibration cameracalibrator --size 8x6 --square 0.025 \
  --ros-args -r image:=/camera/image_raw -p camera:=/camera
