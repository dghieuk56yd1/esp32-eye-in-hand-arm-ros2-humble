#!/bin/bash
# Wrist USB camera -> /camera/image_raw, /camera/camera_info.
# Different device?  VIDEO=/dev/video2 ./scripts/camera.sh
source "$(dirname "$0")/_env.sh"
if [ -n "$VIDEO" ]; then
  ros2 run usb_cam usb_cam_node_exe --ros-args \
    --params-file "$REPO/ros2_ws/src/arm_bringup/config/camera.yaml" -p video_device:="$VIDEO" \
    -r image_raw:=/camera/image_raw -r camera_info:=/camera/camera_info -r __node:=wrist_camera
else
  ros2 launch arm_bringup camera.launch.py
fi
