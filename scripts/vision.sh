#!/bin/bash
# YOLO + ByteTrack on the camera image (needs camera.sh). View: ./scripts/view_camera.sh yolo
source "$(dirname "$0")/_env.sh"
# Faster, less accurate model:  MODEL=yolov8n.pt ./scripts/vision.sh
ros2 run arm_vision yolo_tracker --ros-args --params-file "$REPO/ros2_ws/src/arm_vision/config/vision.yaml" \
  ${MODEL:+-p model:=$MODEL}
