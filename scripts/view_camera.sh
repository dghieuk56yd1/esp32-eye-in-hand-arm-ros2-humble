#!/bin/bash
# Show an image topic (default camera; ./scripts/view_camera.sh /vision/debug_image for YOLO).
source "$(dirname "$0")/_env.sh"
ros2 run rqt_image_view rqt_image_view "${1:-/camera/image_raw}"
