#!/bin/bash
# Wrist USB camera -> /camera/image_raw, /camera/camera_info.
# The /dev/videoN number can change; we look the wrist webcam up by its stable by-id name
# and pass the real device (usb_cam cannot follow the by-id symlink itself).
# Override:  VIDEO=/dev/video2 ./scripts/camera.sh
source "$(dirname "$0")/_env.sh"
BYID="${CAM_BYID:-/dev/v4l/by-id/usb-Sonix_Technology_Co.__Ltd._Webcam_Webcam-video-index0}"
if [ -z "$VIDEO" ]; then
  if [ -e "$BYID" ]; then
    VIDEO="$(readlink -f "$BYID")"
  else
    echo "!! wrist camera not found at $BYID (unplugged?). Devices:"; v4l2-ctl --list-devices 2>/dev/null || ls /dev/video*
    exit 1
  fi
fi
echo "wrist camera: $VIDEO"
# Keep the frame rate in dim light: stop auto-exposure from lowering the fps
# (the control name differs between kernels; unknown ones are ignored).
if command -v v4l2-ctl >/dev/null; then
  v4l2-ctl -d "$VIDEO" -c exposure_dynamic_framerate=0 2>/dev/null
  v4l2-ctl -d "$VIDEO" -c exposure_auto_priority=0 2>/dev/null
fi
ros2 run usb_cam usb_cam_node_exe --ros-args -r __node:=wrist_camera \
  --params-file "$REPO/ros2_ws/src/arm_bringup/config/camera.yaml" -p video_device:="$VIDEO" \
  -r image_raw:=/camera/image_raw -r camera_info:=/camera/camera_info \
  -r image_raw/compressed:=/camera/image_raw/compressed \
  -r image_raw/compressedDepth:=/camera/image_raw/compressedDepth \
  -r image_raw/theora:=/camera/image_raw/theora
