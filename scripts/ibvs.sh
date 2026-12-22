#!/bin/bash
# IBVS state machine (needs robot_real.sh + moveit.sh + camera.sh + vision.sh).
#   ALIGN only (safe first test):  ALIGN_ONLY=1 ./scripts/ibvs.sh
source "$(dirname "$0")/_env.sh"
extra=()
[ -n "$ALIGN_ONLY" ] && extra=(-p align_cycles:=1000000)
ros2 run arm_ibvs ibvs_node --ros-args --params-file "$REPO/ros2_ws/src/arm_ibvs/config/ibvs.yaml" "${extra[@]}"
