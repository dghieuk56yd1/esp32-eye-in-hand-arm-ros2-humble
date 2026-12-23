#!/bin/bash
# IBVS state machine (needs robot_real.sh + moveit.sh + camera.sh + vision.sh).
#   ALIGN only (safe first test):  ALIGN_ONLY=1 ./scripts/ibvs.sh
#   whole sequence, gripper never closes (until it is calibrated):  NO_GRIP=1 ./scripts/ibvs.sh
#   gripper stops higher / lower above the table (m):  MIN_Z=0.025 ./scripts/ibvs.sh
#   stay down after REACH (10 min, Ctrl+C to end) to look and measure:  HOLD=1 NO_GRIP=1 ./scripts/ibvs.sh
source "$(dirname "$0")/_env.sh"
extra=()
[ -n "$ALIGN_ONLY" ] && extra=(-p align_cycles:=1000000)
[ -n "$NO_GRIP" ] && extra+=(-p gripper_closed:=0.0)
[ -n "$MIN_Z" ] && extra+=(-p "min_tool_z:=$MIN_Z")
[ -n "$HOLD" ] && extra+=(-p gripper_wait:=600.0)
ros2 run arm_ibvs ibvs_node --ros-args --params-file "$REPO/ros2_ws/src/arm_ibvs/config/ibvs.yaml" "${extra[@]}"
