#!/bin/bash
# Real arm over USB.   ./scripts/robot_real.sh            (default /dev/ttyUSB0)
#                      PORT=/dev/ttyUSB1 ./scripts/robot_real.sh
source "$(dirname "$0")/_env.sh"
ros2 launch arm_bringup robot.launch.py serial_port:="$PORT"
