#!/bin/bash
source "$(dirname "$(readlink -f "$0")")/pi_common.sh"
echo "Checks the distance sensor + gyro (robot_vision.ino v8). Wheels do not move. Q = quit"
python3 sensor_check.py --port "$PORT"
pause_end
