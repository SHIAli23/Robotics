#!/bin/bash
source "$(dirname "$(readlink -f "$0")")/pi_common.sh"
echo "LIFT THE ROBOT. Close the robot program first."
python3 motor_test.py --port "$PORT"
pause_end
