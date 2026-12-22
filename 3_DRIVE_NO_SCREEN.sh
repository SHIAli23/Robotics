#!/bin/bash
# Drive with NO screen / keyboard on the robot: it starts by itself START_DELAY seconds after everything is ready.
# Stop: pick the robot up and tilt it more than 35 deg (gyro), or type  s + Enter  in this window if a keyboard/screen is attached.
source "$(dirname "$(readlink -f "$0")")/pi_common.sh"
echo "Robot starts driving BY ITSELF $START_DELAY s after it is ready. Put it at START."
python3 vision_drive.py --headless --go-after "$START_DELAY" --port "$PORT" --tape "$TAPE" --lights "$LIGHTS" --cam "$CAM" $LITE
pause_end
