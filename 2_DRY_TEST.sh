#!/bin/bash
source "$(dirname "$(readlink -f "$0")")/pi_common.sh"
echo "Camera test - the wheels do NOT move. SPACE = go/pause, V = debug, Q = quit"
python3 vision_drive.py --dry-run --tape "$TAPE" --lights "$LIGHTS" --cam "$CAM" $LITE
pause_end
