#!/bin/bash
source "$(dirname "$(readlink -f "$0")")/pi_common.sh"
echo "Click the video window: SPACE = go/pause, ESC = emergency stop (saves black box video), +/- speed, T = save camera angle, B = save video, Q = quit. Problems? see TROUBLESHOOTING.md"
python3 vision_drive.py --port "$PORT" --tape "$TAPE" --lights "$LIGHTS" --cam "$CAM" $LITE
pause_end
