#!/bin/bash
source "$(dirname "$(readlink -f "$0")")/pi_common.sh"
echo "Hold the card in front of the ROBOT camera. 1 + click red, 2 + yellow, 3 + green, 4 + click the BLUE centre line, S save, Q quit"
python3 vision_drive.py --calibrate --lights "$LIGHTS" --cam "$CAM"
pause_end
