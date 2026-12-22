#!/bin/bash
source "$(dirname "$(readlink -f "$0")")/pi_common.sh"
echo "SPACE = photo, A = auto photo every 0.7 s, Q = quit"
python3 take_photos.py --cam "$CAM"
pause_end
