#!/bin/bash
source "$(dirname "$(readlink -f "$0")")/pi_common.sh"
echo "!! Training on the Pi takes MANY hours - the laptop (6_TRAIN.bat) is much faster. Ctrl+C to cancel."
python3 train_yolo.py --size 320 --batch 4 && bash SPEED_UP_MODEL.sh --no-pause
pause_end
