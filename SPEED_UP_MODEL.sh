#!/bin/bash
# Makes a fast copy of best.pt for the Pi (NCNN, 320 px). Run again every time you get a NEW best.pt.
# Needs internet the first time (1-3 minutes).
source "$(dirname "$(readlink -f "$0")")/pi_common.sh"
if [ ! -f best.pt ]; then echo "!! best.pt not found next to this file"; [ "$1" = "--no-pause" ] || pause_end; exit 1; fi
echo "Making best_ncnn_model (fast detector, 320 px) ... 1-3 minutes"
python3 - <<'PY'
from ultralytics import YOLO
YOLO("best.pt").export(format="ncnn", imgsz=320)
print("OK - vision_drive.py uses best_ncnn_model by itself now")
PY
[ "$1" = "--no-pause" ] || pause_end
