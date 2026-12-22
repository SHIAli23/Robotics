#!/bin/bash
source "$(dirname "$(readlink -f "$0")")/pi_common.sh"
echo "Shows the distance sensor robot (sensor_only.ino must be uploaded). Q = close."
python3 sensor_view.py --port "$PORT"
pause_end
