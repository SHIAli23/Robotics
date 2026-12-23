#!/bin/bash
source "$(dirname "$(readlink -f "$0")")/pi_common.sh"
echo "Close all other robot programs + the Arduino IDE first. Takes about 2 minutes. Wheels do not move."
echo "WATCH the small TX light on the Arduino: does it keep blinking when the text says QUIET?"
python3 pi_link_test.py --port "$PORT"
pause_end
