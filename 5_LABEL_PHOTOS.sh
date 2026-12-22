#!/bin/bash
source "$(dirname "$(readlink -f "$0")")/pi_common.sh"
echo "1 dog, 2 red, 3 yellow, 4 green, E empty photo, SPACE save + next, U undo, B back, Q quit"
python3 label_photos.py
pause_end
