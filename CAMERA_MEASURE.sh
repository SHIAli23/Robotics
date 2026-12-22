#!/bin/bash
source "$(dirname "$(readlink -f "$0")")/pi_common.sh"
echo "Measure the camera once. You need: a ruler, and something with a known width (A4 sheet = 21 cm)."
read -r -p "Height of the camera LENS above the floor in cm (Enter = skip): " HCM
read -r -p "Width of your object in cm [21]: " WCM
read -r -p "Distance from the lens to the object in cm [30]: " DCM
ARGS="--width-cm ${WCM:-21} --dist-cm ${DCM:-30} --cam $CAM"
[ -n "$HCM" ] && ARGS="$ARGS --height-cm $HCM"
python3 camera_measure.py $ARGS
pause_end
