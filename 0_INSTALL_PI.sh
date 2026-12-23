#!/bin/bash
# Raspberry Pi 4 - install everything ONCE (needs internet: phone hotspot / USB tethering / cable).
# Takes 15-40 minutes. Run:  bash 0_INSTALL_PI.sh
cd "$(dirname "$(readlink -f "$0")")" || exit 1
HERE="$(pwd)"
set -e
echo "=== 1/6  system programs (camera, OpenCV, serial) ==="
sudo apt update
sudo apt install -y python3-opencv python3-serial python3-picamera2 python3-numpy python3-venv python3-pip
echo "=== 2/6  Python box for the robot (~/robotenv) ==="
python3 -m venv --system-site-packages "$HOME/robotenv"
source "$HOME/robotenv/bin/activate"
# keep the SAME numpy the Pi's camera library (picamera2) was built with - never let pip change it
SYSNP=$(/usr/bin/python3 -c "import numpy; print(numpy.__version__)")
echo "numpy==$SYSNP" > "$HOME/robotenv/constraints.txt"
export PIP_CONSTRAINT="$HOME/robotenv/constraints.txt"
pip install --upgrade pip
RETRY=""
pip install --help | grep -q -- "--resume-retries" && RETRY="--resume-retries 50"   # phone hotspot drops: keep resuming
echo "=== 3/6  object detector (ultralytics) - the longest step ==="
# CPU-only torch: ~5x smaller download than the normal one (the Pi has no graphics card for it anyway)
pip install $RETRY torch torchvision --index-url https://download.pytorch.org/whl/cpu
pip install $RETRY ultralytics
echo "=== 4/6  allow the Arduino's USB port ==="
sudo usermod -aG dialout "$USER"
chmod +x "$HERE"/*.sh || true
bash "$HERE/FIX_PI_USB.sh" --no-pause || true
echo "=== 5/6  make the detector fast (NCNN copy of best.pt) ==="
set +e
bash "$HERE/SPEED_UP_MODEL.sh" --no-pause
set -e
echo "=== 6/6  desktop icons ==="
mkdir -p "$HOME/Desktop"
make_icon() {   # name  script
  cat > "$HOME/Desktop/robot-$2.desktop" <<EOD
[Desktop Entry]
Type=Application
Name=$1
Exec=lxterminal -t "$1" -e bash "$HERE/$2.sh"
Icon=applications-science
Terminal=false
EOD
  chmod +x "$HOME/Desktop/robot-$2.desktop"
}
make_icon "Robot 1 CALIBRATE" 1_CALIBRATE
make_icon "Robot 2 DRY TEST" 2_DRY_TEST
make_icon "Robot 3 DRIVE" 3_DRIVE
make_icon "Robot 3 DRIVE (no screen)" 3_DRIVE_NO_SCREEN
make_icon "Robot 4 TAKE PHOTOS" 4_TAKE_PHOTOS
make_icon "Robot 7 MOTOR TEST" 7_MOTOR_TEST
make_icon "Robot 8 SENSOR CHECK" 8_SENSOR_CHECK
make_icon "Robot CAMERA MEASURE" CAMERA_MEASURE
python3 -c "import cv2, serial, numpy, picamera2, ultralytics; print('ALL OK: OpenCV', cv2.__version__, '| numpy', numpy.__version__)"
echo
echo "DONE. Restart the Pi once now (the Arduino port permission needs it):  sudo reboot"
read -r -p "Press Enter to close..." _
